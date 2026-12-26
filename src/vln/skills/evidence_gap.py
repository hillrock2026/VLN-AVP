"""CAP-17.02-03-02A: production evidence-gap analysis and re-observation requests.

The production SkillGraphValidator answers "is this graph structurally and
evidentially executable?". When it is not, this module answers the follow-up
questions a re-observation stage needs:

* which fact is missing (structured gap type, not an exception string);
* which target / region / candidate / graph node it belongs to;
* whether a sensor observation can actually close it;
* if so, exactly what must be observed and what would count as complete;
* if not, why no sensor request may be generated.

The analyzer consumes the *real* production inputs:

    SkillGraph  +  ValidationResult  +  CompositionResult
      +  PlanningEvidence (CandidateContract + CandidateSource)
      +  SceneEvidenceContext (real Ego / occupancy / target evidence)

It never re-plans, never re-validates, never changes the validator's ``ok`` /
``execution_ready`` / node states, never authorizes Kernel execution and never
claims that a request produced evidence. A request is an instruction for a
later stage, not evidence.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from .candidate_contract import CandidateContract
from .composer import CompositionResult
from .graph import SkillGraph
from .planning import JointCandidateEvidence, PlanningEvidence
from .registry import SkillRegistry
from .validator import (
    IssueCode,
    NodeReadiness,
    ValidationResult,
)

__all__ = [
    "EVIDENCE_GAP_SCHEMA",
    "REOBSERVATION_REQUEST_SCHEMA",
    "EVIDENCE_GAP_ANALYZER_VERSION",
    "AnalysisStatus",
    "GapStatus",
    "GapType",
    "GraphReadiness",
    "ObservationFeasibility",
    "RequestStatus",
    "SensorCapabilities",
    "SceneEvidenceContext",
    "EvidenceGap",
    "ReobservationRequest",
    "EvidenceGapReport",
    "EvidenceGapAnalyzer",
    "validate_evidence_gap_report",
]

EVIDENCE_GAP_SCHEMA = "vln.skills.evidence_gap.v1"
REOBSERVATION_REQUEST_SCHEMA = "vln.skills.reobservation_request.v1"
EVIDENCE_GAP_ANALYZER_VERSION = "cap-17-02-03-02a.v1"

MODALITY_RGB = "rgb"
MODALITY_OCCUPANCY = "occupancy_grid"
MODALITY_EGO = "ego_state"

CELL_UNKNOWN = "UNKNOWN"
COORDINATE_FRAME_WORLD = "world"

#: Kept identical to the production Ego/image association skew so the analyzer
#: judges freshness with the same real bound, never a relaxed one.
DEFAULT_EGO_FRAME_SKEW = 30

_VERIFIED_GEOMETRY_STATUSES = frozenset(
    {"valid", "production", "production_route", "verified"}
)
_PRODUCTION_ENTRY_GEOMETRY_STATUSES = frozenset(
    {"production_route", "valid", "production"}
)


class GapType:
    TARGET_BOUNDARY_UNVERIFIED = "TARGET_BOUNDARY_UNVERIFIED"
    OCCUPANCY_UNKNOWN = "OCCUPANCY_UNKNOWN"
    TARGET_POSE_UNCERTAIN = "TARGET_POSE_UNCERTAIN"
    TARGET_IDENTITY_UNVERIFIED = "TARGET_IDENTITY_UNVERIFIED"
    EGO_EVIDENCE_STALE_OR_UNASSOCIATED = "EGO_EVIDENCE_STALE_OR_UNASSOCIATED"
    OBSTACLE_OCCLUSION = "OBSTACLE_OCCLUSION"
    EVIDENCE_CONFLICT = "EVIDENCE_CONFLICT"
    NON_OBSERVABLE_OR_NON_SENSOR_GAP = "NON_OBSERVABLE_OR_NON_SENSOR_GAP"

    ALL = frozenset(
        {
            TARGET_BOUNDARY_UNVERIFIED,
            OCCUPANCY_UNKNOWN,
            TARGET_POSE_UNCERTAIN,
            TARGET_IDENTITY_UNVERIFIED,
            EGO_EVIDENCE_STALE_OR_UNASSOCIATED,
            OBSTACLE_OCCLUSION,
            EVIDENCE_CONFLICT,
            NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        }
    )


class GapStatus:
    OPEN = "OPEN"
    REQUIRES_SPATIAL_ASSOCIATION = "REQUIRES_SPATIAL_ASSOCIATION"
    UNRESOLVABLE_BY_CURRENT_OBSERVATION = (
        "UNRESOLVABLE_BY_CURRENT_OBSERVATION"
    )


class ObservationFeasibility:
    OBSERVABLE = "OBSERVABLE"
    OBSERVABLE_WITH_CONSTRAINTS = "OBSERVABLE_WITH_CONSTRAINTS"
    REQUIRES_SPATIAL_ASSOCIATION = "REQUIRES_SPATIAL_ASSOCIATION"
    REQUIRES_CONFLICT_RESOLUTION = "REQUIRES_CONFLICT_RESOLUTION"
    UNOBSERVABLE = "UNOBSERVABLE"


class RequestStatus:
    PENDING = "PENDING"
    READY_FOR_OBSERVATION = "READY_FOR_OBSERVATION"
    BLOCKED = "BLOCKED"
    UNOBSERVABLE = "UNOBSERVABLE"
    #: Declared for the 02B vocabulary. 02A never emits it: only a later stage
    #: that has actually verified new evidence may mark a request complete.
    COMPLETED = "COMPLETED"

    ALL = frozenset(
        {PENDING, READY_FOR_OBSERVATION, BLOCKED, UNOBSERVABLE, COMPLETED}
    )


class AnalysisStatus:
    COMPLETE = "COMPLETE"
    FAILED = "FAILED"
    NOT_ANALYZED = "NOT_ANALYZED"


class GraphReadiness:
    READY = "READY"
    PENDING_EVIDENCE = "PENDING_EVIDENCE"
    BLOCKED_GRAPH = "BLOCKED_GRAPH"
    NOT_EVALUATED = "NOT_EVALUATED"


_FEASIBILITY_RANK = {
    ObservationFeasibility.OBSERVABLE: 0,
    ObservationFeasibility.OBSERVABLE_WITH_CONSTRAINTS: 1,
    ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION: 2,
    ObservationFeasibility.REQUIRES_SPATIAL_ASSOCIATION: 3,
    ObservationFeasibility.UNOBSERVABLE: 4,
}

_REQUEST_TYPE = {
    GapType.TARGET_BOUNDARY_UNVERIFIED: "VERIFY_TARGET_BOUNDARY",
    GapType.OCCUPANCY_UNKNOWN: "OBSERVE_OCCUPANCY_REGION",
    GapType.TARGET_POSE_UNCERTAIN: "VERIFY_TARGET_POSE",
    GapType.TARGET_IDENTITY_UNVERIFIED: "VERIFY_TARGET_IDENTITY",
    GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED: "REFRESH_EGO_EVIDENCE",
    GapType.OBSTACLE_OCCLUSION: "RESOLVE_OCCLUSION",
    GapType.EVIDENCE_CONFLICT: "INVESTIGATE_EVIDENCE_CONFLICT",
}

_REQUIRED_EVIDENCE_TYPE = {
    GapType.TARGET_BOUNDARY_UNVERIFIED: "VERIFIED_TARGET_BOUNDARY",
    GapType.OCCUPANCY_UNKNOWN: "OCCUPANCY_CLEAR_FOR_CANDIDATE_ROUTE",
    GapType.TARGET_POSE_UNCERTAIN: "VERIFIED_TARGET_POSE",
    GapType.TARGET_IDENTITY_UNVERIFIED: "VERIFIED_TARGET_IDENTITY",
    GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED: "FRESH_EGO_FRAME_ASSOCIATION",
    GapType.OBSTACLE_OCCLUSION: "RESOLVED_OCCLUSION",
    GapType.EVIDENCE_CONFLICT: "RESOLVED_EVIDENCE_CONFLICT",
}

_REQUIRED_MODALITIES = {
    GapType.TARGET_BOUNDARY_UNVERIFIED: (MODALITY_RGB,),
    GapType.OCCUPANCY_UNKNOWN: (MODALITY_OCCUPANCY,),
    GapType.TARGET_POSE_UNCERTAIN: (MODALITY_RGB,),
    GapType.TARGET_IDENTITY_UNVERIFIED: (MODALITY_RGB,),
    GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED: (MODALITY_EGO,),
    GapType.OBSTACLE_OCCLUSION: (MODALITY_RGB, MODALITY_OCCUPANCY),
    GapType.EVIDENCE_CONFLICT: (),
}

_GOAL = {
    "VERIFY_TARGET_BOUNDARY": (
        "Capture real observations that can verify the specified target boundary "
        "region; an estimated boundary must not be promoted to verified."
    ),
    "OBSERVE_OCCUPANCY_REGION": (
        "Capture real occupancy evidence for the specified cells on the current "
        "candidate route; UNKNOWN must remain UNKNOWN until measured."
    ),
    "VERIFY_TARGET_POSE": (
        "Capture real target pose evidence sufficient to verify the target entry "
        "position and heading used by the EntryRoute."
    ),
    "VERIFY_TARGET_IDENTITY": (
        "Capture real observations that associate the requested target identity "
        "with the measured target geometry."
    ),
    "REFRESH_EGO_EVIDENCE": (
        "Acquire a fresh Ego frame/pose association that is consistent with the "
        "occupancy evidence revision and frame window."
    ),
    "RESOLVE_OCCLUSION": (
        "Observe the occluded region from a viewpoint where the line of sight is "
        "not blocked; do not treat an occluded region as clear."
    ),
    "INVESTIGATE_EVIDENCE_CONFLICT": (
        "Investigate the conflicting evidence sources and their association; a "
        "conflict is not cleared by simply looking again."
    ),
}

_PRIORITY = {
    GapType.TARGET_BOUNDARY_UNVERIFIED: "HIGH",
    GapType.OCCUPANCY_UNKNOWN: "HIGH",
    GapType.OBSTACLE_OCCLUSION: "HIGH",
    GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED: "HIGH",
    GapType.EVIDENCE_CONFLICT: "HIGH",
    GapType.TARGET_POSE_UNCERTAIN: "MEDIUM",
    GapType.TARGET_IDENTITY_UNVERIFIED: "MEDIUM",
}

#: Composer evidence-gap vocabulary -> gap semantics.
_COMPOSITION_GAP_MAP: Mapping[str, tuple[str, str, str]] = {
    # composer gap -> (gap type, reason code, observation feasibility)
    "occupancy_grid_unavailable": (
        GapType.OCCUPANCY_UNKNOWN,
        "OCCUPANCY_GRID_UNAVAILABLE",
        ObservationFeasibility.OBSERVABLE,
    ),
    "target_geometry_incomplete": (
        GapType.TARGET_BOUNDARY_UNVERIFIED,
        "TARGET_GEOMETRY_INCOMPLETE",
        ObservationFeasibility.OBSERVABLE,
    ),
    "target_identity_unverified": (
        GapType.TARGET_IDENTITY_UNVERIFIED,
        "TARGET_IDENTITY_UNVERIFIED",
        ObservationFeasibility.OBSERVABLE,
    ),
    "entry_direction_ambiguous": (
        GapType.TARGET_POSE_UNCERTAIN,
        "ENTRY_DIRECTION_AMBIGUOUS",
        ObservationFeasibility.OBSERVABLE,
    ),
    "connector_required_unavailable": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CONNECTOR_CAPABILITY_UNAVAILABLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "geometry_not_production_ready": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "ENTRY_GEOMETRY_NOT_PRODUCTION",
        ObservationFeasibility.UNOBSERVABLE,
    ),
}

#: Graph ``unresolved_unknowns`` vocabulary (composer-owned, structured).
_UNRESOLVED_UNKNOWN_MAP: Mapping[str, tuple[str, str, str]] = {
    "target_geometry_incomplete": (
        GapType.TARGET_BOUNDARY_UNVERIFIED,
        "TARGET_GEOMETRY_INCOMPLETE",
        ObservationFeasibility.OBSERVABLE,
    ),
    "entry_direction_ambiguous": (
        GapType.TARGET_POSE_UNCERTAIN,
        "ENTRY_DIRECTION_AMBIGUOUS",
        ObservationFeasibility.OBSERVABLE,
    ),
    "occupancy_grid_unavailable": (
        GapType.OCCUPANCY_UNKNOWN,
        "OCCUPANCY_GRID_UNAVAILABLE",
        ObservationFeasibility.OBSERVABLE,
    ),
}

#: Capability fact -> gap semantics. ``None`` feasibility means the decision
#: depends on the fact value (see :func:`_fact_gap`).
_FACT_GAP_MAP: Mapping[str, tuple[str, str, Optional[str]]] = {
    "target_identity_bound": (
        GapType.TARGET_IDENTITY_UNVERIFIED,
        "TARGET_IDENTITY_UNVERIFIED",
        ObservationFeasibility.OBSERVABLE,
    ),
    "target_geometry_measured": (
        GapType.TARGET_BOUNDARY_UNVERIFIED,
        "TARGET_GEOMETRY_NOT_MEASURED",
        ObservationFeasibility.OBSERVABLE,
    ),
    "alignment_target_available": (
        GapType.TARGET_POSE_UNCERTAIN,
        "ALIGNMENT_TARGET_UNAVAILABLE",
        ObservationFeasibility.OBSERVABLE,
    ),
    "entry_geometry_resolved": (
        GapType.TARGET_POSE_UNCERTAIN,
        "ENTRY_GEOMETRY_UNRESOLVED",
        ObservationFeasibility.OBSERVABLE,
    ),
    "occupancy_grid_available": (
        GapType.OCCUPANCY_UNKNOWN,
        "OCCUPANCY_GRID_UNAVAILABLE",
        ObservationFeasibility.OBSERVABLE,
    ),
    "pose_conditioned_entry_clearance": (
        GapType.OCCUPANCY_UNKNOWN,
        "ENTRY_CLEARANCE_UNKNOWN",
        None,
    ),
    "connector_scene_available": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CONNECTOR_SCENE_UNAVAILABLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "measured_bay_geometry_available": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "APPROACH_SCENE_UNAVAILABLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "vehicle_stopped": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "VEHICLE_NOT_STOPPED",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "no_collision": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "COLLISION_PRESENT",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "completion_authority": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "COMPLETION_AUTHORITY_UNAVAILABLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "pose_conditioned_candidate_feasible": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CANDIDATE_INFEASIBLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "pose_conditioned_entry_reachability": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "ENTRY_UNREACHABLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "candidate_contract_complete": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CANDIDATE_CONTRACT_INCOMPLETE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "candidate_contract_consistent": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CANDIDATE_CONTRACT_INCONSISTENT",
        ObservationFeasibility.UNOBSERVABLE,
    ),
}

#: Validator issue codes that can never be closed by a sensor observation.
_NON_OBSERVABLE_ISSUE_CODES = frozenset(
    {
        IssueCode.UNKNOWN_SKILL,
        IssueCode.VERSION_MISMATCH,
        IssueCode.SKILL_UNAVAILABLE,
        IssueCode.MOTION_ENTRY_NODE,
        IssueCode.AUTHORIZATION_PRECLAIMED,
        IssueCode.INPUT_MISSING,
        IssueCode.INPUT_UNKNOWN_PORT,
        IssueCode.INPUT_TYPE_MISMATCH,
        IssueCode.INPUT_LITERAL_TYPE,
        IssueCode.BINDING_NODE_UNKNOWN,
        IssueCode.BINDING_OUTPUT_UNKNOWN,
        IssueCode.ILLEGAL_BINDING_ORDER,
        IssueCode.PLAN_INFEASIBLE,
        IssueCode.PLAN_JOINT_ENTRY_FAILED,
        IssueCode.PLAN_SELECTED_SKILL_MISMATCH,
        IssueCode.PLAN_CONNECTOR_NOT_EVALUATED,
        IssueCode.PLAN_GEOMETRY_NOT_PRODUCTION,
        IssueCode.JOINT_PLAN_INFEASIBLE,
        IssueCode.JOINT_PLAN_INCOMPLETE,
        IssueCode.JOINT_PLAN_MISSING_APPROACH,
        IssueCode.JOINT_PLAN_CANDIDATE_MISMATCH,
        IssueCode.JOINT_PLAN_SKILL_MISMATCH,
        IssueCode.JOINT_PLAN_NOT_CONSUMED,
        IssueCode.JOINT_EXECUTION_PLAN_NOT_CONSUMED,
        IssueCode.CANDIDATE_CONTRACT_INVALID,
        IssueCode.CANDIDATE_PROVENANCE_MISSING,
        IssueCode.CANDIDATE_IDENTITY_MISMATCH,
        IssueCode.CANDIDATE_ROUND_MIX,
        IssueCode.CANDIDATE_PARAMETER_MISSING,
        IssueCode.CANDIDATE_PARAMETER_MISMATCH,
        IssueCode.CANDIDATE_DEFAULT_VALUE_USED,
        IssueCode.CANDIDATE_GEOMETRY_MISSING,
        IssueCode.CANDIDATE_GEOMETRY_INVALID,
        IssueCode.CANDIDATE_GEOMETRY_MISMATCH,
        IssueCode.CANDIDATE_WAYPOINT_MISMATCH,
        IssueCode.CANDIDATE_HEADING_MISMATCH,
        IssueCode.CANDIDATE_GEOMETRY_HASH_MISMATCH,
        IssueCode.CANDIDATE_NODE_HASH_MISMATCH,
        IssueCode.CANDIDATE_SOURCE_GEOMETRY_MISMATCH,
        IssueCode.CANDIDATE_SOURCE_GEOMETRY_INVALID,
        IssueCode.CANDIDATE_NOT_EXECUTABLE_BUT_GRAPH_READY,
        IssueCode.BRANCH_UNKNOWN_STATE,
        IssueCode.BRANCH_TARGET_UNKNOWN,
        IssueCode.BRANCH_ACTION_MISMATCH,
        IssueCode.BRANCH_BACKWARD_EDGE,
        IssueCode.BRANCH_TARGET_HAS_DEPENDENTS,
        IssueCode.MISSING_COMPLETION_GATE,
        IssueCode.COMPLETION_GATE_NOT_TERMINAL,
        IssueCode.COMPLETION_GATE_WITHOUT_VERIFICATION,
        IssueCode.MULTIPLE_COMPLETION_GATES,
    }
)

#: Planning verdict / candidate classification tokens mapped to gaps.
_PLANNING_CLASSIFICATION_MAP: Mapping[str, tuple[str, str, str]] = {
    "PENDING_BOUNDARY_VERIFICATION": (
        GapType.TARGET_BOUNDARY_UNVERIFIED,
        "PENDING_BOUNDARY_VERIFICATION",
        ObservationFeasibility.OBSERVABLE,
    ),
    "BAY_BOUNDARY_PREDICTION": (
        GapType.TARGET_BOUNDARY_UNVERIFIED,
        "BAY_BOUNDARY_PREDICTION",
        ObservationFeasibility.OBSERVABLE,
    ),
    "UNKNOWN": (
        GapType.OCCUPANCY_UNKNOWN,
        "UNKNOWN_CLEARANCE",
        ObservationFeasibility.OBSERVABLE,
    ),
    "OUTSIDE_GRID": (
        GapType.OCCUPANCY_UNKNOWN,
        "OUTSIDE_SCENE_COVERAGE",
        ObservationFeasibility.OBSERVABLE_WITH_CONSTRAINTS,
    ),
    "INFEASIBLE_KNOWN_OBSTACLE": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "KNOWN_OBSTACLE_PRESENT",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "INFEASIBLE_GEOMETRY": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CANDIDATE_GEOMETRY_INFEASIBLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "INFEASIBLE_KINEMATICS": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CANDIDATE_KINEMATICS_INFEASIBLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "ENTRY_INCOMPATIBLE": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "ENTRY_INCOMPATIBLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "INFEASIBLE": (
        GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
        "CANDIDATE_INFEASIBLE",
        ObservationFeasibility.UNOBSERVABLE,
    ),
    "EVIDENCE_CONFLICT": (
        GapType.EVIDENCE_CONFLICT,
        "PLANNER_EVIDENCE_CONFLICT",
        ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION,
    ),
}

_OCCUPANCY_NODE_IDS = (
    "plan_approach",
    "plan_connector",
    "derive_entry_geometry",
    "verify_target_occupancy",
    "enter_bay",
    "verify_entry",
    "refine_pose",
)
_GEOMETRY_NODE_IDS = (
    "plan_approach",
    "plan_connector",
    "derive_entry_geometry",
    "align_vehicle",
    "verify_alignment",
    "enter_bay",
    "verify_entry",
    "refine_pose",
)
_TARGET_NODE_IDS = (
    "bind_target",
    "plan_approach",
    "derive_entry_geometry",
    "align_vehicle",
    "enter_bay",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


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


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(float(value), digits)


def _dedupe_sorted(values: Sequence[str]) -> tuple[str, ...]:
    return tuple(sorted({str(item) for item in values if str(item)}))


def _as_float(value: Any) -> Optional[float]:
    if type(value) in (int, float) and math.isfinite(float(value)):
        return float(value)
    return None


def _as_int(value: Any) -> Optional[int]:
    if type(value) is int:
        return value
    if type(value) is float and math.isfinite(value) and value.is_integer():
        return int(value)
    return None


def _point_segment_distance(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _polyline_distance(
    px: float, py: float, points: Sequence[Sequence[float]]
) -> float:
    if not points:
        return math.inf
    if len(points) == 1:
        return math.hypot(px - float(points[0][0]), py - float(points[0][1]))
    best = math.inf
    for first, second in zip(points, points[1:]):
        best = min(
            best,
            _point_segment_distance(
                px,
                py,
                float(first[0]),
                float(first[1]),
                float(second[0]),
                float(second[1]),
            ),
        )
    return best


def _bbox(
    points: Sequence[Sequence[float]],
) -> Optional[list[float]]:
    if not points:
        return None
    xs = [float(point[0]) for point in points]
    ys = [float(point[1]) for point in points]
    return [
        round(min(xs), 6),
        round(max(xs), 6),
        round(min(ys), 6),
        round(max(ys), 6),
    ]


def _polygon_segments(
    polygon: Sequence[Sequence[float]],
) -> list[list[list[float]]]:
    points = [[round(float(p[0]), 6), round(float(p[1]), 6)] for p in polygon]
    if len(points) < 2:
        return []
    return [
        [points[index], points[(index + 1) % len(points)]]
        for index in range(len(points))
    ]


@dataclass(frozen=True)
class SensorCapabilities:
    """The sensor/telemetry modalities this scene can actually provide."""

    available_modalities: Optional[frozenset[str]] = None
    source: str = ""

    @property
    def known(self) -> bool:
        return self.available_modalities is not None

    def missing(self, required: Sequence[str]) -> tuple[str, ...]:
        if self.available_modalities is None:
            return tuple(sorted(set(required)))
        return tuple(
            sorted(
                {
                    str(item)
                    for item in required
                    if str(item) not in self.available_modalities
                }
            )
        )

    def to_metadata(self) -> dict:
        return {
            "available_modalities": (
                None
                if self.available_modalities is None
                else sorted(self.available_modalities)
            ),
            "capability_status": (
                "UNKNOWN"
                if self.available_modalities is None
                else "DECLARED"
            ),
            "source": self.source,
        }

    @classmethod
    def unknown(cls) -> "SensorCapabilities":
        return cls(available_modalities=None, source="not_declared")

    @classmethod
    def from_bundle(cls, bundle: Any) -> "SensorCapabilities":
        if bundle is None:
            return cls.unknown()
        modalities: set[str] = set()
        if tuple(getattr(bundle, "images", ()) or ()):
            modalities.add(MODALITY_RGB)
        occupancy = getattr(bundle, "occupancy", None)
        if isinstance(occupancy, Mapping) and occupancy.get("grid_available"):
            modalities.add(MODALITY_OCCUPANCY)
        if str(getattr(bundle, "ego_status", "")) == "AVAILABLE":
            modalities.add(MODALITY_EGO)
        return cls(
            available_modalities=frozenset(modalities),
            source="scene_evidence_bundle",
        )


@dataclass(frozen=True)
class SceneEvidenceContext:
    """Serialisable view of one real scene's evidence for gap analysis.

    Built from the production :class:`PoseConditionedPlan` (real Ego actor,
    measured occupancy, measured target). The analyzer never invents any of
    these values; an absent value stays ``None`` and is reported as missing.
    """

    scene_id: str = ""
    scene_revision: str = ""
    occupancy_scene_id: Optional[str] = None
    bundle_scene_id: Optional[str] = None
    task_id: str = ""
    ego_actor_id: Optional[int] = None
    ego_type_id: str = ""
    ego_frame: Optional[int] = None
    ego_captured_at_utc: Optional[str] = None
    ego_status: str = "UNKNOWN"
    ego_stopped: Optional[bool] = None
    ego_pose: Mapping[str, Any] = field(default_factory=dict)
    occupancy_run_id: Optional[str] = None
    occupancy_frame_before: Optional[int] = None
    occupancy_frame_after: Optional[int] = None
    occupancy_captured_at_utc: Optional[str] = None
    occupancy_digest: Optional[str] = None
    occupancy_status_counts: Mapping[str, int] = field(default_factory=dict)
    occupancy_coverage_xy: Optional[tuple[float, float, float, float]] = None
    occupancy_step_m: Optional[float] = None
    unknown_cells: tuple[tuple[int, int, float, float], ...] = ()
    target_id: str = ""
    target_bay_id: str = ""
    target_slot_node_id: str = ""
    target_registration_id: str = ""
    target_geometry_status: str = ""
    target_boundary_verified: Optional[bool] = None
    target_boundary_polygon: tuple[tuple[float, float], ...] = ()
    target_entry_xy: Optional[tuple[float, float]] = None
    target_reference_xy: Optional[tuple[float, float]] = None
    target_reference_heading_deg: Optional[float] = None
    target_source_evidence: tuple[str, ...] = ()
    target_evidence_hashes: Mapping[str, str] = field(default_factory=dict)
    coordinate_frame: str = COORDINATE_FRAME_WORLD
    image_associations: tuple[Mapping[str, Any], ...] = ()
    clearance_status: Optional[str] = None
    clearance_identity_status: Optional[str] = None
    clearance_revision_status: Optional[str] = None
    clearance_coverage_status: Optional[str] = None
    clearance_unknown_cell_count: int = 0
    clearance_unknown_cell_ids: tuple[str, ...] = ()
    clearance_blocked_cell_count: int = 0
    clearance_conflict_cell_count: int = 0
    clearance_conflict_cell_ids: tuple[str, ...] = ()
    clearance_issues: tuple[str, ...] = ()
    connector_unknown_pose_count: int = 0
    connector_known_obstacle_pose_count: int = 0
    connector_outside_coverage_pose_count: int = 0
    route_points: tuple[tuple[float, float], ...] = ()
    route_source: str = ""
    footprint_half_width_m: Optional[float] = None
    footprint_half_length_m: Optional[float] = None
    candidate_id: str = ""
    frame_skew_limit: int = DEFAULT_EGO_FRAME_SKEW
    provenance: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_plan(
        cls,
        plan: Any,
        *,
        bundle: Any = None,
        frame_skew_limit: int = DEFAULT_EGO_FRAME_SKEW,
    ) -> "SceneEvidenceContext":
        ego = getattr(plan, "ego", None)
        occupancy = getattr(plan, "occupancy", None)
        target = getattr(plan, "target", None)
        alignment = getattr(target, "alignment_target", target)
        bay = getattr(target, "bay", None)
        clearance = getattr(plan, "clearance", None)
        focus = getattr(plan, "selected", None) or getattr(plan, "focus", None)
        route = getattr(plan, "entry_route", None)
        connector = (
            {}
            if focus is None
            else dict(getattr(focus, "connector", {}) or {})
        )

        scene_id = str(getattr(plan, "scene_id", "") or "")
        occupancy_scene_id = (
            None
            if occupancy is None
            else str(getattr(occupancy, "scene_id", "") or "") or None
        )
        occupancy_run_id = (
            None
            if occupancy is None
            else str(getattr(occupancy, "source_run_id", "") or "") or None
        )
        scene_revision = occupancy_run_id or scene_id

        unknown_cells: list[tuple[int, int, float, float]] = []
        status_counts: dict[str, int] = {}
        step_m = None
        coverage = None
        occupancy_digest = None
        if occupancy is not None:
            statuses = tuple(getattr(occupancy, "statuses", ()) or ())
            if statuses:
                occupancy_digest = hashlib.sha256(
                    ";".join(str(item) for item in statuses).encode("utf-8")
                ).hexdigest()
            nx = _as_int(getattr(occupancy, "nx", None))
            ny = _as_int(getattr(occupancy, "ny", None))
            origin = getattr(occupancy, "origin_xy", None)
            step_m = _as_float(getattr(occupancy, "step_m", None))
            for status in statuses:
                status_counts[str(status)] = status_counts.get(str(status), 0) + 1
            if nx and ny and origin is not None and step_m is not None:
                for index, status in enumerate(statuses):
                    if str(status) != CELL_UNKNOWN:
                        continue
                    iy, ix = divmod(index, nx)
                    unknown_cells.append(
                        (
                            ix,
                            iy,
                            round(float(origin[0]) + ix * step_m, 6),
                            round(float(origin[1]) + iy * step_m, 6),
                        )
                    )
            bounds = getattr(occupancy, "coverage_bounds", None)
            if bounds is not None and len(bounds) == 4:
                coverage = tuple(round(float(v), 6) for v in bounds)

        polygon: tuple[tuple[float, float], ...] = ()
        raw_polygon = (
            getattr(alignment, "bay_polygon", None)
            or getattr(bay, "slot_polygon", None)
            or ()
        )
        try:
            polygon = tuple(
                (round(float(point[0]), 6), round(float(point[1]), 6))
                for point in raw_polygon
            )
        except (TypeError, IndexError, ValueError):
            polygon = ()

        boundary_verified = getattr(target, "verified_boundary", None)
        if boundary_verified is None:
            geometry = str(getattr(alignment, "geometry_status", "") or "")
            boundary_verified = (
                geometry.strip().lower() in _VERIFIED_GEOMETRY_STATUSES
            )
        else:
            boundary_verified = bool(boundary_verified)
        if target is None:
            boundary_verified = None

        entry_xy = getattr(alignment, "entry_xy", None)
        reference_xy = getattr(alignment, "reference_xy", None)
        heading_rad = getattr(alignment, "reference_heading_rad", None)
        footprint = getattr(alignment, "footprint", None)
        half_width = _as_float(getattr(footprint, "half_width", None))
        half_length = _as_float(getattr(footprint, "half_length", None))

        route_points: tuple[tuple[float, float], ...] = ()
        raw_points = getattr(route, "points", None) if route is not None else None
        if raw_points:
            route_points = tuple(
                (round(float(point[0]), 6), round(float(point[1]), 6))
                for point in raw_points
            )

        image_association = getattr(plan, "image_association", None) or {}
        images = ()
        if isinstance(image_association, Mapping):
            images = tuple(
                dict(item)
                for item in image_association.get("images", ()) or ()
                if isinstance(item, Mapping)
            )

        identity = getattr(target, "identity", None)
        if not isinstance(identity, Mapping):
            identity = {}

        ego_status = (
            "AVAILABLE"
            if ego is not None
            else "UNAVAILABLE"
        )
        if bundle is not None:
            ego_status = str(getattr(bundle, "ego_status", ego_status))

        return cls(
            scene_id=scene_id,
            scene_revision=scene_revision,
            occupancy_scene_id=occupancy_scene_id,
            bundle_scene_id=(
                None if bundle is None else str(getattr(bundle, "scene_id", "") or "")
            ),
            task_id=str(getattr(plan, "task_id", "") or ""),
            ego_actor_id=_as_int(getattr(ego, "actor_id", None)),
            ego_type_id=str(getattr(ego, "type_id", "") or ""),
            ego_frame=_as_int(getattr(ego, "frame", None)),
            ego_captured_at_utc=(
                None
                if ego is None
                else str(getattr(ego, "captured_at_utc", "") or "") or None
            ),
            ego_status=ego_status,
            ego_stopped=(
                None
                if ego is None
                else bool(getattr(ego, "stopped", False))
            ),
            ego_pose={
                "x": _as_float(getattr(ego, "x", None)),
                "y": _as_float(getattr(ego, "y", None)),
                "yaw_deg": _as_float(getattr(ego, "yaw_deg", None)),
            },
            occupancy_run_id=occupancy_run_id,
            occupancy_frame_before=_as_int(
                getattr(occupancy, "frame_before", None)
            ),
            occupancy_frame_after=_as_int(
                getattr(occupancy, "frame_after", None)
            ),
            occupancy_captured_at_utc=(
                None
                if occupancy is None
                else str(getattr(occupancy, "captured_at_utc", "") or "") or None
            ),
            occupancy_digest=occupancy_digest,
            occupancy_status_counts=dict(sorted(status_counts.items())),
            occupancy_coverage_xy=coverage,
            occupancy_step_m=step_m,
            unknown_cells=tuple(unknown_cells),
            target_id=str(
                getattr(alignment, "target_id", "")
                or identity.get("target_id", "")
                or identity.get("bay_id", "")
                or ""
            ),
            target_bay_id=str(
                getattr(target, "bay_id", "")
                or getattr(alignment, "bay_id", "")
                or identity.get("bay_id", "")
                or ""
            ),
            target_slot_node_id=str(
                getattr(target, "slot_node_id", "")
                or getattr(alignment, "slot_node_id", "")
                or identity.get("slot_node_id", "")
                or ""
            ),
            target_registration_id=str(
                getattr(target, "registration_id", "")
                or identity.get("registration_id", "")
                or ""
            ),
            target_geometry_status=str(
                getattr(alignment, "geometry_status", "")
                or getattr(target, "geometry_status", "")
                or ""
            ),
            target_boundary_verified=boundary_verified,
            target_boundary_polygon=polygon,
            target_entry_xy=(
                None
                if entry_xy is None
                else (round(float(entry_xy[0]), 6), round(float(entry_xy[1]), 6))
            ),
            target_reference_xy=(
                None
                if reference_xy is None
                else (
                    round(float(reference_xy[0]), 6),
                    round(float(reference_xy[1]), 6),
                )
            ),
            target_reference_heading_deg=(
                None
                if heading_rad is None
                else round(math.degrees(float(heading_rad)), 6)
            ),
            target_source_evidence=tuple(
                str(item) for item in getattr(target, "source_evidence", ()) or ()
            ),
            target_evidence_hashes=dict(
                getattr(target, "evidence_sha256", {}) or {}
            ),
            coordinate_frame=str(
                getattr(occupancy, "coordinate_frame", COORDINATE_FRAME_WORLD)
                or COORDINATE_FRAME_WORLD
            ),
            image_associations=images,
            clearance_status=(
                None
                if clearance is None
                else str(getattr(clearance, "status", "") or "") or None
            ),
            clearance_identity_status=(
                None
                if clearance is None
                else str(getattr(clearance, "identity_status", "") or "") or None
            ),
            clearance_revision_status=(
                None
                if clearance is None
                else str(getattr(clearance, "revision_status", "") or "") or None
            ),
            clearance_coverage_status=(
                None
                if clearance is None
                else str(getattr(clearance, "coverage_status", "") or "") or None
            ),
            clearance_unknown_cell_count=int(
                getattr(clearance, "unknown_cell_count", 0) or 0
            ),
            clearance_unknown_cell_ids=tuple(
                str(item)
                for item in getattr(clearance, "unknown_cell_ids", ()) or ()
            ),
            clearance_blocked_cell_count=int(
                getattr(clearance, "blocked_cell_count", 0) or 0
            ),
            clearance_conflict_cell_count=int(
                getattr(clearance, "conflict_cell_count", 0) or 0
            ),
            clearance_conflict_cell_ids=tuple(
                str(item)
                for item in getattr(clearance, "conflict_cell_ids", ()) or ()
            ),
            clearance_issues=tuple(
                str(item) for item in getattr(clearance, "issues", ()) or ()
            ),
            connector_unknown_pose_count=int(
                connector.get("unknown_pose_count")
                or connector.get("unknown_cell_count")
                or 0
            ),
            connector_known_obstacle_pose_count=int(
                connector.get("known_obstacle_pose_count") or 0
            ),
            connector_outside_coverage_pose_count=int(
                connector.get("outside_coverage_pose_count") or 0
            ),
            route_points=route_points,
            route_source=str(
                getattr(route, "source", "")
                or getattr(route, "route_id", "")
                or ""
            ),
            footprint_half_width_m=half_width,
            footprint_half_length_m=half_length,
            candidate_id=str(getattr(focus, "candidate_id", "") or ""),
            frame_skew_limit=int(frame_skew_limit),
            provenance={
                "source": (
                    "vln.carla.scene_adaptive_planning:PoseConditionedPlan"
                ),
                "plan_scene_id": scene_id,
                "bundle_scene_id": (
                    None
                    if bundle is None
                    else str(getattr(bundle, "scene_id", "") or "")
                ),
                "occupancy_scene_id": occupancy_scene_id,
                "occupancy_run_id": occupancy_run_id,
                "ego_actor_id": _as_int(getattr(ego, "actor_id", None)),
                "ego_frame": _as_int(getattr(ego, "frame", None)),
                "candidate_id": str(getattr(focus, "candidate_id", "") or ""),
            },
        )


@dataclass(frozen=True)
class EvidenceGap:
    gap_id: str
    gap_type: str
    severity: str
    status: str
    reason_codes: tuple[str, ...]
    description: str
    affected_target_ids: tuple[str, ...]
    affected_node_ids: tuple[str, ...]
    affected_candidate_ids: tuple[str, ...]
    affected_regions: tuple[Mapping[str, Any], ...]
    source_issue_codes: tuple[str, ...]
    source_evidence_ids: tuple[str, ...]
    source_evidence_hashes: tuple[str, ...]
    required_evidence: tuple[str, ...]
    observation_feasibility: str
    provenance: Mapping[str, Any] = field(default_factory=dict)

    @property
    def reason_code(self) -> str:
        return self.reason_codes[0] if self.reason_codes else ""

    def to_dict(self) -> dict:
        return {
            "gap_id": self.gap_id,
            "gap_type": self.gap_type,
            "severity": self.severity,
            "status": self.status,
            "reason_code": self.reason_code,
            "reason_codes": list(self.reason_codes),
            "description": self.description,
            "affected_target_ids": list(self.affected_target_ids),
            "affected_node_ids": list(self.affected_node_ids),
            "affected_candidate_ids": list(self.affected_candidate_ids),
            "affected_regions": [_jsonable(item) for item in self.affected_regions],
            "source_issue_codes": list(self.source_issue_codes),
            "source_evidence_ids": list(self.source_evidence_ids),
            "source_evidence_hashes": list(self.source_evidence_hashes),
            "required_evidence": list(self.required_evidence),
            "observation_feasibility": self.observation_feasibility,
            "provenance": _jsonable(self.provenance),
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "EvidenceGap":
        """Rebuild a persisted gap for downstream request consumption."""

        gap_type = str(payload["gap_type"])
        if gap_type not in GapType.ALL:
            raise ValueError(f"unknown persisted gap type {gap_type!r}")
        reasons = payload.get("reason_codes")
        if reasons is None:
            single = payload.get("reason_code")
            reasons = () if not single else (single,)
        return cls(
            gap_id=str(payload["gap_id"]),
            gap_type=gap_type,
            severity=str(payload.get("severity", "ERROR")),
            status=str(payload.get("status", GapStatus.OPEN)),
            reason_codes=tuple(str(item) for item in reasons),
            description=str(payload.get("description", "")),
            affected_target_ids=tuple(
                str(item) for item in payload.get("affected_target_ids", ())
            ),
            affected_node_ids=tuple(
                str(item) for item in payload.get("affected_node_ids", ())
            ),
            affected_candidate_ids=tuple(
                str(item) for item in payload.get("affected_candidate_ids", ())
            ),
            affected_regions=tuple(
                dict(item)
                for item in payload.get("affected_regions", ())
                if isinstance(item, Mapping)
            ),
            source_issue_codes=tuple(
                str(item) for item in payload.get("source_issue_codes", ())
            ),
            source_evidence_ids=tuple(
                str(item) for item in payload.get("source_evidence_ids", ())
            ),
            source_evidence_hashes=tuple(
                str(item) for item in payload.get("source_evidence_hashes", ())
            ),
            required_evidence=tuple(
                str(item) for item in payload.get("required_evidence", ())
            ),
            observation_feasibility=str(
                payload.get(
                    "observation_feasibility",
                    ObservationFeasibility.OBSERVABLE,
                )
            ),
            provenance=dict(payload.get("provenance") or {}),
        )


@dataclass(frozen=True)
class ReobservationRequest:
    request_id: str
    gap_ids: tuple[str, ...]
    request_type: str
    target_entity: Mapping[str, Any]
    target_region: Mapping[str, Any]
    required_sensor_modalities: tuple[str, ...]
    observation_goal: str
    observation_constraints: tuple[str, ...]
    required_provenance: Mapping[str, Any]
    completion_criteria: Mapping[str, Any]
    priority: str
    blocking_nodes: tuple[str, ...]
    candidate_id: str
    scene_revision: str
    ego_frame_reference: Optional[int]
    status: str
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {
            "schema": REOBSERVATION_REQUEST_SCHEMA,
            "request_id": self.request_id,
            "gap_ids": list(self.gap_ids),
            "request_type": self.request_type,
            "target_entity": _jsonable(self.target_entity),
            "target_region": _jsonable(self.target_region),
            "required_sensor_modalities": list(self.required_sensor_modalities),
            "observation_goal": self.observation_goal,
            "observation_constraints": list(self.observation_constraints),
            "required_provenance": _jsonable(self.required_provenance),
            "completion_criteria": _jsonable(self.completion_criteria),
            "priority": self.priority,
            "blocking_nodes": list(self.blocking_nodes),
            "candidate_id": self.candidate_id,
            "scene_revision": self.scene_revision,
            "ego_frame_reference": self.ego_frame_reference,
            "status": self.status,
            "provenance": _jsonable(self.provenance),
        }

    @classmethod
    def from_dict(cls, payload: Mapping[str, Any]) -> "ReobservationRequest":
        return cls(
            request_id=str(payload["request_id"]),
            gap_ids=tuple(str(item) for item in payload.get("gap_ids", ())),
            request_type=str(payload["request_type"]),
            target_entity=dict(payload.get("target_entity") or {}),
            target_region=dict(payload.get("target_region") or {}),
            required_sensor_modalities=tuple(
                str(item)
                for item in payload.get("required_sensor_modalities", ())
            ),
            observation_goal=str(payload.get("observation_goal", "")),
            observation_constraints=tuple(
                str(item) for item in payload.get("observation_constraints", ())
            ),
            required_provenance=dict(payload.get("required_provenance") or {}),
            completion_criteria=dict(payload.get("completion_criteria") or {}),
            priority=str(payload.get("priority", "MEDIUM")),
            blocking_nodes=tuple(
                str(item) for item in payload.get("blocking_nodes", ())
            ),
            candidate_id=str(payload.get("candidate_id", "")),
            scene_revision=str(payload.get("scene_revision", "")),
            ego_frame_reference=(
                None
                if payload.get("ego_frame_reference") is None
                else int(payload["ego_frame_reference"])
            ),
            status=str(payload.get("status", RequestStatus.PENDING)),
            provenance=dict(payload.get("provenance") or {}),
        )


@dataclass(frozen=True)
class EvidenceGapReport:
    analysis_status: str
    scene_id: str
    scene_revision: str
    ego_actor_id: Optional[int]
    ego_frame: Optional[int]
    graph_id: str
    graph_fingerprint: str
    candidate_id: Optional[str]
    contract_id: Optional[str]
    validator_ok: bool
    validator_execution_ready: bool
    validator_issue_codes: tuple[str, ...]
    validator_warnings: tuple[Mapping[str, Any], ...]
    validator_node_statuses: Mapping[str, str]
    validator_checks: Mapping[str, bool]
    graph_readiness: str
    gaps: tuple[EvidenceGap, ...] = ()
    unresolvable_gaps: tuple[EvidenceGap, ...] = ()
    unassociated_evidence: tuple[Mapping[str, Any], ...] = ()
    reobservation_requests: tuple[ReobservationRequest, ...] = ()
    generated_at_utc: str = ""
    provenance: Mapping[str, Any] = field(default_factory=dict)
    error: Optional[Mapping[str, Any]] = None

    @property
    def summary(self) -> dict:
        conflicts = sum(
            1
            for gap in (*self.gaps, *self.unresolvable_gaps)
            if gap.gap_type == GapType.EVIDENCE_CONFLICT
        )
        return {
            "total_gaps": len(self.gaps) + len(self.unresolvable_gaps),
            "observable_gaps": len(self.gaps),
            "unresolvable_gaps": len(self.unresolvable_gaps),
            "conflicts": conflicts,
            "reobservation_requests": len(self.reobservation_requests),
            "unassociated_evidence": len(self.unassociated_evidence),
        }

    def to_metadata(self) -> dict:
        return {
            "schema_version": "1.0",
            "schema": EVIDENCE_GAP_SCHEMA,
            "analysis_status": self.analysis_status,
            "generated_at_utc": self.generated_at_utc,
            "scene_id": self.scene_id,
            "scene_revision": self.scene_revision,
            "ego_actor_id": self.ego_actor_id,
            "ego_frame": self.ego_frame,
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "candidate_id": self.candidate_id,
            "contract_id": self.contract_id,
            "validator_ok": self.validator_ok,
            "validator_execution_ready": self.validator_execution_ready,
            "validator_issue_codes": list(self.validator_issue_codes),
            "validator_warnings": [
                _jsonable(item) for item in self.validator_warnings
            ],
            "validator_node_statuses": dict(
                sorted(self.validator_node_statuses.items())
            ),
            "validator_checks": dict(sorted(self.validator_checks.items())),
            "graph_readiness": self.graph_readiness,
            "gaps": [gap.to_dict() for gap in self.gaps],
            "unresolvable_gaps": [
                gap.to_dict() for gap in self.unresolvable_gaps
            ],
            "unassociated_evidence": [
                _jsonable(item) for item in self.unassociated_evidence
            ],
            "reobservation_requests": [
                request.to_dict() for request in self.reobservation_requests
            ],
            "summary": self.summary,
            "provenance": _jsonable(self.provenance),
            "error": None if self.error is None else _jsonable(self.error),
        }

    def to_json(self, *, indent: int = 1) -> str:
        return json.dumps(
            self.to_metadata(), indent=indent, ensure_ascii=False, sort_keys=True
        )

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "EvidenceGapReport":
        """Rebuild a persisted report for CAP-17.02-03-02B consumption."""

        schema = payload.get("schema")
        if schema not in (None, EVIDENCE_GAP_SCHEMA):
            raise ValueError(f"unexpected evidence gap schema {schema!r}")
        return cls(
            analysis_status=str(payload.get("analysis_status", "")),
            scene_id=str(payload.get("scene_id", "")),
            scene_revision=str(payload.get("scene_revision", "")),
            ego_actor_id=(
                None
                if payload.get("ego_actor_id") is None
                else int(payload["ego_actor_id"])
            ),
            ego_frame=(
                None
                if payload.get("ego_frame") is None
                else int(payload["ego_frame"])
            ),
            graph_id=str(payload.get("graph_id", "")),
            graph_fingerprint=str(payload.get("graph_fingerprint", "")),
            candidate_id=(
                None
                if payload.get("candidate_id") is None
                else str(payload["candidate_id"])
            ),
            contract_id=(
                None
                if payload.get("contract_id") is None
                else str(payload["contract_id"])
            ),
            validator_ok=bool(payload.get("validator_ok", False)),
            validator_execution_ready=bool(
                payload.get("validator_execution_ready", False)
            ),
            validator_issue_codes=tuple(
                str(item) for item in payload.get("validator_issue_codes", ())
            ),
            validator_warnings=tuple(
                dict(item)
                for item in payload.get("validator_warnings", ())
                if isinstance(item, Mapping)
            ),
            validator_node_statuses={
                str(key): str(value)
                for key, value in (
                    payload.get("validator_node_statuses") or {}
                ).items()
            },
            validator_checks={
                str(key): bool(value)
                for key, value in (payload.get("validator_checks") or {}).items()
            },
            graph_readiness=str(payload.get("graph_readiness", "")),
            gaps=tuple(
                EvidenceGap.from_dict(item)
                for item in payload.get("gaps", ())
                if isinstance(item, Mapping)
            ),
            unresolvable_gaps=tuple(
                EvidenceGap.from_dict(item)
                for item in payload.get("unresolvable_gaps", ())
                if isinstance(item, Mapping)
            ),
            unassociated_evidence=tuple(
                dict(item)
                for item in payload.get("unassociated_evidence", ())
                if isinstance(item, Mapping)
            ),
            reobservation_requests=tuple(
                ReobservationRequest.from_dict(item)
                for item in payload.get("reobservation_requests", ())
                if isinstance(item, Mapping)
            ),
            generated_at_utc=str(payload.get("generated_at_utc", "")),
            provenance=dict(payload.get("provenance") or {}),
            error=(
                None
                if payload.get("error") is None
                else dict(payload["error"])
            ),
        )

    @classmethod
    def load(
        cls,
        path: str | Any,
        *,
        requests_path: str | Any = None,
    ) -> "EvidenceGapReport":
        from pathlib import Path

        report = cls.from_metadata(
            json.loads(Path(path).read_text(encoding="utf-8"))
        )
        if requests_path is not None and not report.reobservation_requests:
            payload = json.loads(
                Path(requests_path).read_text(encoding="utf-8")
            )
            requests = tuple(
                ReobservationRequest.from_dict(item)
                for item in payload
                if isinstance(item, Mapping)
            )
            report = replace(report, reobservation_requests=requests)
        return report

    @classmethod
    def _base(
        cls,
        *,
        analysis_status: str,
        graph: Optional[SkillGraph],
        validation: Optional[ValidationResult],
        scene: Optional[SceneEvidenceContext],
        composition_status: Optional[str],
        provenance: Mapping[str, Any],
        error: Optional[Mapping[str, Any]] = None,
    ) -> "EvidenceGapReport":
        graph = graph if isinstance(graph, SkillGraph) else None
        validation = (
            validation if isinstance(validation, ValidationResult) else None
        )
        scene = scene if isinstance(scene, SceneEvidenceContext) else None
        issues = () if validation is None else validation.issues
        warnings = tuple(
            issue.to_dict() for issue in issues if issue.severity == "warning"
        )
        error_codes = (
            ()
            if validation is None
            else tuple(
                issue.code for issue in issues if issue.severity == "error"
            )
        )
        return cls(
            analysis_status=analysis_status,
            scene_id=(
                "" if scene is None else scene.scene_id
            ) or ("" if graph is None else graph.scene_id),
            scene_revision="" if scene is None else scene.scene_revision,
            ego_actor_id=None if scene is None else scene.ego_actor_id,
            ego_frame=None if scene is None else scene.ego_frame,
            graph_id="" if graph is None else graph.graph_id,
            graph_fingerprint=(
                "" if graph is None else graph.fingerprint()
            ),
            candidate_id=None,
            contract_id=None,
            validator_ok=False if validation is None else bool(validation.ok),
            validator_execution_ready=(
                False
                if validation is None
                else bool(validation.execution_ready)
            ),
            validator_issue_codes=_dedupe_sorted(error_codes),
            validator_warnings=warnings,
            validator_node_statuses=(
                {} if validation is None else dict(validation.node_statuses)
            ),
            validator_checks=(
                {} if validation is None else dict(validation.checks)
            ),
            graph_readiness=_graph_readiness(
                validation, composition_status, graph
            ),
            generated_at_utc=_utc_now(),
            provenance=dict(provenance),
            error=error,
        )

    @classmethod
    def analysis_failed(
        cls,
        *,
        graph: Optional[SkillGraph],
        validation: Optional[ValidationResult],
        scene: Optional[SceneEvidenceContext],
        composition_status: Optional[str],
        error: Exception | str,
        provenance: Optional[Mapping[str, Any]] = None,
    ) -> "EvidenceGapReport":
        message = (
            error
            if isinstance(error, str)
            else f"{type(error).__name__}: {error}"
        )
        report = cls._base(
            analysis_status=AnalysisStatus.FAILED,
            graph=graph,
            validation=validation,
            scene=scene,
            composition_status=composition_status,
            provenance={
                "schema": EVIDENCE_GAP_SCHEMA,
                "analyzer": "vln.skills.evidence_gap",
                "analyzer_version": EVIDENCE_GAP_ANALYZER_VERSION,
                "failed_closed": True,
                "semantic_note": (
                    "analysis failed; validator outcome, node states and graph "
                    "readiness are unchanged and no request was generated"
                ),
                **dict(provenance or {}),
            },
            error={"type": "ANALYSIS_FAILED", "message": message},
        )
        return report

    @classmethod
    def not_analyzed(
        cls,
        *,
        graph: Optional[SkillGraph],
        validation: Optional[ValidationResult],
        scene: Optional[SceneEvidenceContext],
        reason: str,
        composition_status: Optional[str] = None,
        provenance: Optional[Mapping[str, Any]] = None,
    ) -> "EvidenceGapReport":
        return cls._base(
            analysis_status=AnalysisStatus.NOT_ANALYZED,
            graph=graph,
            validation=validation,
            scene=scene,
            composition_status=composition_status,
            provenance={
                "schema": EVIDENCE_GAP_SCHEMA,
                "analyzer": "vln.skills.evidence_gap",
                "analyzer_version": EVIDENCE_GAP_ANALYZER_VERSION,
                "reason": reason,
                "semantic_note": (
                    "no composed graph + validator result was available; no gap "
                    "or request is claimed"
                ),
                **dict(provenance or {}),
            },
        )


def _graph_readiness(
    validation: Optional[ValidationResult],
    composition_status: Optional[str],
    graph: Optional[SkillGraph],
) -> str:
    if validation is None:
        return GraphReadiness.NOT_EVALUATED
    if validation.execution_ready:
        return GraphReadiness.READY
    recorded = None
    if graph is not None:
        recorded = graph.metadata.get("composition_status")
    status = composition_status or recorded
    if status == "PENDING_EVIDENCE":
        return GraphReadiness.PENDING_EVIDENCE
    if not validation.ok:
        return GraphReadiness.BLOCKED_GRAPH
    return GraphReadiness.PENDING_EVIDENCE


class _GapAccumulator:
    """Merge drafts for one gap identity while retaining every reference."""

    def __init__(self, scene_id: str, scene_revision: str) -> None:
        self.scene_id = scene_id
        self.scene_revision = scene_revision
        self._items: dict[str, dict[str, Any]] = {}

    @staticmethod
    def _key(
        gap_type: str,
        subject: str,
        target_id: str,
        candidate_id: str,
        scene_revision: str,
        reason_code: str,
    ) -> str:
        payload = {
            "gap_type": gap_type,
            "subject": subject,
            "target_id": target_id,
            "candidate_id": candidate_id,
            "scene_revision": scene_revision,
        }
        if gap_type == GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP:
            payload["reason_code"] = reason_code
        return _sha256_json(payload)

    def add(
        self,
        gap_type: str,
        *,
        subject: str,
        reason_code: str,
        description: str,
        target_id: str = "",
        candidate_id: str = "",
        node_ids: Sequence[str] = (),
        regions: Sequence[Mapping[str, Any]] = (),
        issue_codes: Sequence[str] = (),
        evidence_ids: Sequence[str] = (),
        evidence_hashes: Sequence[str] = (),
        required_evidence: Sequence[str] = (),
        feasibility: str = ObservationFeasibility.OBSERVABLE,
        provenance: Optional[Mapping[str, Any]] = None,
    ) -> str:
        if gap_type not in GapType.ALL:
            raise ValueError(f"unknown gap type {gap_type!r}")
        key = self._key(
            gap_type,
            subject,
            target_id,
            candidate_id,
            self.scene_revision,
            reason_code,
        )
        item = self._items.get(key)
        if item is None:
            item = {
                "key": key,
                "gap_type": gap_type,
                "subject": subject,
                "reason_codes": [],
                "description": description,
                "target_ids": set(),
                "candidate_ids": set(),
                "node_ids": set(),
                "regions": {},
                "issue_codes": set(),
                "evidence_ids": set(),
                "evidence_hashes": set(),
                "required_evidence": set(),
                "feasibility": feasibility,
                "provenance": dict(provenance or {}),
            }
            self._items[key] = item
        item["reason_codes"].append(reason_code)
        for target in (target_id,):
            if target:
                item["target_ids"].add(str(target))
        if candidate_id:
            item["candidate_ids"].add(str(candidate_id))
        item["node_ids"].update(str(node) for node in node_ids if node)
        item["issue_codes"].update(str(code) for code in issue_codes if code)
        item["evidence_ids"].update(str(item_) for item_ in evidence_ids if item_)
        item["evidence_hashes"].update(
            str(hash_) for hash_ in evidence_hashes if hash_
        )
        item["required_evidence"].update(
            str(required) for required in required_evidence if required
        )
        for region in regions:
            if isinstance(region, Mapping):
                encoded = _sha256_json(region)
                item["regions"].setdefault(encoded, dict(region))
        if _FEASIBILITY_RANK.get(feasibility, 0) > _FEASIBILITY_RANK.get(
            item["feasibility"], 0
        ):
            item["feasibility"] = feasibility
        if provenance:
            for key_, value_ in provenance.items():
                item["provenance"].setdefault(str(key_), _jsonable(value_))
        return key

    def items(self) -> list[dict[str, Any]]:
        return sorted(
            self._items.values(),
            key=lambda item: (item["gap_type"], item["key"]),
        )


class EvidenceGapAnalyzer:
    """Turn real validator/composition/planning results into evidence gaps."""

    def __init__(
        self,
        *,
        planning: Optional[PlanningEvidence] = None,
        composition: Optional[CompositionResult] = None,
        scene: Optional[SceneEvidenceContext] = None,
        sensor_capabilities: Optional[SensorCapabilities] = None,
        registry: Optional[SkillRegistry] = None,
    ) -> None:
        if planning is not None and not isinstance(planning, PlanningEvidence):
            raise TypeError("planning must be a PlanningEvidence or None")
        if composition is not None and not isinstance(
            composition, CompositionResult
        ):
            raise TypeError("composition must be a CompositionResult or None")
        if scene is not None and not isinstance(scene, SceneEvidenceContext):
            raise TypeError("scene must be a SceneEvidenceContext or None")
        if sensor_capabilities is not None and not isinstance(
            sensor_capabilities, SensorCapabilities
        ):
            raise TypeError(
                "sensor_capabilities must be a SensorCapabilities or None"
            )
        if registry is not None and not isinstance(registry, SkillRegistry):
            raise TypeError("registry must be a SkillRegistry or None")
        self.planning = planning or PlanningEvidence()
        self.composition = composition
        self.scene = scene
        self.sensor_capabilities = sensor_capabilities
        self.registry = registry
        self._graph: Optional[SkillGraph] = None
        self._node_statuses: Mapping[str, str] = {}

    # -- public entry --------------------------------------------------

    def analyze(
        self, graph: SkillGraph, validation: ValidationResult
    ) -> "EvidenceGapReport":
        if not isinstance(graph, SkillGraph):
            raise TypeError("graph must be a SkillGraph")
        if not isinstance(validation, ValidationResult):
            raise TypeError("validation must be a ValidationResult")
        if validation.graph_id != graph.graph_id:
            raise ValueError("validation result belongs to another graph")
        if (
            validation.graph_fingerprint
            and validation.graph_fingerprint != graph.fingerprint()
        ):
            raise ValueError("validation result belongs to another graph content")

        scene = self.scene or SceneEvidenceContext(
            scene_id=graph.scene_id, scene_revision=""
        )
        self._graph = graph
        self._node_statuses = dict(validation.node_statuses)
        accumulator = _GapAccumulator(scene.scene_id, scene.scene_revision)
        contract = self.planning.candidate_contract
        source = self.planning.candidate_source or self.planning.joint
        facts = dict(self.composition.facts) if self.composition else {}

        self._scene_gaps(accumulator, scene, contract, source)
        self._composition_gaps(accumulator, graph, scene)
        self._planning_gaps(accumulator, source, scene, contract)
        self._validator_gaps(
            accumulator, graph, validation, facts, scene, contract
        )

        unassociated = self._unassociated_evidence(scene, contract)
        gaps, unresolvable = self._finalize_gaps(
            accumulator,
            scene,
            validation,
            graph,
            contract,
        )
        requests = self._requests(gaps, scene, validation, contract, graph)

        provenance = {
            "schema": EVIDENCE_GAP_SCHEMA,
            "analyzer": "vln.skills.evidence_gap",
            "analyzer_version": EVIDENCE_GAP_ANALYZER_VERSION,
            "generated_at_utc": _utc_now(),
            "scene": {
                "scene_id": scene.scene_id,
                "scene_revision": scene.scene_revision,
                "bundle_scene_id": scene.bundle_scene_id,
                "occupancy_scene_id": scene.occupancy_scene_id,
                "occupancy_run_id": scene.occupancy_run_id,
                "ego_actor_id": scene.ego_actor_id,
                "ego_frame": scene.ego_frame,
                "ego_captured_at_utc": scene.ego_captured_at_utc,
                "occupancy_frame_before": scene.occupancy_frame_before,
                "occupancy_frame_after": scene.occupancy_frame_after,
                "occupancy_captured_at_utc": scene.occupancy_captured_at_utc,
                "occupancy_digest": scene.occupancy_digest,
                "target_id": scene.target_id,
                "target_registration_id": scene.target_registration_id,
                "target_geometry_status": scene.target_geometry_status,
                "target_boundary_verified": scene.target_boundary_verified,
                "candidate_id": scene.candidate_id,
                "coordinate_frame": scene.coordinate_frame,
            },
            "inputs": {
                "graph_id": graph.graph_id,
                "graph_fingerprint": graph.fingerprint(),
                "validation_fingerprint": _sha256_json(validation.to_dict()),
                "composition_status": (
                    None if self.composition is None else self.composition.status
                ),
                "planning_evidence": bool(
                    self.planning.approach
                    or self.planning.connectors
                    or self.planning.geometry
                    or self.planning.joint
                    or self.planning.candidate_source
                ),
                "candidate_contract_id": (
                    None if contract is None else contract.contract_id
                ),
                "candidate_id": (
                    None if contract is None else contract.candidate_id
                ),
            },
            "sensor_capabilities": (
                None
                if self.sensor_capabilities is None
                else self.sensor_capabilities.to_metadata()
            ),
            "semantic_note": (
                "analysis only; validator outcome, node states and graph "
                "readiness are unchanged; no Kernel authorization, no motion, "
                "no parking completion"
            ),
        }

        return EvidenceGapReport(
            analysis_status=AnalysisStatus.COMPLETE,
            scene_id=scene.scene_id,
            scene_revision=scene.scene_revision,
            ego_actor_id=scene.ego_actor_id,
            ego_frame=scene.ego_frame,
            graph_id=graph.graph_id,
            graph_fingerprint=graph.fingerprint(),
            candidate_id=(
                None
                if contract is None
                else contract.candidate_id
            ),
            contract_id=None if contract is None else contract.contract_id,
            validator_ok=bool(validation.ok),
            validator_execution_ready=bool(validation.execution_ready),
            validator_issue_codes=_dedupe_sorted(
                issue.code
                for issue in validation.issues
                if issue.severity == "error"
            ),
            validator_warnings=tuple(
                issue.to_dict()
                for issue in validation.issues
                if issue.severity == "warning"
            ),
            validator_node_statuses=dict(validation.node_statuses),
            validator_checks=dict(validation.checks),
            graph_readiness=_graph_readiness(
                validation,
                None if self.composition is None else self.composition.status,
                graph,
            ),
            gaps=tuple(gaps),
            unresolvable_gaps=tuple(unresolvable),
            unassociated_evidence=tuple(unassociated),
            reobservation_requests=tuple(requests),
            generated_at_utc=_utc_now(),
            provenance=provenance,
        )

    # -- scene evidence ------------------------------------------------

    def _scene_gaps(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
        source: Optional[JointCandidateEvidence],
    ) -> None:
        self._target_boundary_gap(accumulator, scene, contract, source)
        self._target_pose_gap(accumulator, scene)
        self._target_identity_gap(accumulator, scene)
        self._ego_gap(accumulator, scene, contract)
        self._occupancy_gap(accumulator, scene, contract, source)
        self._occlusion_gap(accumulator, scene)
        self._conflict_gap(accumulator, scene, contract)

    def _target_boundary_gap(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
        source: Optional[JointCandidateEvidence],
    ) -> None:
        reasons: list[str] = []
        if scene.target_boundary_verified is False:
            reasons.append("TARGET_BOUNDARY_UNVERIFIED")
        if (
            contract is not None
            and contract.provenance.target_verified_boundary is False
        ):
            reasons.append("CANDIDATE_SOURCE_TARGET_BOUNDARY_UNVERIFIED")
        if source is not None:
            if "PENDING_BOUNDARY_VERIFICATION" in source.rejection_reasons:
                reasons.append("PENDING_BOUNDARY_VERIFICATION")
            entry = dict(source.entry or {})
            geometry = str(
                entry.get("geometry_status")
                or (entry.get("details") or {}).get("geometry_status")
                or ""
            )
            if (
                geometry
                and geometry.strip().lower()
                not in _PRODUCTION_ENTRY_GEOMETRY_STATUSES
            ):
                reasons.append("ENTRY_GEOMETRY_NON_PRODUCTION_BOUNDARY")
        if not reasons:
            return
        polygon = scene.target_boundary_polygon
        region = {
            "coordinate_frame": scene.coordinate_frame,
            "region_status": "ESTIMATED_UNVERIFIED",
            "kind": "target_boundary_polygon",
            "target_id": scene.target_id,
            "target_geometry_status": scene.target_geometry_status,
            "polygon_m": [[round(x, 6), round(y, 6)] for x, y in polygon],
            "segments_m": _polygon_segments(polygon),
            "bbox_xy_m": _bbox(polygon),
            "source_evidence": list(scene.target_source_evidence),
        }
        accumulator.add(
            GapType.TARGET_BOUNDARY_UNVERIFIED,
            subject="target_boundary",
            reason_code=reasons[0],
            description=(
                "The target boundary used by the final candidate is estimated "
                "or unverified; it cannot be treated as a verified parking "
                "boundary."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(
                None, gap_type=GapType.TARGET_BOUNDARY_UNVERIFIED
            ),
            regions=(region,),
            issue_codes=reasons,
            evidence_ids=scene.target_source_evidence,
            evidence_hashes=tuple(scene.target_evidence_hashes.values()),
            required_evidence=(_REQUIRED_EVIDENCE_TYPE[GapType.TARGET_BOUNDARY_UNVERIFIED],),
            provenance={
                "target_registration_id": scene.target_registration_id,
                "target_geometry_status": scene.target_geometry_status,
            },
        )

    def _target_pose_gap(
        self, accumulator: _GapAccumulator, scene: SceneEvidenceContext
    ) -> None:
        reasons: list[str] = []
        if scene.target_entry_xy is None:
            reasons.append("TARGET_ENTRY_POSE_UNAVAILABLE")
        if scene.target_reference_xy is None:
            reasons.append("TARGET_REFERENCE_POSE_UNAVAILABLE")
        if scene.target_reference_heading_deg is None:
            reasons.append("TARGET_HEADING_UNAVAILABLE")
        composition = self.composition
        if composition is not None:
            if "entry_direction_ambiguous" in composition.evidence_gaps:
                reasons.append("ENTRY_DIRECTION_AMBIGUOUS")
        if not reasons:
            return
        region = {
            "coordinate_frame": scene.coordinate_frame,
            "region_status": "TARGET_ENTRY_POSE",
            "kind": "target_entry_pose",
            "target_id": scene.target_id,
            "entry_xy_m": (
                None
                if scene.target_entry_xy is None
                else list(scene.target_entry_xy)
            ),
            "reference_xy_m": (
                None
                if scene.target_reference_xy is None
                else list(scene.target_reference_xy)
            ),
            "reference_heading_deg": scene.target_reference_heading_deg,
        }
        accumulator.add(
            GapType.TARGET_POSE_UNCERTAIN,
            subject="target_entry_pose",
            reason_code=reasons[0],
            description=(
                "Target position/heading evidence is missing or ambiguous for "
                "the EntryRoute used by the final candidate."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(None, gap_type=GapType.TARGET_POSE_UNCERTAIN),
            regions=(region,),
            issue_codes=reasons,
            evidence_ids=scene.target_source_evidence,
            evidence_hashes=tuple(scene.target_evidence_hashes.values()),
            required_evidence=(_REQUIRED_EVIDENCE_TYPE[GapType.TARGET_POSE_UNCERTAIN],),
            provenance={
                "target_registration_id": scene.target_registration_id,
            },
        )

    def _target_identity_gap(
        self, accumulator: _GapAccumulator, scene: SceneEvidenceContext
    ) -> None:
        composition = self.composition
        reasons: list[str] = []
        if composition is not None and "target_identity_unverified" in (
            composition.evidence_gaps
        ):
            reasons.append("TARGET_IDENTITY_UNVERIFIED")
        if (
            composition is not None
            and composition.facts.get("target_identity_bound")
            in ("UNKNOWN", "UNSATISFIED")
        ):
            reasons.append("TARGET_IDENTITY_FACT_UNVERIFIED")
        if not reasons:
            return
        accumulator.add(
            GapType.TARGET_IDENTITY_UNVERIFIED,
            subject="target_identity",
            reason_code=reasons[0],
            description=(
                "The requested target identity is not verified against the "
                "measured target geometry."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(
                None, gap_type=GapType.TARGET_IDENTITY_UNVERIFIED
            ),
            regions=(
                {
                    "coordinate_frame": scene.coordinate_frame,
                    "region_status": "TARGET_IDENTITY_REGION",
                    "kind": "target_identity",
                    "target_id": scene.target_id,
                    "target_registration_id": scene.target_registration_id,
                    "bay_id": scene.target_bay_id,
                    "slot_node_id": scene.target_slot_node_id,
                },
            ),
            issue_codes=reasons,
            evidence_ids=scene.target_source_evidence,
            evidence_hashes=tuple(scene.target_evidence_hashes.values()),
            required_evidence=(
                _REQUIRED_EVIDENCE_TYPE[GapType.TARGET_IDENTITY_UNVERIFIED],
            ),
        )

    def _ego_gap(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
    ) -> None:
        reasons: list[str] = []
        if scene.ego_status != "AVAILABLE":
            reasons.append(f"EGO_{scene.ego_status or 'UNKNOWN'}")
        if scene.ego_frame is None:
            reasons.append("EGO_FRAME_MISSING")
        before = scene.occupancy_frame_before
        after = scene.occupancy_frame_after
        if (
            scene.ego_frame is not None
            and before is not None
            and after is not None
            and not (
                before - scene.frame_skew_limit
                <= scene.ego_frame
                <= after + scene.frame_skew_limit
            )
        ):
            reasons.append("EGO_FRAME_OUTSIDE_OCCUPANCY_WINDOW")
        if (
            contract is not None
            and scene.ego_frame is not None
            and contract.provenance.ego_frame != scene.ego_frame
        ):
            reasons.append("CONTRACT_EGO_FRAME_MISMATCH")
        for association in scene.image_associations:
            delta = _as_int(association.get("frame_delta"))
            if delta is None:
                image_frame = _as_int(association.get("image_sim_frame"))
                ego_frame = _as_int(association.get("ego_frame"))
                if image_frame is not None and ego_frame is not None:
                    delta = image_frame - ego_frame
            if delta is not None and abs(delta) > scene.frame_skew_limit:
                reasons.append("IMAGE_FRAME_OUTSIDE_SKEW")
                break
        if scene.clearance_revision_status == "MISMATCH":
            reasons.append("CLEARANCE_OBSERVATION_REVISION_MISMATCH")
        if not reasons:
            return
        region = {
            "coordinate_frame": scene.coordinate_frame,
            "region_status": "EGO_SCENE_ASSOCIATION",
            "kind": "ego_evidence",
            "ego_actor_id": scene.ego_actor_id,
            "ego_frame": scene.ego_frame,
            "ego_captured_at_utc": scene.ego_captured_at_utc,
            "occupancy_frame_before": before,
            "occupancy_frame_after": after,
            "occupancy_run_id": scene.occupancy_run_id,
            "max_frame_skew": scene.frame_skew_limit,
        }
        accumulator.add(
            GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED,
            subject="ego_scene_association",
            reason_code=reasons[0],
            description=(
                "The Ego pose/frame cannot be correctly associated with the "
                "current scene evidence revision."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(
                None, gap_type=GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED
            ),
            regions=(region,),
            issue_codes=reasons,
            evidence_ids=tuple(
                item
                for item in (
                    f"ego_actor:{scene.ego_actor_id}" if scene.ego_actor_id else None,
                    f"occupancy_run:{scene.occupancy_run_id}"
                    if scene.occupancy_run_id
                    else None,
                )
                if item
            ),
            required_evidence=(
                _REQUIRED_EVIDENCE_TYPE[
                    GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED
                ],
            ),
            provenance={
                "ego_captured_at_utc": scene.ego_captured_at_utc,
                "occupancy_captured_at_utc": scene.occupancy_captured_at_utc,
            },
        )

    def _occupancy_gap(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
        source: Optional[JointCandidateEvidence],
    ) -> None:
        route_points = scene.route_points
        if not route_points and contract is not None:
            geometry = contract.entry.geometry
            if geometry is not None:
                route_points = tuple(
                    (round(float(x), 6), round(float(y), 6))
                    for x, y in geometry.points
                )
        radius: Optional[float] = None
        if route_points:
            if scene.footprint_half_width_m is not None:
                radius = scene.footprint_half_width_m + max(
                    scene.occupancy_step_m or 0.0, 0.1
                )
            elif scene.occupancy_step_m is not None:
                radius = scene.occupancy_step_m * 1.5

        relevant_cells: list[tuple[int, int, float, float]] = []
        unrelated_count = 0
        association = "REQUIRES_SPATIAL_ASSOCIATION"
        if scene.unknown_cells:
            if route_points and radius is not None:
                for cell in scene.unknown_cells:
                    if _polyline_distance(cell[2], cell[3], route_points) <= radius:
                        relevant_cells.append(cell)
                unrelated_count = len(scene.unknown_cells) - len(relevant_cells)
                association = "CANDIDATE_ROUTE_CORRIDOR"
            else:
                relevant_cells = list(scene.unknown_cells)

        reasons: list[str] = []
        required: list[str] = []
        if relevant_cells:
            reasons.append(
                "UNKNOWN_CELLS_ON_CANDIDATE_ROUTE"
                if association == "CANDIDATE_ROUTE_CORRIDOR"
                else "UNKNOWN_CELLS_REQUIRE_SPATIAL_ASSOCIATION"
            )
            required.append("OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE")
        if scene.connector_unknown_pose_count > 0:
            reasons.append("CONNECTOR_UNKNOWN_POSE_COUNT")
            required.append("OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE")
        if scene.connector_known_obstacle_pose_count > 0:
            reasons.append("CONNECTOR_KNOWN_OBSTACLE_POSE_COUNT")
            required.append("CANDIDATE_ROUTE_OBSTACLE_STATUS")
        clearance_identity_issue = (
            scene.clearance_identity_status == "MISMATCH"
        )
        if (
            scene.clearance_unknown_cell_count > 0
            and not clearance_identity_issue
        ):
            reasons.append("CLEARANCE_UNKNOWN_CELLS")
            required.append("OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE")
        if scene.connector_outside_coverage_pose_count > 0:
            reasons.append("EXTENDED_SCENE_COVERAGE_REQUIRED")
            required.append("EXTENDED_OCCUPANCY_COVERAGE")
        if not reasons:
            return
        region_cells = relevant_cells or ()
        region = {
            "coordinate_frame": scene.coordinate_frame,
            "region_status": (
                "REQUIRES_SPATIAL_ASSOCIATION"
                if association == "REQUIRES_SPATIAL_ASSOCIATION"
                else "CANDIDATE_ROUTE_CORRIDOR"
            ),
            "kind": "occupancy_cells",
            "grid_id": scene.occupancy_run_id,
            "association": association,
            "corridor_radius_m": _round(radius),
            "cell_count": len(region_cells),
            "bbox_xy_m": _bbox([cell[2:] for cell in region_cells]),
            "cell_ids": [
                f"x{cell[0]}_y{cell[1]}" for cell in region_cells[:200]
            ],
            "cell_ids_truncated": len(region_cells) > 200,
            "clearance_unknown_cell_count": scene.clearance_unknown_cell_count,
            "clearance_unknown_cell_ids": list(
                scene.clearance_unknown_cell_ids[:200]
            ),
            "clearance_unknown_cell_ids_truncated": (
                len(scene.clearance_unknown_cell_ids) > 200
            ),
            "connector_unknown_pose_count": scene.connector_unknown_pose_count,
            "connector_outside_coverage_pose_count": (
                scene.connector_outside_coverage_pose_count
            ),
            "occupancy_status_counts": dict(scene.occupancy_status_counts),
        }
        accumulator.add(
            GapType.OCCUPANCY_UNKNOWN,
            subject="candidate_route_occupancy",
            reason_code=reasons[0],
            description=(
                "Occupancy evidence relevant to the final candidate route is "
                "UNKNOWN or insufficiently associated; UNKNOWN is not CLEAR."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(None, gap_type=GapType.OCCUPANCY_UNKNOWN),
            regions=(region,),
            issue_codes=reasons,
            evidence_ids=tuple(
                item
                for item in (
                    f"occupancy_run:{scene.occupancy_run_id}"
                    if scene.occupancy_run_id
                    else None,
                    (
                        f"connector:{source.candidate_id}"
                        if source is not None
                        else None
                    ),
                )
                if item
            ),
            required_evidence=required,
            feasibility=(
                ObservationFeasibility.REQUIRES_SPATIAL_ASSOCIATION
                if association == "REQUIRES_SPATIAL_ASSOCIATION"
                else ObservationFeasibility.OBSERVABLE
            ),
        )

    def _occlusion_gap(
        self, accumulator: _GapAccumulator, scene: SceneEvidenceContext
    ) -> None:
        reasons: list[str] = []
        if (
            scene.clearance_coverage_status == "INCOMPLETE"
            and scene.clearance_unknown_cell_count > 0
        ):
            reasons.append("SWEPT_PATH_OUTSIDE_MEASURED_COVERAGE")
        if not reasons:
            return
        region = {
            "coordinate_frame": scene.coordinate_frame,
            "region_status": "OCCLUDED_OR_UNCOVERED_REGION",
            "kind": "occluded_region",
            "grid_id": scene.occupancy_run_id,
            "coverage_status": scene.clearance_coverage_status,
            "unknown_cell_count": scene.clearance_unknown_cell_count,
            "unknown_cell_ids": list(scene.clearance_unknown_cell_ids[:200]),
            "unknown_cell_ids_truncated": (
                len(scene.clearance_unknown_cell_ids) > 200
            ),
        }
        accumulator.add(
            GapType.OBSTACLE_OCCLUSION,
            subject="occluded_candidate_region",
            reason_code=reasons[0],
            description=(
                "Part of the candidate swept path is outside measured coverage "
                "or occluded, so the obstacle state there is not observed."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(
                None, gap_type=GapType.OBSTACLE_OCCLUSION
            ),
            regions=(region,),
            issue_codes=reasons,
            evidence_ids=tuple(
                f"clearance:{scene.clearance_status or 'UNKNOWN'}"
                for _ in (0,)
            ),
        )

    def _conflict_gap(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
    ) -> None:
        self._identity_conflict_gap(accumulator, scene)
        if scene.clearance_conflict_cell_count > 0:
            accumulator.add(
                GapType.EVIDENCE_CONFLICT,
                subject="clearance_cell_conflict",
                reason_code="SWEPT_CELL_EVIDENCE_CONFLICT",
                description=(
                    "Valid evidence sources disagree about the status of cells "
                    "on the candidate swept path."
                ),
                target_id=scene.target_id,
                candidate_id=scene.candidate_id,
                node_ids=self._node_ids(
                    None, gap_type=GapType.EVIDENCE_CONFLICT
                ),
                regions=(
                    {
                        "coordinate_frame": scene.coordinate_frame,
                        "region_status": "CONFLICTING_SWEPT_CELLS",
                        "kind": "occupancy_cells",
                        "grid_id": scene.occupancy_run_id,
                        "conflict_cell_count": scene.clearance_conflict_cell_count,
                        "conflict_cell_ids": list(
                            scene.clearance_conflict_cell_ids[:200]
                        ),
                    },
                ),
                issue_codes=(
                    "SWEPT_CELL_EVIDENCE_CONFLICT",
                    *scene.clearance_issues,
                ),
                evidence_ids=tuple(
                    item
                    for item in (
                        f"occupancy_run:{scene.occupancy_run_id}"
                        if scene.occupancy_run_id
                        else None,
                        f"clearance:{scene.clearance_status or 'UNKNOWN'}",
                    )
                    if item
                ),
                feasibility=ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION,
            )

        if contract is not None:
            if (
                scene.target_boundary_verified is not None
                and contract.provenance.target_verified_boundary
                != scene.target_boundary_verified
            ):
                accumulator.add(
                    GapType.EVIDENCE_CONFLICT,
                    subject="target_boundary_status_conflict",
                    reason_code="TARGET_BOUNDARY_STATUS_CONFLICT",
                    description=(
                        "The candidate provenance and the current scene "
                        "evidence disagree on the target boundary status."
                    ),
                    target_id=scene.target_id,
                    candidate_id=scene.candidate_id,
                    node_ids=self._node_ids(
                        None, gap_type=GapType.EVIDENCE_CONFLICT
                    ),
                    regions=(
                        {
                            "coordinate_frame": scene.coordinate_frame,
                            "region_status": "EVIDENCE_SOURCES_DISAGREE",
                            "kind": "target_boundary",
                            "candidate_boundary_verified": (
                                contract.provenance.target_verified_boundary
                            ),
                            "scene_boundary_verified": (
                                scene.target_boundary_verified
                            ),
                        },
                    ),
                    issue_codes=("TARGET_BOUNDARY_STATUS_CONFLICT",),
                    feasibility=(
                        ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION
                    ),
                )
            if (
                scene.occupancy_digest
                and contract.provenance.occupancy_status_digest
                != scene.occupancy_digest
            ):
                accumulator.add(
                    GapType.EVIDENCE_CONFLICT,
                    subject="occupancy_evidence_conflict",
                    reason_code="OCCUPANCY_EVIDENCE_CONFLICT",
                    description=(
                        "The candidate was contracted on a different occupancy "
                        "evidence digest than the current scene evidence."
                    ),
                    target_id=scene.target_id,
                    candidate_id=scene.candidate_id,
                    node_ids=self._node_ids(
                        None, gap_type=GapType.EVIDENCE_CONFLICT
                    ),
                    regions=(
                        {
                            "coordinate_frame": scene.coordinate_frame,
                            "region_status": "EVIDENCE_DIGEST_DISAGREES",
                            "kind": "occupancy_evidence",
                            "candidate_digest": (
                                contract.provenance.occupancy_status_digest
                            ),
                            "scene_digest": scene.occupancy_digest,
                            "occupancy_run_id": scene.occupancy_run_id,
                        },
                    ),
                    issue_codes=("OCCUPANCY_EVIDENCE_CONFLICT",),
                    feasibility=(
                        ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION
                    ),
                )

    # -- structured production results ---------------------------------

    def _composition_gaps(
        self,
        accumulator: _GapAccumulator,
        graph: SkillGraph,
        scene: SceneEvidenceContext,
    ) -> None:
        composition = self.composition
        if composition is not None:
            for gap in composition.evidence_gaps:
                self._add_mapped_gap(
                    accumulator,
                    gap,
                    _COMPOSITION_GAP_MAP,
                    scene,
                    node_ids=(),
                    issue_prefix="COMPOSITION",
                )
            for constraint in composition.unresolved_constraints:
                token = str(constraint).split(":", 1)[0]
                accumulator.add(
                    GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                    subject="unresolved_constraint",
                    reason_code=token or "UNRESOLVED_CONSTRAINT",
                    description=(
                        "The composer reported an unresolved non-sensor "
                        "constraint."
                    ),
                    target_id=scene.target_id,
                    candidate_id=scene.candidate_id,
                    node_ids=(),
                    issue_codes=(str(constraint),),
                    required_evidence=(),
                    feasibility=ObservationFeasibility.UNOBSERVABLE,
                )
        for name in graph.metadata.get("unresolved_unknowns", ()) or ():
            self._add_mapped_gap(
                accumulator,
                str(name),
                _UNRESOLVED_UNKNOWN_MAP,
                scene,
                node_ids=(),
                issue_prefix="GRAPH_UNRESOLVED_UNKNOWN",
                fallback_non_observable=True,
            )

    def _add_mapped_gap(
        self,
        accumulator: _GapAccumulator,
        token: str,
        mapping: Mapping[str, tuple[str, str, str]],
        scene: SceneEvidenceContext,
        *,
        node_ids: Sequence[str],
        issue_prefix: str,
        fallback_non_observable: bool = False,
    ) -> None:
        entry = mapping.get(str(token))
        if entry is None:
            if not fallback_non_observable:
                return
            accumulator.add(
                GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                subject="unmapped_structured_token",
                reason_code="UNMAPPED_UNRESOLVED_UNKNOWN",
                description=(
                    "A structured composer gap token has no observation "
                    "semantics; it is preserved as non-observable."
                ),
                target_id=scene.target_id,
                candidate_id=scene.candidate_id,
                node_ids=node_ids,
                issue_codes=(f"{issue_prefix}:{token}",),
                feasibility=ObservationFeasibility.UNOBSERVABLE,
            )
            return
        gap_type, reason, feasibility = entry
        if gap_type == GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP:
            node_ids = ()
        elif not node_ids:
            node_ids = self._node_ids(None, gap_type=gap_type)
        accumulator.add(
            gap_type,
            subject=(
                "target_boundary"
                if gap_type == GapType.TARGET_BOUNDARY_UNVERIFIED
                else (
                    "candidate_route_occupancy"
                    if gap_type == GapType.OCCUPANCY_UNKNOWN
                    else (
                        "target_entry_pose"
                        if gap_type == GapType.TARGET_POSE_UNCERTAIN
                        else (
                            "target_identity"
                            if gap_type == GapType.TARGET_IDENTITY_UNVERIFIED
                            else "non_observable"
                        )
                    )
                )
            ),
            reason_code=reason,
            description=(
                "The composer reported a structured evidence gap for the "
                "current scene."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=node_ids,
            regions=(
                ()
                if gap_type == GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP
                else (self._default_region(scene, gap_type),)
            ),
            issue_codes=(f"{issue_prefix}:{token}",),
            required_evidence=(
                (_REQUIRED_EVIDENCE_TYPE.get(gap_type),)
                if _REQUIRED_EVIDENCE_TYPE.get(gap_type)
                else ()
            ),
            feasibility=feasibility,
        )

    def _planning_gaps(
        self,
        accumulator: _GapAccumulator,
        source: Optional[JointCandidateEvidence],
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
    ) -> None:
        if source is None or source.feasible:
            return
        reasons = set(str(item) for item in source.rejection_reasons)
        connector = dict(source.connector or {})
        if _as_int(connector.get("unknown_pose_count")) or _as_int(
            connector.get("unknown_cell_count")
        ):
            reasons.add("UNKNOWN")
        if _as_int(connector.get("known_obstacle_pose_count")):
            reasons.add("INFEASIBLE_KNOWN_OBSTACLE")
        if _as_int(connector.get("outside_coverage_pose_count")):
            reasons.add("OUTSIDE_GRID")
        for token in sorted(reasons):
            mapped = _PLANNING_CLASSIFICATION_MAP.get(token)
            if mapped is not None:
                gap_type, reason, feasibility = mapped
                self._add_planning_gap(
                    accumulator,
                    gap_type,
                    reason,
                    feasibility,
                    scene,
                    token,
                    source.candidate_id,
                )
                continue
            if token.startswith("INFEASIBLE") or token in (
                "ENTRY_INCOMPATIBLE",
                "DOWNSTREAM_INCOMPATIBLE",
                "ALIGNMENT_INCOMPATIBLE",
                "INVALID_TARGET_GEOMETRY",
                "INVALID_ENTRY_DIRECTION",
            ):
                accumulator.add(
                    GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                    subject="candidate_planner_rejection",
                    reason_code="CANDIDATE_INFEASIBLE",
                    description=(
                        "The production planner rejected the final candidate; "
                        "this is a planning/geometry constraint, not a sensor "
                        "evidence gap."
                    ),
                    target_id=scene.target_id,
                    candidate_id=source.candidate_id or scene.candidate_id,
                    node_ids=self._node_ids(
                        None, gap_type=GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP
                    ),
                    issue_codes=(token,),
                    feasibility=ObservationFeasibility.UNOBSERVABLE,
                )

    def _add_planning_gap(
        self,
        accumulator: _GapAccumulator,
        gap_type: str,
        reason: str,
        feasibility: str,
        scene: SceneEvidenceContext,
        token: str,
        candidate_id: str,
    ) -> None:
        subject = {
            GapType.TARGET_BOUNDARY_UNVERIFIED: "target_boundary",
            GapType.OCCUPANCY_UNKNOWN: "candidate_route_occupancy",
            GapType.TARGET_POSE_UNCERTAIN: "target_entry_pose",
            GapType.EVIDENCE_CONFLICT: f"conflict:{reason}",
        }.get(gap_type, "non_observable")
        required = _REQUIRED_EVIDENCE_TYPE.get(gap_type)
        if reason == "OUTSIDE_SCENE_COVERAGE":
            required = "EXTENDED_OCCUPANCY_COVERAGE"
        node_ids = self._node_ids(None, gap_type=gap_type)
        if gap_type == GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP:
            node_ids = self._node_ids(
                None, gap_type=GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP
            )
        accumulator.add(
            gap_type,
            subject=subject,
            reason_code=reason,
            description=(
                "The real production planner's final-candidate verdict names "
                "this fact; it is not inferred from free text."
            ),
            target_id=scene.target_id,
            candidate_id=candidate_id or scene.candidate_id,
            node_ids=node_ids,
            regions=(
                ()
                if gap_type == GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP
                else (self._default_region(scene, gap_type),)
            ),
            issue_codes=(f"PLANNER:{token}",),
            evidence_ids=(
                f"candidate:{candidate_id}" if candidate_id else "",
            ),
            required_evidence=(required,) if required else (),
            feasibility=feasibility,
        )

    def _validator_gaps(
        self,
        accumulator: _GapAccumulator,
        graph: SkillGraph,
        validation: ValidationResult,
        facts: Mapping[str, str],
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
    ) -> None:
        for issue in validation.issues:
            if issue.severity != "error":
                continue
            code = issue.code
            if code in (
                IssueCode.PRECONDITION_UNKNOWN,
                IssueCode.PRECONDITION_UNSATISFIED,
            ):
                self._precondition_gaps(
                    accumulator,
                    graph,
                    facts,
                    scene,
                    node_id=issue.node_id,
                    issue_code=code,
                )
                continue
            if code == IssueCode.UNRESOLVED_UNKNOWN:
                for token in graph.metadata.get("unresolved_unknowns", ()) or ():
                    self._add_mapped_gap(
                        accumulator,
                        str(token),
                        _UNRESOLVED_UNKNOWN_MAP,
                        scene,
                        node_ids=(
                            (issue.node_id,) if issue.node_id else ()
                        ),
                        issue_prefix="VALIDATOR_UNRESOLVED_UNKNOWN",
                        fallback_non_observable=True,
                    )
                continue
            if code == IssueCode.CANDIDATE_EVIDENCE_MISMATCH:
                accumulator.add(
                    GapType.EVIDENCE_CONFLICT,
                    subject="provenance_evidence_conflict",
                    reason_code="PROVENANCE_SOURCE_CONFLICT",
                    description=(
                        "The candidate source evidence and the contract "
                        "provenance disagree; this is a data-integrity "
                        "conflict that current observation cannot resolve."
                    ),
                    target_id=scene.target_id,
                    candidate_id=scene.candidate_id,
                    node_ids=((issue.node_id,) if issue.node_id else ()),
                    issue_codes=(code,),
                    feasibility=ObservationFeasibility.UNOBSERVABLE,
                )
                continue
            if code in _NON_OBSERVABLE_ISSUE_CODES:
                accumulator.add(
                    GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                    subject="validator_issue",
                    reason_code=code,
                    description=(
                        "The production validator rejected this node for a "
                        "structural/capability reason, not a missing sensor "
                        "observation."
                    ),
                    target_id=scene.target_id,
                    candidate_id=scene.candidate_id,
                    node_ids=((issue.node_id,) if issue.node_id else ()),
                    issue_codes=(code,),
                    feasibility=ObservationFeasibility.UNOBSERVABLE,
                )
                continue
            accumulator.add(
                GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                subject="validator_issue",
                reason_code=code,
                description=(
                    "An unmapped production validator error is preserved as "
                    "non-observable rather than guessed into a sensor request."
                ),
                target_id=scene.target_id,
                candidate_id=scene.candidate_id,
                node_ids=((issue.node_id,) if issue.node_id else ()),
                issue_codes=(code,),
                feasibility=ObservationFeasibility.UNOBSERVABLE,
            )

    def _precondition_gaps(
        self,
        accumulator: _GapAccumulator,
        graph: SkillGraph,
        facts: Mapping[str, str],
        scene: SceneEvidenceContext,
        *,
        node_id: Optional[str],
        issue_code: str,
    ) -> None:
        unmet: list[tuple[str, str, str]] = []
        if self.registry is not None:
            for node in graph.nodes:
                if node_id is not None and node.node_id != node_id:
                    continue
                contract = self.registry.try_get(node.skill_id)
                if contract is None:
                    continue
                for requirement in contract.preconditions:
                    value = str(facts.get(requirement.code, "UNKNOWN"))
                    if value != "SATISFIED":
                        unmet.append((node.node_id, requirement.code, value))
        elif self.composition is not None:
            for item in self.composition.unmet_preconditions:
                node_part, _, rest = str(item).partition(":")
                if node_id is not None and node_part != node_id:
                    continue
                code, _, value = rest.partition("=")
                if code:
                    unmet.append((node_part, code, value or "UNKNOWN"))
        if not unmet:
            accumulator.add(
                GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                subject="validator_issue",
                reason_code=issue_code,
                description=(
                    "A node precondition is not established and no structured "
                    "fact code was available to classify it."
                ),
                target_id=scene.target_id,
                candidate_id=scene.candidate_id,
                node_ids=((node_id,) if node_id else ()),
                issue_codes=(issue_code,),
                feasibility=ObservationFeasibility.UNOBSERVABLE,
            )
            return
        for unmet_node, fact, value in unmet:
            self._fact_gap(
                accumulator, scene, unmet_node, fact, value, issue_code
            )

    def _fact_gap(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        node_id: str,
        fact: str,
        value: str,
        issue_code: str,
    ) -> None:
        mapping = _FACT_GAP_MAP.get(fact)
        if mapping is None:
            accumulator.add(
                GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP,
                subject="unmapped_precondition_fact",
                reason_code="UNMAPPED_PRECONDITION_FACT",
                description=(
                    f"Precondition fact {fact!r}={value!r} has no observation "
                    "semantics; it is preserved as non-observable."
                ),
                target_id=scene.target_id,
                candidate_id=scene.candidate_id,
                node_ids=(node_id,),
                issue_codes=(issue_code, f"FACT:{fact}={value}"),
                feasibility=ObservationFeasibility.UNOBSERVABLE,
            )
            return
        gap_type, reason, feasibility = mapping
        if fact == "pose_conditioned_entry_clearance":
            if value == "UNKNOWN":
                if scene.clearance_identity_status == "MISMATCH":
                    self._identity_conflict_gap(accumulator, scene)
                    return
                gap_type = GapType.OCCUPANCY_UNKNOWN
                reason = "ENTRY_CLEARANCE_UNKNOWN"
                feasibility = ObservationFeasibility.OBSERVABLE
            else:
                gap_type = GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP
                reason = "ENTRY_CLEARANCE_BLOCKED"
                feasibility = ObservationFeasibility.UNOBSERVABLE
        subject = {
            GapType.TARGET_BOUNDARY_UNVERIFIED: "target_boundary",
            GapType.OCCUPANCY_UNKNOWN: "candidate_route_occupancy",
            GapType.TARGET_POSE_UNCERTAIN: "target_entry_pose",
            GapType.TARGET_IDENTITY_UNVERIFIED: "target_identity",
        }.get(gap_type, "non_observable")
        required = _REQUIRED_EVIDENCE_TYPE.get(gap_type)
        accumulator.add(
            gap_type,
            subject=subject,
            reason_code=reason,
            description=(
                f"Precondition fact {fact!r}={value!r} is not satisfied."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=(node_id,),
            issue_codes=(issue_code, f"FACT:{fact}={value}"),
            required_evidence=(required,) if required else (),
            feasibility=feasibility,
        )

    def _identity_conflict_gap(
        self, accumulator: _GapAccumulator, scene: SceneEvidenceContext
    ) -> None:
        reasons: list[str] = []
        if scene.clearance_identity_status == "MISMATCH":
            reasons.append("CLEARANCE_SCENE_IDENTITY_MISMATCH")
        if (
            scene.scene_id
            and scene.occupancy_scene_id
            and scene.scene_id != scene.occupancy_scene_id
        ):
            reasons.append("SCENE_IDENTITY_MISMATCH")
        if (
            scene.bundle_scene_id
            and scene.scene_id
            and scene.bundle_scene_id != scene.scene_id
        ):
            reasons.append("BUNDLE_PLAN_SCENE_IDENTITY_MISMATCH")
        if not reasons:
            return
        accumulator.add(
            GapType.EVIDENCE_CONFLICT,
            subject="scene_identity_conflict",
            reason_code=reasons[0],
            description=(
                "The scene evidence sources report different scene identities "
                "for the same planning evidence. A sensor look cannot resolve "
                "a provenance identity mismatch."
            ),
            target_id=scene.target_id,
            candidate_id=scene.candidate_id,
            node_ids=self._node_ids(None, gap_type=GapType.EVIDENCE_CONFLICT),
            regions=(
                {
                    "coordinate_frame": scene.coordinate_frame,
                    "region_status": "EVIDENCE_IDENTITIES_DISAGREE",
                    "kind": "scene_identity",
                    "scene_id": scene.scene_id,
                    "bundle_scene_id": scene.bundle_scene_id,
                    "occupancy_scene_id": scene.occupancy_scene_id,
                    "occupancy_run_id": scene.occupancy_run_id,
                },
            ),
            issue_codes=tuple(reasons),
            evidence_ids=tuple(
                item
                for item in (
                    f"scene:{scene.scene_id}" if scene.scene_id else None,
                    (
                        f"bundle_scene:{scene.bundle_scene_id}"
                        if scene.bundle_scene_id
                        else None
                    ),
                    (
                        f"occupancy_scene:{scene.occupancy_scene_id}"
                        if scene.occupancy_scene_id
                        else None
                    ),
                )
                if item
            ),
            feasibility=ObservationFeasibility.UNOBSERVABLE,
        )

    # -- unassociated evidence -----------------------------------------

    def _unassociated_evidence(
        self,
        scene: SceneEvidenceContext,
        contract: Optional[CandidateContract],
    ) -> list[Mapping[str, Any]]:
        entries: list[Mapping[str, Any]] = []
        route_points = scene.route_points
        if not route_points and contract is not None:
            geometry = contract.entry.geometry
            if geometry is not None:
                route_points = tuple(
                    (round(float(x), 6), round(float(y), 6))
                    for x, y in geometry.points
                )
        if scene.unknown_cells and route_points:
            radius = None
            if scene.footprint_half_width_m is not None:
                radius = scene.footprint_half_width_m + max(
                    scene.occupancy_step_m or 0.0, 0.1
                )
            elif scene.occupancy_step_m is not None:
                radius = scene.occupancy_step_m * 1.5
            if radius is not None:
                unrelated = [
                    cell
                    for cell in scene.unknown_cells
                    if _polyline_distance(cell[2], cell[3], route_points) > radius
                ]
                if unrelated:
                    entries.append(
                        {
                            "evidence_type": "OCCUPANCY_GRID",
                            "source_id": scene.occupancy_run_id,
                            "reason": (
                                "NOT_SPATIALLY_ASSOCIATED_WITH_CANDIDATE_ROUTE"
                            ),
                            "cell_count": len(unrelated),
                            "bbox_xy_m": _bbox([cell[2:] for cell in unrelated]),
                            "cell_ids": [
                                f"x{cell[0]}_y{cell[1]}"
                                for cell in unrelated[:100]
                            ],
                            "cell_ids_truncated": len(unrelated) > 100,
                            "semantic_note": (
                                "Preserved as unassociated evidence; it is not "
                                "promoted to CLEAR and does not by itself block "
                                "the candidate."
                            ),
                        }
                    )
        for association in scene.image_associations:
            delta = _as_int(association.get("frame_delta"))
            if delta is not None and abs(delta) > scene.frame_skew_limit:
                entries.append(
                    {
                        "evidence_type": "RGB_FRAME",
                        "source_id": str(association.get("image_id") or ""),
                        "reason": "FRAME_OUTSIDE_EGO_SKEW",
                        "image_sim_frame": association.get("image_sim_frame"),
                        "ego_frame": association.get("ego_frame"),
                        "frame_delta": delta,
                        "max_frame_skew": scene.frame_skew_limit,
                    }
                )
        return sorted(
            entries,
            key=lambda item: (
                str(item.get("evidence_type")),
                str(item.get("source_id")),
                str(item.get("reason")),
            ),
        )

    # -- finalisation --------------------------------------------------

    def _finalize_gaps(
        self,
        accumulator: _GapAccumulator,
        scene: SceneEvidenceContext,
        validation: ValidationResult,
        graph: SkillGraph,
        contract: Optional[CandidateContract],
    ) -> tuple[list[EvidenceGap], list[EvidenceGap]]:
        capabilities = self.sensor_capabilities
        observable: list[EvidenceGap] = []
        unresolvable: list[EvidenceGap] = []
        for item in accumulator.items():
            gap_type = item["gap_type"]
            feasibility = item["feasibility"]
            reasons = list(item["reason_codes"])
            required_modalities = _REQUIRED_MODALITIES.get(gap_type, ())
            if feasibility != ObservationFeasibility.UNOBSERVABLE:
                missing = (
                    ()
                    if capabilities is None
                    else capabilities.missing(required_modalities)
                )
                if capabilities is None and required_modalities:
                    feasibility = ObservationFeasibility.UNOBSERVABLE
                    reasons.append("SENSOR_CAPABILITY_UNKNOWN")
                elif capabilities is not None and capabilities.available_modalities is None and required_modalities:
                    feasibility = ObservationFeasibility.UNOBSERVABLE
                    reasons.append("SENSOR_CAPABILITY_UNKNOWN")
                elif missing:
                    feasibility = ObservationFeasibility.UNOBSERVABLE
                    reasons.append(
                        "SENSOR_MODALITY_UNAVAILABLE:" + ",".join(missing)
                    )
            gap_id = "gap-" + item["key"][:16]
            status = self._gap_status(feasibility)
            gap = EvidenceGap(
                gap_id=gap_id,
                gap_type=gap_type,
                severity="ERROR",
                status=status,
                reason_codes=_dedupe_sorted(reasons),
                description=str(item["description"]),
                affected_target_ids=_dedupe_sorted(item["target_ids"]),
                affected_node_ids=_dedupe_sorted(item["node_ids"]),
                affected_candidate_ids=_dedupe_sorted(
                    item["candidate_ids"]
                ),
                affected_regions=tuple(
                    item["regions"][key]
                    for key in sorted(item["regions"])
                ),
                source_issue_codes=_dedupe_sorted(item["issue_codes"]),
                source_evidence_ids=_dedupe_sorted(item["evidence_ids"]),
                source_evidence_hashes=_dedupe_sorted(
                    item["evidence_hashes"]
                ),
                required_evidence=_dedupe_sorted(item["required_evidence"]),
                observation_feasibility=feasibility,
                provenance={
                    "gap_key_sha256": item["key"],
                    "scene_id": scene.scene_id,
                    "scene_revision": scene.scene_revision,
                    "candidate_contract_id": (
                        None if contract is None else contract.contract_id
                    ),
                    "validator_issue_codes": [
                        issue.code
                        for issue in validation.issues
                        if issue.severity == "error"
                    ],
                    **dict(item["provenance"]),
                },
            )
            if gap.observation_feasibility == ObservationFeasibility.UNOBSERVABLE:
                unresolvable.append(gap)
            else:
                observable.append(gap)
        observable.sort(key=lambda gap: (gap.gap_type, gap.gap_id))
        unresolvable.sort(key=lambda gap: (gap.gap_type, gap.gap_id))
        return observable, unresolvable

    @staticmethod
    def _gap_status(feasibility: str) -> str:
        if feasibility == ObservationFeasibility.UNOBSERVABLE:
            return GapStatus.UNRESOLVABLE_BY_CURRENT_OBSERVATION
        if feasibility == ObservationFeasibility.REQUIRES_SPATIAL_ASSOCIATION:
            return GapStatus.REQUIRES_SPATIAL_ASSOCIATION
        return GapStatus.OPEN

    # -- requests ------------------------------------------------------

    def _requests(
        self,
        gaps: Sequence[EvidenceGap],
        scene: SceneEvidenceContext,
        validation: ValidationResult,
        contract: Optional[CandidateContract],
        graph: SkillGraph,
    ) -> list[ReobservationRequest]:
        grouped: dict[str, dict[str, Any]] = {}
        for gap in gaps:
            request_type = _REQUEST_TYPE.get(gap.gap_type)
            if request_type is None:
                continue
            region = gap.affected_regions[0] if gap.affected_regions else {}
            if not region:
                region = self._default_region(scene, gap.gap_type)
            if gap.gap_type == GapType.EVIDENCE_CONFLICT:
                # A conflict request is about the candidate evidence as a
                # whole; the per-conflict detail stays on each gap.
                region = {
                    "coordinate_frame": scene.coordinate_frame,
                    "region_status": "CANDIDATE_EVIDENCE_CONFLICTS",
                    "kind": "candidate_evidence",
                    "target_id": scene.target_id,
                    "candidate_id": scene.candidate_id,
                    "scene_id": scene.scene_id,
                    "occupancy_run_id": scene.occupancy_run_id,
                }
            required_evidence = (
                gap.required_evidence[0]
                if gap.required_evidence
                else _REQUIRED_EVIDENCE_TYPE.get(gap.gap_type, "")
            )
            modalities = tuple(
                sorted(_REQUIRED_MODALITIES.get(gap.gap_type, ()))
            )
            key = _sha256_json(
                {
                    "request_type": request_type,
                    "target_id": (
                        gap.affected_target_ids[0]
                        if gap.affected_target_ids
                        else scene.target_id
                    ),
                    "candidate_id": scene.candidate_id,
                    "region": region,
                    "required_evidence": required_evidence,
                    "modalities": list(modalities),
                    "scene_revision": scene.scene_revision,
                    "coordinate_frame": scene.coordinate_frame,
                }
            )
            entry = grouped.get(key)
            if entry is None:
                entry = {
                    "key": key,
                    "request_type": request_type,
                    "required_evidence": required_evidence,
                    "modalities": modalities,
                    "region": region,
                    "gap_ids": [],
                    "blocking_nodes": set(),
                    "priority": _PRIORITY.get(gap.gap_type, "MEDIUM"),
                    "feasibility": gap.observation_feasibility,
                }
                grouped[key] = entry
            entry["gap_ids"].append(gap.gap_id)
            entry["blocking_nodes"].update(gap.affected_node_ids)

        requests: list[ReobservationRequest] = []
        for key in sorted(grouped):
            entry = grouped[key]
            gaps_for_request = [gap for gap in gaps if gap.gap_id in entry["gap_ids"]]
            feasibility = _max_feasibility(
                gap.observation_feasibility for gap in gaps_for_request
            )
            request_id = "req-" + key[:16]
            blocking_nodes = tuple(
                sorted(
                    node
                    for node in entry["blocking_nodes"]
                    if validation.node_statuses.get(node) != NodeReadiness.READY
                )
            ) or tuple(sorted(entry["blocking_nodes"]))
            status = _request_status(feasibility, bool(entry["region"]))
            if (
                entry["request_type"] == "VERIFY_TARGET_POSE"
                and scene.target_entry_xy is None
            ):
                status = RequestStatus.PENDING
            if (
                entry["request_type"] == "VERIFY_TARGET_BOUNDARY"
                and not scene.target_boundary_polygon
            ):
                status = RequestStatus.PENDING
            target_entity = {
                "target_id": scene.target_id,
                "target_registration_id": scene.target_registration_id,
                "target_bay_id": scene.target_bay_id,
                "target_slot_node_id": scene.target_slot_node_id,
                "candidate_id": (
                    None if contract is None else contract.candidate_id
                ),
            }
            requests.append(
                ReobservationRequest(
                    request_id=request_id,
                    gap_ids=tuple(sorted(set(entry["gap_ids"]))),
                    request_type=entry["request_type"],
                    target_entity=target_entity,
                    target_region=entry["region"],
                    required_sensor_modalities=tuple(entry["modalities"]),
                    observation_goal=_GOAL.get(
                        entry["request_type"], "Observe the requested evidence."
                    ),
                    observation_constraints=_observation_constraints(
                        entry["request_type"], scene
                    ),
                    required_provenance={
                        "scene_id": scene.scene_id,
                        "scene_revision": scene.scene_revision,
                        "ego_actor_id": scene.ego_actor_id,
                        "ego_frame_reference": scene.ego_frame,
                        "requires_source_provenance": True,
                        "requires_frame_pose_association": True,
                        "requires_geometry_consistency": True,
                        # A re-observation necessarily captures a new scene
                        # revision. The source revision is what must match;
                        # the observation must also carry an explicit,
                        # scoped compatibility proof for the new revision.
                        "requires_scene_revision_match": False,
                        "requires_source_scene_revision_match": True,
                        "coordinate_frame": scene.coordinate_frame,
                    },
                    completion_criteria=_completion_criteria(
                        entry["request_type"],
                        entry["required_evidence"],
                        scene,
                    ),
                    priority=entry["priority"],
                    blocking_nodes=blocking_nodes,
                    candidate_id=(
                        "" if contract is None else contract.candidate_id
                    ),
                    scene_revision=scene.scene_revision,
                    ego_frame_reference=scene.ego_frame,
                    status=status,
                    provenance={
                        "source": "vln.skills.evidence_gap:EvidenceGapAnalyzer",
                        "gap_types": sorted(
                            {gap.gap_type for gap in gaps_for_request}
                        ),
                        "semantic_note": (
                            "request only; it is not evidence and must not be "
                            "treated as COMPLETED before real verification"
                        ),
                    },
                )
            )
        requests.sort(key=lambda item: (item.request_type, item.request_id))
        return requests

    # -- regions / node association ------------------------------------

    def _default_region(
        self, scene: SceneEvidenceContext, gap_type: str
    ) -> Mapping[str, Any]:
        if gap_type == GapType.TARGET_BOUNDARY_UNVERIFIED:
            return {
                "coordinate_frame": scene.coordinate_frame,
                "region_status": "ESTIMATED_UNVERIFIED",
                "kind": "target_boundary_polygon",
                "target_id": scene.target_id,
                "target_geometry_status": scene.target_geometry_status,
                "polygon_m": [
                    [round(x, 6), round(y, 6)]
                    for x, y in scene.target_boundary_polygon
                ],
                "segments_m": _polygon_segments(scene.target_boundary_polygon),
                "bbox_xy_m": _bbox(scene.target_boundary_polygon),
            }
        if gap_type == GapType.OCCUPANCY_UNKNOWN:
            return {
                "coordinate_frame": scene.coordinate_frame,
                "region_status": "CANDIDATE_ROUTE_CORRIDOR",
                "kind": "occupancy_cells",
                "grid_id": scene.occupancy_run_id,
                "association": "CANDIDATE_ROUTE_CORRIDOR",
                "bbox_xy_m": _bbox(scene.route_points),
                "cell_count": len(scene.unknown_cells),
                "clearance_unknown_cell_count": (
                    scene.clearance_unknown_cell_count
                ),
                "connector_unknown_pose_count": (
                    scene.connector_unknown_pose_count
                ),
                "connector_outside_coverage_pose_count": (
                    scene.connector_outside_coverage_pose_count
                ),
            }
        if gap_type == GapType.TARGET_POSE_UNCERTAIN:
            return {
                "coordinate_frame": scene.coordinate_frame,
                "region_status": "TARGET_ENTRY_POSE",
                "kind": "target_entry_pose",
                "target_id": scene.target_id,
                "entry_xy_m": (
                    None
                    if scene.target_entry_xy is None
                    else list(scene.target_entry_xy)
                ),
                "reference_xy_m": (
                    None
                    if scene.target_reference_xy is None
                    else list(scene.target_reference_xy)
                ),
                "reference_heading_deg": scene.target_reference_heading_deg,
            }
        if gap_type == GapType.TARGET_IDENTITY_UNVERIFIED:
            return {
                "coordinate_frame": scene.coordinate_frame,
                "region_status": "TARGET_IDENTITY_REGION",
                "kind": "target_identity",
                "target_id": scene.target_id,
                "target_registration_id": scene.target_registration_id,
                "bay_id": scene.target_bay_id,
                "slot_node_id": scene.target_slot_node_id,
            }
        if gap_type == GapType.OBSTACLE_OCCLUSION:
            return {
                "coordinate_frame": scene.coordinate_frame,
                "region_status": "OCCLUDED_OR_UNCOVERED_REGION",
                "kind": "occluded_region",
                "grid_id": scene.occupancy_run_id,
                "coverage_status": scene.clearance_coverage_status,
                "unknown_cell_count": scene.clearance_unknown_cell_count,
            }
        if gap_type == GapType.EVIDENCE_CONFLICT:
            return {
                "coordinate_frame": scene.coordinate_frame,
                "region_status": "EVIDENCE_SOURCES_DISAGREE",
                "kind": "candidate_evidence",
                "scene_id": scene.scene_id,
                "occupancy_run_id": scene.occupancy_run_id,
                "candidate_id": scene.candidate_id,
            }
        return {
            "coordinate_frame": scene.coordinate_frame,
            "region_status": "SCENE_ASSOCIATION",
            "kind": "ego_evidence",
            "ego_actor_id": scene.ego_actor_id,
            "ego_frame": scene.ego_frame,
        }

    def _node_ids(
        self,
        graph: Optional[SkillGraph],
        *,
        gap_type: str,
    ) -> tuple[str, ...]:
        graph = getattr(self, "_graph", None) or graph
        if graph is None:
            return ()
        ids = set(graph.node_ids)
        if gap_type in (
            GapType.TARGET_BOUNDARY_UNVERIFIED,
            GapType.TARGET_POSE_UNCERTAIN,
        ):
            preferred = set(_GEOMETRY_NODE_IDS)
        elif gap_type == GapType.TARGET_IDENTITY_UNVERIFIED:
            preferred = set(_TARGET_NODE_IDS)
        elif gap_type in (GapType.OCCUPANCY_UNKNOWN, GapType.OBSTACLE_OCCLUSION):
            preferred = set(_OCCUPANCY_NODE_IDS)
        elif gap_type == GapType.EVIDENCE_CONFLICT:
            preferred = set(_GEOMETRY_NODE_IDS)
        elif gap_type == GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED:
            return tuple(sorted(ids))
        elif gap_type == GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP:
            preferred = {"plan_approach", "plan_connector"}
        else:
            return ()
        linked = tuple(sorted(ids & preferred))
        if gap_type == GapType.EVIDENCE_CONFLICT:
            # Conflicts on scene identity affect every candidate-bearing node.
            return tuple(sorted(ids)) if not linked else linked
        return linked

    def _unready_nodes(self, graph: SkillGraph) -> tuple[str, ...]:
        return tuple(
            sorted(
                node_id
                for node_id, status in self._validation_node_statuses.items()
                if status != NodeReadiness.READY
            )
        )

    @property
    def _validation_node_statuses(self) -> Mapping[str, str]:
        return getattr(self, "_node_statuses", {})


def _max_feasibility(values: Sequence[str]) -> str:
    best = ObservationFeasibility.OBSERVABLE
    for value in values:
        if _FEASIBILITY_RANK.get(value, 0) > _FEASIBILITY_RANK.get(best, 0):
            best = value
    return best


def _request_status(feasibility: str, has_region: bool) -> str:
    if feasibility == ObservationFeasibility.UNOBSERVABLE:
        return RequestStatus.UNOBSERVABLE
    if not has_region:
        return RequestStatus.PENDING
    if feasibility in (
        ObservationFeasibility.REQUIRES_SPATIAL_ASSOCIATION,
        ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION,
    ):
        return RequestStatus.PENDING
    return RequestStatus.READY_FOR_OBSERVATION


def _observation_constraints(
    request_type: str, scene: SceneEvidenceContext
) -> tuple[str, ...]:
    constraints = [
        "Capture must be a real sensor observation; synthetic or reused "
        "evidence is not acceptable.",
        "UNKNOWN must remain UNKNOWN; do not promote it to CLEAR, VACANT or "
        "VERIFIED.",
    ]
    if request_type == "VERIFY_TARGET_BOUNDARY":
        constraints.append(
            "Do not promote an estimated boundary to a verified boundary."
        )
    if request_type == "OBSERVE_OCCUPANCY_REGION":
        constraints.append(
            "The observation must cover the specified candidate-route corridor."
        )
    if request_type == "REFRESH_EGO_EVIDENCE":
        constraints.append(
            f"Ego frame must be within {scene.frame_skew_limit} frames of the "
            "occupancy capture window."
        )
    if request_type == "RESOLVE_OCCLUSION":
        constraints.append(
            "The new viewpoint must actually clear the reported occlusion."
        )
    if request_type == "INVESTIGATE_EVIDENCE_CONFLICT":
        constraints.append(
            "Name both conflicting sources and the association failure; do not "
            "silently overwrite either source."
        )
    return tuple(constraints)


def _completion_criteria(
    request_type: str, required_evidence: str, scene: SceneEvidenceContext
) -> Mapping[str, Any]:
    return {
        "required_evidence_type": required_evidence,
        "requires_source_provenance": True,
        "requires_frame_pose_association": True,
        "requires_geometry_consistency": True,
        # New observations run in a new scene revision. Match the source
        # revision exactly and require an explicit compatibility proof for the
        # observed revision; never silently accept a cross-revision merge.
        "requires_scene_revision_match": False,
        "requires_source_scene_revision_match": True,
        "requires_scene_revision_compatibility_proof": True,
        "requires_new_observation_after": {
            "ego_frame": scene.ego_frame,
            "occupancy_frame_after": scene.occupancy_frame_after,
        },
        "minimum_independent_observations": 1,
        "must_not_promote_unknown": True,
        "must_not_promote_estimated_geometry": (
            request_type
            in ("VERIFY_TARGET_BOUNDARY", "VERIFY_TARGET_POSE")
        ),
        "completion_requires_external_verification": True,
    }


def validate_evidence_gap_report(
    report: Optional[EvidenceGapReport],
    graph: Optional[SkillGraph],
    validation: Optional[ValidationResult],
    composition: Optional[CompositionResult] = None,
) -> dict:
    """Check that a report is faithful to the validator and safe to consume."""

    checks: dict[str, bool] = {}
    if report is None:
        return {
            "schema": "vln.skills.evidence_gap_validation.v1",
            "ok": False,
            "checks": {"report_present": False},
            "generated_at_utc": _utc_now(),
        }
    checks["report_present"] = True
    checks["analysis_status_known"] = report.analysis_status in {
        AnalysisStatus.COMPLETE,
        AnalysisStatus.FAILED,
        AnalysisStatus.NOT_ANALYZED,
    }
    if validation is not None:
        checks["validator_ok_unchanged"] = report.validator_ok == bool(
            validation.ok
        )
        checks["validator_execution_ready_unchanged"] = (
            report.validator_execution_ready
            == bool(validation.execution_ready)
        )
        checks["validator_node_statuses_unchanged"] = dict(
            report.validator_node_statuses
        ) == dict(validation.node_statuses)
        checks["validator_issue_codes_unchanged"] = set(
            report.validator_issue_codes
        ) == {
            issue.code for issue in validation.issues if issue.severity == "error"
        }
    else:
        checks["validator_ok_unchanged"] = report.validator_ok is False
        checks["validator_execution_ready_unchanged"] = (
            report.validator_execution_ready is False
        )
        checks["validator_node_statuses_unchanged"] = True
        checks["validator_issue_codes_unchanged"] = True
    checks["graph_readiness_not_promoted"] = not (
        report.graph_readiness == GraphReadiness.READY
        and not report.validator_execution_ready
    )
    checks["no_request_completed"] = all(
        request.status != RequestStatus.COMPLETED
        for request in report.reobservation_requests
    )
    checks["requests_structured"] = all(
        bool(request.request_type)
        and isinstance(request.target_entity, Mapping)
        and isinstance(request.target_region, Mapping)
        and isinstance(request.completion_criteria, Mapping)
        and bool(request.completion_criteria.get("required_evidence_type"))
        and request.status in RequestStatus.ALL
        for request in report.reobservation_requests
    )
    checks["request_modalities_declared"] = all(
        all(
            modality in {MODALITY_RGB, MODALITY_OCCUPANCY, MODALITY_EGO}
            for modality in request.required_sensor_modalities
        )
        for request in report.reobservation_requests
    )
    summary = report.summary
    checks["summary_counts_consistent"] = (
        summary["total_gaps"]
        == len(report.gaps) + len(report.unresolvable_gaps)
        and summary["observable_gaps"] == len(report.gaps)
        and summary["unresolvable_gaps"] == len(report.unresolvable_gaps)
        and summary["reobservation_requests"]
        == len(report.reobservation_requests)
    )
    checks["gap_ids_unique"] = len(
        {gap.gap_id for gap in (*report.gaps, *report.unresolvable_gaps)}
    ) == len(report.gaps) + len(report.unresolvable_gaps)
    checks["request_ids_unique"] = len(
        {request.request_id for request in report.reobservation_requests}
    ) == len(report.reobservation_requests)
    if graph is not None:
        checks["graph_fingerprint_matches"] = (
            report.graph_fingerprint == graph.fingerprint()
        )
    else:
        checks["graph_fingerprint_matches"] = report.graph_fingerprint == ""
    note = str(report.provenance.get("semantic_note", ""))
    checks["no_authorization_claim"] = bool(
        "no Kernel authorization" in note
        or report.provenance.get("failed_closed")
        or report.provenance.get("reason")
    )
    return {
        "schema": "vln.skills.evidence_gap_validation.v1",
        "ok": all(checks.values()),
        "checks": checks,
        "summary": summary,
        "generated_at_utc": _utc_now(),
    }