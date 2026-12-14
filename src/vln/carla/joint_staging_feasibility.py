"""CAP-18.03-08-20 WP1: execution-robust staging / joint Entry feasibility.

The historical staging search qualifies each candidate with the production
Entry selector at the *nominal* staging pose. run-03 showed why that is not
enough: the nominal pose cleared the unchanged 0.20 m preview gate by 0.023 m,
but the real Restaging ended ``0.0777 m / 0.929 deg`` off, the Entry route was
rebuilt from the measured pose (adaptive radius ``R4.856 -> R5.007``) and the
preview clearance fell to ``0.159 m`` -> SAFE_STOP.

This module adds the missing execution-aware layer. A staging pose is only
``ROBUST_EXECUTABLE`` when, in addition to the nominal production Entry
qualification:

* a bounded Restaging maneuver exists from the measured pose to the staging
  pose under the unchanged kinematics, steering, clearance, budget, telemetry
  and endpoint checks (:func:`vln.carla.reposition_maneuvers.plan_reposition`);
* the maneuver's own declared endpoint error is small enough to matter to the
  Entry preview;
* at every endpoint perturbation the Entry route is *rebuilt* and re-qualified
  by the production selector (``qualify_production_entry_route``); the nominal
  route is never reused and no clearance margin is subtracted.

Endpoint perturbations are explicit and labelled. They are derived from the
single real Restaging observation of run-03 and, optionally, from the plan's
own endpoint tolerance. They are bounded scenarios, not a fitted statistical
distribution.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.entry_maneuvers import (
    STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED,
    STAGING_DISPOSITION_ORDERED_AFTER_BUDGET,
    STAGING_DISPOSITION_SELECTED,
    ProductionEntryQualification,
    _fair_pose_order,
    qualify_production_entry_route,
)
from vln.carla.entry_reachability import (
    SteeringEvidenceValidity,
    evaluate_steering_evidence_validity,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.reposition_maneuvers import (
    DEFAULT_ALIGNMENT_BUDGET_M,
    build_reposition_phases,
    plan_reposition,
    sample_maneuver,
    wrap_angle,
)
from vln.carla.route_control import MAX_STEER_EFF as _MAX_STEER_EFF
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "ENDPOINT_EVIDENCE_REAL_OBSERVED",
    "ENDPOINT_EVIDENCE_BOUNDED_DERIVED",
    "ENDPOINT_EVIDENCE_PLANNER_TOLERANCE",
    "ENDPOINT_EVIDENCE_PLAN_PREDICTION",
    "JOINT_STATUS_ROBUST_EXECUTABLE",
    "JOINT_STATUS_NOMINAL_ONLY",
    "JOINT_STATUS_RESTAGING_INFEASIBLE",
    "JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED",
    "JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION",
    "JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING",
    "JOINT_STATUS_EVIDENCE_INSUFFICIENT",
    "JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED",
    "JOINT_STATUS_NO_EXECUTABLE_STAGING",
    "JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE",
    "EndpointError",
    "EndpointScenario",
    "NominalEntryEvidence",
    "RestagingQualification",
    "EndpointEvaluation",
    "JointCandidateEvaluation",
    "JointSearchResult",
    "endpoint_error_between",
    "perturb_pose",
    "default_endpoint_scenarios",
    "nominal_from_qualification",
    "nominal_from_staging_candidate",
    "qualify_restaging",
    "make_cheap_restaging_priority",
    "evaluate_joint_candidate",
    "evaluate_joint_staging",
    "RECORDED_RESTAGING_ENDPOINT_ERROR",
    "production_endpoint_scenarios",
    "restaging_qualification_from_plan",
    "RobustStagingCandidate",
    "RobustStagingSelection",
    "select_robust_staging",
]

JOINT_SCHEMA = "vln.carla.joint_staging_feasibility.v1"

JOINT_STATUS_ROBUST_EXECUTABLE = "ROBUST_EXECUTABLE"
JOINT_STATUS_NOMINAL_ONLY = "NOMINAL_ONLY"
JOINT_STATUS_RESTAGING_INFEASIBLE = "RESTAGING_INFEASIBLE"
JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED = "ENDPOINT_ROBUSTNESS_FAILED"
JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION = "ENTRY_INFEASIBLE_AFTER_EXECUTION"
JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING = "ENTRY_INFEASIBLE_AT_STAGING"
JOINT_STATUS_EVIDENCE_INSUFFICIENT = "EVIDENCE_INSUFFICIENT"
JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED = "SEARCH_BUDGET_EXHAUSTED"
JOINT_STATUS_NO_EXECUTABLE_STAGING = "NO_EXECUTABLE_STAGING"
#: The plan itself predicts delivering the vehicle off the staging pose enough
#: that the production Entry selector rejects the predicted delivery pose. This
#: is a planning-level infeasibility that the ideal-goal-only qualification
#: missed (run-03 candidate A/B: 2.711 deg / 3.289 deg predicted heading error).
JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE = "PREDICTED_ENDPOINT_INFEASIBLE"

ENDPOINT_EVIDENCE_REAL_OBSERVED = "REAL_OBSERVED"
ENDPOINT_EVIDENCE_BOUNDED_DERIVED = "BOUNDED_DERIVED_FROM_OBSERVED"
ENDPOINT_EVIDENCE_PLANNER_TOLERANCE = "PLANNER_TOLERANCE_BOUND"
#: Absolute endpoint predicted by the Restaging plan itself (not an execution
#: observation). Always evaluated so the plan's own delivery error is included.
ENDPOINT_EVIDENCE_PLAN_PREDICTION = "PLAN_PREDICTED_ENDPOINT"

#: Reused unchanged from the reposition planner. These are the production
#: bounds the restaging acceptance check already enforces; they are *not*
#: widened and are not re-derived here.
from vln.carla.reposition_maneuvers import (  # noqa: E402  (kept next to use)
    _ENDPOINT_HEADING_TOL_DEG,
    _ENDPOINT_POSITION_TOL_M,
)

@dataclass(frozen=True)
class EndpointError:
    """Staging-pose end error expressed in the staging-pose frame."""

    longitudinal_m: float = 0.0
    lateral_m: float = 0.0
    heading_deg: float = 0.0

    def __post_init__(self) -> None:
        for name in ("longitudinal_m", "lateral_m", "heading_deg"):
            value = float(getattr(self, name))
            if not math.isfinite(value):
                raise ValueError(f"{name} must be finite")

    @property
    def magnitude_m(self) -> float:
        return math.hypot(self.longitudinal_m, self.lateral_m)

    def to_metadata(self) -> dict:
        return {
            "longitudinal_m": round(self.longitudinal_m, 6),
            "lateral_m": round(self.lateral_m, 6),
            "heading_deg": round(self.heading_deg, 6),
            "magnitude_m": round(self.magnitude_m, 6),
        }


@dataclass(frozen=True)
class EndpointScenario:
    label: str
    error: EndpointError
    evidence_grade: str
    provenance: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "label": self.label,
            "evidence_grade": self.evidence_grade,
            "error": self.error.to_metadata(),
            "provenance": dict(self.provenance),
        }


@dataclass(frozen=True)
class NominalEntryEvidence:
    """Nominal-pose production Entry qualification (from the selector)."""

    ok: bool
    pose: tuple[float, float, float]
    candidate_id: Optional[str] = None
    family: Optional[str] = None
    route_hash: Optional[str] = None
    route_length_m: Optional[float] = None
    preview_clearance_m: Optional[float] = None
    route_clearance_m: Optional[float] = None
    required_steer_deg: Optional[float] = None
    steer_margin_deg: Optional[float] = None
    start_heading_error_deg: Optional[float] = None
    start_offset_m: Optional[float] = None
    execution_ready: bool = False
    overall_reachability: Optional[str] = None
    margins: Mapping[str, Any] = field(default_factory=dict)
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "ok": bool(self.ok),
            "pose": {
                "x": round(self.pose[0], 6),
                "y": round(self.pose[1], 6),
                "yaw_deg": round(math.degrees(self.pose[2]), 6),
            },
            "candidate_id": self.candidate_id,
            "family": self.family,
            "route_hash": self.route_hash,
            "route_length_m": self.route_length_m,
            "preview_clearance_m": self.preview_clearance_m,
            "route_clearance_m": self.route_clearance_m,
            "required_steer_deg": self.required_steer_deg,
            "steer_margin_deg": self.steer_margin_deg,
            "start_heading_error_deg": self.start_heading_error_deg,
            "start_offset_m": self.start_offset_m,
            "execution_ready": bool(self.execution_ready),
            "overall_reachability": self.overall_reachability,
            "margins": dict(self.margins),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class RestagingQualification:
    ok: bool
    status: str
    maneuver_id: Optional[str] = None
    topology: Optional[str] = None
    gear_sequence: tuple[str, ...] = ()
    path_length_m: Optional[float] = None
    phase_count: int = 0
    endpoint_position_error_m: Optional[float] = None
    endpoint_heading_error_deg: Optional[float] = None
    min_obstacle_clearance_m: Optional[float] = None
    remaining_budget_m: Optional[float] = None
    reasons: tuple[str, ...] = ()
    plan_status: Optional[str] = None
    #: Absolute pose the plan predicts delivering the vehicle to (maneuver end
    #: position + sampled end vehicle yaw). Distinct from the staging goal and
    #: from any observed execution endpoint.
    predicted_endpoint_pose: Optional[tuple[float, float, float]] = None
    predicted_position_error_m: Optional[float] = None
    #: Signed predicted heading error ``predicted_yaw - goal_yaw`` in degrees.
    predicted_heading_error_deg: Optional[float] = None

    def to_metadata(self) -> dict:
        return {
            "ok": bool(self.ok),
            "status": self.status,
            "plan_status": self.plan_status,
            "maneuver_id": self.maneuver_id,
            "topology": self.topology,
            "gear_sequence": list(self.gear_sequence),
            "path_length_m": self.path_length_m,
            "phase_count": self.phase_count,
            "endpoint_position_error_m": self.endpoint_position_error_m,
            "endpoint_heading_error_deg": self.endpoint_heading_error_deg,
            "min_obstacle_clearance_m": self.min_obstacle_clearance_m,
            "remaining_budget_m": self.remaining_budget_m,
            "predicted_endpoint_pose": (
                None
                if self.predicted_endpoint_pose is None
                else {
                    "x": round(self.predicted_endpoint_pose[0], 6),
                    "y": round(self.predicted_endpoint_pose[1], 6),
                    "yaw_deg": round(
                        math.degrees(self.predicted_endpoint_pose[2]), 6
                    ),
                }
            ),
            "predicted_position_error_m": self.predicted_position_error_m,
            "predicted_heading_error_deg": self.predicted_heading_error_deg,
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class EndpointEvaluation:
    scenario: EndpointScenario
    pose: tuple[float, float, float]
    ok: bool
    candidate_id: Optional[str] = None
    family: Optional[str] = None
    route_hash: Optional[str] = None
    preview_clearance_m: Optional[float] = None
    required_steer_deg: Optional[float] = None
    overall_reachability: Optional[str] = None
    execution_ready: bool = False
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "scenario": self.scenario.to_metadata(),
            "pose": {
                "x": round(self.pose[0], 6),
                "y": round(self.pose[1], 6),
                "yaw_deg": round(math.degrees(self.pose[2]), 6),
            },
            "ok": bool(self.ok),
            "candidate_id": self.candidate_id,
            "family": self.family,
            "route_hash": self.route_hash,
            "preview_clearance_m": self.preview_clearance_m,
            "required_steer_deg": self.required_steer_deg,
            "overall_reachability": self.overall_reachability,
            "execution_ready": bool(self.execution_ready),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class JointCandidateEvaluation:
    status: str
    nominal: NominalEntryEvidence
    restaging: RestagingQualification
    endpoints: tuple[EndpointEvaluation, ...] = ()
    reasons: tuple[str, ...] = ()
    metrics: Mapping[str, Any] = field(default_factory=dict)
    selector_calls: int = 0
    elapsed_s: float = 0.0

    @property
    def robust(self) -> bool:
        return self.status == JOINT_STATUS_ROBUST_EXECUTABLE

    @property
    def pose(self) -> tuple[float, float, float]:
        return self.nominal.pose

    def to_metadata(self) -> dict:
        return {
            "schema": JOINT_SCHEMA,
            "status": self.status,
            "robust": self.robust,
            "pose": self.nominal.to_metadata()["pose"],
            "nominal": self.nominal.to_metadata(),
            "restaging": self.restaging.to_metadata(),
            "endpoints": [item.to_metadata() for item in self.endpoints],
            "reasons": list(self.reasons),
            "metrics": dict(self.metrics),
            "selector_calls": int(self.selector_calls),
            "elapsed_s": round(self.elapsed_s, 3),
        }


@dataclass(frozen=True)
class JointSearchResult:
    status: str
    selected: Optional[JointCandidateEvaluation] = None
    candidates: tuple[JointCandidateEvaluation, ...] = ()
    stats: Mapping[str, Any] = field(default_factory=dict)
    evidence_gate: Mapping[str, Any] = field(default_factory=dict)
    termination_reason: str = ""

    @property
    def robust(self) -> bool:
        return self.status == JOINT_STATUS_ROBUST_EXECUTABLE

    def to_metadata(self) -> dict:
        return {
            "schema": JOINT_SCHEMA,
            "status": self.status,
            "robust": self.robust,
            "selected": None if self.selected is None else self.selected.to_metadata(),
            "candidates": [item.to_metadata() for item in self.candidates],
            "stats": dict(self.stats),
            "evidence_gate": dict(self.evidence_gate),
            "termination_reason": self.termination_reason,
        }


# --------------------------------------------------------------------------- #
# Pose / endpoint helpers
# --------------------------------------------------------------------------- #
def _pose3(pose: Sequence[float]) -> tuple[float, float, float]:
    if len(pose) != 3:
        raise ValueError("pose must be an (x, y, yaw_rad) triple")
    return (float(pose[0]), float(pose[1]), float(pose[2]))


def endpoint_error_between(
    goal_pose: Sequence[float], measured_pose: Sequence[float]
) -> EndpointError:
    """Express ``measured - goal`` in the goal pose's forward/left frame."""

    gx, gy, gyaw = _pose3(goal_pose)
    mx, my, myaw = _pose3(measured_pose)
    dx, dy = mx - gx, my - gy
    forward = (math.cos(gyaw), math.sin(gyaw))
    left = (-math.sin(gyaw), math.cos(gyaw))
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    heading = math.degrees(math.atan2(math.sin(myaw - gyaw), math.cos(myaw - gyaw)))
    return EndpointError(longitudinal, lateral, heading)


def perturb_pose(
    pose: Sequence[float], error: EndpointError
) -> tuple[float, float, float]:
    """Apply a staging-frame endpoint error to a pose."""

    x, y, yaw = _pose3(pose)
    forward = (math.cos(yaw), math.sin(yaw))
    left = (-math.sin(yaw), math.cos(yaw))
    nx = x + forward[0] * error.longitudinal_m + left[0] * error.lateral_m
    ny = y + forward[1] * error.longitudinal_m + left[1] * error.lateral_m
    return (nx, ny, yaw + math.radians(error.heading_deg))


#: Recorded real Restaging endpoint error from the CAP-18.03-08-19 run-03
#: execution: ``measured - staging goal`` in the staging frame. This is a real
#: historical observation used only as a *bounded* perturbation model for a
#: candidate that has not been executed yet; it is never treated as a
#: statistical guarantee and is labelled ``BOUNDED_DERIVED_FROM_OBSERVED``.
RECORDED_RESTAGING_ENDPOINT_ERROR = EndpointError(
    longitudinal_m=-0.07755,
    lateral_m=0.004965,
    heading_deg=-0.929,
)


def production_endpoint_scenarios(
    observed: Optional[EndpointError] = None,
) -> tuple[EndpointScenario, ...]:
    """Endpoint perturbations used by production staging selection.

    A caller that measured a real Restaging endpoint for *this* vehicle may
    pass it (graded ``REAL_OBSERVED``). Otherwise the recorded run-03 real
    endpoint is used as a clearly labelled bounded model. The planner tolerance
    bound is intentionally not used by default: it is an acceptance bound, not
    a measured execution error.
    """

    error = observed if observed is not None else RECORDED_RESTAGING_ENDPOINT_ERROR
    grade = (
        ENDPOINT_EVIDENCE_REAL_OBSERVED
        if observed is not None
        else ENDPOINT_EVIDENCE_BOUNDED_DERIVED
    )
    return default_endpoint_scenarios(error, observed_grade=grade)


def default_endpoint_scenarios(
    observed: Optional[EndpointError] = None,
    *,
    observed_grade: str = ENDPOINT_EVIDENCE_REAL_OBSERVED,
    include_tolerance_bound: bool = False,
    tolerance_position_m: float = _ENDPOINT_POSITION_TOL_M,
    tolerance_heading_deg: float = _ENDPOINT_HEADING_TOL_DEG,
) -> tuple[EndpointScenario, ...]:
    """Bounded endpoint scenarios, explicitly labelled by evidence grade.

    The single real Restaging observation (run-03) is used as measured. The
    remaining scenarios are deliberate sign / axis perturbations of that
    observation so the joint decision cannot rely on the error happening to
    point in a favourable direction. If requested, the planner's own acceptance
    tolerance is added as a labelled upper bound.
    """

    scenarios: list[EndpointScenario] = []
    if observed is not None:
        lon = observed.longitudinal_m
        lat = observed.lateral_m
        head = observed.heading_deg
        scenarios.extend(
            (
                EndpointScenario("observed", observed, observed_grade),
                EndpointScenario(
                    "observed_mirrored",
                    EndpointError(-lon, -lat, -head),
                    ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                ),
                EndpointScenario(
                    "observed_longitudinal_only",
                    EndpointError(lon, 0.0, 0.0),
                    ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                ),
                EndpointScenario(
                    "observed_heading_only",
                    EndpointError(0.0, 0.0, head),
                    ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                ),
            )
        )
    if include_tolerance_bound:
        scenarios.extend(
            (
                EndpointScenario(
                    "planner_tolerance_longitudinal",
                    EndpointError(tolerance_position_m, 0.0, 0.0),
                    ENDPOINT_EVIDENCE_PLANNER_TOLERANCE,
                ),
                EndpointScenario(
                    "planner_tolerance_heading",
                    EndpointError(0.0, 0.0, tolerance_heading_deg),
                    ENDPOINT_EVIDENCE_PLANNER_TOLERANCE,
                ),
            )
        )
    # Deterministic de-duplication by rounded error tuple.
    seen: set[tuple] = set()
    unique: list[EndpointScenario] = []
    for scenario in scenarios:
        key = (
            round(scenario.error.longitudinal_m, 6),
            round(scenario.error.lateral_m, 6),
            round(scenario.error.heading_deg, 6),
        )
        if key in seen:
            continue
        seen.add(key)
        unique.append(scenario)
    return tuple(unique)


# --------------------------------------------------------------------------- #
# Nominal-entry adapters
# --------------------------------------------------------------------------- #
def nominal_from_qualification(
    qualification: ProductionEntryQualification,
    *,
    pose: Optional[Sequence[float]] = None,
) -> NominalEntryEvidence:
    preview = qualification.tracking_preview or {}
    return NominalEntryEvidence(
        ok=bool(qualification.ok),
        pose=_pose3(pose if pose is not None else qualification.pose),
        candidate_id=qualification.candidate_id,
        family=qualification.family,
        route_hash=(
            None if qualification.route is None else qualification.route.route_hash
        ),
        route_length_m=qualification.route_length_m,
        preview_clearance_m=preview.get("min_obstacle_clearance_m"),
        route_clearance_m=qualification.min_obstacle_clearance_m,
        required_steer_deg=qualification.required_steer_deg,
        steer_margin_deg=qualification.margins.get("steer_margin_deg"),
        start_heading_error_deg=qualification.start_heading_error_deg,
        start_offset_m=qualification.start_offset_m,
        execution_ready=bool(qualification.execution_ready),
        overall_reachability=qualification.overall_reachability,
        margins=dict(qualification.margins),
        reasons=tuple(qualification.reasons),
    )


def nominal_from_staging_candidate(
    candidate: Mapping[str, Any],
) -> NominalEntryEvidence:
    """Build the nominal evidence from a ``find_executable_entry_staging_pose``
    candidate row (already produced by the production selector)."""

    pose = candidate.get("pose") or {}
    yaw = math.radians(float(pose.get("yaw_deg", 0.0)))
    preview = candidate.get("tracking_preview") or {}
    margins = dict(candidate.get("margins") or {})
    return NominalEntryEvidence(
        ok=True,
        pose=(float(pose.get("x")), float(pose.get("y")), yaw),
        candidate_id=candidate.get("candidate_id"),
        family=candidate.get("family"),
        route_hash=candidate.get("production_route_hash"),
        route_length_m=candidate.get("route_length_m"),
        preview_clearance_m=(
            candidate.get("predicted_executed_clearance_m")
            if candidate.get("predicted_executed_clearance_m") is not None
            else preview.get("min_obstacle_clearance_m")
        ),
        route_clearance_m=candidate.get("min_obstacle_clearance_m"),
        required_steer_deg=candidate.get("required_steer_deg"),
        steer_margin_deg=margins.get("steer_margin_deg"),
        start_heading_error_deg=candidate.get("start_heading_error_deg"),
        start_offset_m=candidate.get("start_offset_m"),
        execution_ready=bool(candidate.get("execution_ready")),
        overall_reachability=candidate.get("overall_reachability"),
        margins=margins,
        reasons=tuple(candidate.get("reasons") or ()),
    )


# --------------------------------------------------------------------------- #
# Restaging qualification
# --------------------------------------------------------------------------- #
def qualify_restaging(
    *,
    current_pose: Sequence[float],
    staging_pose: Sequence[float],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    entry_route_length_m: Optional[float],
    telemetry: Optional[Mapping[str, Any]] = None,
    tolerances: Optional[EntryTolerances] = None,
    total_budget_m: Optional[float] = None,
    alignment_budget_m: float = DEFAULT_ALIGNMENT_BUDGET_M,
    boundary_clearance_m: float = 0.10,
    restaging_planner: Callable[..., Any] = plan_reposition,
    retry_full_family: bool = True,
) -> RestagingQualification:
    """Qualify an executable Restaging plan from the measured pose.

    ``restaging_planner`` defaults to the production :func:`plan_reposition`;
    it is injectable so tests exercise the joint layer without a real search.
    """

    tolerances = tolerances or EntryTolerances()
    if total_budget_m is None:
        total_budget_m = EntryBudget().max_total_distance_m + alignment_budget_m
    start = _pose3(current_pose)
    goal = _pose3(staging_pose)
    common = dict(
        start_pose=start,
        goal_pose=goal,
        footprint=footprint,
        obstacle_points=tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        ),
        bay_polygon=tuple(
            (float(point[0]), float(point[1])) for point in bay_polygon
        ),
        entry_route_length_m=entry_route_length_m,
        total_budget_m=float(total_budget_m),
        alignment_budget_m=float(alignment_budget_m),
        required_clearance_m=tolerances.obstacle_clearance_m,
        boundary_clearance_m=float(boundary_clearance_m),
        telemetry=dict(telemetry or {}),
    )
    try:
        plan = restaging_planner(**common, prefer_topologies=("FORWARD_S_CURVE",))
        if not getattr(plan, "ok", False) and retry_full_family:
            plan = restaging_planner(**common)
    except Exception as error:  # noqa: BLE001 - fail closed
        return RestagingQualification(
            ok=False,
            status=JOINT_STATUS_RESTAGING_INFEASIBLE,
            reasons=(f"restaging_planner_error:{type(error).__name__}:{error}",),
        )
    return restaging_qualification_from_plan(plan)


def restaging_qualification_from_plan(plan: Any) -> RestagingQualification:
    """Build the Restaging qualification from an already-computed plan.

    Production computes the plan once (it must also execute it), so the joint
    layer reuses that plan instead of planning a second time.
    """

    plan_status = getattr(plan, "status", None)
    plan_reasons = tuple(str(item) for item in (getattr(plan, "reasons", ()) or ()))
    selected = getattr(plan, "selected", None)
    if not getattr(plan, "ok", False) or selected is None:
        return RestagingQualification(
            ok=False,
            status=JOINT_STATUS_RESTAGING_INFEASIBLE,
            plan_status=plan_status,
            reasons=plan_reasons or ("restaging_plan_not_feasible",),
        )
    maneuver = getattr(selected, "maneuver", None)
    phase_count = 0
    if maneuver is not None:
        try:
            phase_count = len(build_reposition_phases(maneuver))
        except Exception:  # noqa: BLE001 - phase split is diagnostic only
            phase_count = 0
    # Plan-predicted delivery endpoint: maneuver end position + sampled end
    # vehicle yaw. This is distinct from the staging goal (which the search
    # qualified) and from any observed execution endpoint.
    predicted_pose = getattr(selected, "predicted_endpoint_pose", None)
    goal_pose = getattr(maneuver, "goal_pose", None) if maneuver is not None else None
    if predicted_pose is None and maneuver is not None:
        points = getattr(maneuver, "points", None)
        if points and len(points) >= 2:
            px, py = float(points[-1][0]), float(points[-1][1])
            try:
                rows = sample_maneuver(maneuver)
                pyaw = float(rows[-1][3])
            except Exception:  # noqa: BLE001 - non-RepositionManeuver test double
                # A reverse final leg's chord heading is the motion heading, not
                # the vehicle yaw, so fall back to the goal yaw rather than
                # inventing a predicted error.
                pyaw = float(goal_pose[2]) if goal_pose is not None else 0.0
            predicted_pose = (px, py, pyaw)
    predicted_position_error = None
    predicted_heading_error = None
    if predicted_pose is not None:
        predicted_pose = _pose3(predicted_pose)
        if goal_pose is not None:
            gx, gy, gyaw = _pose3(goal_pose)
            predicted_position_error = math.hypot(
                predicted_pose[0] - gx, predicted_pose[1] - gy
            )
            predicted_heading_error = math.degrees(
                wrap_angle(predicted_pose[2] - gyaw)
            )
    return RestagingQualification(
        ok=True,
        status="FEASIBLE",
        maneuver_id=None if maneuver is None else getattr(maneuver, "maneuver_id", None),
        topology=None if maneuver is None else getattr(maneuver, "topology", None),
        gear_sequence=(
            ()
            if maneuver is None
            else tuple(getattr(maneuver, "gear_sequence", ()) or ())
        ),
        path_length_m=(
            None if maneuver is None else getattr(maneuver, "path_length_m", None)
        ),
        phase_count=phase_count,
        endpoint_position_error_m=getattr(
            selected, "endpoint_position_error_m", None
        ),
        endpoint_heading_error_deg=getattr(
            selected, "endpoint_heading_error_deg", None
        ),
        min_obstacle_clearance_m=getattr(
            selected, "min_obstacle_clearance_m", None
        ),
        remaining_budget_m=getattr(selected, "remaining_budget_m", None),
        reasons=plan_reasons,
        plan_status=plan_status,
        predicted_endpoint_pose=predicted_pose,
        predicted_position_error_m=(
            None
            if predicted_position_error is None
            else round(float(predicted_position_error), 6)
        ),
        predicted_heading_error_deg=(
            None
            if predicted_heading_error is None
            else round(float(predicted_heading_error), 6)
        ),
    )


# --------------------------------------------------------------------------- #
# Cheap prioritization (ranking only, never a veto)
# --------------------------------------------------------------------------- #
def make_cheap_restaging_priority(
    *,
    current_pose: Sequence[float],
    heading_tol_rad: float = math.radians(0.5),
    lateral_tol_m: float = 0.05,
    min_behind_m: float = 0.5,
) -> Callable[[Sequence[float]], tuple[float, ...]]:
    """Build an O(1), deterministic Restaging priority for a pose.

    A full :func:`plan_reposition` is *not* cheap (run-03 scale: ~16 s), so the
    broad-phase prioritizer uses the analytic production preference: a staging
    pose on the measured heading line behind the vehicle connects with the
    validated zero-steer reverse-straight leg and is tried first, then the
    smallest heading change, then the shortest move. The key only *orders*
    poses before the production selector; it can never remove a pose. A pose
    that is not provably violating a hard constraint is still submitted when
    budget allows.
    """

    current = _pose3(current_pose)

    def _priority(pose: Sequence[float]) -> tuple[float, ...]:
        candidate = _pose3(pose)
        dx = candidate[0] - current[0]
        dy = candidate[1] - current[1]
        lateral = abs(-dx * math.sin(current[2]) + dy * math.cos(current[2]))
        behind = -(dx * math.cos(current[2]) + dy * math.sin(current[2]))
        heading_delta = abs(
            math.degrees(math.atan2(
                math.sin(candidate[2] - current[2]),
                math.cos(candidate[2] - current[2]),
            ))
        )
        straight = (
            behind >= float(min_behind_m)
            and lateral <= float(lateral_tol_m)
            and math.radians(heading_delta) <= float(heading_tol_rad)
        )
        return (0.0 if straight else 1.0, heading_delta, math.hypot(dx, dy))

    return _priority


# --------------------------------------------------------------------------- #
# Joint candidate evaluation
# --------------------------------------------------------------------------- #
def _endpoint_evaluation(
    *,
    scenario: EndpointScenario,
    pose: tuple[float, float, float],
    task_id: str,
    entry_route_selector: Callable[..., Any],
    obstacle_points: Sequence[Sequence[float]],
    closed_loop_evidence: Any,
    evidence_expectation: Any,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    require_tracking_preview: bool,
    include_alignment_replan: bool,
) -> EndpointEvaluation:
    qualification = qualify_production_entry_route(
        task_id=task_id,
        start_pose=pose,
        entry_route_selector=entry_route_selector,
        obstacle_points=obstacle_points,
        closed_loop_evidence=closed_loop_evidence,
        evidence_expectation=evidence_expectation,
        tolerances=tolerances,
        budget=budget,
        require_tracking_preview=require_tracking_preview,
        include_alignment_replan=include_alignment_replan,
    )
    preview = qualification.tracking_preview or {}
    return EndpointEvaluation(
        scenario=scenario,
        pose=pose,
        ok=bool(qualification.ok),
        candidate_id=qualification.candidate_id,
        family=qualification.family,
        route_hash=(
            None if qualification.route is None else qualification.route.route_hash
        ),
        preview_clearance_m=preview.get("min_obstacle_clearance_m"),
        required_steer_deg=qualification.required_steer_deg,
        overall_reachability=qualification.overall_reachability,
        execution_ready=bool(qualification.execution_ready),
        reasons=tuple(qualification.reasons),
    )


def evaluate_joint_candidate(
    *,
    task_id: str,
    nominal: NominalEntryEvidence,
    current_pose: Sequence[float],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    entry_route_selector: Callable[..., Any],
    closed_loop_evidence: Any,
    evidence_expectation: Any,
    evidence_validity: Any,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    telemetry: Optional[Mapping[str, Any]] = None,
    total_budget_m: Optional[float] = None,
    endpoint_scenarios: Optional[Sequence[EndpointScenario]] = None,
    observed_error: Optional[EndpointError] = None,
    measured_endpoint_pose: Optional[Sequence[float]] = None,
    measured_endpoint_provenance: Optional[Mapping[str, Any]] = None,
    require_measured_provenance: bool = True,
    measured_endpoint_max_distance_m: float = 0.5,
    include_tolerance_bound: bool = False,
    planned_endpoint_heading_limit_deg: float = 5.0,
    planned_endpoint_position_limit_m: float = 0.25,
    require_tracking_preview: bool = True,
    include_alignment_replan: bool = False,
    restaging_planner: Callable[..., Any] = plan_reposition,
    retry_full_family: bool = True,
    restaging_qualification: Optional[RestagingQualification] = None,
    boundary_clearance_m: float = 0.10,
    fail_fast_endpoints: bool = True,
) -> JointCandidateEvaluation:
    """Qualify one nominal staging candidate jointly.

    Order of decision (hard constraints first):

    1. evidence gate -> ``EVIDENCE_INSUFFICIENT`` (fail closed, no selector);
    2. nominal production Entry -> ``ENTRY_INFEASIBLE_AT_STAGING`` if it fails;
    3. executable Restaging plan -> ``RESTAGING_INFEASIBLE`` if none;
    4. the plan's own endpoint error -> ``ENDPOINT_ROBUSTNESS_FAILED`` if it
       already exceeds the Entry-relevant envelope;
    5. every endpoint perturbation rebuilt + re-qualified; the measured/real
       endpoint failing -> ``ENTRY_INFEASIBLE_AFTER_EXECUTION``; any other
       perturbation failing -> ``NOMINAL_ONLY``; all pass -> ``ROBUST_EXECUTABLE``.
    """

    started = time.monotonic()
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    selector_calls = 0

    gate = _validity_gate(evidence_validity)
    if not gate["live_eligible"]:
        return JointCandidateEvaluation(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            nominal=nominal,
            restaging=RestagingQualification(
                ok=False, status=JOINT_STATUS_EVIDENCE_INSUFFICIENT
            ),
            reasons=tuple(gate["reasons"]) or ("evidence_not_live_eligible",),
            selector_calls=0,
            elapsed_s=time.monotonic() - started,
        )

    if not nominal.ok:
        return JointCandidateEvaluation(
            status=JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING,
            nominal=nominal,
            restaging=RestagingQualification(
                ok=False, status=JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING
            ),
            reasons=("nominal_entry_not_qualified",) + tuple(nominal.reasons),
            selector_calls=0,
            elapsed_s=time.monotonic() - started,
        )

    restaging = restaging_qualification
    if restaging is None:
        restaging = qualify_restaging(
            current_pose=current_pose,
            staging_pose=nominal.pose,
            footprint=footprint,
            obstacle_points=obstacle_points,
            bay_polygon=bay_polygon,
            entry_route_length_m=nominal.route_length_m,
            telemetry=telemetry,
            tolerances=tolerances,
            total_budget_m=total_budget_m,
            boundary_clearance_m=boundary_clearance_m,
            restaging_planner=restaging_planner,
            retry_full_family=retry_full_family,
        )
    if not restaging.ok:
        return JointCandidateEvaluation(
            status=JOINT_STATUS_RESTAGING_INFEASIBLE,
            nominal=nominal,
            restaging=restaging,
            reasons=tuple(restaging.reasons) or ("restaging_not_feasible",),
            selector_calls=0,
            elapsed_s=time.monotonic() - started,
        )

    # The plan can be "feasible" under a loose endpoint tolerance while still
    # landing too far from the staging pose for the Entry preview to hold.
    planned_reasons: list[str] = []
    if (
        restaging.endpoint_position_error_m is not None
        and restaging.endpoint_position_error_m > planned_endpoint_position_limit_m + 1e-9
    ):
        planned_reasons.append(
            "planned_endpoint_position:"
            f"{restaging.endpoint_position_error_m}>{planned_endpoint_position_limit_m}"
        )
    if (
        restaging.endpoint_heading_error_deg is not None
        and restaging.endpoint_heading_error_deg > planned_endpoint_heading_limit_deg + 1e-9
    ):
        planned_reasons.append(
            "planned_endpoint_heading:"
            f"{restaging.endpoint_heading_error_deg}>{planned_endpoint_heading_limit_deg}"
        )
    if planned_reasons:
        return JointCandidateEvaluation(
            status=JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED,
            nominal=nominal,
            restaging=restaging,
            reasons=tuple(planned_reasons),
            selector_calls=0,
            elapsed_s=time.monotonic() - started,
        )

    predicted_pose = restaging.predicted_endpoint_pose
    predicted_error: Optional[EndpointError] = None
    scenarios: list[EndpointScenario] = []
    # 1) The plan's own predicted delivery endpoint is mandatory: the ideal
    #    staging goal is not what the maneuver actually delivers. This is the
    #    check that catches run-03 candidate A/B's 2.711 deg / 3.289 deg
    #    predicted heading error.
    if predicted_pose is not None:
        predicted_error = endpoint_error_between(nominal.pose, predicted_pose)
        scenarios.append(
            EndpointScenario(
                "plan_predicted_endpoint",
                predicted_error,
                ENDPOINT_EVIDENCE_PLAN_PREDICTION,
                provenance={
                    "source": "reposition_plan_prediction",
                    "maneuver_id": restaging.maneuver_id,
                    "topology": restaging.topology,
                    "predicted_endpoint_pose": {
                        "x": round(predicted_pose[0], 6),
                        "y": round(predicted_pose[1], 6),
                        "yaw_deg": round(math.degrees(predicted_pose[2]), 6),
                    },
                    "predicted_position_error_m": (
                        None
                        if predicted_error is None
                        else round(predicted_error.magnitude_m, 6)
                    ),
                    "predicted_heading_error_deg": (
                        None
                        if predicted_error is None
                        else round(predicted_error.heading_deg, 6)
                    ),
                },
            )
        )

    # 2) Observed / bounded execution scenarios.
    if endpoint_scenarios is None:
        base_scenarios = list(
            default_endpoint_scenarios(
                observed_error,
                include_tolerance_bound=include_tolerance_bound,
            )
        )
    else:
        base_scenarios = list(endpoint_scenarios)
    scenarios.extend(base_scenarios)

    # 3) The exact measured endpoint, only with strict proximity + provenance.
    measured_used = False
    measured_rejection: Optional[str] = None
    measured_pose = None
    if measured_endpoint_pose is not None:
        measured_pose = _pose3(measured_endpoint_pose)
        distance_goal = math.hypot(
            measured_pose[0] - nominal.pose[0], measured_pose[1] - nominal.pose[1]
        )
        distance_predicted = (
            None
            if predicted_pose is None
            else math.hypot(
                measured_pose[0] - predicted_pose[0],
                measured_pose[1] - predicted_pose[1],
            )
        )
        near = distance_goal <= measured_endpoint_max_distance_m or (
            distance_predicted is not None
            and distance_predicted <= measured_endpoint_max_distance_m
        )
        provenance_ok, provenance_reason = _measured_provenance_ok(
            measured_endpoint_provenance
        )
        if not near:
            measured_rejection = "measured_endpoint_not_near_goal"
        elif require_measured_provenance and not provenance_ok:
            measured_rejection = provenance_reason
        else:
            measured_error = endpoint_error_between(nominal.pose, measured_pose)
            scenarios.insert(
                0,
                EndpointScenario(
                    "observed_measured_pose",
                    measured_error,
                    ENDPOINT_EVIDENCE_REAL_OBSERVED,
                    provenance={
                        "source": str(
                            (measured_endpoint_provenance or {}).get("source")
                            or "measured_execution_endpoint"
                        ),
                        "captured_at": (measured_endpoint_provenance or {}).get(
                            "captured_at"
                        ),
                        "distance_to_goal_m": round(distance_goal, 6),
                        "distance_to_predicted_m": (
                            None
                            if distance_predicted is None
                            else round(distance_predicted, 6)
                        ),
                    },
                ),
            )
            measured_used = True

    # 4) Execution deviation from the plan prediction, as bounded scenarios.
    observed_for_delta = observed_error
    if observed_for_delta is None:
        for scenario in base_scenarios:
            if scenario.label in ("observed", "observed_measured_pose"):
                observed_for_delta = scenario.error
                break
        if observed_for_delta is None and measured_used and measured_pose is not None:
            observed_for_delta = endpoint_error_between(nominal.pose, measured_pose)
    if predicted_pose is not None and observed_for_delta is not None:
        e_plan = endpoint_error_between(nominal.pose, predicted_pose)
        delta = EndpointError(
            observed_for_delta.longitudinal_m - e_plan.longitudinal_m,
            observed_for_delta.lateral_m - e_plan.lateral_m,
            observed_for_delta.heading_deg - e_plan.heading_deg,
        )
        scenarios.extend(
            (
                EndpointScenario(
                    "plan_predicted_minus_execution_delta",
                    EndpointError(
                        e_plan.longitudinal_m - delta.longitudinal_m,
                        e_plan.lateral_m - delta.lateral_m,
                        e_plan.heading_deg - delta.heading_deg,
                    ),
                    ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                    provenance={"source": "predicted_endpoint_minus_execution_delta"},
                ),
                EndpointScenario(
                    "plan_predicted_heading_deviation",
                    EndpointError(
                        e_plan.longitudinal_m,
                        e_plan.lateral_m,
                        e_plan.heading_deg - delta.heading_deg,
                    ),
                    ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                    provenance={"source": "predicted_endpoint_heading_deviation"},
                ),
                EndpointScenario(
                    "plan_predicted_longitudinal_deviation",
                    EndpointError(
                        e_plan.longitudinal_m - delta.longitudinal_m,
                        e_plan.lateral_m,
                        e_plan.heading_deg,
                    ),
                    ENDPOINT_EVIDENCE_BOUNDED_DERIVED,
                    provenance={"source": "predicted_endpoint_longitudinal_deviation"},
                ),
            )
        )

    scenarios = _dedupe_endpoint_scenarios(scenarios)
    if not scenarios:
        # No plan prediction, no execution-error evidence and no bounded set:
        # fail closed rather than declaring an untested pose robust.
        return JointCandidateEvaluation(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            nominal=nominal,
            restaging=restaging,
            reasons=("endpoint_execution_error_evidence_missing",),
            selector_calls=0,
            elapsed_s=time.monotonic() - started,
        )

    endpoints: list[EndpointEvaluation] = []
    for scenario in scenarios:
        pose = perturb_pose(nominal.pose, scenario.error)
        endpoint = _endpoint_evaluation(
            scenario=scenario,
            pose=pose,
            task_id=task_id,
            entry_route_selector=entry_route_selector,
            obstacle_points=obstacle_points,
            closed_loop_evidence=closed_loop_evidence,
            evidence_expectation=evidence_expectation,
            tolerances=tolerances,
            budget=budget,
            require_tracking_preview=require_tracking_preview,
            include_alignment_replan=include_alignment_replan,
        )
        endpoints.append(endpoint)
        selector_calls += 1
        # A robust pose must pass every perturbation, so the first failure is
        # already a rejection. Stop the (expensive) Entry selector calls there;
        # a candidate that would be accepted still evaluates every scenario.
        if fail_fast_endpoints and not endpoint.ok:
            break

    failing = [item for item in endpoints if not item.ok]
    measured_failed = any(
        not item.ok and item.scenario.evidence_grade == ENDPOINT_EVIDENCE_REAL_OBSERVED
        for item in endpoints
    )
    predicted_failed = any(
        not item.ok and item.scenario.label == "plan_predicted_endpoint"
        for item in endpoints
    )
    if not failing:
        status = JOINT_STATUS_ROBUST_EXECUTABLE
        reasons: list[str] = []
    elif measured_failed:
        status = JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
        reasons = [f"{item.scenario.label}:{','.join(item.reasons[:3])}" for item in failing]
    elif predicted_failed:
        status = JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
        reasons = [f"{item.scenario.label}:{','.join(item.reasons[:3])}" for item in failing]
    else:
        status = JOINT_STATUS_NOMINAL_ONLY
        reasons = [f"{item.scenario.label}:{','.join(item.reasons[:3])}" for item in failing]

    preview_values = [
        item.preview_clearance_m
        for item in endpoints
        if item.preview_clearance_m is not None
    ]
    steer_margins = []
    for item in endpoints:
        if item.required_steer_deg is not None:
            steer_margins.append(math.degrees(_MAX_STEER_EFF) - item.required_steer_deg)
    predicted_eval = next(
        (item for item in endpoints if item.scenario.label == "plan_predicted_endpoint"),
        None,
    )
    metrics = {
        "worst_endpoint_preview_clearance_m": (
            None if not preview_values else min(preview_values)
        ),
        "nominal_preview_clearance_m": nominal.preview_clearance_m,
        "plan_predicted_endpoint_pose": (
            None
            if predicted_pose is None
            else {
                "x": round(predicted_pose[0], 6),
                "y": round(predicted_pose[1], 6),
                "yaw_deg": round(math.degrees(predicted_pose[2]), 6),
            }
        ),
        "plan_predicted_position_error_m": (
            None if predicted_error is None else round(predicted_error.magnitude_m, 6)
        ),
        "plan_predicted_heading_error_deg": (
            None if predicted_error is None else round(predicted_error.heading_deg, 6)
        ),
        "plan_predicted_endpoint_evaluated": predicted_eval is not None,
        "plan_predicted_endpoint_entry_ok": (
            None if predicted_eval is None else bool(predicted_eval.ok)
        ),
        "measured_endpoint_used": bool(measured_used),
        "measured_endpoint_rejection": measured_rejection,
        "worst_steer_margin_deg": (None if not steer_margins else min(steer_margins)),
        "restaging_path_length_m": restaging.path_length_m,
        "restaging_remaining_budget_m": restaging.remaining_budget_m,
        "planned_endpoint_position_error_m": restaging.endpoint_position_error_m,
        "planned_endpoint_heading_error_deg": restaging.endpoint_heading_error_deg,
        "endpoint_scenarios_planned": len(scenarios),
        "endpoint_scenarios_evaluated": len(endpoints),
        "fail_fast_endpoints": bool(fail_fast_endpoints),
        "distinct_endpoint_route_hashes": len(
            {item.route_hash for item in endpoints if item.route_hash is not None}
        ),
        "nominally_passed_endpoint": True,
    }
    return JointCandidateEvaluation(
        status=status,
        nominal=nominal,
        restaging=restaging,
        endpoints=tuple(endpoints),
        reasons=tuple(reasons),
        metrics=metrics,
        selector_calls=selector_calls,
        elapsed_s=time.monotonic() - started,
    )


def _validity_gate(validity: Any) -> dict:
    if validity is None:
        return {"live_eligible": False, "reasons": ["evidence_validity_missing"]}
    live_eligible = bool(getattr(validity, "live_eligible", False))
    reasons = tuple(str(item) for item in (getattr(validity, "reasons", ()) or ()))
    return {"live_eligible": live_eligible, "reasons": reasons}


def _measured_provenance_ok(
    provenance: Optional[Mapping[str, Any]],
) -> tuple[bool, Optional[str]]:
    """Strict gate for labelling a measured endpoint ``REAL_OBSERVED``.

    Requires a non-empty source and, when a capture time is supplied, a
    parseable time inside the steering-evidence freshness window. A missing or
    stale provenance is never upgraded to ``REAL_OBSERVED``.
    """

    if not isinstance(provenance, Mapping) or not provenance:
        return False, "measured_endpoint_provenance_missing"
    if not str(provenance.get("source") or "").strip():
        return False, "measured_endpoint_source_missing"
    captured = provenance.get("captured_at")
    if captured is not None:
        try:
            parsed = datetime.fromisoformat(str(captured).replace("Z", "+00:00"))
        except ValueError:
            return False, "measured_endpoint_captured_at_invalid"
        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=timezone.utc)
        age_s = (datetime.now(timezone.utc) - parsed).total_seconds()
        if age_s < -60.0 or age_s > 1800.0:
            return False, "measured_endpoint_evidence_stale"
    return True, None


_EVIDENCE_GRADE_RANK = {
    ENDPOINT_EVIDENCE_REAL_OBSERVED: 3,
    ENDPOINT_EVIDENCE_PLAN_PREDICTION: 2,
    ENDPOINT_EVIDENCE_BOUNDED_DERIVED: 1,
    ENDPOINT_EVIDENCE_PLANNER_TOLERANCE: 0,
}


def _dedupe_endpoint_scenarios(
    scenarios: Sequence[EndpointScenario],
) -> list[EndpointScenario]:
    """Deduplicate by rounded staging-frame error, keeping the strongest grade."""

    deduped: list[EndpointScenario] = []
    seen: dict[tuple, int] = {}
    for scenario in scenarios:
        key = (
            round(scenario.error.longitudinal_m, 4),
            round(scenario.error.lateral_m, 4),
            round(scenario.error.heading_deg, 4),
        )
        if key in seen:
            index = seen[key]
            if _EVIDENCE_GRADE_RANK.get(scenario.evidence_grade, -1) > (
                _EVIDENCE_GRADE_RANK.get(deduped[index].evidence_grade, -1)
            ):
                deduped[index] = scenario
            continue
        seen[key] = len(deduped)
        deduped.append(scenario)
    return deduped


# --------------------------------------------------------------------------- #
# Joint search over staging candidates
# --------------------------------------------------------------------------- #
def _lexicographic_rank(evaluation: JointCandidateEvaluation) -> tuple:
    """Safety-first lexicographic order; no unit-mixing weighted score."""

    metrics = evaluation.metrics
    clearance = metrics.get("worst_endpoint_preview_clearance_m")
    steer = metrics.get("worst_steer_margin_deg")
    budget = metrics.get("restaging_remaining_budget_m")
    path = metrics.get("restaging_path_length_m")
    return (
        0 if evaluation.status == JOINT_STATUS_ROBUST_EXECUTABLE else 1,
        -(1e9 if clearance is None else float(clearance)),
        -(1e9 if steer is None else float(steer)),
        -(1e9 if budget is None else float(budget)),
        1e9 if path is None else float(path),
        evaluation.nominal.candidate_id or "",
    )


def evaluate_joint_staging(
    *,
    task_id: str,
    staging_result: Mapping[str, Any],
    current_pose: Sequence[float],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    entry_route_selector: Callable[..., Any],
    closed_loop_evidence: Any,
    evidence_expectation: Any,
    evidence_validity: Any = None,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    telemetry: Optional[Mapping[str, Any]] = None,
    total_budget_m: Optional[float] = None,
    observed_error: Optional[EndpointError] = None,
    endpoint_scenarios: Optional[Sequence[EndpointScenario]] = None,
    measured_endpoint_pose: Optional[Sequence[float]] = None,
    include_tolerance_bound: bool = False,
    max_joint_evaluations: int = 8,
    max_selector_calls: Optional[int] = None,
    stop_on_first_robust: bool = True,
    restaging_planner: Callable[..., Any] = plan_reposition,
    retry_full_family: bool = True,
) -> JointSearchResult:
    """Evaluate the staging search's nominal candidates jointly.

    ``staging_result`` is the dict returned by
    :func:`vln.carla.entry_maneuvers.find_executable_entry_staging_pose`. Its
    candidates already passed the production selector at the nominal pose, so
    only the Restaging plan and the perturbed-endpoint Entry rebuilds are new.
    """

    started = time.monotonic()
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    if evidence_validity is None:
        evidence_validity = evaluate_steering_evidence_validity(
            closed_loop_evidence, mode="live", expectation=evidence_expectation
        )
    gate = _validity_gate(evidence_validity)
    gate_metadata = {
        "live_eligible": gate["live_eligible"],
        "reasons": list(gate["reasons"]),
    }
    bounds = dict(staging_result.get("search_bounds") or {})
    stats = {
        "staging_search_status": staging_result.get("status"),
        "cheap_screen_count": int(bounds.get("poses_enumerated") or 0),
        "staging_selector_budget": bounds.get("max_selector_invocations"),
        "candidate_rows": len(tuple(staging_result.get("candidates") or ())),
        "joint_evaluations": 0,
        "restaging_plans": 0,
        "production_selector_calls_nominal": int(
            staging_result.get("selector_invocations") or 0
        ),
        "production_selector_calls_endpoint": 0,
        "rejected_by_status": {},
        "rejected_reasons": [],
        "search_elapsed_s": 0.0,
        "max_joint_evaluations": int(max_joint_evaluations),
        "max_selector_calls": None if max_selector_calls is None else int(max_selector_calls),
        "ranking_policy": "hard_constraints_then_lexicographic_safety_first",
    }
    if not gate["live_eligible"]:
        stats["search_elapsed_s"] = round(time.monotonic() - started, 3)
        return JointSearchResult(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            evidence_gate=gate_metadata,
            stats=stats,
            termination_reason="evidence_not_live_eligible",
        )

    rows = tuple(staging_result.get("candidates") or ())
    if not rows:
        # Propagate the staging search's own bounded/infeasible verdict rather
        # than inventing a global infeasibility claim.
        upstream = str(staging_result.get("status") or "")
        status = (
            JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
            if upstream == "SEARCH_BUDGET_EXHAUSTED"
            else JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING
        )
        stats["search_elapsed_s"] = round(time.monotonic() - started, 3)
        return JointSearchResult(
            status=status,
            evidence_gate=gate_metadata,
            stats=stats,
            termination_reason=f"no_nominal_candidates:{upstream}",
        )

    evaluations: list[JointCandidateEvaluation] = []
    robust: list[JointCandidateEvaluation] = []
    termination = "candidates_exhausted"
    selector_calls_used = 0
    for row in rows:
        if len(evaluations) >= int(max_joint_evaluations):
            termination = "joint_evaluation_budget_exhausted"
            break
        nominal = nominal_from_staging_candidate(row)
        # The measured endpoint is only applied to the pose it was measured
        # from; evaluate_joint_candidate enforces the proximity guard.
        evaluation = evaluate_joint_candidate(
            task_id=task_id,
            nominal=nominal,
            current_pose=current_pose,
            footprint=footprint,
            obstacle_points=obstacle_points,
            bay_polygon=bay_polygon,
            entry_route_selector=entry_route_selector,
            closed_loop_evidence=closed_loop_evidence,
            evidence_expectation=evidence_expectation,
            evidence_validity=evidence_validity,
            tolerances=tolerances,
            budget=budget,
            telemetry=telemetry,
            total_budget_m=total_budget_m,
            observed_error=observed_error,
            endpoint_scenarios=endpoint_scenarios,
            measured_endpoint_pose=measured_endpoint_pose,
            include_tolerance_bound=include_tolerance_bound,
            require_tracking_preview=True,
            include_alignment_replan=False,
            restaging_planner=restaging_planner,
            retry_full_family=retry_full_family,
        )
        evaluations.append(evaluation)
        stats["joint_evaluations"] += 1
        stats["restaging_plans"] += 1
        stats["production_selector_calls_endpoint"] += int(evaluation.selector_calls)
        selector_calls_used += int(evaluation.selector_calls)
        stats["rejected_by_status"][evaluation.status] = (
            stats["rejected_by_status"].get(evaluation.status, 0) + 1
        )
        if not evaluation.robust:
            stats["rejected_reasons"].append(
                {
                    "candidate_id": evaluation.nominal.candidate_id,
                    "pose": evaluation.nominal.to_metadata()["pose"],
                    "status": evaluation.status,
                    "reasons": list(evaluation.reasons)[:6],
                }
            )
        if evaluation.robust:
            robust.append(evaluation)
            if stop_on_first_robust:
                termination = "robust_found"
                break
        if max_selector_calls is not None and selector_calls_used >= int(
            max_selector_calls
        ):
            termination = "selector_call_budget_exhausted"
            break

    evaluations.sort(key=_lexicographic_rank)
    robust.sort(key=_lexicographic_rank)
    if robust:
        status = JOINT_STATUS_ROBUST_EXECUTABLE
        selected = robust[0]
    else:
        selected = None
        statuses = {item.status for item in evaluations}
        if termination in (
            "joint_evaluation_budget_exhausted",
            "selector_call_budget_exhausted",
        ) and len(evaluations) < len(rows):
            status = JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
        elif statuses and statuses == {JOINT_STATUS_EVIDENCE_INSUFFICIENT}:
            status = JOINT_STATUS_EVIDENCE_INSUFFICIENT
        elif statuses and statuses == {JOINT_STATUS_RESTAGING_INFEASIBLE}:
            status = JOINT_STATUS_RESTAGING_INFEASIBLE
        elif statuses and statuses == {JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED}:
            status = JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED
        elif any(
            item.status == JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
            for item in evaluations
        ):
            status = JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
        else:
            status = JOINT_STATUS_NOMINAL_ONLY

    stats["search_elapsed_s"] = round(time.monotonic() - started, 3)
    stats["joint_evaluations_total"] = len(evaluations)
    stats["nominally_qualified_rows"] = len(rows)
    stats["robust_candidates"] = len(robust)
    stats["uninvoked_candidate_rows"] = max(0, len(rows) - len(evaluations))
    return JointSearchResult(
        status=status,
        selected=selected,
        candidates=tuple(evaluations),
        stats=stats,
        evidence_gate=gate_metadata,
        termination_reason=termination,
    )


# --------------------------------------------------------------------------- #
# Production staging selection
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class RobustStagingCandidate:
    """A staging row that passed nominal Entry, Restaging and endpoint checks.

    The full production :class:`RepositionPlan` is retained so the orchestrator
    can execute exactly the plan that was qualified (no second planning pass).
    """

    row: Mapping[str, Any]
    pose: tuple[float, float, float]
    plan: Any
    restaging: RestagingQualification
    joint: JointCandidateEvaluation

    def to_metadata(self) -> dict:
        return {
            "pose": {
                "x": round(self.pose[0], 6),
                "y": round(self.pose[1], 6),
                "yaw_deg": round(math.degrees(self.pose[2]), 6),
            },
            "candidate_id": self.row.get("candidate_id"),
            "family": self.row.get("family"),
            "entry_route_length_m": self.row.get("route_length_m"),
            "required_steer_deg": self.row.get("required_steer_deg"),
            "restaging": self.restaging.to_metadata(),
            "joint": self.joint.to_metadata(),
        }


@dataclass(frozen=True)
class RobustStagingSelection:
    status: str
    selected: Optional[RobustStagingCandidate] = None
    robust_candidates: tuple[RobustStagingCandidate, ...] = ()
    evaluations: tuple[JointCandidateEvaluation, ...] = ()
    stats: Mapping[str, Any] = field(default_factory=dict)
    evidence_gate: Mapping[str, Any] = field(default_factory=dict)
    termination_reason: str = ""

    @property
    def robust(self) -> bool:
        return self.status == JOINT_STATUS_ROBUST_EXECUTABLE

    def to_metadata(self) -> dict:
        return {
            "schema": JOINT_SCHEMA,
            "status": self.status,
            "robust": self.robust,
            "selected": None if self.selected is None else self.selected.to_metadata(),
            "robust_candidates": [item.to_metadata() for item in self.robust_candidates],
            "evaluations": [item.to_metadata() for item in self.evaluations],
            "stats": dict(self.stats),
            "evidence_gate": dict(self.evidence_gate),
            "termination_reason": self.termination_reason,
        }


def _fair_robust_row_order(rows: Sequence[Mapping[str, Any]]) -> list[Mapping[str, Any]]:
    """Fair deterministic evaluation order over nominal staging rows.

    Rows are interleaved across heading and spatial cells so a caller's
    nominal-margin order cannot permanently starve a geometrically distinct
    staging search row when the joint candidate budget is smaller than the
    returned row count. Caller order is the tie-break inside a cell.
    """

    records: list[dict] = []
    for index, row in enumerate(rows):
        pose = row.get("pose") or {}
        x = float(pose.get("x", 0.0))
        y = float(pose.get("y", 0.0))
        yaw = float(pose.get("yaw_deg", 0.0))
        longitudinal = row.get("longitudinal_offset_m")
        lateral = row.get("lateral_offset_m")
        heading_offset = row.get("heading_offset_deg")
        margins = row.get("margins") or {}
        records.append(
            {
                "row": row,
                "pose_meta": {
                    "x": round(x, 4),
                    "y": round(y, 4),
                    "yaw_deg": round(yaw, 4),
                },
                "tier": 0,
                "longitudinal_offset_m": (
                    float(longitudinal) if longitudinal is not None else x
                ),
                "lateral_offset_m": (
                    float(lateral) if lateral is not None else y
                ),
                "heading_offset_deg": (
                    float(heading_offset) if heading_offset is not None else yaw
                ),
                "priority": (
                    0,
                    -float(margins.get("preview_clearance_margin_m", -1e9)),
                    -float(margins.get("preview_cross_track_margin_m", -1e9)),
                    -float(margins.get("route_clearance_margin_m", -1e9)),
                    -float(margins.get("steer_margin_deg", -1e9)),
                    float(row.get("distance_from_current_m") or 0.0),
                    abs(float(row.get("heading_delta_deg") or 0.0)),
                    index,
                ),
            }
        )
    return [record["row"] for record in _fair_pose_order(records)]


def select_robust_staging(
    *,
    task_id: str,
    staging_result: Mapping[str, Any],
    current_pose: Sequence[float],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    entry_route_selector: Callable[..., Any],
    closed_loop_evidence: Any,
    evidence_expectation: Any,
    evidence_validity: Any = None,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    telemetry: Optional[Mapping[str, Any]] = None,
    total_budget_m: Optional[float] = None,
    alignment_budget_m: float = DEFAULT_ALIGNMENT_BUDGET_M,
    boundary_clearance_m: float = 0.10,
    endpoint_scenarios: Optional[Sequence[EndpointScenario]] = None,
    observed_error: Optional[EndpointError] = None,
    measured_endpoint_pose: Optional[Sequence[float]] = None,
    measured_endpoint_provenance: Optional[Mapping[str, Any]] = None,
    require_measured_provenance: bool = True,
    measured_endpoint_max_distance_m: float = 0.5,
    restaging_planner: Callable[..., Any] = plan_reposition,
    retry_full_family: bool = True,
    include_alignment_replan: bool = False,
    require_tracking_preview: bool = True,
    max_candidates: int = 6,
    max_endpoint_selector_calls: Optional[int] = None,
    stop_on_first_robust: bool = True,
    fail_fast_endpoints: bool = True,
) -> RobustStagingSelection:
    """Choose a staging candidate that survives *execution* error.

    This is the production decision function. A candidate is returned only when
    the production Entry selector passes at the nominal pose **and** at every
    endpoint perturbation of the qualified Restaging plan. There is no
    nominal-only fallback: if no candidate qualifies, the precise failure state
    is returned and the caller must not execute Entry.

    The plan is computed once here and returned for execution, so the joint
    layer does not re-plan. Endpoint perturbations default to the labelled
    production model (:func:`production_endpoint_scenarios`).
    """

    started = time.monotonic()
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    if total_budget_m is None:
        total_budget_m = float(EntryBudget().max_total_distance_m)
    if evidence_validity is None:
        evidence_validity = evaluate_steering_evidence_validity(
            closed_loop_evidence, mode="live", expectation=evidence_expectation
        )
    gate = _validity_gate(evidence_validity)
    gate_metadata = {"live_eligible": gate["live_eligible"], "reasons": list(gate["reasons"])}
    scenarios = (
        tuple(endpoint_scenarios)
        if endpoint_scenarios is not None
        else production_endpoint_scenarios()
    )
    rows = tuple(staging_result.get("candidates") or ())
    stats: dict[str, Any] = {
        "staging_search_status": staging_result.get("status"),
        "cheap_screen_count": int(
            dict(staging_result.get("search_bounds") or {}).get("poses_enumerated") or 0
        ),
        "candidate_rows": len(rows),
        "joint_evaluations": 0,
        "restaging_plans": 0,
        "endpoint_selector_calls": 0,
        "endpoint_scenarios_per_candidate": len(scenarios),
        "rejected_by_status": {},
        "rejected_reasons": [],
        "elapsed_s": 0.0,
        "max_candidates": int(max_candidates),
        "max_endpoint_selector_calls": (
            None if max_endpoint_selector_calls is None else int(max_endpoint_selector_calls)
        ),
        "ranking_policy": "hard_constraints_then_lexicographic_safety_first",
    }

    if not gate["live_eligible"]:
        stats["elapsed_s"] = round(time.monotonic() - started, 3)
        return RobustStagingSelection(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            stats=stats,
            evidence_gate=gate_metadata,
            termination_reason="evidence_not_live_eligible",
        )
    if not rows:
        upstream = str(staging_result.get("status") or "")
        if upstream == "SEARCH_BUDGET_EXHAUSTED":
            status = JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
        elif upstream == "EVIDENCE_INSUFFICIENT":
            status = JOINT_STATUS_EVIDENCE_INSUFFICIENT
        else:
            status = JOINT_STATUS_NO_EXECUTABLE_STAGING
        stats["elapsed_s"] = round(time.monotonic() - started, 3)
        return RobustStagingSelection(
            status=status,
            stats=stats,
            evidence_gate=gate_metadata,
            termination_reason=f"no_nominal_candidates:{upstream}",
        )

    robust: list[RobustStagingCandidate] = []
    evaluations: list[JointCandidateEvaluation] = []
    termination = "candidates_exhausted"
    selector_calls_used = 0
    if len(rows) > int(max_candidates):
        ordered_rows = _fair_robust_row_order(rows)
    else:
        ordered_rows = list(rows)
    row_dispositions: dict[int, str] = {}
    evaluated_rows: list[Mapping[str, Any]] = []
    for row in ordered_rows[: int(max_candidates)]:
        if (
            max_endpoint_selector_calls is not None
            and selector_calls_used >= int(max_endpoint_selector_calls)
        ):
            termination = "endpoint_selector_budget_exhausted"
            break
        evaluated_rows.append(row)
        pose_meta = row.get("pose") or {}
        goal = (
            float(pose_meta.get("x")),
            float(pose_meta.get("y")),
            math.radians(float(pose_meta.get("yaw_deg"))),
        )
        plan = None
        restaging: RestagingQualification
        try:
            common = dict(
                start_pose=_pose3(current_pose),
                goal_pose=goal,
                footprint=footprint,
                obstacle_points=tuple(
                    (float(point[0]), float(point[1])) for point in obstacle_points
                ),
                bay_polygon=tuple(
                    (float(point[0]), float(point[1])) for point in bay_polygon
                ),
                entry_route_length_m=row.get("route_length_m"),
                total_budget_m=float(total_budget_m),
                alignment_budget_m=float(alignment_budget_m),
                required_clearance_m=tolerances.obstacle_clearance_m,
                boundary_clearance_m=float(boundary_clearance_m),
                telemetry=dict(telemetry or {}),
            )
            plan = restaging_planner(**common, prefer_topologies=("FORWARD_S_CURVE",))
            if not getattr(plan, "ok", False) and retry_full_family:
                plan = restaging_planner(**common)
            restaging = restaging_qualification_from_plan(plan)
        except Exception as error:  # noqa: BLE001 - fail closed
            restaging = RestagingQualification(
                ok=False,
                status=JOINT_STATUS_RESTAGING_INFEASIBLE,
                reasons=(f"restaging_planner_error:{type(error).__name__}:{error}",),
            )
        stats["restaging_plans"] += 1
        evaluation = evaluate_joint_candidate(
            task_id=task_id,
            nominal=nominal_from_staging_candidate(row),
            current_pose=current_pose,
            footprint=footprint,
            obstacle_points=obstacle_points,
            bay_polygon=bay_polygon,
            entry_route_selector=entry_route_selector,
            closed_loop_evidence=closed_loop_evidence,
            evidence_expectation=evidence_expectation,
            evidence_validity=evidence_validity,
            tolerances=tolerances,
            budget=budget,
            telemetry=telemetry,
            total_budget_m=total_budget_m,
            boundary_clearance_m=boundary_clearance_m,
            endpoint_scenarios=scenarios,
            observed_error=observed_error,
            measured_endpoint_pose=measured_endpoint_pose,
            measured_endpoint_provenance=measured_endpoint_provenance,
            require_measured_provenance=require_measured_provenance,
            measured_endpoint_max_distance_m=measured_endpoint_max_distance_m,
            require_tracking_preview=require_tracking_preview,
            include_alignment_replan=include_alignment_replan,
            restaging_qualification=restaging,
            fail_fast_endpoints=fail_fast_endpoints,
        )
        evaluations.append(evaluation)
        row_dispositions[id(row)] = (
            JOINT_STATUS_ROBUST_EXECUTABLE
            if evaluation.robust
            else STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED
        )
        stats["joint_evaluations"] += 1
        stats["endpoint_selector_calls"] += int(evaluation.selector_calls)
        selector_calls_used += int(evaluation.selector_calls)
        stats["rejected_by_status"][evaluation.status] = (
            stats["rejected_by_status"].get(evaluation.status, 0) + 1
        )
        if not evaluation.robust:
            stats["rejected_reasons"].append(
                {
                    "candidate_id": row.get("candidate_id"),
                    "pose": {
                        "x": round(goal[0], 6),
                        "y": round(goal[1], 6),
                        "yaw_deg": round(math.degrees(goal[2]), 6),
                    },
                    "status": evaluation.status,
                    "reasons": list(evaluation.reasons)[:6],
                    "plan_predicted_heading_error_deg": evaluation.metrics.get(
                        "plan_predicted_heading_error_deg"
                    ),
                    "plan_predicted_endpoint_entry_ok": evaluation.metrics.get(
                        "plan_predicted_endpoint_entry_ok"
                    ),
                }
            )
            continue
        robust.append(
            RobustStagingCandidate(
                row=row, pose=goal, plan=plan, restaging=restaging, joint=evaluation
            )
        )
        if stop_on_first_robust:
            termination = "robust_found"
            break

    robust.sort(key=lambda item: _lexicographic_rank(item.joint))
    selected = robust[0] if robust else None
    dispositions: list[dict] = []
    if selected is not None:
        row_dispositions[id(selected.row)] = STAGING_DISPOSITION_SELECTED
    for row in rows:
        pose = row.get("pose") or {}
        disposition = row_dispositions.get(
            id(row), STAGING_DISPOSITION_ORDERED_AFTER_BUDGET
        )
        dispositions.append(
            {
                "pose": {
                    "x": round(float(pose.get("x", 0.0)), 4),
                    "y": round(float(pose.get("y", 0.0)), 4),
                    "yaw_deg": round(float(pose.get("yaw_deg", 0.0)), 4),
                },
                "candidate_id": row.get("candidate_id"),
                "disposition": disposition,
            }
        )
    stats["candidate_dispositions"] = dispositions
    statuses = {item.status for item in evaluations}
    if robust:
        status = JOINT_STATUS_ROBUST_EXECUTABLE
    elif len(evaluations) < len(rows):
        # Some nominal rows were not joint-evaluated (candidate or selector
        # budget). This is a bounded search, never a global infeasibility.
        status = JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    elif statuses and statuses == {JOINT_STATUS_EVIDENCE_INSUFFICIENT}:
        status = JOINT_STATUS_EVIDENCE_INSUFFICIENT
    elif statuses and statuses == {JOINT_STATUS_RESTAGING_INFEASIBLE}:
        status = JOINT_STATUS_RESTAGING_INFEASIBLE
    elif statuses and statuses == {JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED}:
        status = JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED
    elif any(
        item.status == JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
        for item in evaluations
    ):
        status = JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
    elif any(
        item.status == JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
        for item in evaluations
    ):
        # The plan's own predicted delivery is not Entry-feasible. This is a
        # planning-level failure that the ideal-goal qualification missed.
        status = JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
    else:
        status = JOINT_STATUS_NOMINAL_ONLY

    stats["predicted_endpoint_infeasible_candidates"] = sum(
        1
        for item in evaluations
        if item.status == JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
    )
    stats["elapsed_s"] = round(time.monotonic() - started, 3)
    stats["joint_evaluations_total"] = len(evaluations)
    stats["robust_candidates"] = len(robust)
    stats["uninvoked_candidate_rows"] = max(0, min(len(rows), int(max_candidates)) - len(evaluations))
    stats["unevaluated_candidate_rows"] = max(0, len(rows) - int(max_candidates))
    return RobustStagingSelection(
        status=status,
        selected=selected,
        robust_candidates=tuple(robust),
        evaluations=tuple(evaluations),
        stats=stats,
        evidence_gate=gate_metadata,
        termination_reason=termination,
    )
