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

import functools
import math
import time
from dataclasses import dataclass, field, replace
from datetime import datetime, timedelta, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.entry_maneuvers import (
    STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED,
    STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED,
    STAGING_DISPOSITION_SELECTED,
    STAGING_DISPOSITION_UNASSESSED,
    ProductionEntryQualification,
    _fair_pose_order,
    qualify_production_entry_route,
)
from vln.carla.evidence_deadline import (
    EvidenceDeadline,
    EvidenceDeadlineExpired,
    evidence_deadline_scope,
    raise_if_active_deadline_expired,
)
from vln.carla.performance_instrumentation import (
    fingerprint_payload,
    performance_scope,
    record_operation,
    traced_operation,
)
from vln.carla.evidence_budget import build_evidence_budget_snapshot
from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    EVIDENCE_MODE_LIVE,
    evaluate_post_execution_support,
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
from vln.carla.route_control import (
    MAX_STEER_EFF as _MAX_STEER_EFF,
    WHEELBASE as _WHEELBASE,
)
from vln.parking.alignment import AlignmentTolerances
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "ENDPOINT_EVIDENCE_REAL_OBSERVED",
    "ENDPOINT_EVIDENCE_BOUNDED_DERIVED",
    "ENDPOINT_EVIDENCE_PLANNER_TOLERANCE",
    "ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE",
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
    "JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT",
    "JOINT_STATUS_UNASSESSED",
    "EndpointError",
    "EndpointScenario",
    "ErrorAwareCandidateSpec",
    "NominalEntryEvidence",
    "RestagingQualification",
    "EndpointEvaluation",
    "JointCandidateEvaluation",
    "JointSearchResult",
    "endpoint_error_between",
    "perturb_pose",
    "compensated_pose_for_error",
    "execution_error_hypotheses",
    "generate_error_aware_staging_candidates",
    "row_from_entry_qualification",
    "default_endpoint_scenarios",
    "nominal_from_qualification",
    "nominal_from_staging_candidate",
    "qualify_restaging",
    "make_cheap_restaging_priority",
    "evaluate_joint_candidate",
    "evaluate_joint_staging",
    "RECORDED_RESTAGING_ENDPOINT_ERROR",
    "production_endpoint_scenarios",
    "JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT",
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
#: The planned Restaging maneuver's conservative post-execution closed-loop
#: support lower bound cannot support the candidate Entry steering demand.
JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT = "EXECUTION_SUPPORT_INSUFFICIENT"
#: A candidate that was intentionally not submitted to the expensive joint
#: evaluation because a declared search/selector budget or candidate cap was
#: exhausted. It is never classified as INFEASIBLE.
JOINT_STATUS_UNASSESSED = "UNASSESSED"

ENDPOINT_EVIDENCE_REAL_OBSERVED = "REAL_OBSERVED"
ENDPOINT_EVIDENCE_BOUNDED_DERIVED = "BOUNDED_DERIVED_FROM_OBSERVED"
ENDPOINT_EVIDENCE_PLANNER_TOLERANCE = "PLANNER_TOLERANCE_BOUND"
#: The upstream Alignment gate accepts state uncertainty up to AlignmentTolerances.
#: Entry really starts from that accepted state, so robustness must cover it.
ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE = "ALIGNMENT_TOLERANCE_ENVELOPE"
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
    source: str = "nominal"
    compensation: Optional[Mapping[str, Any]] = None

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
            "source": self.source,
            "compensation": (
                None if self.compensation is None else dict(self.compensation)
            ),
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
    min_boundary_clearance_m: Optional[float] = None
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
    #: Predicted steering-command profile/duration extracted from the selected
    #: maneuver (primitives when available, otherwise conservative path-length
    #: fallback). Used to bound post-execution closed-loop support degradation.
    maneuver_profile: Mapping[str, Any] = field(default_factory=dict)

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
            "min_boundary_clearance_m": self.min_boundary_clearance_m,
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
            "maneuver_profile": dict(self.maneuver_profile),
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


def compensated_pose_for_error(
    goal_pose: Sequence[float], error: EndpointError
) -> tuple[float, float, float]:
    """Exact inverse of :func:`perturb_pose` in the compensated pose's frame.

    If an execution is expected to deliver ``perturbed = perturb_pose(goal,
    error)``, this returns the commanded goal whose expected delivered pose is
    the requested nominal ``goal_pose``. The translation is rotated by the
    compensated goal's heading (``goal_yaw - error.heading``), not the original
    goal yaw, so the transform is exact under heading error.
    """

    if not isinstance(error, EndpointError):
        raise TypeError("error must be an EndpointError")
    x, y, yaw = _pose3(goal_pose)
    compensated_yaw = wrap_angle(yaw - math.radians(error.heading_deg))
    forward = (math.cos(compensated_yaw), math.sin(compensated_yaw))
    left = (-math.sin(compensated_yaw), math.cos(compensated_yaw))
    nx = x - (
        forward[0] * error.longitudinal_m + left[0] * error.lateral_m
    )
    ny = y - (
        forward[1] * error.longitudinal_m + left[1] * error.lateral_m
    )
    return (nx, ny, compensated_yaw)


def execution_error_hypotheses(
    *,
    observed_error: Optional[EndpointError] = None,
    endpoint_scenarios: Optional[Sequence[EndpointScenario]] = None,
) -> tuple[EndpointScenario, ...]:
    """Conservative axis/sign hypotheses derived from bounded error evidence.

    The single real Restaging observation is not treated as a deterministic
    coordinate offset. Each base bounded scenario is decomposed into isolated
    heading, longitudinal and lateral hypotheses plus its full vector, with
    deterministic de-duplication. Heading is visited first because the tested
    Restaging family preserves vehicle heading at the predicted endpoint.
    """

    base = (
        tuple(endpoint_scenarios)
        if endpoint_scenarios is not None
        else production_endpoint_scenarios(observed_error)
    )
    hypotheses: list[EndpointScenario] = []
    seen: set[tuple] = set()
    for scenario in base:
        err = scenario.error
        components = (
            ("heading_only", EndpointError(0.0, 0.0, err.heading_deg)),
            (
                "longitudinal_only",
                EndpointError(err.longitudinal_m, 0.0, 0.0),
            ),
            ("lateral_only", EndpointError(0.0, err.lateral_m, 0.0)),
            ("full", err),
        )
        for suffix, component in components:
            if (
                abs(component.longitudinal_m) <= 1e-12
                and abs(component.lateral_m) <= 1e-12
                and abs(component.heading_deg) <= 1e-12
            ):
                continue
            key = (
                round(component.longitudinal_m, 6),
                round(component.lateral_m, 6),
                round(component.heading_deg, 6),
            )
            if key in seen:
                continue
            seen.add(key)
            grade = (
                scenario.evidence_grade
                if suffix == "full"
                else ENDPOINT_EVIDENCE_BOUNDED_DERIVED
            )
            hypotheses.append(
                EndpointScenario(
                    f"compensate_{scenario.label}_{suffix}",
                    component,
                    grade,
                    provenance={
                        "source": "execution_error_hypothesis",
                        "base_scenario": scenario.label,
                        "component": suffix,
                        "base_evidence_grade": scenario.evidence_grade,
                    },
                )
            )
    return tuple(hypotheses)


@dataclass(frozen=True)
class ErrorAwareCandidateSpec:
    """One compensated staging pose candidate derived from a nominal row."""

    nominal_row: Mapping[str, Any]
    nominal_pose: tuple[float, float, float]
    pose: tuple[float, float, float]
    hypothesis: EndpointScenario
    nominal_index: int

    @property
    def label(self) -> str:
        return self.hypothesis.label

    def to_metadata(self) -> dict:
        return {
            "source": "execution_error_compensated",
            "nominal_candidate_id": self.nominal_row.get("candidate_id"),
            "nominal_pose": {
                "x": round(self.nominal_pose[0], 6),
                "y": round(self.nominal_pose[1], 6),
                "yaw_deg": round(math.degrees(self.nominal_pose[2]), 6),
            },
            "pose": {
                "x": round(self.pose[0], 6),
                "y": round(self.pose[1], 6),
                "yaw_deg": round(math.degrees(self.pose[2]), 6),
            },
            "hypothesis": self.hypothesis.to_metadata(),
            "nominal_index": self.nominal_index,
        }


def _row_pose(row: Mapping[str, Any]) -> tuple[float, float, float]:
    pose = row.get("pose") or {}
    return (
        float(pose.get("x", 0.0)),
        float(pose.get("y", 0.0)),
        math.radians(float(pose.get("yaw_deg", 0.0))),
    )


def generate_error_aware_staging_candidates(
    nominal_rows: Sequence[Mapping[str, Any]],
    *,
    endpoint_scenarios: Optional[Sequence[EndpointScenario]] = None,
    observed_error: Optional[EndpointError] = None,
    max_candidates: Optional[int] = None,
) -> tuple[ErrorAwareCandidateSpec, ...]:
    """Generate conservative compensated staging poses from nominal rows.

    ``nominal_rows`` are preserved by the caller. Each compensation candidate
    is derived by inverting one bounded execution-error hypothesis in the
    nominal staging frame. Candidates are de-duplicated against the nominal
    poses and each other. They are **not** qualified here: the production
    caller must rebuild and re-validate every Entry route and Restaging plan.
    Ordering is hypothesis-major then nominal-row-major so every nominal cell
    gets a fair share of the bounded hypotheses.
    """

    rows = list(nominal_rows)
    if not rows:
        return ()
    if max_candidates is not None and (
        type(max_candidates) is not int or max_candidates < 0
    ):
        raise ValueError("max_candidates must be a non-negative int or None")
    if max_candidates == 0:
        return ()
    hypotheses = execution_error_hypotheses(
        observed_error=observed_error,
        endpoint_scenarios=endpoint_scenarios,
    )
    nominal_poses = [_row_pose(row) for row in rows]
    nominal_keys = {
        (
            round(pose[0], 5),
            round(pose[1], 5),
            round(math.degrees(pose[2]), 4),
        )
        for pose in nominal_poses
    }
    seen_compensated: set[tuple] = set()
    specs: list[ErrorAwareCandidateSpec] = []
    for hypothesis in hypotheses:
        for index, (row, nominal_pose) in enumerate(
            zip(rows, nominal_poses)
        ):
            pose = compensated_pose_for_error(
                nominal_pose, hypothesis.error
            )
            key = (
                round(pose[0], 5),
                round(pose[1], 5),
                round(math.degrees(pose[2]), 4),
            )
            if key in nominal_keys or key in seen_compensated:
                continue
            seen_compensated.add(key)
            specs.append(
                ErrorAwareCandidateSpec(
                    nominal_row=row,
                    nominal_pose=nominal_pose,
                    pose=pose,
                    hypothesis=hypothesis,
                    nominal_index=index,
                )
            )
            if max_candidates is not None and len(specs) >= max_candidates:
                return tuple(specs)
    return tuple(specs)


def row_from_entry_qualification(
    pose: Sequence[float],
    qualification: ProductionEntryQualification,
    *,
    compensation: Optional[Mapping[str, Any]] = None,
    source: str = "nominal",
) -> dict:
    """Build a staging-search-shaped row from a fresh Entry qualification."""

    px, py, pyaw = _pose3(pose)
    preview = qualification.tracking_preview or {}
    route = qualification.route
    return {
        "pose": {
            "x": round(px, 6),
            "y": round(py, 6),
            "yaw_deg": round(math.degrees(pyaw), 6),
        },
        "candidate_id": qualification.candidate_id,
        "family": qualification.family,
        "source": source,
        "compensation": (
            None if compensation is None else dict(compensation)
        ),
        "production_route_hash": (
            None if route is None else getattr(route, "route_hash", None)
        ),
        "route_length_m": qualification.route_length_m,
        "predicted_executed_clearance_m": preview.get(
            "min_obstacle_clearance_m"
        ),
        "min_obstacle_clearance_m": qualification.min_obstacle_clearance_m,
        "required_steer_deg": qualification.required_steer_deg,
        "required_command": qualification.required_command,
        "overall_reachability": qualification.overall_reachability,
        "execution_ready": bool(qualification.execution_ready),
        "start_heading_error_deg": qualification.start_heading_error_deg,
        "start_offset_m": qualification.start_offset_m,
        "tracking_preview": (
            dict(qualification.tracking_preview)
            if qualification.tracking_preview is not None
            else None
        ),
        "margins": dict(qualification.margins),
        "reasons": list(qualification.reasons),
    }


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
    *,
    include_alignment_envelope: bool = True,
) -> tuple[EndpointScenario, ...]:
    """Endpoint perturbations used by production staging selection.

    A caller that measured a real Restaging endpoint for *this* vehicle may
    pass it (graded ``REAL_OBSERVED``). Otherwise the recorded run-03 real
    endpoint is used as a clearly labelled bounded model. The robust set always
    covers the state envelope the preceding Alignment gate accepts (lateral,
    longitudinal and heading), because Entry starts from the post-Alignment
    state even when Restaging itself delivered closer to the goal.
    """

    error = observed if observed is not None else RECORDED_RESTAGING_ENDPOINT_ERROR
    grade = (
        ENDPOINT_EVIDENCE_REAL_OBSERVED
        if observed is not None
        else ENDPOINT_EVIDENCE_BOUNDED_DERIVED
    )
    return default_endpoint_scenarios(
        error,
        observed_grade=grade,
        include_alignment_envelope=include_alignment_envelope,
    )


def default_endpoint_scenarios(
    observed: Optional[EndpointError] = None,
    *,
    observed_grade: str = ENDPOINT_EVIDENCE_REAL_OBSERVED,
    include_tolerance_bound: bool = False,
    tolerance_position_m: float = _ENDPOINT_POSITION_TOL_M,
    tolerance_heading_deg: float = _ENDPOINT_HEADING_TOL_DEG,
    include_alignment_envelope: bool = False,
) -> tuple[EndpointScenario, ...]:
    """Bounded endpoint scenarios, explicitly labelled by evidence grade.

    The single real Restaging observation (run-03) is used as measured. The
    remaining scenarios are deliberate sign / axis perturbations of that
    observation so the joint decision cannot rely on the error happening to
    point in a favourable direction. The Alignment tolerance envelope is a
    separate, clearly labelled contract: it is the largest state deviation the
    upstream Alignment gate can accept before Entry starts, not an execution
    measurement or a plan prediction.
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
    if include_alignment_envelope:
        tol = AlignmentTolerances()
        provenance = {
            "source": "vln.parking.alignment.AlignmentTolerances",
            "semantics": "upstream Alignment gate accepted state envelope",
            "lateral_m": tol.lateral_m,
            "longitudinal_m": tol.longitudinal_m,
            "heading_deg": tol.heading_deg,
        }
        for label, error in (
            (
                "alignment_tolerance_lateral_positive",
                EndpointError(0.0, tol.lateral_m, 0.0),
            ),
            (
                "alignment_tolerance_lateral_negative",
                EndpointError(0.0, -tol.lateral_m, 0.0),
            ),
            (
                "alignment_tolerance_longitudinal_positive",
                EndpointError(tol.longitudinal_m, 0.0, 0.0),
            ),
            (
                "alignment_tolerance_longitudinal_negative",
                EndpointError(-tol.longitudinal_m, 0.0, 0.0),
            ),
            (
                "alignment_tolerance_heading_positive",
                EndpointError(0.0, 0.0, tol.heading_deg),
            ),
            (
                "alignment_tolerance_heading_negative",
                EndpointError(0.0, 0.0, -tol.heading_deg),
            ),
            (
                "alignment_tolerance_lateral_heading_pp",
                EndpointError(0.0, tol.lateral_m, tol.heading_deg),
            ),
            (
                "alignment_tolerance_lateral_heading_pn",
                EndpointError(0.0, tol.lateral_m, -tol.heading_deg),
            ),
            (
                "alignment_tolerance_lateral_heading_np",
                EndpointError(0.0, -tol.lateral_m, tol.heading_deg),
            ),
            (
                "alignment_tolerance_lateral_heading_nn",
                EndpointError(0.0, -tol.lateral_m, -tol.heading_deg),
            ),
        ):
            scenarios.append(
                EndpointScenario(
                    label,
                    error,
                    ENDPOINT_EVIDENCE_ALIGNMENT_TOLERANCE,
                    provenance=provenance,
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
    source: str = "nominal",
    compensation: Optional[Mapping[str, Any]] = None,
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
        source=source,
        compensation=(
            None if compensation is None else dict(compensation)
        ),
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
    compensation = candidate.get("compensation")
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
        source=str(candidate.get("source") or "nominal"),
        compensation=(
            dict(compensation)
            if isinstance(compensation, Mapping)
            else None
        ),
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


def _maneuver_command_profile(maneuver: Any) -> dict:
    """Extract a conservative predicted command/duration profile.

    The profile is deliberately descriptive and generic: it reads whatever
    primitives/directions the production maneuver carries, and otherwise
    degrades to the path length with the production low-speed caps. Missing
    information stays ``None`` so the post-execution support estimator can fail
    closed instead of inventing a capability margin.
    """

    if maneuver is None:
        return {}
    from vln.carla.alignment_control import (
        ALIGNMENT_FORWARD_SPEED_CAP_MPS,
        ALIGNMENT_REVERSE_SPEED_CAP_MPS,
    )

    forward_cap = float(ALIGNMENT_FORWARD_SPEED_CAP_MPS)
    reverse_cap = float(ALIGNMENT_REVERSE_SPEED_CAP_MPS)
    max_steer_deg = math.degrees(_MAX_STEER_EFF)
    high_command_threshold = 0.6
    gear_sequence = tuple(getattr(maneuver, "gear_sequence", ()) or ())
    directions = tuple(getattr(maneuver, "directions", ()) or ())
    primitives = tuple(getattr(maneuver, "primitives", ()) or ())
    path_length = getattr(maneuver, "path_length_m", None)
    if path_length is None:
        points = getattr(maneuver, "points", None) or ()
        try:
            path_length = float(
                sum(
                    math.hypot(
                        float(points[index][0]) - float(points[index - 1][0]),
                        float(points[index][1]) - float(points[index - 1][1]),
                    )
                    for index in range(1, len(points))
                )
            ) if len(points) >= 2 else None
        except Exception:  # noqa: BLE001 - profile is diagnostic input
            path_length = None
    if primitives:
        forward_length = 0.0
        reverse_length = 0.0
        high_command_length = 0.0
        high_command_time = 0.0
        predicted_duration = 0.0
        max_required_steer = 0.0
        for index, primitive in enumerate(primitives):
            try:
                length = float(getattr(primitive, "length_m", 0.0) or 0.0)
                steer = float(primitive.required_steer_deg(_WHEELBASE))
            except Exception:  # noqa: BLE001
                continue
            direction = (
                str(directions[index])
                if index < len(directions)
                else str(gear_sequence[index] if index < len(gear_sequence) else "FORWARD")
            )
            reverse = direction.upper() == "REVERSE"
            cap = reverse_cap if reverse else forward_cap
            if reverse:
                reverse_length += length
            else:
                forward_length += length
            predicted_duration += length / cap
            max_required_steer = max(max_required_steer, abs(steer))
            if max_steer_deg > 0.0 and (abs(steer) / max_steer_deg) >= high_command_threshold:
                high_command_length += length
                high_command_time += length / cap
        if predicted_duration > 0.0:
            return {
                "profile_source": "maneuver_primitives",
                "path_length_m": round(
                    float(path_length if path_length is not None else predicted_duration),
                    6,
                ),
                "forward_length_m": round(forward_length, 6),
                "reverse_length_m": round(reverse_length, 6),
                "predicted_duration_s": round(predicted_duration, 4),
                "high_command_threshold": high_command_threshold,
                "high_command_length_m": round(high_command_length, 6),
                "high_command_time_s": round(high_command_time, 4),
                "max_required_steer_deg": round(max_required_steer, 4),
                "max_required_command": round(
                    max_required_steer / max_steer_deg, 6
                )
                if max_steer_deg > 0.0
                else None,
                "gear_sequence": list(gear_sequence),
                "topology": getattr(maneuver, "topology", None),
            }
    if path_length is None or float(path_length) <= 0.0:
        return {}
    path_length = float(path_length)
    direction_labels = {
        str(item).upper()
        for item in (*directions, *gear_sequence)
        if str(item).strip()
    }
    has_forward = "FORWARD" in direction_labels or not direction_labels
    has_reverse = "REVERSE" in direction_labels
    if has_reverse and not has_forward:
        forward_length = 0.0
        reverse_length = path_length
        duration = path_length / reverse_cap
        cap = reverse_cap
    elif has_forward and not has_reverse:
        forward_length = path_length
        reverse_length = 0.0
        duration = path_length / forward_cap
        cap = forward_cap
    else:
        forward_length = None
        reverse_length = None
        # Mixed/unknown split: use the slower production cap conservatively.
        cap = min(forward_cap, reverse_cap)
        duration = path_length / cap
    max_required_steer = None
    radius = getattr(maneuver, "radius_m", None)
    if type(radius) in (int, float) and math.isfinite(float(radius)) and float(radius) > 0.0:
        max_required_steer = math.degrees(
            math.atan(_WHEELBASE / max(float(radius), 1e-6))
        )
    high_command_time = None
    high_command_length = None
    if max_required_steer is not None and max_steer_deg > 0.0:
        if (max_required_steer / max_steer_deg) >= high_command_threshold:
            high_command_time = duration
            high_command_length = path_length
        else:
            high_command_time = 0.0
            high_command_length = 0.0
    return {
        "profile_source": "path_length_fallback",
        "path_length_m": round(path_length, 6),
        "forward_length_m": (
            None if forward_length is None else round(forward_length, 6)
        ),
        "reverse_length_m": (
            None if reverse_length is None else round(reverse_length, 6)
        ),
        "predicted_duration_s": round(duration, 4),
        "high_command_threshold": high_command_threshold,
        "high_command_length_m": (
            None if high_command_length is None else round(high_command_length, 6)
        ),
        "high_command_time_s": (
            None if high_command_time is None else round(high_command_time, 4)
        ),
        "max_required_steer_deg": (
            None if max_required_steer is None else round(max_required_steer, 4)
        ),
        "max_required_command": (
            None
            if max_required_steer is None or max_steer_deg <= 0.0
            else round(max_required_steer / max_steer_deg, 6)
        ),
        "gear_sequence": list(gear_sequence),
        "topology": getattr(maneuver, "topology", None),
        "speed_cap_mps": round(cap, 4),
    }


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
        min_boundary_clearance_m=getattr(
            selected, "min_boundary_clearance_m", None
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
        maneuver_profile=_maneuver_command_profile(maneuver),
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
    evidence_deadline: Optional[EvidenceDeadline] = None,
    evidence_clock: Optional[Callable[[], datetime]] = None,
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
        evidence_deadline=evidence_deadline,
        evidence_clock=evidence_clock,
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


def _explicit_deadline_expired(
    deadline: Optional[EvidenceDeadline],
    clock: Optional[Callable[[], datetime]],
) -> bool:
    if deadline is None or clock is None:
        return False
    now = clock()
    if isinstance(now, str):
        now = datetime.fromisoformat(now.replace("Z", "+00:00"))
    if getattr(now, "tzinfo", None) is None:
        now = now.replace(tzinfo=timezone.utc)
    return bool(deadline.expired(now))


def _explicit_deadline_metadata(
    deadline: Optional[EvidenceDeadline],
    clock: Optional[Callable[[], datetime]],
) -> Optional[dict]:
    if deadline is None or clock is None:
        return None
    now = clock()
    if isinstance(now, str):
        now = datetime.fromisoformat(now.replace("Z", "+00:00"))
    if getattr(now, "tzinfo", None) is None:
        now = now.replace(tzinfo=timezone.utc)
    return deadline.to_metadata(now)


def _support_evidence_active(evidence: Any) -> bool:
    """Whether the caller supplied evidence that can bound closed-loop support.

    Lightweight legacy test doubles expose none of these fields; production
    ClosedLoopEvidence always does. When active, an unavailable lower bound is
    fail-closed rather than silently skipped.
    """

    if evidence is None:
        return False
    if hasattr(evidence, "quality") or hasattr(
        evidence, "high_command_sample_count"
    ):
        return True
    return hasattr(evidence, "support_envelope_deg") and hasattr(
        evidence, "response_ratio_low"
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
    evidence_deadline: Optional[EvidenceDeadline] = None,
    evidence_clock: Optional[Callable[[], datetime]] = None,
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
    deadline = evidence_deadline
    clock = evidence_clock

    def _deadline_expired() -> bool:
        return _explicit_deadline_expired(deadline, clock)

    def _expired_result(reason: str, endpoints=()) -> JointCandidateEvaluation:
        return JointCandidateEvaluation(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            nominal=nominal,
            restaging=restaging,
            endpoints=tuple(endpoints),
            reasons=(reason,),
            metrics={
                "evidence_deadline": _explicit_deadline_metadata(
                    deadline, clock
                )
            },
            selector_calls=selector_calls,
            elapsed_s=time.monotonic() - started,
        )

    if _deadline_expired():
        return JointCandidateEvaluation(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            nominal=nominal,
            restaging=RestagingQualification(
                ok=False, status=JOINT_STATUS_EVIDENCE_INSUFFICIENT
            ),
            reasons=("evidence_expired_before_joint_candidate",),
            selector_calls=0,
            elapsed_s=time.monotonic() - started,
        )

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
        if _deadline_expired():
            return JointCandidateEvaluation(
                status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
                nominal=nominal,
                restaging=RestagingQualification(
                    ok=False, status=JOINT_STATUS_EVIDENCE_INSUFFICIENT
                ),
                reasons=(
                    "evidence_expired_before_restaging_qualification",
                ),
                selector_calls=0,
                elapsed_s=time.monotonic() - started,
            )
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
    if _deadline_expired():
        return _expired_result(
            "evidence_expired_after_restaging_qualification"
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
    if _deadline_expired():
        return _expired_result("evidence_expired_after_restaging_qualification")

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

    if _deadline_expired():
        return _expired_result("evidence_expired_before_support_bound")

    support_bound = None
    support_bound_metadata: Optional[dict] = None
    support_gate_active = measured_endpoint_pose is None
    if _support_evidence_active(closed_loop_evidence):
        maneuver_profile = restaging.maneuver_profile
        if not maneuver_profile and restaging.path_length_m is not None:
            from types import SimpleNamespace

            maneuver_profile = _maneuver_command_profile(
                SimpleNamespace(
                    path_length_m=restaging.path_length_m,
                    gear_sequence=restaging.gear_sequence,
                    topology=restaging.topology,
                )
            )
        support_bound = evaluate_post_execution_support(
            closed_loop_evidence,
            required_steer_deg=nominal.required_steer_deg,
            maneuver_profile=maneuver_profile,
            evidence_validity=evidence_validity,
        )
        if support_bound.available:
            support_bound_metadata = support_bound.to_metadata()
        if support_gate_active and not support_bound.available:
            reason = (
                support_bound.reasons[0]
                if support_bound.reasons
                else "unknown"
            )
            support_failure_metadata = (
                support_bound_metadata
                or support_bound.to_metadata()
            )
            return JointCandidateEvaluation(
                status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
                nominal=nominal,
                restaging=restaging,
                reasons=(
                    f"execution_support_lower_bound_unavailable:{reason}",
                ),
                metrics={
                    "execution_support_bound": support_failure_metadata,
                    "required_steer_deg": nominal.required_steer_deg,
                },
                selector_calls=0,
                elapsed_s=time.monotonic() - started,
            )
        if support_gate_active and (
            support_bound.support_lower_deg is None
            or support_bound.support_margin_deg is None
            or support_bound.support_margin_deg < -1e-9
        ):
            return JointCandidateEvaluation(
                status=JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT,
                nominal=nominal,
                restaging=restaging,
                reasons=(
                    "execution_support_insufficient:"
                    f"required_steer_deg={support_bound.required_steer_deg}"
                    f">support_lower_deg={round(float(support_bound.support_lower_deg or 0.0), 4)}:"
                    f"baseline_support_deg={round(float(support_bound.baseline_support_deg or 0.0), 4)}:"
                    f"degradation_reserve_deg={round(float(support_bound.degradation_reserve_deg or 0.0), 4)}",
                ),
                metrics={
                    "execution_support_bound": support_bound_metadata,
                    "required_steer_deg": support_bound.required_steer_deg,
                    "support_lower_deg": support_bound.support_lower_deg,
                    "support_upper_deg": support_bound.support_upper_deg,
                    "support_margin_deg": support_bound.support_margin_deg,
                    "evidence_timestamp": support_bound.evidence_timestamp,
                    "evidence_provenance": list(
                        support_bound.evidence_provenance
                    ),
                },
                selector_calls=0,
                elapsed_s=time.monotonic() - started,
            )

    if _deadline_expired():
        return _expired_result(
            "evidence_expired_before_endpoint_scenario_generation"
        )

    predicted_pose = restaging.predicted_endpoint_pose
    predicted_error: Optional[EndpointError] = None
    scenarios: list[EndpointScenario] = []
    scenario_generation_start_ns = time.monotonic_ns()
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
                include_alignment_envelope=observed_error is not None,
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
    record_operation(
        "endpoint_scenario_generation",
        candidate_id=nominal.candidate_id,
        input_fingerprint=fingerprint_payload(
            {
                "nominal_pose": [round(float(v), 6) for v in nominal.pose],
                "predicted_pose": (
                    None
                    if predicted_pose is None
                    else [round(float(v), 6) for v in predicted_pose]
                ),
                "base_scenario_labels": [
                    str(item.label) for item in base_scenarios
                ],
                "include_tolerance_bound": bool(include_tolerance_bound),
            }
        ),
        result=f"scenarios_{len(scenarios)}",
        elapsed_ms=(time.monotonic_ns() - scenario_generation_start_ns) / 1e6,
        metadata={
            "planned_scenario_count": len(scenarios),
            "labels": [str(item.label) for item in scenarios],
        },
    )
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
        if _deadline_expired():
            return _expired_result(
                "evidence_expired_during_endpoint_evaluation", endpoints
            )
        pose = perturb_pose(nominal.pose, scenario.error)
        try:
            with evidence_deadline_scope(deadline, clock):
                with traced_operation(
                    "joint_endpoint_selector_evaluation",
                    candidate_id=f"{nominal.candidate_id}:{scenario.label}",
                    input_fingerprint=fingerprint_payload(
                        {
                            "pose": [round(float(v), 6) for v in pose],
                            "scenario": scenario.label,
                            "evidence_grade": scenario.evidence_grade,
                        }
                    ),
                ) as endpoint_ctx:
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
                        evidence_deadline=deadline,
                        evidence_clock=clock,
                    )
                    endpoint_ctx.result = "ok" if endpoint.ok else "failed"
                    if not endpoint.ok:
                        endpoint_ctx.failure_reason = (
                            endpoint.reasons[0]
                            if endpoint.reasons
                            else "endpoint_not_qualified"
                        )
        except EvidenceDeadlineExpired as error:
            return _expired_result(str(error), endpoints)
        if (
            support_gate_active
            and support_bound is not None
            and endpoint.ok
            and support_bound.support_lower_deg is not None
            and endpoint.required_steer_deg is not None
            and endpoint.required_steer_deg
            > support_bound.support_lower_deg + 1e-9
        ):
            endpoint = replace(
                endpoint,
                ok=False,
                execution_ready=False,
                reasons=tuple(
                    dict.fromkeys(
                        (
                            *endpoint.reasons,
                            "execution_support_insufficient:"
                            f"{endpoint.required_steer_deg:.4f}>"
                            f"{support_bound.support_lower_deg:.4f}",
                        )
                    )
                ),
            )
        endpoints.append(endpoint)
        selector_calls += 1
        if _deadline_expired():
            return _expired_result(
                "evidence_expired_during_endpoint_evaluation", endpoints
            )
        # A robust pose must pass every perturbation, so the first failure is
        # already a rejection. Stop the (expensive) Entry selector calls there;
        # a candidate that would be accepted still evaluates every scenario.
        if fail_fast_endpoints and not endpoint.ok:
            break
    if _deadline_expired():
        return _expired_result("evidence_expired_after_endpoint_evaluation", endpoints)

    failing = [item for item in endpoints if not item.ok]
    measured_failed = any(
        not item.ok and item.scenario.evidence_grade == ENDPOINT_EVIDENCE_REAL_OBSERVED
        for item in endpoints
    )
    predicted_failed = any(
        not item.ok and item.scenario.label == "plan_predicted_endpoint"
        for item in endpoints
    )
    support_failed = any(
        not item.ok
        and any(
            str(reason).startswith("execution_support_insufficient")
            for reason in item.reasons
        )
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
    elif support_failed:
        status = JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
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
    support_steer_margins = []
    endpoint_support_steer_margins: list[dict] = []
    support_steer_margins_by_grade: dict[str, list[float]] = {}
    support_lower_for_margin = (
        support_bound.support_lower_deg
        if support_bound is not None
        and getattr(support_bound, "available", False)
        and getattr(support_bound, "support_lower_deg", None) is not None
        else None
    )
    for item in endpoints:
        if item.required_steer_deg is not None:
            steer_margins.append(math.degrees(_MAX_STEER_EFF) - item.required_steer_deg)
            margin_ref = (
                float(support_lower_for_margin)
                if support_lower_for_margin is not None
                else math.degrees(_MAX_STEER_EFF)
            )
            support_margin = margin_ref - float(item.required_steer_deg)
            support_steer_margins.append(support_margin)
            grade = str(getattr(item.scenario, "evidence_grade", "") or "")
            support_steer_margins_by_grade.setdefault(grade, []).append(
                support_margin
            )
            endpoint_support_steer_margins.append(
                {
                    "scenario": item.scenario.label,
                    "evidence_grade": grade,
                    "required_steer_deg": float(item.required_steer_deg),
                    "support_lower_deg": margin_ref,
                    "steering_margin_deg": support_margin,
                    "ok": bool(item.ok),
                }
            )
    restaging_gear = tuple(restaging.gear_sequence or ())
    restaging_forward_only = bool(restaging_gear) and all(
        direction == "FORWARD" for direction in restaging_gear
    )
    maneuver_profile = restaging.maneuver_profile or {}
    restaging_max_steer = maneuver_profile.get("max_required_steer_deg")
    degradation_reserve = (
        None
        if support_bound is None
        else getattr(support_bound, "degradation_reserve_deg", None)
    )
    evidence_remaining_s = None
    try:
        now_for_remaining = (
            clock() if clock is not None else datetime.now(timezone.utc)
        )
        if (
            deadline is not None
            and getattr(deadline, "has_deadline", False)
        ):
            evidence_remaining_s = deadline.remaining_s(now_for_remaining)
        elif support_bound is not None and support_bound.evidence_timestamp:
            captured = datetime.fromisoformat(
                str(support_bound.evidence_timestamp).replace("Z", "+00:00")
            )
            if captured.tzinfo is None:
                captured = captured.replace(tzinfo=timezone.utc)
            max_age = float(
                getattr(evidence_validity, "max_age_s", 1800.0) or 1800.0
            )
            evidence_remaining_s = max_age - (
                now_for_remaining - captured
            ).total_seconds()
    except Exception:  # noqa: BLE001 - observation only
        evidence_remaining_s = None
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
        "worst_endpoint_support_steer_margin_deg": (
            None
            if not support_steer_margins
            else min(support_steer_margins)
        ),
        "steering_margin_deg": (
            None
            if not support_steer_margins
            else min(support_steer_margins)
        ),
        "steering_margin_definition": (
            "support_lower_bound - required_entry_steering; worst across "
            "all evaluated endpoint scenarios"
        ),
        "endpoint_steering_margins": endpoint_support_steer_margins,
        "worst_endpoint_support_steer_margin_by_grade": {
            grade: min(values)
            for grade, values in sorted(
                support_steer_margins_by_grade.items()
            )
        },
        "steering_degradation_reserve_deg": degradation_reserve,
        "evidence_remaining_s": (
            None
            if evidence_remaining_s is None
            else round(float(evidence_remaining_s), 3)
        ),
        "restaging_forward_only": bool(restaging_forward_only),
        "restaging_max_steering_deg": restaging_max_steer,
        "restaging_gear_sequence": list(restaging_gear),
        "restaging_path_length_m": restaging.path_length_m,
        "restaging_min_obstacle_clearance_m": restaging.min_obstacle_clearance_m,
        "restaging_min_boundary_clearance_m": restaging.min_boundary_clearance_m,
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
        "execution_support_bound": support_bound_metadata,
        "required_steer_deg": nominal.required_steer_deg,
        "support_lower_deg": (
            None
            if support_bound is None
            else support_bound.support_lower_deg
        ),
        "support_upper_deg": (
            None
            if support_bound is None
            else support_bound.support_upper_deg
        ),
        "support_margin_deg": (
            None
            if support_bound is None
            else support_bound.support_margin_deg
        ),
        "evidence_timestamp": (
            None
            if support_bound is None
            else support_bound.evidence_timestamp
        ),
        "evidence_provenance": (
            []
            if support_bound is None
            else list(support_bound.evidence_provenance)
        ),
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
class _JointDeadlineExceeded(Exception):
    """Internal signal that the evidence deadline expired between phases."""

    def __init__(self, boundary: str):
        self.boundary = str(boundary)
        super().__init__(self.boundary)


def _candidate_outcome_category(status: str, reasons: Any = ()) -> str:
    """Classify one evaluation without treating unassessed rows as infeasible."""

    reason_list = [str(item) for item in (reasons or ())]
    if status == JOINT_STATUS_ROBUST_EXECUTABLE:
        return "robust_executable"
    if status == JOINT_STATUS_EVIDENCE_INSUFFICIENT or any(
        reason.startswith(
            (
                "evidence_expired",
                "evidence_deadline_expired",
                "evidence_not_live_eligible",
                "closed_loop_evidence_expired",
            )
        )
        for reason in reason_list
    ):
        return "evidence_expired"
    if status == JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED:
        return "planning_budget_exhausted"
    return "candidate_infeasible"


def _lexicographic_rank(evaluation: JointCandidateEvaluation) -> tuple:
    """Safety-first lexicographic order; no unit-mixing weighted score."""

    metrics = evaluation.metrics
    clearance = metrics.get("worst_endpoint_preview_clearance_m")
    steer = metrics.get("worst_steer_margin_deg")
    support_steer = metrics.get("worst_endpoint_support_steer_margin_deg")
    boundary = metrics.get("restaging_min_boundary_clearance_m")
    obstacle = metrics.get("restaging_min_obstacle_clearance_m")
    budget = metrics.get("restaging_remaining_budget_m")
    path = metrics.get("restaging_path_length_m")
    forward_only = metrics.get("restaging_forward_only")
    restaging_max_steer = metrics.get("restaging_max_steering_deg")
    remaining = metrics.get("evidence_remaining_s")
    return (
        0 if evaluation.status == JOINT_STATUS_ROBUST_EXECUTABLE else 1,
        0 if forward_only is True else 1,
        -(1e9 if support_steer is None else float(support_steer)),
        -(1e9 if steer is None else float(steer)),
        -(1e9 if clearance is None else float(clearance)),
        -(1e9 if boundary is None else float(boundary)),
        -(1e9 if obstacle is None else float(obstacle)),
        -(1e9 if budget is None else float(budget)),
        1e9 if restaging_max_steer is None else float(restaging_max_steer),
        1e9 if path is None else float(path),
        -(1e9 if remaining is None else float(remaining)),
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
    experience_preference: Optional[Any] = None,
) -> JointSearchResult:
    """Evaluate the staging search's nominal candidates jointly.

    ``staging_result`` is the dict returned by
    :func:`vln.carla.entry_maneuvers.find_executable_entry_staging_pose`. Its
    candidates already passed the production selector at the nominal pose, so
    only the Restaging plan and the perturbed-endpoint Entry rebuilds are new.

    ``experience_preference`` (WP2-03) is an optional
    :class:`vln.carla.experience_preference.ExperiencePreference`. When
    supplied it may reorder the already hard-filtered robust candidates
    inside safety-equivalence bands of the baseline safety-first order —
    never across bands, never for infeasible candidates. ``None`` (the
    default) keeps the exact baseline behavior.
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
    experience_preference_audit: Mapping[str, Any] = {
        "applied": False,
        "reason": "no experience preference supplied (baseline ordering)",
    }
    if experience_preference is not None and len(robust) > 1:
        # WP2-03: a bounded soft preference may reorder candidates ONLY
        # inside safety-equivalence bands of the baseline order. Hard
        # feasibility is untouched (robust-only input) and a measurably
        # safer candidate can never be demoted.
        from vln.carla.experience_preference import apply_experience_preference

        robust_sequence, experience_preference_audit = (
            apply_experience_preference(robust, experience_preference)
        )
        robust = list(robust_sequence)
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
        elif any(
            item.status == JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
            for item in evaluations
        ):
            status = JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
        else:
            status = JOINT_STATUS_NOMINAL_ONLY

    stats["search_elapsed_s"] = round(time.monotonic() - started, 3)
    stats["joint_evaluations_total"] = len(evaluations)
    stats["nominally_qualified_rows"] = len(rows)
    stats["robust_candidates"] = len(robust)
    stats["uninvoked_candidate_rows"] = max(0, len(rows) - len(evaluations))
    stats["experience_preference"] = dict(experience_preference_audit)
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
        compensation = self.row.get("compensation")
        return {
            "pose": {
                "x": round(self.pose[0], 6),
                "y": round(self.pose[1], 6),
                "yaw_deg": round(math.degrees(self.pose[2]), 6),
            },
            "candidate_id": self.row.get("candidate_id"),
            "family": self.row.get("family"),
            "source": str(self.row.get("source") or "nominal"),
            "compensation": (
                None if compensation is None else dict(compensation)
            ),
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
    compensated_evaluations: tuple[JointCandidateEvaluation, ...] = ()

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
            "compensated_evaluations": [
                item.to_metadata() for item in self.compensated_evaluations
            ],
            "evaluated_candidates": [
                dict(item)
                for item in (self.stats.get("evaluated_candidates") or ())
            ],
            "unevaluated_candidates": [
                dict(item)
                for item in (self.stats.get("unevaluated_candidates") or ())
            ],
            "termination_category": self.stats.get("termination_category"),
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
        required_steer = row.get("required_steer_deg")
        try:
            required_steer_value = float(required_steer)
        except (TypeError, ValueError):
            required_steer_value = 1e9
        if not math.isfinite(required_steer_value):
            required_steer_value = 1e9
        steer_margin_raw = margins.get("steer_margin_deg")
        try:
            steer_margin_value = float(steer_margin_raw)
        except (TypeError, ValueError):
            steer_margin_value = -1e9
        if not math.isfinite(steer_margin_value):
            steer_margin_value = -1e9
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
                # CAP-SIM-LOOP-08: lower Entry steering demand (larger
                # measured steering/support headroom) is evaluated first.
                # This changes evaluation order only; every candidate still
                # passes the same full joint feasibility gates.
                "priority": (
                    0,
                    required_steer_value,
                    -steer_margin_value,
                    -float(margins.get("preview_clearance_margin_m", -1e9)),
                    -float(margins.get("preview_cross_track_margin_m", -1e9)),
                    -float(margins.get("route_clearance_margin_m", -1e9)),
                    float(row.get("distance_from_current_m") or 0.0),
                    abs(float(row.get("heading_delta_deg") or 0.0)),
                    index,
                ),
            }
        )
    return [record["row"] for record in _fair_pose_order(records)]


def _parse_capture_time(value: Any) -> Optional[datetime]:
    if isinstance(value, datetime):
        parsed = value
    elif isinstance(value, str) and value.strip():
        try:
            parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
        except ValueError:
            return None
    else:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def _evidence_freshness_check(
    evidence: Any,
    validity: Any,
    expectation: Any,
    *,
    now_utc: datetime,
) -> tuple[bool, Any, dict, Optional[datetime]]:
    """Revalidate live evidence at ``now_utc`` and expose its TTL deadline."""

    now = now_utc.astimezone(timezone.utc) if now_utc.tzinfo else now_utc.replace(tzinfo=timezone.utc)
    captured_raw = None
    if validity is not None:
        captured_raw = getattr(validity, "captured_at", None)
    if (
        captured_raw is None
        and evidence is not None
        and getattr(evidence, "quality", None) is not None
    ):
        captured_raw = getattr(evidence, "captured_at", None)
    max_age_s = None
    if validity is not None:
        max_age_s = getattr(validity, "max_age_s", None)
    if max_age_s is None:
        policy = getattr(evidence, "validity_policy", None)
        if policy is not None:
            max_age_s = getattr(policy, "max_age_s", None)
    if max_age_s is None:
        max_age_s = DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s
    max_age_s = float(max_age_s)

    # Re-run the production qualification whenever the object carries real
    # evidence metadata. Lightweight test doubles without captured_at/quality
    # are checked through their supplied validity object only.
    if (
        evidence is not None
        and getattr(evidence, "captured_at", None) is not None
        and getattr(evidence, "quality", None) is not None
    ):
        try:
            validity = evaluate_steering_evidence_validity(
                evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=expectation,
                now_utc=now,
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return (
                False,
                validity,
                {
                    "live_eligible": False,
                    "reasons": [f"evidence_revalidation_error:{type(error).__name__}:{error}"],
                    "captured_at": captured_raw,
                    "age_s": None,
                    "max_age_s": max_age_s,
                    "deadline_at": None,
                },
                None,
            )
        captured_raw = getattr(validity, "captured_at", None) or captured_raw

    live = bool(getattr(validity, "live_eligible", False))
    reasons = [str(item) for item in (getattr(validity, "reasons", ()) or ())]
    captured_dt = _parse_capture_time(captured_raw)
    age_s: Optional[float] = None
    deadline: Optional[datetime] = None
    if captured_dt is not None:
        age_s = (now - captured_dt).total_seconds()
        deadline = captured_dt + timedelta(seconds=max_age_s)
        if age_s > max_age_s + 1e-9:
            live = False
            if "evidence_expired" not in reasons:
                reasons.append("evidence_expired")
    if not live and not reasons:
        reasons.append("evidence_not_live_eligible")
    metadata = {
        "live_eligible": live,
        "reasons": list(dict.fromkeys(reasons)),
        "captured_at": captured_raw,
        "age_s": None if age_s is None else round(age_s, 3),
        "max_age_s": max_age_s,
        "deadline_at": None if deadline is None else deadline.isoformat(),
    }
    return live, validity, metadata, deadline


def _select_robust_staging_impl(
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
    max_candidates: Optional[int] = None,
    max_endpoint_selector_calls: Optional[int] = None,
    max_compensated_candidates: int = 16,
    error_aware_candidates: bool = True,
    stop_on_first_robust: bool = True,
    fail_fast_endpoints: bool = True,
    evidence_clock: Optional[Callable[[], datetime]] = None,
    evidence_deadline: Optional[EvidenceDeadline] = None,
    forward_only_restaging: bool = False,
) -> RobustStagingSelection:
    """Choose a staging candidate that survives *execution* error.

    The nominal staging rows are preserved and evaluated. When execution-error
    evidence is available, conservative compensated candidate hypotheses are
    also generated by exact staging-frame inverse transforms, re-qualified
    through the production Entry selector and then subjected to the same full
    Restaging + endpoint-scenario gate. A candidate is returned only when the
    production Entry selector passes at the nominal pose **and** at every
    endpoint perturbation of the qualified Restaging plan. There is no
    nominal-only fallback.

    Budget semantics distinguish evaluated candidates from candidates that
    were not assessed because a declared candidate/selector budget was
    exhausted (``UNASSESSED``); unassessed is never marked infeasible.
    """

    started = time.monotonic()
    clock = evidence_clock or (lambda: datetime.now(timezone.utc))
    explicit_deadline = evidence_deadline
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    if total_budget_m is None:
        total_budget_m = float(EntryBudget().max_total_distance_m)
    if max_candidates is not None:
        if type(max_candidates) is not int or max_candidates < 1:
            raise ValueError("max_candidates must be a positive int or None")
    if type(max_compensated_candidates) is not int or max_compensated_candidates < 0:
        raise ValueError("max_compensated_candidates must be a non-negative int")
    if type(error_aware_candidates) is not bool:
        raise ValueError("error_aware_candidates must be a bool")
    if evidence_validity is None:
        evidence_validity = evaluate_steering_evidence_validity(
            closed_loop_evidence, mode=EVIDENCE_MODE_LIVE,
            expectation=evidence_expectation,
        )
    live, evidence_validity, freshness_entry, freshness_deadline = (
        _evidence_freshness_check(
            closed_loop_evidence,
            evidence_validity,
            evidence_expectation,
            now_utc=clock(),
        )
    )
    gate_metadata = {
        "live_eligible": live,
        "reasons": list(freshness_entry.get("reasons") or ()),
        "freshness_entry": dict(freshness_entry),
    }
    scenarios = (
        tuple(endpoint_scenarios)
        if endpoint_scenarios is not None
        else production_endpoint_scenarios(observed_error)
    )
    rows = tuple(staging_result.get("candidates") or ())
    nominal_limit = (
        len(rows)
        if max_candidates is None
        else min(len(rows), int(max_candidates))
    )
    stats: dict[str, Any] = {
        "staging_search_status": staging_result.get("status"),
        "cheap_screen_count": int(
            dict(staging_result.get("search_bounds") or {}).get("poses_enumerated") or 0
        ),
        "candidate_rows": len(rows),
        "nominal_candidate_rows": len(rows),
        "nominal_candidates_planned": nominal_limit,
        "compensated_candidate_rows": 0,
        "compensation_attempts": 0,
        "compensated_evaluations": 0,
        "compensated_candidates_qualified": 0,
        "compensated_candidates_rejected": 0,
        "compensation_nominal_selector_calls": 0,
        "joint_evaluations": 0,
        "nominal_evaluations": 0,
        "restaging_plans": 0,
        "endpoint_selector_calls": 0,
        "total_selector_calls": 0,
        "endpoint_scenarios_per_candidate": len(scenarios),
        "rejected_by_status": {},
        "rejected_reasons": [],
        "elapsed_s": 0.0,
        "max_candidates": None if max_candidates is None else int(max_candidates),
        "max_endpoint_selector_calls": (
            None if max_endpoint_selector_calls is None else int(max_endpoint_selector_calls)
        ),
        "max_compensated_candidates": int(max_compensated_candidates),
        "error_aware_candidates": bool(error_aware_candidates),
        "forward_only_restaging": bool(forward_only_restaging),
        "evidence_freshness_entry": dict(freshness_entry),
        "evidence_age_entry_s": freshness_entry.get("age_s"),
        "evidence_deadline_entry": _explicit_deadline_metadata(
            explicit_deadline, clock
        ),
        "ranking_policy": "hard_constraints_then_lexicographic_safety_first",
    }

    if not live:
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

    if len(rows) > nominal_limit:
        ordered_nominal_rows = _fair_robust_row_order(rows)[:nominal_limit]
    else:
        ordered_nominal_rows = list(rows)

    compensation_specs: tuple[ErrorAwareCandidateSpec, ...] = ()
    if error_aware_candidates and scenarios:
        with traced_operation(
            "compensation_candidate_generation",
            candidate_id="error_aware_candidates",
            input_fingerprint=fingerprint_payload(
                {
                    "nominal_rows": [
                        row.get("candidate_id") or row.get("pose")
                        for row in ordered_nominal_rows
                    ],
                    "scenarios": [item.label for item in scenarios],
                    "max_compensated_candidates": int(
                        max_compensated_candidates
                    ),
                }
            ),
        ) as comp_ctx:
            compensation_specs = generate_error_aware_staging_candidates(
                ordered_nominal_rows,
                endpoint_scenarios=scenarios,
                observed_error=observed_error,
                max_candidates=max_compensated_candidates,
            )
            comp_ctx.result = f"specs_{len(compensation_specs)}"
            comp_ctx.metadata["spec_count"] = len(compensation_specs)
    stats["compensated_candidate_rows"] = len(compensation_specs)
    stats["compensation_hypotheses"] = len(
        execution_error_hypotheses(
            observed_error=observed_error,
            endpoint_scenarios=scenarios,
        )
    ) if error_aware_candidates else 0

    specs_by_row: dict[int, list[ErrorAwareCandidateSpec]] = {}
    for spec in compensation_specs:
        specs_by_row.setdefault(id(spec.nominal_row), []).append(spec)

    tasks: list[tuple[str, Any]] = []
    used_spec_ids: set[int] = set()
    # CAP-SIM-LOOP-08: evaluate every original nominal staging candidate
    # first; execution-error-compensated hypotheses are derived candidates
    # and must not starve the remaining nominal rows inside the evidence
    # window. This changes evaluation order only, not any gate.
    for rank, row in enumerate(ordered_nominal_rows):
        tasks.append(("nominal", (rank, row)))
    for rank, row in enumerate(ordered_nominal_rows):
        row_specs = specs_by_row.get(id(row), [])
        if row_specs:
            tasks.append(("compensated", row_specs[0]))
            used_spec_ids.add(id(row_specs[0]))
    for spec in compensation_specs:
        if id(spec) not in used_spec_ids:
            tasks.append(("compensated", spec))

    robust: list[RobustStagingCandidate] = []
    evaluations: list[JointCandidateEvaluation] = []
    compensated_evaluations: list[JointCandidateEvaluation] = []
    termination = "candidates_exhausted"
    selector_calls_used = 0
    nominal_evaluated_rows: set[int] = set()
    nominal_eval_by_row: dict[int, JointCandidateEvaluation] = {}
    row_dispositions: dict[int, tuple[str, tuple[str, ...]]] = {}
    comp_dispositions: dict[int, dict[str, Any]] = {}
    row_to_spec_id: dict[int, int] = {}
    robust_spec_ids: set[int] = set()
    selected_spec_id: Optional[int] = None
    evidence_expired_reason: Optional[str] = None
    unevaluated_reasons: dict[int, str] = {}
    unevaluated_spec_reasons: dict[int, str] = {}
    candidate_boundaries: list[dict] = []
    stats["evidence_age_at_candidate_boundaries"] = candidate_boundaries
    for spec in compensation_specs:
        item = spec.to_metadata()
        item.update(
            {
                "disposition": STAGING_DISPOSITION_UNASSESSED,
                "reasons": ["not_evaluated"],
                "budget_limited": False,
            }
        )
        comp_dispositions[id(spec)] = item

    def _deadline_expired() -> bool:
        if _explicit_deadline_expired(explicit_deadline, clock):
            return True
        if freshness_deadline is None:
            return False
        current = clock()
        if getattr(current, "tzinfo", None) is None:
            current = current.replace(tzinfo=timezone.utc)
        return current > freshness_deadline

    def _record_candidate_boundary(label: str) -> dict:
        """Record one authoritative evidence-budget boundary snapshot."""

        try:
            snapshot = build_evidence_budget_snapshot(
                validity=evidence_validity,
                evidence=closed_loop_evidence,
                evidence_deadline=explicit_deadline,
                now_utc=clock(),
                boundary=label,
            )
        except Exception as error:  # noqa: BLE001 - observation only
            snapshot = {
                "schema": "vln.carla.evidence_budget.v1",
                "boundary": label,
                "error": f"{type(error).__name__}:{error}",
            }
        candidate_boundaries.append(snapshot)
        return snapshot

    def _plan_for_goal(
        goal: tuple[float, float, float],
        entry_route_length_m: Optional[float],
    ) -> tuple[Any, RestagingQualification]:
        plan = None
        plan_started_ns = time.monotonic_ns()
        try:
            common = dict(
                start_pose=_pose3(current_pose),
                goal_pose=goal,
                footprint=footprint,
                obstacle_points=tuple(
                    (float(point[0]), float(point[1]))
                    for point in obstacle_points
                ),
                bay_polygon=tuple(
                    (float(point[0]), float(point[1]))
                    for point in bay_polygon
                ),
                entry_route_length_m=entry_route_length_m,
                total_budget_m=float(total_budget_m),
                alignment_budget_m=float(alignment_budget_m),
                required_clearance_m=tolerances.obstacle_clearance_m,
                boundary_clearance_m=float(boundary_clearance_m),
                telemetry=dict(telemetry or {}),
            )
            if forward_only_restaging:
                plan = restaging_planner(**common, forward_only=True)
            else:
                plan = restaging_planner(
                    **common, prefer_topologies=("FORWARD_S_CURVE",)
                )
                if not getattr(plan, "ok", False) and retry_full_family:
                    plan = restaging_planner(**common)
            restaging = restaging_qualification_from_plan(plan)
        except Exception as error:  # noqa: BLE001 - fail closed
            restaging = RestagingQualification(
                ok=False,
                status=JOINT_STATUS_RESTAGING_INFEASIBLE,
                reasons=(
                    f"restaging_planner_error:{type(error).__name__}:{error}",
                ),
            )
        stats["restaging_plans"] += 1
        record_operation(
            "restaging_plan",
            candidate_id=(
                f"goal:{goal[0]:.4f},{goal[1]:.4f},"
                f"{math.degrees(goal[2]):.4f}"
            ),
            input_fingerprint=fingerprint_payload(
                {
                    "current_pose": [round(float(v), 6) for v in current_pose],
                    "goal": [round(float(v), 6) for v in goal],
                    "entry_route_length_m": entry_route_length_m,
                    "obstacle_count": len(tuple(obstacle_points)),
                    "total_budget_m": total_budget_m,
                }
            ),
            result="feasible" if getattr(plan, "ok", False) else "infeasible",
            failure_reason=(
                None
                if getattr(plan, "ok", False)
                else (
                    restaging.reasons[0]
                    if restaging.reasons
                    else "restaging_infeasible"
                )
            ),
            elapsed_ms=(time.monotonic_ns() - plan_started_ns) / 1e6,
            metadata={"restaging_status": restaging.status},
        )
        return plan, restaging

    def _evaluate_candidate(
        *,
        nominal: NominalEntryEvidence,
        goal: tuple[float, float, float],
        entry_route_length_m: Optional[float],
        source_kind: str,
    ) -> tuple[JointCandidateEvaluation, Any, RestagingQualification]:
        if _deadline_expired():
            raise _JointDeadlineExceeded("before_restaging_plan")
        _record_candidate_boundary(
            f"{source_kind}:{nominal.candidate_id}:before_restaging_plan"
        )
        plan, restaging = _plan_for_goal(goal, entry_route_length_m)
        if _deadline_expired():
            raise _JointDeadlineExceeded("after_restaging_plan")
        _record_candidate_boundary(
            f"{source_kind}:{nominal.candidate_id}:after_restaging_plan"
        )
        evaluation_started_ns = time.monotonic_ns()
        with evidence_deadline_scope(explicit_deadline, clock):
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
                endpoint_scenarios=scenarios,
                measured_endpoint_pose=measured_endpoint_pose,
                measured_endpoint_provenance=measured_endpoint_provenance,
                require_measured_provenance=require_measured_provenance,
                measured_endpoint_max_distance_m=measured_endpoint_max_distance_m,
                require_tracking_preview=require_tracking_preview,
                include_alignment_replan=include_alignment_replan,
                restaging_qualification=restaging,
                fail_fast_endpoints=fail_fast_endpoints,
                evidence_deadline=explicit_deadline,
                evidence_clock=clock,
            )
        record_operation(
            "joint_compensated_evaluation"
            if source_kind == "execution_error_compensated"
            else "joint_nominal_evaluation",
            candidate_id=nominal.candidate_id,
            input_fingerprint=fingerprint_payload(
                {
                    "goal": [round(float(v), 6) for v in goal],
                    "candidate_id": nominal.candidate_id,
                    "endpoint_scenarios": len(scenarios),
                }
            ),
            result=evaluation.status,
            failure_reason=(
                None
                if evaluation.robust
                else (
                    evaluation.reasons[0]
                    if evaluation.reasons
                    else "not_robust"
                )
            ),
            elapsed_ms=(time.monotonic_ns() - evaluation_started_ns) / 1e6,
            metadata={
                "selector_calls": int(evaluation.selector_calls),
                "endpoint_scenarios_evaluated": int(
                    evaluation.metrics.get("endpoint_scenarios_evaluated") or 0
                ),
            },
        )
        nonlocal selector_calls_used
        stats["endpoint_selector_calls"] += int(evaluation.selector_calls)
        stats["total_selector_calls"] = (
            stats["endpoint_selector_calls"]
            + stats["compensation_nominal_selector_calls"]
        )
        selector_calls_used += int(evaluation.selector_calls)
        stats["rejected_by_status"][evaluation.status] = (
            stats["rejected_by_status"].get(evaluation.status, 0) + 1
        )
        if not evaluation.robust:
            stats["rejected_reasons"].append(
                {
                    "candidate_id": evaluation.nominal.candidate_id,
                    "pose": {
                        "x": round(goal[0], 6),
                        "y": round(goal[1], 6),
                        "yaw_deg": round(math.degrees(goal[2]), 6),
                    },
                    "source": source_kind,
                    "compensation": (
                        None
                        if evaluation.nominal.compensation is None
                        else dict(evaluation.nominal.compensation)
                    ),
                    "status": evaluation.status,
                    "reasons": list(evaluation.reasons)[:6],
                    "plan_predicted_heading_error_deg": evaluation.metrics.get(
                        "plan_predicted_heading_error_deg"
                    ),
                    "plan_predicted_endpoint_entry_ok": evaluation.metrics.get(
                        "plan_predicted_endpoint_entry_ok"
                    ),
                    "required_steer_deg": evaluation.metrics.get(
                        "required_steer_deg"
                    ),
                    "support_lower_deg": evaluation.metrics.get(
                        "support_lower_deg"
                    ),
                    "support_upper_deg": evaluation.metrics.get(
                        "support_upper_deg"
                    ),
                    "support_margin_deg": evaluation.metrics.get(
                        "support_margin_deg"
                    ),
                    "evidence_timestamp": evaluation.metrics.get(
                        "evidence_timestamp"
                    ),
                    "evidence_provenance": evaluation.metrics.get(
                        "evidence_provenance"
                    ),
                    "execution_support_bound": evaluation.metrics.get(
                        "execution_support_bound"
                    ),
                }
            )
        return evaluation, plan, restaging

    _record_candidate_boundary("selection_tasks_begin")
    for task_kind, task_item in tasks:
        if task_kind == "nominal":
            _task_row = task_item[1]
            _task_label = f"nominal:{_task_row.get('candidate_id')}"
        else:
            _task_spec = task_item
            _task_label = (
                "compensated:"
                f"{_task_spec.nominal_row.get('candidate_id')}:"
                f"{_task_spec.label}"
            )
        _record_candidate_boundary(f"{_task_label}:task_start")
        if _deadline_expired():
            evidence_expired_reason = "evidence_expired_during_search"
            termination = "evidence_expired_during_search"
            stats["evidence_expired_boundary"] = f"{_task_label}:before_task"
            if task_kind == "nominal":
                unevaluated_reasons[id(_task_row)] = (
                    "evidence_expired_before_joint_candidate"
                )
            else:
                unevaluated_spec_reasons[id(_task_spec)] = (
                    "evidence_expired_before_compensated_evaluation"
                )
            break
        if (
            max_endpoint_selector_calls is not None
            and selector_calls_used >= int(max_endpoint_selector_calls)
        ):
            termination = "endpoint_selector_budget_exhausted"
            break

        if task_kind == "nominal":
            _rank, row = task_item
            nominal = nominal_from_staging_candidate(row)
            goal = nominal.pose
            try:
                evaluation, plan, restaging = _evaluate_candidate(
                    nominal=nominal,
                    goal=goal,
                    entry_route_length_m=row.get("route_length_m"),
                    source_kind="nominal",
                )
            except _JointDeadlineExceeded as error:
                evidence_expired_reason = "evidence_expired_during_search"
                termination = "evidence_expired_during_search"
                stats["evidence_expired_boundary"] = (
                    f"nominal:{error.boundary}"
                )
                unevaluated_reasons[id(row)] = (
                    f"evidence_expired_{error.boundary}"
                )
                break
            nominal_evaluated_rows.add(id(row))
            evaluations.append(evaluation)
            nominal_eval_by_row[id(row)] = evaluation
            stats["nominal_evaluations"] += 1
            stats["joint_evaluations"] += 1
            _record_candidate_boundary(
                f"nominal:{nominal.candidate_id}:evaluated"
            )
            row_dispositions[id(row)] = (
                (
                    JOINT_STATUS_ROBUST_EXECUTABLE,
                    tuple(evaluation.reasons[:6]),
                )
                if evaluation.robust
                else (
                    STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED,
                    tuple(evaluation.reasons[:6]),
                )
            )
            if _deadline_expired():
                evidence_expired_reason = "evidence_expired_during_search"
                termination = "evidence_expired_during_search"
                stats["evidence_expired_boundary"] = (
                    f"nominal:{nominal.candidate_id}:after_evaluation"
                )
                break
            if evaluation.robust:
                robust.append(
                    RobustStagingCandidate(
                        row=row,
                        pose=goal,
                        plan=plan,
                        restaging=restaging,
                        joint=evaluation,
                    )
                )
                if stop_on_first_robust:
                    termination = "robust_found"
                    break
            continue

        spec: ErrorAwareCandidateSpec = task_item
        comp_item = comp_dispositions[id(spec)]
        base_eval = nominal_eval_by_row.get(id(spec.nominal_row))
        if base_eval is not None and (
            not base_eval.restaging.ok
            or base_eval.status
            in (
                JOINT_STATUS_RESTAGING_INFEASIBLE,
                JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING,
                JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            )
        ):
            comp_item["disposition"] = STAGING_DISPOSITION_UNASSESSED
            comp_item["reasons"] = ["nominal_candidate_restaging_infeasible"]
            comp_item["budget_limited"] = False
            stats["compensation_skipped_nominal_infeasible"] = (
                stats.get("compensation_skipped_nominal_infeasible", 0) + 1
            )
            continue
        if stats["compensation_attempts"] >= int(max_compensated_candidates):
            comp_item["disposition"] = STAGING_DISPOSITION_UNASSESSED
            comp_item["reasons"] = ["compensated_candidate_budget_exhausted"]
            comp_item["budget_limited"] = True
            continue
        stats["compensation_attempts"] += 1
        _record_candidate_boundary(
            f"{_task_label}:before_compensated_qualification"
        )
        # Rebuild and re-qualify this candidate's Entry route from scratch; a
        # compensated pose never inherits the nominal feasibility.
        try:
            with evidence_deadline_scope(explicit_deadline, clock):
                qualification = qualify_production_entry_route(
                    task_id=task_id,
                    start_pose=spec.pose,
                    entry_route_selector=entry_route_selector,
                    obstacle_points=obstacle_points,
                    closed_loop_evidence=closed_loop_evidence,
                    evidence_expectation=evidence_expectation,
                    tolerances=tolerances,
                    budget=budget,
                    require_tracking_preview=require_tracking_preview,
                    include_alignment_replan=False,
                    selector_source="execution_error_compensation",
                    evidence_deadline=explicit_deadline,
                    evidence_clock=clock,
                )
        except EvidenceDeadlineExpired:
            evidence_expired_reason = "evidence_expired_during_search"
            termination = "evidence_expired_during_search"
            stats["evidence_expired_boundary"] = (
                f"{_task_label}:during_compensated_qualification"
            )
            unevaluated_spec_reasons[id(spec)] = (
                "evidence_expired_during_compensated_qualification"
            )
            break
        _record_candidate_boundary(
            f"{_task_label}:after_compensated_qualification"
        )
        stats["compensation_nominal_selector_calls"] += 1
        stats["total_selector_calls"] = (
            stats["endpoint_selector_calls"]
            + stats["compensation_nominal_selector_calls"]
        )
        if _deadline_expired():
            evidence_expired_reason = "evidence_expired_during_search"
            termination = "evidence_expired_during_search"
            stats["evidence_expired_boundary"] = (
                f"{_task_label}:after_compensated_qualification"
            )
            unevaluated_spec_reasons[id(spec)] = (
                "evidence_expired_after_compensated_qualification"
            )
            break
        comp_meta = spec.to_metadata()
        if not (qualification.ok and qualification.execution_ready):
            stats["compensated_candidates_rejected"] += 1
            nominal_ev = nominal_from_qualification(
                qualification,
                pose=spec.pose,
                source="execution_error_compensated",
                compensation=comp_meta,
            )
            try:
                with evidence_deadline_scope(explicit_deadline, clock):
                    evaluation = evaluate_joint_candidate(
                        task_id=task_id,
                        nominal=nominal_ev,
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
                        endpoint_scenarios=scenarios,
                        measured_endpoint_pose=measured_endpoint_pose,
                        measured_endpoint_provenance=measured_endpoint_provenance,
                        require_measured_provenance=require_measured_provenance,
                        measured_endpoint_max_distance_m=measured_endpoint_max_distance_m,
                        require_tracking_preview=require_tracking_preview,
                        include_alignment_replan=include_alignment_replan,
                        restaging_qualification=RestagingQualification(
                            ok=False,
                            status=JOINT_STATUS_ENTRY_INFEASIBLE_AT_STAGING,
                            reasons=tuple(qualification.reasons)
                            or ("production_selector_rejected",),
                        ),
                        fail_fast_endpoints=fail_fast_endpoints,
                        evidence_deadline=explicit_deadline,
                        evidence_clock=clock,
                    )
            except EvidenceDeadlineExpired:
                evidence_expired_reason = "evidence_expired_during_search"
                termination = "evidence_expired_during_search"
                stats["evidence_expired_boundary"] = (
                    f"{_task_label}:during_compensated_evaluation"
                )
                unevaluated_spec_reasons[id(spec)] = (
                    "evidence_expired_during_compensated_evaluation"
                )
                break
            compensated_evaluations.append(evaluation)
            stats["compensated_evaluations"] += 1
            stats["rejected_by_status"][evaluation.status] = (
                stats["rejected_by_status"].get(evaluation.status, 0) + 1
            )
            comp_item["disposition"] = STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED
            comp_item["reasons"] = list(qualification.reasons)[:8] or [
                "entry_selector_rejected"
            ]
            if _deadline_expired():
                evidence_expired_reason = "evidence_expired_during_search"
                termination = "evidence_expired_during_search"
                break
            continue

        stats["compensated_candidates_qualified"] += 1
        comp_row = row_from_entry_qualification(
            spec.pose,
            qualification,
            compensation=comp_meta,
            source="execution_error_compensated",
        )
        nominal_ev = nominal_from_qualification(
            qualification,
            pose=spec.pose,
            source="execution_error_compensated",
            compensation=comp_meta,
        )
        try:
            evaluation, plan, restaging = _evaluate_candidate(
                nominal=nominal_ev,
                goal=spec.pose,
                entry_route_length_m=qualification.route_length_m,
                source_kind="execution_error_compensated",
            )
        except _JointDeadlineExceeded as error:
            evidence_expired_reason = "evidence_expired_during_search"
            termination = "evidence_expired_during_search"
            stats["evidence_expired_boundary"] = (
                f"compensated:{error.boundary}"
            )
            unevaluated_spec_reasons[id(spec)] = (
                f"evidence_expired_{error.boundary}"
            )
            break
        compensated_evaluations.append(evaluation)
        stats["compensated_evaluations"] += 1
        stats["joint_evaluations"] += 1
        comp_item["disposition"] = (
            JOINT_STATUS_ROBUST_EXECUTABLE
            if evaluation.robust
            else STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED
        )
        comp_item["reasons"] = list(evaluation.reasons)[:6]
        comp_item["detected_entry_candidate_id"] = qualification.candidate_id
        row_to_spec_id[id(comp_row)] = id(spec)
        if _deadline_expired():
            evidence_expired_reason = "evidence_expired_during_search"
            termination = "evidence_expired_during_search"
            break
        if evaluation.robust:
            robust.append(
                RobustStagingCandidate(
                    row=comp_row,
                    pose=spec.pose,
                    plan=plan,
                    restaging=restaging,
                    joint=evaluation,
                )
            )
            robust_spec_ids.add(id(spec))
            if stop_on_first_robust:
                termination = "robust_found"
                break

    _record_candidate_boundary("selection_tasks_complete")
    # Completion freshness check: evidence that expired while the candidates
    # were being evaluated must not remain valid in memory.
    live_exit, evidence_validity, freshness_exit, _ = (
        _evidence_freshness_check(
            closed_loop_evidence,
            evidence_validity,
            evidence_expectation,
            now_utc=clock(),
        )
    )
    stats["evidence_freshness_exit"] = dict(freshness_exit)
    stats["evidence_age_exit_s"] = freshness_exit.get("age_s")
    stats["evidence_deadline_exit"] = _explicit_deadline_metadata(
        explicit_deadline, clock
    )
    if _explicit_deadline_expired(explicit_deadline, clock):
        freshness_exit = dict(freshness_exit)
        freshness_exit["live_eligible"] = False
        freshness_exit["reasons"] = list(
            dict.fromkeys(
                [*(freshness_exit.get("reasons") or ()), "evidence_expired"]
            )
        )
        live_exit = False
        evidence_expired_reason = (
            evidence_expired_reason or "evidence_expired_during_search"
        )
    if not live_exit:
        evidence_expired_reason = (
            evidence_expired_reason or "evidence_expired_at_search_completion"
        )

    def _evaluation_entry(evaluation: JointCandidateEvaluation) -> dict:
        metrics = evaluation.metrics or {}
        return {
            "pose": evaluation.nominal.to_metadata()["pose"],
            "candidate_id": evaluation.nominal.candidate_id,
            "source": evaluation.nominal.source,
            "compensation": (
                None
                if evaluation.nominal.compensation is None
                else dict(evaluation.nominal.compensation)
            ),
            "status": evaluation.status,
            "robust": bool(evaluation.robust),
            "outcome_category": _candidate_outcome_category(
                evaluation.status, evaluation.reasons
            ),
            "reasons": list(evaluation.reasons),
            "required_steer_deg": (
                metrics.get("required_steer_deg")
                if metrics.get("required_steer_deg") is not None
                else evaluation.nominal.required_steer_deg
            ),
            "support_lower_deg": metrics.get("support_lower_deg"),
            "support_margin_deg": metrics.get("support_margin_deg"),
            "worst_endpoint_support_steer_margin_deg": metrics.get(
                "worst_endpoint_support_steer_margin_deg"
            ),
            "steering_margin_deg": metrics.get("steering_margin_deg"),
            "steering_degradation_reserve_deg": metrics.get(
                "steering_degradation_reserve_deg"
            ),
            "evidence_remaining_s": metrics.get("evidence_remaining_s"),
            "restaging_forward_only": metrics.get("restaging_forward_only"),
            "restaging_max_steering_deg": metrics.get(
                "restaging_max_steering_deg"
            ),
            "restaging_min_boundary_clearance_m": metrics.get(
                "restaging_min_boundary_clearance_m"
            ),
            "selector_calls": int(evaluation.selector_calls),
            "elapsed_s": round(float(evaluation.elapsed_s), 3),
        }

    evaluated_candidates = [
        _evaluation_entry(item) for item in (*evaluations, *compensated_evaluations)
    ]
    unevaluated_candidates: list[dict] = []
    ordered_ids = {id(item) for item in ordered_nominal_rows}
    for row in rows:
        if id(row) in nominal_eval_by_row:
            continue
        pose = row.get("pose") or {}
        reason = unevaluated_reasons.get(id(row))
        if reason is None:
            if id(row) not in ordered_ids:
                reason = "max_candidates_limit"
            elif evidence_expired_reason is not None:
                reason = "evidence_expired_before_joint_candidate"
            elif termination in (
                "joint_evaluation_budget_exhausted",
                "endpoint_selector_budget_exhausted",
                "selector_call_budget_exhausted",
            ):
                reason = termination
            else:
                reason = "not_evaluated_after_search_stop"
        if reason.startswith("evidence_expired"):
            category = "evidence_expired"
        elif reason == "max_candidates_limit" or "budget" in reason:
            category = "planning_budget_exhausted"
        else:
            category = "not_evaluated"
        unevaluated_candidates.append(
            {
                "pose": {
                    "x": round(float(pose.get("x", 0.0)), 4),
                    "y": round(float(pose.get("y", 0.0)), 4),
                    "yaw_deg": round(float(pose.get("yaw_deg", 0.0)), 4),
                },
                "candidate_id": row.get("candidate_id"),
                "source": str(row.get("source") or "nominal"),
                "compensation": None,
                "disposition": STAGING_DISPOSITION_UNASSESSED,
                "assessment": JOINT_STATUS_UNASSESSED,
                "assessment_reason": reason,
                "outcome_category": category,
                "infeasible": False,
                "reasons": [reason],
            }
        )
    for spec in compensation_specs:
        item = comp_dispositions.get(id(spec)) or {}
        if item.get("disposition") != STAGING_DISPOSITION_UNASSESSED:
            continue
        reason = unevaluated_spec_reasons.get(id(spec))
        if reason is None:
            reasons = list(item.get("reasons") or ())
            reason = reasons[0] if reasons else "not_evaluated"
        if reason.startswith("evidence_expired"):
            category = "evidence_expired"
        elif "budget" in reason:
            category = "planning_budget_exhausted"
        else:
            category = "not_evaluated"
        unevaluated_candidates.append(
            {
                "pose": item.get("pose"),
                "candidate_id": item.get("nominal_candidate_id"),
                "nominal_candidate_id": item.get("nominal_candidate_id"),
                "source": "execution_error_compensated",
                "compensation": dict(item),
                "disposition": STAGING_DISPOSITION_UNASSESSED,
                "assessment": JOINT_STATUS_UNASSESSED,
                "assessment_reason": reason,
                "outcome_category": category,
                "infeasible": False,
                "reasons": [reason],
            }
        )
    stats["evaluated_candidates"] = evaluated_candidates
    stats["unevaluated_candidates"] = unevaluated_candidates
    stats["evaluated_candidate_count"] = len(evaluated_candidates)
    stats["unevaluated_candidate_count"] = len(unevaluated_candidates)
    stats["unevaluated_candidate_rows"] = sum(
        1 for item in unevaluated_candidates if item.get("source") == "nominal"
    )
    stats["planning_budget_exhausted"] = bool(
        termination in (
            "joint_evaluation_budget_exhausted",
            "endpoint_selector_budget_exhausted",
            "selector_call_budget_exhausted",
        )
        or any(
            item.get("outcome_category") == "planning_budget_exhausted"
            for item in unevaluated_candidates
        )
    )

    if evidence_expired_reason is not None:
        stats["evidence_expired_during_search"] = True
        stats["elapsed_s"] = round(time.monotonic() - started, 3)
        stats["joint_evaluations_total"] = len(evaluations) + len(compensated_evaluations)
        stats["nominal_evaluations_total"] = len(evaluations)
        stats["compensated_evaluations_total"] = len(compensated_evaluations)
        stats["robust_candidates"] = 0
        stats["uninvoked_candidate_rows"] = max(
            0, len(rows) - len(nominal_evaluated_rows)
        )
        stats["termination_category"] = "evidence_expired"
        record_operation(
            "joint_final_selection",
            candidate_id="joint_selection",
            input_fingerprint=fingerprint_payload(
                {
                    "status": JOINT_STATUS_EVIDENCE_INSUFFICIENT,
                    "rows": len(rows),
                    "evaluations": len(evaluations),
                    "compensated_evaluations": len(compensated_evaluations),
                }
            ),
            result=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            failure_reason=evidence_expired_reason,
            elapsed_ms=0.0,
            metadata={"robust_candidates": 0},
        )
        return RobustStagingSelection(
            status=JOINT_STATUS_EVIDENCE_INSUFFICIENT,
            selected=None,
            robust_candidates=(),
            evaluations=tuple(evaluations),
            compensated_evaluations=tuple(compensated_evaluations),
            stats=stats,
            evidence_gate={
                "live_eligible": False,
                "reasons": list(
                    dict.fromkeys(
                        (
                            evidence_expired_reason,
                            *freshness_exit.get("reasons", ()),
                        )
                    )
                ),
                "freshness_entry": dict(freshness_entry),
                "freshness_exit": dict(freshness_exit),
            },
            termination_reason=evidence_expired_reason,
        )

    robust.sort(key=lambda item: _lexicographic_rank(item.joint))
    selected = robust[0] if robust else None
    if selected is not None:
        selected_spec_id = row_to_spec_id.get(id(selected.row))
        if selected_spec_id is not None:
            comp_dispositions[selected_spec_id]["disposition"] = (
                STAGING_DISPOSITION_SELECTED
            )
            comp_dispositions[selected_spec_id]["budget_limited"] = False
        else:
            row_dispositions[id(selected.row)] = (
                STAGING_DISPOSITION_SELECTED,
                (),
            )

    nominal_dispositions: list[dict] = []
    unassessed: list[dict] = []
    for row in rows:
        pose = row.get("pose") or {}
        if id(row) in row_dispositions:
            disposition, reasons = row_dispositions[id(row)]
        elif id(row) not in {
            id(item) for item in ordered_nominal_rows
        }:
            disposition, reasons = STAGING_DISPOSITION_UNASSESSED, (
                "max_candidates_limit",
            )
        else:
            disposition, reasons = STAGING_DISPOSITION_UNASSESSED, (
                termination if termination in (
                    "endpoint_selector_budget_exhausted",
                    "evidence_expired_during_search",
                ) else "not_evaluated_after_search_stop",
            )
        entry = {
            "pose": {
                "x": round(float(pose.get("x", 0.0)), 4),
                "y": round(float(pose.get("y", 0.0)), 4),
                "yaw_deg": round(float(pose.get("yaw_deg", 0.0)), 4),
            },
            "candidate_id": row.get("candidate_id"),
            "source": str(row.get("source") or "nominal"),
            "disposition": disposition,
            "reasons": list(reasons),
        }
        nominal_dispositions.append(entry)
        if disposition == STAGING_DISPOSITION_UNASSESSED:
            unassessed.append(
                {
                    **entry,
                    "assessment": JOINT_STATUS_UNASSESSED,
                    "assessment_reason": "not_joint_evaluated",
                }
            )
    compensated_dispositions = []
    for spec in compensation_specs:
        item = dict(comp_dispositions[id(spec)])
        compensated_dispositions.append(item)
        if item["disposition"] == STAGING_DISPOSITION_UNASSESSED:
            unassessed.append(
                {
                    "pose": item.get("pose"),
                    "candidate_id": item.get("nominal_candidate_id"),
                    "nominal_candidate_id": item.get("nominal_candidate_id"),
                    "source": "execution_error_compensated",
                    "compensation": item,
                    "disposition": STAGING_DISPOSITION_UNASSESSED,
                    "assessment": JOINT_STATUS_UNASSESSED,
                    "assessment_reason": "compensation_not_joint_evaluated",
                    "reasons": list(item.get("reasons") or ()),
                }
            )
    stats["candidate_dispositions"] = nominal_dispositions
    stats["compensated_candidate_dispositions"] = compensated_dispositions
    stats["unassessed_candidates"] = unassessed
    stats["unassessed_candidate_count"] = len(unassessed)

    statuses = {
        item.status
        for item in (*evaluations, *compensated_evaluations)
    }
    any_unassessed_budget = any(
        entry.get("disposition") == STAGING_DISPOSITION_UNASSESSED
        for entry in nominal_dispositions
    ) or any(
        item.get("disposition") == STAGING_DISPOSITION_UNASSESSED
        and bool(item.get("budget_limited"))
        for item in compensated_dispositions
    )
    if robust:
        status = JOINT_STATUS_ROBUST_EXECUTABLE
    elif len(nominal_evaluated_rows) < len(rows) or any_unassessed_budget:
        status = JOINT_STATUS_SEARCH_BUDGET_EXHAUSTED
    elif statuses and statuses == {JOINT_STATUS_EVIDENCE_INSUFFICIENT}:
        status = JOINT_STATUS_EVIDENCE_INSUFFICIENT
    elif statuses and statuses == {JOINT_STATUS_RESTAGING_INFEASIBLE}:
        status = JOINT_STATUS_RESTAGING_INFEASIBLE
    elif statuses and statuses == {JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED}:
        status = JOINT_STATUS_ENDPOINT_ROBUSTNESS_FAILED
    elif any(
        item.status == JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
        for item in (*evaluations, *compensated_evaluations)
    ):
        status = JOINT_STATUS_ENTRY_INFEASIBLE_AFTER_EXECUTION
    elif any(
        item.status == JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
        for item in (*evaluations, *compensated_evaluations)
    ):
        status = JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
    elif any(
        item.status == JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
        for item in (*evaluations, *compensated_evaluations)
    ):
        status = JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
    else:
        status = JOINT_STATUS_NOMINAL_ONLY

    stats["execution_support_insufficient_candidates"] = sum(
        1
        for item in (*evaluations, *compensated_evaluations)
        if item.status == JOINT_STATUS_EXECUTION_SUPPORT_INSUFFICIENT
    )
    stats["predicted_endpoint_infeasible_candidates"] = sum(
        1
        for item in (*evaluations, *compensated_evaluations)
        if item.status == JOINT_STATUS_PREDICTED_ENDPOINT_INFEASIBLE
    )
    stats["elapsed_s"] = round(time.monotonic() - started, 3)
    stats["joint_evaluations_total"] = len(evaluations) + len(compensated_evaluations)
    stats["nominal_evaluations_total"] = len(evaluations)
    stats["compensated_evaluations_total"] = len(compensated_evaluations)
    stats["robust_candidates"] = len(robust)
    stats["uninvoked_candidate_rows"] = max(
        0, len(rows) - len(nominal_evaluated_rows)
    )
    stats["total_selector_calls"] = (
        stats["endpoint_selector_calls"]
        + stats["compensation_nominal_selector_calls"]
    )
    if robust:
        stats["termination_category"] = "robust_found"
    elif stats.get("planning_budget_exhausted"):
        stats["termination_category"] = "planning_budget_exhausted"
    elif stats.get("unevaluated_candidate_count", 0) > 0:
        stats["termination_category"] = "not_evaluated_after_search_stop"
    else:
        stats["termination_category"] = "candidates_exhausted"
    record_operation(
        "joint_final_selection",
        candidate_id="joint_selection",
        input_fingerprint=fingerprint_payload(
            {
                "status": status,
                "rows": len(rows),
                "evaluations": len(evaluations),
                "compensated_evaluations": len(compensated_evaluations),
                "robust_candidates": len(robust),
            }
        ),
        result=status,
        failure_reason=(
            None
            if status == JOINT_STATUS_ROBUST_EXECUTABLE
            else "no_robust_staging_candidate"
        ),
        elapsed_ms=0.0,
        metadata={
            "robust_candidates": len(robust),
            "selected_candidate_id": (
                None
                if selected is None
                else selected.row.get("candidate_id")
            ),
        },
    )
    return RobustStagingSelection(
        status=status,
        selected=selected,
        robust_candidates=tuple(robust),
        evaluations=tuple(evaluations),
        compensated_evaluations=tuple(compensated_evaluations),
        stats=stats,
        evidence_gate=gate_metadata,
        termination_reason=termination,
    )


def select_robust_staging(**kwargs) -> RobustStagingSelection:
    recorder = kwargs.pop("performance_recorder", None)
    pose = kwargs.get("current_pose")
    try:
        pose_values = [round(float(v), 6) for v in pose] if pose is not None else None
    except Exception:  # noqa: BLE001 - trace only
        pose_values = repr(pose)
    staging_result = kwargs.get("staging_result") or {}
    deadline = kwargs.get("evidence_deadline")
    payload = {
        "task_id": kwargs.get("task_id"),
        "current_pose": pose_values,
        "candidate_rows": len(tuple(staging_result.get("candidates") or ())),
        "staging_status": staging_result.get("status"),
        "evidence_clock": repr(kwargs.get("evidence_clock")),
        "deadline_at": (
            None
            if deadline is None or not getattr(deadline, "has_deadline", False)
            else deadline.deadline_utc.isoformat()
        ),
        "flags": {
            "max_candidates": kwargs.get("max_candidates"),
            "max_endpoint_selector_calls": kwargs.get(
                "max_endpoint_selector_calls"
            ),
            "max_compensated_candidates": kwargs.get(
                "max_compensated_candidates"
            ),
            "error_aware_candidates": kwargs.get("error_aware_candidates"),
            "stop_on_first_robust": kwargs.get("stop_on_first_robust"),
        },
    }
    fingerprint = fingerprint_payload(payload)

    def _run() -> RobustStagingSelection:
        with traced_operation(
            "joint_selection",
            candidate_id="joint_selection",
            input_fingerprint=fingerprint,
        ) as ctx:
            result = _select_robust_staging_impl(**kwargs)
            ctx.result = result.status
            if result.status != JOINT_STATUS_ROBUST_EXECUTABLE:
                ctx.failure_reason = str(
                    result.termination_reason or result.status
                )
            ctx.metadata.update(
                {
                    "robust_candidates": len(result.robust_candidates),
                    "evaluations": len(result.evaluations),
                    "compensated_evaluations": len(result.compensated_evaluations),
                    "selected_candidate_id": (
                        None
                        if result.selected is None
                        else result.selected.row.get("candidate_id")
                    ),
                }
            )
            return result

    if recorder is not None:
        with performance_scope(
            recorder,
            deadline=kwargs.get("evidence_deadline"),
            clock=kwargs.get("evidence_clock"),
        ):
            return _run()
    return _run()
