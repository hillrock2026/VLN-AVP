"""Bounded Alignment -> Entry feasibility recovery.

The Alignment acceptance envelope (lateral 0.15 m, heading 2 deg) is wider
than the Entry-feasible cone.  A real approach stop can therefore satisfy
``ALIGNMENT_COMPLETED`` while the production Entry route rejects the connector
kink, exactly as the historical CAP-10A-01 S4 and CAP-12-01-02 S6 evidence
shows::

    required_steer_exceeds_limit:56.887
    required_steer_exceeds_limit:52.698

This module is a pure planner.  It never moves a vehicle, talks to the Kernel
or relaxes a threshold.  It:

* evaluates the *production* Entry route from a real pose
  (:func:`build_bay03_entry_route`);
* previews a bounded two-phase restage (reverse heading-bias arc + forward
  return to the staging line) with the same low-speed kinematic law and stop
  conditions used by :mod:`vln.carla.alignment_control`;
* validates every sampled pose with the existing Alignment geometry
  (:func:`validate_alignment_poses`);
* accepts a candidate only when the endpoint also satisfies the existing
  alignment acceptance/improvement checks and the production Entry route.

The executor is still the existing Alignment skill: one Agent-Kernel
``parking.move`` permit per phase, the same bridge, the same session.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from vln.carla.alignment_control import alignment_overall_improved
from vln.carla.alignment_route import AlignmentPlan, validate_alignment_poses
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
    SteeringEvidenceValidity,
    evaluate_entry_reachability,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
from vln.carla.route_control import WHEELBASE, clamp, wrap_angle
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentMeasurement,
    AlignmentPhase,
    AlignmentTarget,
    measure_alignment,
)
from vln.parking.entry import (
    EntryBudget,
    EntryGeometryError,
    EntryTolerances,
)

__all__ = [
    "EntryRecoveryStatus",
    "EntryStartFeasibility",
    "RestagePhase",
    "RestagePlan",
    "evaluate_entry_start_feasibility",
    "plan_reverse_phase",
    "plan_forward_phase",
    "plan_restage",
    "defer_post_approach_feasibility",
    "RESTAGE_HEADING_OFFSETS_DEG",
]

#: Candidate reverse-heading biases, searched smallest first.  This is a
#: bounded search resolution, not a tuned controller gain: every candidate is
#: still accepted only after the production path/clearance/Entry checks pass.
RESTAGE_HEADING_OFFSETS_DEG = (5.0, 10.0, 15.0, 20.0)

#: Mirrors the alignment controller/planner integration step.
RESTAGE_STEP_M = 0.05

#: Mirrors ``vln.carla.alignment_control.HEADING_STOP_DEG``.
RESTAGE_HEADING_STOP_DEG = 0.3

#: Mirrors the forward staging decision in ``alignment_phase_command``.
RESTAGE_STAGING_STOP_M = 0.02
RESTAGE_OVERSHOOT_M = -0.04

#: Mirrors the north/south margins used by ``alignment_route`` integration.
RESTAGE_NORTH_MARGIN_M = 0.02
RESTAGE_SOUTH_MARGIN_M = 0.04

#: Mirrors ``alignment_route._plan``'s minimum usable phase displacement.
RESTAGE_MIN_PHASE_M = 0.15


class EntryRecoveryStatus:
    NOT_NEEDED = "not_needed"
    SELECTED = "selected"
    NO_FEASIBLE_RESTAGE = "no_feasible_restage"

    ALL = frozenset({NOT_NEEDED, SELECTED, NO_FEASIBLE_RESTAGE})


def _require_target(target: object) -> AlignmentTarget:
    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if (target.bay_id, target.slot_node_id) not in ENTRY_ROUTE_SELECTORS:
        raise ValueError(
            "Entry feasibility recovery requires a measured Entry route; got "
            f"{target.bay_id!r}/{target.slot_node_id!r}"
        )
    return target


@dataclass(frozen=True)
class EntryStartFeasibility:
    """The production Entry route verdict for one real start pose."""

    ok: bool
    reasons: tuple[str, ...]
    required_steer_deg: Optional[float]
    max_steer_deg: Optional[float]
    route_length_m: Optional[float]
    min_obstacle_clearance_m: Optional[float]
    terminal_footprint_inside_bay: Optional[bool]
    selected_candidate_id: Optional[str] = None
    selection_status: Optional[str] = None
    candidate_count: int = 0
    route_source: Optional[str] = None
    alignment_replan_required: Optional[dict] = None
    #: Fresh-evidence execution readiness. When no telemetry was supplied this
    #: mirrors ``ok`` and ``evidence_status`` is ``NOT_REQUESTED``.
    execution_ready: bool = True
    required_command: Optional[float] = None
    support_envelope_deg: Optional[float] = None
    evidence_status: str = "NOT_REQUESTED"
    reachability: Optional[dict] = None

    def __post_init__(self) -> None:
        if type(self.ok) is not bool:
            raise ValueError("ok must be a bool")
        if type(self.reasons) is not tuple or not all(
            isinstance(reason, str) for reason in self.reasons
        ):
            raise ValueError("reasons must be a tuple of strings")
        if self.ok and self.reasons:
            raise ValueError("a feasible Entry start cannot carry reasons")
        if not self.ok and not self.reasons:
            raise ValueError("an infeasible Entry start must carry a reason")

    def to_metadata(self) -> dict:
        return {
            "ok": self.ok,
            "reasons": list(self.reasons),
            "required_steer_deg": self.required_steer_deg,
            "max_steer_deg": self.max_steer_deg,
            "steer_margin_deg": (
                None
                if self.required_steer_deg is None or self.max_steer_deg is None
                else round(
                    float(self.max_steer_deg) - float(self.required_steer_deg),
                    3,
                )
            ),
            "route_length_m": self.route_length_m,
            "min_obstacle_clearance_m": self.min_obstacle_clearance_m,
            "terminal_footprint_inside_bay": self.terminal_footprint_inside_bay,
            "selected_candidate_id": self.selected_candidate_id,
            "selection_status": self.selection_status,
            "candidate_count": int(self.candidate_count),
            "route_source": self.route_source,
            "alignment_replan_required": self.alignment_replan_required,
            "execution_ready": self.execution_ready,
            "required_command": self.required_command,
            "support_envelope_deg": self.support_envelope_deg,
            "evidence_status": self.evidence_status,
            "reachability": self.reachability,
        }


def evaluate_entry_start_feasibility(
    *,
    target: AlignmentTarget,
    pose: Sequence[float],
    task_id: Optional[str] = None,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    closed_loop_evidence: Any = None,
    evidence_validity: Optional[SteeringEvidenceValidity] = None,
    evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    require_fresh_evidence: bool = False,
) -> EntryStartFeasibility:
    """Run the production Entry route audit from ``pose`` (no motion).

    When ``closed_loop_evidence`` (or ``require_fresh_evidence``) is supplied,
    the verdict additionally requires ``execution_ready`` from the same
    closed-loop reachability layer the Entry stage uses. A missing, stale or
    configuration-mismatched record can therefore never turn a trackable
    geometric candidate into an "Entry is feasible" claim.
    """

    target = _require_target(target)
    task_id = task_id or target.task_id
    if len(pose) != 3:
        raise ValueError("pose must be (x, y, z)")
    evidence_required = bool(
        require_fresh_evidence
        or closed_loop_evidence is not None
        or evidence_validity is not None
    )
    if evidence_required and closed_loop_evidence is None:
        return EntryStartFeasibility(
            ok=False,
            reasons=(
                "telemetry_evidence_unavailable: fresh closed-loop telemetry "
                "is required and none was supplied",
            ),
            required_steer_deg=None,
            max_steer_deg=None,
            route_length_m=None,
            min_obstacle_clearance_m=None,
            terminal_footprint_inside_bay=None,
            execution_ready=False,
            evidence_status="UNAVAILABLE",
        )
    try:
        builder = ENTRY_ROUTE_SELECTORS[
            (target.bay_id, target.slot_node_id)
        ]
        _, audit = builder(
            task_id=task_id,
            actual_pose=(float(pose[0]), float(pose[1]), float(pose[2])),
            obstacle_points=target.obstacle_points,
            tolerances=tolerances or EntryTolerances(),
            budget=budget or EntryBudget(),
            recover_from_rejection=evidence_required,
            recovery_closed_loop_evidence=closed_loop_evidence,
            recovery_evidence_expectation=evidence_expectation,
        )
    except EntryGeometryError as error:
        return EntryStartFeasibility(
            ok=False,
            reasons=(f"entry_geometry:{error}",),
            required_steer_deg=None,
            max_steer_deg=None,
            route_length_m=None,
            min_obstacle_clearance_m=None,
            terminal_footprint_inside_bay=None,
            execution_ready=False,
            evidence_status="ERROR",
        )
    except (TypeError, ValueError) as error:
        return EntryStartFeasibility(
            ok=False,
            reasons=(
                f"entry_route_invalid:{type(error).__name__}:{error}",
            ),
            required_steer_deg=None,
            max_steer_deg=None,
            route_length_m=None,
            min_obstacle_clearance_m=None,
            terminal_footprint_inside_bay=None,
            execution_ready=False,
            evidence_status="ERROR",
        )

    turn = audit.get("turn") or {}
    selection = audit.get("candidate_selection") or {}
    selection_status = selection.get("status")
    selected_meta = selection.get("selected") or {}
    selected_candidate_id = selection.get("selected_candidate_id")
    selection_selected = selection_status in (None, "SELECTED")
    reasons = tuple(str(reason) for reason in audit.get("reasons") or ())
    reachability = audit.get("reachability")
    geometry_ok = audit.get("ok") is True
    evidence_status = "NOT_REQUESTED"
    if evidence_required:
        validity = evidence_validity
        if validity is None:
            validity = evaluate_steering_evidence_validity(
                closed_loop_evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=evidence_expectation,
            )
        evidence_status = "VALID" if validity.live_eligible else "INVALID"
        execution_ready = bool(
            validity.live_eligible and audit.get("execution_ready") is True
        )
        if not validity.live_eligible:
            reasons = tuple(
                dict.fromkeys(
                    [*(f"closed_loop_{reason}" for reason in validity.reasons),
                     *reasons]
                )
            )
        if not execution_ready:
            execution_reasons = tuple(
                str(reason)
                for reason in (
                    audit.get("execution_reasons")
                    or (reachability or {}).get("reasons")
                    or ()
                )
            )
            if not execution_reasons:
                execution_reasons = (
                    "entry_route_not_execution_ready",
                )
            reasons = tuple(
                dict.fromkeys(
                    [*execution_reasons, *reasons]
                )
            )
    else:
        execution_ready = geometry_ok
    ok = bool(geometry_ok and selection_selected and execution_ready)
    if not selection_selected:
        reasons = tuple(
            dict.fromkeys(
                [
                    str(reason)
                    for reason in selection.get("reasons") or ()
                ]
                + list(reasons)
            )
        )
    if not ok and not reasons:
        reasons = ("entry_audit_rejected",)
    counts = selection.get("counts") or {}
    return EntryStartFeasibility(
        ok=ok,
        reasons=reasons,
        required_steer_deg=turn.get("max_required_steer_deg"),
        max_steer_deg=turn.get("max_steer_deg"),
        route_length_m=audit.get("route_length_m"),
        min_obstacle_clearance_m=audit.get("min_obstacle_clearance_m"),
        terminal_footprint_inside_bay=audit.get("terminal_footprint_inside_bay"),
        selected_candidate_id=selected_candidate_id,
        selection_status=selection_status,
        candidate_count=int(counts.get("generated") or 0),
        route_source=selected_meta.get("route_source"),
        alignment_replan_required=selection.get("alignment_replan_required"),
        execution_ready=execution_ready,
        required_command=(reachability or {}).get("required_command"),
        support_envelope_deg=(reachability or {}).get("support_envelope_deg"),
        evidence_status=evidence_status,
        reachability=reachability,
    )


@dataclass(frozen=True)
class RestagePhase:
    """One bounded restage phase preview (not an execution authorization)."""

    phase: str
    reverse: bool
    heading_target_rad: float
    start_pose: tuple[float, float, float]
    points: tuple[tuple[float, float], ...]
    poses: tuple[tuple[float, float, float], ...]
    length_m: float
    max_distance_m: float
    speed_cap_mps: float
    max_sim_seconds: float

    def __post_init__(self) -> None:
        if self.phase not in AlignmentPhase.ALL:
            raise ValueError(f"unknown restage phase {self.phase!r}")
        if type(self.reverse) is not bool:
            raise ValueError("reverse must be a bool")
        if self.reverse != (self.phase == AlignmentPhase.REVERSE_ALIGN):
            raise ValueError("phase and reverse flag disagree")
        if len(self.points) < 2 or len(self.poses) != len(self.points):
            raise ValueError("a restage phase needs matching points and poses")
        if not math.isfinite(self.length_m) or self.length_m <= 0.0:
            raise ValueError("length_m must be positive and finite")
        if self.length_m > self.max_distance_m + 1e-6:
            raise ValueError("phase length exceeds its distance limit")
        if not math.isfinite(self.heading_target_rad):
            raise ValueError("heading_target_rad must be finite")

    @property
    def end_pose(self) -> tuple[float, float, float]:
        return self.poses[-1]

    def to_alignment_plan(
        self, *, round_index: int, before: AlignmentMeasurement
    ) -> AlignmentPlan:
        """Convert this preview into the existing Alignment execution plan.

        The execution distance limit stays the bounded ``AlignmentBudget``
        cap. The real charger does not follow the zero-order preview exactly;
        the post-phase real-pose Entry audit, not the preview endpoint, is the
        authority on whether the restage worked.
        """

        if not isinstance(before, AlignmentMeasurement):
            raise TypeError("before must be an AlignmentMeasurement")
        return AlignmentPlan(
            phase=self.phase,
            round_index=round_index,
            reverse=self.reverse,
            points=self.points,
            poses=self.poses,
            length_m=self.length_m,
            start_pose=self.start_pose,
            end_pose=self.end_pose,
            heading_target_rad=self.heading_target_rad,
            speed_cap_mps=self.speed_cap_mps,
            max_sim_seconds=self.max_sim_seconds,
            max_distance_m=self.max_distance_m,
            heading_before_deg=before.heading_error_deg,
            longitudinal_before_m=before.longitudinal_error_m,
            lateral_before_m=before.lateral_error_m,
            checks={
                "source": "vln.parking.entry_recovery",
                "restage_phase": self.phase,
            },
        )

    def to_metadata(self) -> dict:
        return {
            "phase": self.phase,
            "reverse": self.reverse,
            "heading_target_deg": round(
                math.degrees(wrap_angle(self.heading_target_rad)), 4
            ),
            "start_pose": {
                "x": round(self.start_pose[0], 4),
                "y": round(self.start_pose[1], 4),
                "yaw_deg": round(math.degrees(self.start_pose[2]), 4),
            },
            "end_pose": {
                "x": round(self.end_pose[0], 4),
                "y": round(self.end_pose[1], 4),
                "yaw_deg": round(math.degrees(self.end_pose[2]), 4),
            },
            "length_m": round(self.length_m, 4),
            "max_distance_m": round(self.max_distance_m, 4),
            "speed_cap_mps": self.speed_cap_mps,
            "max_sim_seconds": self.max_sim_seconds,
            "poses_checked": len(self.poses),
        }


@dataclass(frozen=True)
class RestagePlan:
    """A bounded restage proposal plus the evidence used to accept it."""

    status: str
    reason: str
    offset_deg: Optional[float]
    phases: tuple[RestagePhase, ...]
    predicted_end_pose: Optional[tuple[float, float, float]]
    predicted_measurement: Optional[dict]
    predicted_entry_feasibility: Optional[EntryStartFeasibility]
    path_violations: tuple[str, ...]
    rejected_offsets: tuple[dict, ...]
    budget: dict

    def __post_init__(self) -> None:
        if self.status not in EntryRecoveryStatus.ALL:
            raise ValueError(f"unknown recovery status {self.status!r}")
        if self.status == EntryRecoveryStatus.SELECTED:
            if len(self.phases) != 2 or self.offset_deg is None:
                raise ValueError("a selected restage needs exactly two phases")
            if self.predicted_entry_feasibility is None:
                raise ValueError("a selected restage needs Entry feasibility")
        elif self.phases:
            raise ValueError("only a selected restage carries phases")

    @property
    def ok(self) -> bool:
        return self.status == EntryRecoveryStatus.SELECTED

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "ok": self.ok,
            "reason": self.reason,
            "offset_deg": self.offset_deg,
            "phases": [phase.to_metadata() for phase in self.phases],
            "predicted_end_pose": (
                None
                if self.predicted_end_pose is None
                else {
                    "x": round(self.predicted_end_pose[0], 4),
                    "y": round(self.predicted_end_pose[1], 4),
                    "yaw_deg": round(
                        math.degrees(self.predicted_end_pose[2]), 4
                    ),
                }
            ),
            "predicted_measurement": self.predicted_measurement,
            "predicted_entry_feasibility": (
                None
                if self.predicted_entry_feasibility is None
                else self.predicted_entry_feasibility.to_metadata()
            ),
            "path_violations": list(self.path_violations),
            "rejected_offsets": list(self.rejected_offsets),
            "budget": dict(self.budget),
        }


def _pose_tuple(measurement: AlignmentMeasurement) -> tuple[float, float, float]:
    return (measurement.x, measurement.y, measurement.yaw_rad)


def _reverse_preview(
    target: AlignmentTarget,
    *,
    start: tuple[float, float, float],
    heading_target_rad: float,
    max_distance_m: float,
) -> tuple[
    tuple[tuple[float, float], ...],
    tuple[tuple[float, float, float], ...],
    float,
]:
    x, y, yaw = start
    points: list[tuple[float, float]] = [(x, y)]
    poses: list[tuple[float, float, float]] = [(x, y, yaw)]
    travelled = 0.0
    north_limit = target.region_y_max - RESTAGE_NORTH_MARGIN_M
    while travelled < max_distance_m - 1e-9:
        heading_error = wrap_angle(heading_target_rad - yaw)
        if abs(math.degrees(heading_error)) <= RESTAGE_HEADING_STOP_DEG:
            break
        steer = clamp(-10.0 * heading_error, -0.9, 0.9)
        step = min(RESTAGE_STEP_M, max_distance_m - travelled)
        yaw_next = yaw + (math.tan(steer) / WHEELBASE) * (-step)
        mid = 0.5 * (yaw + yaw_next)
        x_next = x + math.cos(mid) * (-step)
        y_next = y + math.sin(mid) * (-step)
        if y_next > north_limit:
            break
        points.append((x_next, y_next))
        poses.append((x_next, y_next, yaw_next))
        travelled += step
        x, y, yaw = x_next, y_next, yaw_next
    return tuple(points), tuple(poses), travelled


def _forward_preview(
    target: AlignmentTarget,
    *,
    start: tuple[float, float, float],
    max_distance_m: float,
) -> tuple[
    tuple[tuple[float, float], ...],
    tuple[tuple[float, float, float], ...],
    float,
]:
    x, y, yaw = start
    points: list[tuple[float, float]] = [(x, y)]
    poses: list[tuple[float, float, float]] = [(x, y, yaw)]
    travelled = 0.0
    forward = target.forward
    reference_x, reference_y = target.reference_xy
    south_limit = reference_y - RESTAGE_SOUTH_MARGIN_M
    while travelled < max_distance_m - 1e-9:
        longitudinal = -(
            (x - reference_x) * forward[0] + (y - reference_y) * forward[1]
        )
        heading_error = wrap_angle(target.reference_heading_rad - yaw)
        if (
            longitudinal <= RESTAGE_STAGING_STOP_M
            and abs(math.degrees(heading_error)) <= RESTAGE_HEADING_STOP_DEG
        ) or longitudinal <= RESTAGE_OVERSHOOT_M:
            break
        steer = clamp(10.0 * heading_error, -0.9, 0.9)
        step = min(RESTAGE_STEP_M, max_distance_m - travelled)
        yaw_next = yaw + (math.tan(steer) / WHEELBASE) * step
        mid = 0.5 * (yaw + yaw_next)
        x_next = x + math.cos(mid) * step
        y_next = y + math.sin(mid) * step
        if y_next < south_limit:
            break
        points.append((x_next, y_next))
        poses.append((x_next, y_next, yaw_next))
        travelled += step
        x, y, yaw = x_next, y_next, yaw_next
    return tuple(points), tuple(poses), travelled


def _phase_limit(budget: AlignmentBudget) -> float:
    return min(budget.max_phase_distance_m, budget.remaining_distance_m())


def plan_reverse_phase(
    *,
    target: AlignmentTarget,
    start_pose: Sequence[float],
    budget: AlignmentBudget,
    offset_deg: float,
) -> Optional[RestagePhase]:
    """Preview the reverse heading-bias phase from a real pose."""

    target = _require_target(target)
    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    max_distance = _phase_limit(budget)
    if max_distance < RESTAGE_MIN_PHASE_M:
        return None
    start = (
        float(start_pose[0]),
        float(start_pose[1]),
        float(start_pose[2]),
    )
    heading_target = target.reference_heading_rad + math.radians(offset_deg)
    points, poses, length = _reverse_preview(
        target,
        start=start,
        heading_target_rad=heading_target,
        max_distance_m=max_distance,
    )
    if length < RESTAGE_MIN_PHASE_M:
        return None
    return RestagePhase(
        phase=AlignmentPhase.REVERSE_ALIGN,
        reverse=True,
        heading_target_rad=heading_target,
        start_pose=start,
        points=points,
        poses=poses,
        length_m=length,
        max_distance_m=max_distance,
        speed_cap_mps=budget.reverse_speed_cap_mps,
        max_sim_seconds=budget.max_phase_sim_seconds,
    )


def plan_forward_phase(
    *,
    target: AlignmentTarget,
    start_pose: Sequence[float],
    budget: AlignmentBudget,
) -> Optional[RestagePhase]:
    """Preview the forward return-to-staging phase from a real pose."""

    target = _require_target(target)
    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    max_distance = _phase_limit(budget)
    if max_distance < RESTAGE_MIN_PHASE_M:
        return None
    start = (
        float(start_pose[0]),
        float(start_pose[1]),
        float(start_pose[2]),
    )
    points, poses, length = _forward_preview(
        target,
        start=start,
        max_distance_m=max_distance,
    )
    if length < RESTAGE_MIN_PHASE_M:
        return None
    return RestagePhase(
        phase=AlignmentPhase.FORWARD_TO_STAGING,
        reverse=False,
        heading_target_rad=target.reference_heading_rad,
        start_pose=start,
        points=points,
        poses=poses,
        length_m=length,
        max_distance_m=max_distance,
        speed_cap_mps=budget.forward_speed_cap_mps,
        max_sim_seconds=budget.max_phase_sim_seconds,
    )


def _alignment_acceptance_reasons(
    target: AlignmentTarget, measurement: AlignmentMeasurement
) -> tuple[str, ...]:
    tolerance = target.tolerances
    reasons: list[str] = []
    if not measurement.inside_allowed_region:
        reasons.append("alignment_pose_outside_region")
    if measurement.reference_inside_bay:
        reasons.append("alignment_pose_inside_bay")
    if (
        measurement.boundary_clearance_m is None
        or measurement.boundary_clearance_m < tolerance.boundary_clearance_m
    ):
        reasons.append("alignment_boundary_clearance")
    if (
        measurement.obstacle_clearance_m is not None
        and measurement.obstacle_clearance_m < tolerance.obstacle_clearance_m
    ):
        reasons.append("alignment_obstacle_clearance")
    if abs(measurement.lateral_error_m) > tolerance.lateral_m:
        reasons.append("alignment_lateral_tolerance")
    if abs(measurement.heading_error_deg) > tolerance.heading_deg:
        reasons.append("alignment_heading_tolerance")
    if abs(measurement.longitudinal_error_m) > tolerance.longitudinal_m:
        reasons.append("alignment_longitudinal_tolerance")
    return tuple(reasons)


def defer_post_approach_feasibility(
    alignment_status: object, alignment_measurement: object
) -> bool:
    """Whether a post-Approach Entry failure may be deferred to Alignment.

    Deferral is allowed only when the real stop is already inside the declared
    Alignment envelope and outside the bay.  The Approach terminal gate still
    records the original failure; Entry is not authorized until Alignment has
    re-measured the pose and the production Entry route passes.
    """

    if alignment_status not in ("ALREADY_ALIGNED", "CORRECTIVE_PHASE"):
        return False
    if not isinstance(alignment_measurement, dict):
        return False
    return (
        alignment_measurement.get("inside_allowed_region") is True
        and alignment_measurement.get("reference_inside_bay") is not True
    )


def _measure_pose(
    target: AlignmentTarget, pose: Sequence[float]
) -> AlignmentMeasurement:
    return measure_alignment(
        target,
        x=float(pose[0]),
        y=float(pose[1]),
        yaw_rad=float(pose[2]),
        speed_mps=0.0,
        stopped=True,
    )


def plan_restage(
    *,
    target: AlignmentTarget,
    measurement: AlignmentMeasurement,
    budget: AlignmentBudget,
    reference_measurement: Optional[AlignmentMeasurement] = None,
    task_id: Optional[str] = None,
    entry_tolerances: Optional[EntryTolerances] = None,
    entry_budget: Optional[EntryBudget] = None,
) -> RestagePlan:
    """Select one bounded restage that makes the Entry route feasible.

    Candidate order is deterministic: the direction opposite the measured
    lateral error first, then the other side, each smallest heading bias first.
    A candidate is accepted only after all of the following pass:

    * every preview pose passes the existing Alignment region/clearance audit;
    * the predicted final pose passes the existing Alignment acceptance
      tolerances;
    * the cumulative improvement check against ``reference_measurement``
      (the original pre-recovery pose by default) still passes;
    * the production Entry route from the predicted final pose passes.
    """

    target = _require_target(target)
    if not isinstance(measurement, AlignmentMeasurement):
        raise TypeError("measurement must be an AlignmentMeasurement")
    if not isinstance(budget, AlignmentBudget):
        raise TypeError("budget must be an AlignmentBudget")
    task_id = task_id or target.task_id
    reference = reference_measurement or measurement

    current = evaluate_entry_start_feasibility(
        target=target,
        pose=_pose_tuple(measurement),
        task_id=task_id,
        tolerances=entry_tolerances,
        budget=entry_budget,
    )
    base = {
        "rounds_remaining": max(0, budget.max_rounds - budget.rounds_used),
        "distance_remaining_m": round(budget.remaining_distance_m(), 4),
        "offset_candidates_deg": list(RESTAGE_HEADING_OFFSETS_DEG),
        "entry_initial": current.to_metadata(),
    }
    if current.ok:
        return RestagePlan(
            status=EntryRecoveryStatus.NOT_NEEDED,
            reason="the current pose already passes the production Entry route",
            offset_deg=None,
            phases=(),
            predicted_end_pose=None,
            predicted_measurement=None,
            predicted_entry_feasibility=current,
            path_violations=(),
            rejected_offsets=(),
            budget=base,
        )
    if budget.max_rounds - budget.rounds_used < 2:
        return RestagePlan(
            status=EntryRecoveryStatus.NO_FEASIBLE_RESTAGE,
            reason="at least two bounded phases are needed for a restage",
            offset_deg=None,
            phases=(),
            predicted_end_pose=None,
            predicted_measurement=None,
            predicted_entry_feasibility=None,
            path_violations=(),
            rejected_offsets=(),
            budget=base,
        )

    preferred_sign = 1.0 if measurement.lateral_error_m >= 0.0 else -1.0
    offsets: list[float] = []
    for sign in (preferred_sign, -preferred_sign):
        for magnitude in RESTAGE_HEADING_OFFSETS_DEG:
            value = sign * magnitude
            if value not in offsets:
                offsets.append(value)

    rejected: list[dict] = []
    for offset in offsets:
        reverse = plan_reverse_phase(
            target=target,
            start_pose=_pose_tuple(measurement),
            budget=budget,
            offset_deg=offset,
        )
        if reverse is None:
            rejected.append(
                {"offset_deg": offset, "reasons": ["reverse_phase_not_usable"]}
            )
            continue
        try:
            forward_budget = budget.record_round(reverse.length_m)
        except ValueError:
            rejected.append(
                {"offset_deg": offset, "reasons": ["phase_budget_exhausted"]}
            )
            continue
        forward = plan_forward_phase(
            target=target,
            start_pose=reverse.end_pose,
            budget=forward_budget,
        )
        if forward is None:
            rejected.append(
                {"offset_deg": offset, "reasons": ["forward_phase_not_usable"]}
            )
            continue

        poses = reverse.poses + forward.poses[1:]
        violations = validate_alignment_poses(target, poses)
        final_measurement = _measure_pose(target, poses[-1])
        acceptance = _alignment_acceptance_reasons(target, final_measurement)
        overall_ok, overall_reasons = alignment_overall_improved(
            target,
            initial=reference,
            final=final_measurement,
        )
        entry = evaluate_entry_start_feasibility(
            target=target,
            pose=poses[-1],
            task_id=task_id,
            tolerances=entry_tolerances,
            budget=entry_budget,
        )
        reasons: list[str] = []
        reasons.extend(violations)
        reasons.extend(acceptance)
        if not overall_ok:
            reasons.extend(f"overall:{reason}" for reason in overall_reasons)
        if not entry.ok:
            reasons.extend(f"entry:{reason}" for reason in entry.reasons)
        if reasons:
            rejected.append(
                {
                    "offset_deg": offset,
                    "reasons": list(dict.fromkeys(reasons)),
                    "end_pose": {
                        "x": round(poses[-1][0], 4),
                        "y": round(poses[-1][1], 4),
                        "yaw_deg": round(math.degrees(poses[-1][2]), 4),
                    },
                }
            )
            continue
        return RestagePlan(
            status=EntryRecoveryStatus.SELECTED,
            reason=(
                f"reverse heading bias {offset:+.1f} deg then forward return "
                "makes the production Entry route feasible"
            ),
            offset_deg=offset,
            phases=(reverse, forward),
            predicted_end_pose=poses[-1],
            predicted_measurement=final_measurement.to_metadata(),
            predicted_entry_feasibility=entry,
            path_violations=(),
            rejected_offsets=tuple(rejected),
            budget=base,
        )

    return RestagePlan(
        status=EntryRecoveryStatus.NO_FEASIBLE_RESTAGE,
        reason="no bounded restage reached a feasible production Entry route",
        offset_deg=None,
        phases=(),
        predicted_end_pose=None,
        predicted_measurement=None,
        predicted_entry_feasibility=None,
        path_violations=(),
        rejected_offsets=tuple(rejected),
        budget=base,
    )
