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
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.alignment_control import alignment_overall_improved
from vln.carla.alignment_route import AlignmentPlan, validate_alignment_poses
from vln.carla.evidence_deadline import (
    EvidenceDeadline,
    EvidenceDeadlineExpired,
    active_deadline_context,
    deadline_snapshot,
    evidence_deadline_scope,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
    SteeringEvidenceValidity,
    evaluate_entry_reachability,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_scene import ENTRY_ROUTE_SELECTORS
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    clamp,
    wrap_angle,
)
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
    "EntryFeasibilityState",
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


class EntryFeasibilityState:
    """Clear separation between planning, production readiness and execution."""

    PLANNING_ONLY = "PLANNING_ONLY"
    PRODUCTION_FEASIBLE = "PRODUCTION_FEASIBLE"
    NOT_EVALUABLE = "NOT_EVALUABLE"
    SAFE_STOP = "SAFE_STOP"

    ALL = frozenset(
        {PLANNING_ONLY, PRODUCTION_FEASIBLE, NOT_EVALUABLE, SAFE_STOP}
    )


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
    summary_route_source: Optional[str] = None
    returned_route_source: Optional[str] = None
    reachability_counts: Mapping[str, Any] = field(default_factory=dict)
    candidate_rejection_reasons: Mapping[str, Any] = field(
        default_factory=dict
    )
    supported_steering_bounds_deg: Mapping[str, Any] = field(
        default_factory=dict
    )
    candidate_required_steer_deg: Optional[float] = None
    support_margin_deg: Optional[float] = None
    evidence_timestamp: Optional[str] = None
    evidence_provenance: Mapping[str, Any] = field(default_factory=dict)
    candidate_states: tuple[Mapping[str, Any], ...] = ()
    candidate_evaluation_complete: bool = False
    feasibility_state: Optional[str] = None
    production_feasible: bool = False
    planning_only: bool = False
    selected_route_points: Optional[tuple] = None
    selected_route_directions: Optional[tuple] = None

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
        if type(self.candidate_states) is not tuple:
            raise ValueError("candidate_states must be a tuple")
        if type(self.candidate_evaluation_complete) is not bool:
            raise ValueError("candidate_evaluation_complete must be a bool")
        if type(self.production_feasible) is not bool:
            raise ValueError("production_feasible must be a bool")
        if type(self.planning_only) is not bool:
            raise ValueError("planning_only must be a bool")
        state = self.feasibility_state
        if state is None:
            if (
                self.ok
                and self.execution_ready
                and self.evidence_status == "VALID"
            ):
                state = EntryFeasibilityState.PRODUCTION_FEASIBLE
            elif self.ok:
                state = EntryFeasibilityState.PLANNING_ONLY
            elif self.evidence_status in ("UNAVAILABLE", "INVALID", "ERROR", "EXPIRED"):
                state = EntryFeasibilityState.NOT_EVALUABLE
            else:
                state = EntryFeasibilityState.SAFE_STOP
            object.__setattr__(self, "feasibility_state", state)
        if state not in EntryFeasibilityState.ALL:
            raise ValueError(f"unknown feasibility_state {state!r}")
        if state == EntryFeasibilityState.PRODUCTION_FEASIBLE and not (
            self.ok and self.execution_ready and self.evidence_status == "VALID"
        ):
            raise ValueError(
                "PRODUCTION_FEASIBLE requires ok, execution_ready and VALID "
                "steering evidence"
            )
        if state != EntryFeasibilityState.PRODUCTION_FEASIBLE:
            object.__setattr__(self, "production_feasible", False)
        else:
            object.__setattr__(self, "production_feasible", True)
        if state == EntryFeasibilityState.PLANNING_ONLY:
            object.__setattr__(self, "planning_only", True)
        elif self.planning_only:
            raise ValueError(
                "planning_only is only valid for PLANNING_ONLY state"
            )
        if state != EntryFeasibilityState.PRODUCTION_FEASIBLE and self.production_feasible:
            raise ValueError("production_feasible requires PRODUCTION_FEASIBLE")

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
            "summary_route_source": self.summary_route_source,
            "returned_route_source": self.returned_route_source,
            "reachability_counts": dict(self.reachability_counts),
            "candidate_rejection_reasons": dict(
                self.candidate_rejection_reasons
            ),
            "supported_steering_bounds_deg": dict(
                self.supported_steering_bounds_deg
            ),
            "candidate_required_steer_deg": self.candidate_required_steer_deg,
            "support_margin_deg": self.support_margin_deg,
            "evidence_timestamp": self.evidence_timestamp,
            "evidence_provenance": dict(self.evidence_provenance),
            "candidate_states": [
                dict(row) for row in self.candidate_states
            ],
            "candidate_state_counts": {
                state: sum(
                    1
                    for row in self.candidate_states
                    if row.get("state") == state
                )
                for state in sorted(
                    {
                        str(row.get("state") or "")
                        for row in self.candidate_states
                    }
                )
            },
            "candidate_evaluation_complete": bool(
                self.candidate_evaluation_complete
            ),
            "feasibility_state": self.feasibility_state,
            "production_feasible": bool(self.production_feasible),
            "planning_only": bool(self.planning_only),
        }


def _rejection_diagnostics(selection: Optional[Mapping[str, Any]]) -> dict:
    if not isinstance(selection, Mapping):
        return {}
    per_class: dict[str, dict] = {}
    for item in selection.get("candidates") or ():
        if not isinstance(item, Mapping) or item.get("selected") is True:
            continue
        family = str(item.get("family") or "UNKNOWN")
        bucket = per_class.setdefault(
            family, {"candidate_count": 0, "reason_counts": {}}
        )
        bucket["candidate_count"] += 1
        reasons = [str(reason) for reason in (item.get("reasons") or ())]
        reachability = item.get("reachability")
        if isinstance(reachability, Mapping):
            reasons.extend(
                str(reason) for reason in (reachability.get("reasons") or ())
            )
        for reason in reasons:
            key = reason.split(":", 1)[0]
            bucket["reason_counts"][key] = (
                bucket["reason_counts"].get(key, 0) + 1
            )
    return dict(sorted(per_class.items()))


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
    evidence_unavailable_reason: Optional[str] = None,
    evidence_deadline: Optional[EvidenceDeadline] = None,
    evidence_clock: Optional[Callable[[], datetime]] = None,
    include_alignment_replan: bool = True,
    evidence_now_utc: Optional[datetime] = None,
    geometry_evaluation_regardless_of_evidence: bool = False,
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
    if evidence_deadline is None or evidence_clock is None:
        active_deadline = active_deadline_context()
        if active_deadline is not None:
            evidence_deadline, evidence_clock = active_deadline
    if evidence_deadline is not None and evidence_clock is None:
        evidence_clock = lambda: datetime.now(timezone.utc)  # noqa: E731

    def _clock_utc() -> Optional[datetime]:
        if evidence_clock is None:
            return None
        value = evidence_clock()
        if isinstance(value, str):
            try:
                value = datetime.fromisoformat(value.replace("Z", "+00:00"))
            except ValueError:
                return None
        if not isinstance(value, datetime):
            return None
        if value.tzinfo is None:
            return value.replace(tzinfo=timezone.utc)
        return value.astimezone(timezone.utc)

    def _deadline_expired_now() -> bool:
        if evidence_deadline is None or evidence_clock is None:
            return False
        now = _clock_utc()
        if now is None:
            return True
        return bool(evidence_deadline.expired(now))

    def _deadline_failed(reason: str) -> EntryStartFeasibility:
        now = _clock_utc()
        snapshot = (
            deadline_snapshot(evidence_deadline, now)
            if evidence_deadline is not None
            and now is not None
            and getattr(evidence_deadline, "has_deadline", False)
            else {
                "eligible": False,
                "expired": True,
                "reasons": ["evidence_deadline_missing"],
            }
        )
        return EntryStartFeasibility(
            ok=False,
            reasons=(reason,),
            required_steer_deg=None,
            max_steer_deg=None,
            route_length_m=None,
            min_obstacle_clearance_m=None,
            terminal_footprint_inside_bay=None,
            execution_ready=False,
            evidence_status="EXPIRED",
            evidence_provenance={
                "evidence_deadline": snapshot,
                "deadline_reason": reason,
            },
        )

    if _deadline_expired_now():
        return _deadline_failed(
            "evidence_deadline_expired_before_entry_feasibility"
        )
    evidence_required = bool(
        require_fresh_evidence
        or closed_loop_evidence is not None
        or evidence_validity is not None
    )
    planning_only_evidence_missing = bool(
        evidence_required and closed_loop_evidence is None
    )
    geometry_only = bool(
        geometry_evaluation_regardless_of_evidence
        and evidence_required
        and not planning_only_evidence_missing
    )
    telemetry_unavailable_reason = (
        "telemetry_evidence_unavailable:"
        + (
            str(evidence_unavailable_reason)
            if evidence_unavailable_reason
            else (
                "fresh closed-loop telemetry is required and none was "
                "supplied"
            )
        )
    )
    try:
        builder = ENTRY_ROUTE_SELECTORS[
            (target.bay_id, target.slot_node_id)
        ]
        builder_kwargs = dict(
            task_id=task_id,
            actual_pose=(float(pose[0]), float(pose[1]), float(pose[2])),
            obstacle_points=target.obstacle_points,
            tolerances=tolerances or EntryTolerances(),
            budget=budget or EntryBudget(),
            recover_from_rejection=bool(
                evidence_required
                and not planning_only_evidence_missing
                and not geometry_only
            ),
            recovery_closed_loop_evidence=closed_loop_evidence,
            recovery_evidence_expectation=evidence_expectation,
            recovery_evidence_now_utc=evidence_now_utc,
            include_alignment_replan=bool(include_alignment_replan),
        )
        if planning_only_evidence_missing or geometry_only:
            # Missing/insufficient steering evidence must not skip real-scene
            # geometry analysis: generate and evaluate the production
            # candidate family as PLANNING_ONLY while the production verdict
            # stays fail-closed.
            builder_kwargs["planning_only"] = True
        with evidence_deadline_scope(evidence_deadline, evidence_clock):
            selected_route, audit = builder(**builder_kwargs)
    except EvidenceDeadlineExpired as error:
        return _deadline_failed(
            str(error)
            if str(error).startswith("evidence_deadline_expired")
            else f"evidence_deadline_expired_during_entry_feasibility:{error}"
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

    if _deadline_expired_now():
        return _deadline_failed(
            "evidence_deadline_expired_after_entry_feasibility"
        )
    turn = audit.get("turn") or {}
    selection = audit.get("candidate_selection") or {}
    selection_status = selection.get("status")
    selected_meta = selection.get("selected") or {}
    selected_candidate_id = selection.get("selected_candidate_id")
    selection_selected = selection_status in (None, "SELECTED")
    reasons = tuple(str(reason) for reason in audit.get("reasons") or ())
    if geometry_only and selection_selected and selected_route is not None:
        from vln.carla.entry_reachability import evaluate_entry_reachability

        directions = tuple(
            str(item) for item in (selected_meta.get("directions") or ())
        ) or ("FORWARD",)
        live_reachability = evaluate_entry_reachability(
            selected_route,
            closed_loop_evidence=closed_loop_evidence,
            evidence_validity=evidence_validity,
            motion_directions=directions,
        )
        live_meta = live_reachability.to_metadata()
        audit = dict(audit)
        audit["reachability"] = live_meta
        audit["execution_ready"] = bool(
            live_reachability.execution_ready is True
        )
        audit["execution_reasons"] = list(live_reachability.reasons)
    reachability = audit.get("reachability")
    geometry_ok = audit.get("ok") is True
    evidence_status = "NOT_REQUESTED"
    if planning_only_evidence_missing:
        evidence_status = "UNAVAILABLE"
        execution_ready = False
        reasons = tuple(
            dict.fromkeys(
                [telemetry_unavailable_reason, *reasons]
            )
        )
    elif evidence_required:
        validity = evidence_validity
        if validity is None:
            validity = evaluate_steering_evidence_validity(
                closed_loop_evidence,
                mode=EVIDENCE_MODE_LIVE,
                expectation=evidence_expectation,
                now_utc=_clock_utc(),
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
    selected_route_source = (
        selected_meta.get("route_source")
        if selected_meta
        else None
    )
    summary_route_source = audit.get("summary_route_source")
    if summary_route_source is None:
        summary_route_source = (
            selected_route_source or "SELECTED_ROUTE"
            if selection_status == "SELECTED" and selected_meta
            else "NONE_UNSELECTED"
        )
    returned_route_source = audit.get("returned_route_source")
    if returned_route_source is None and selected_route is not None:
        returned_route_source = getattr(selected_route, "source", None)
    support_lower = (reachability or {}).get("support_envelope_deg")
    support_upper = (reachability or {}).get("support_upper_envelope_deg")
    if support_lower is None and evidence_status == "VALID":
        support_lower = getattr(closed_loop_evidence, "support_envelope_deg", None)
    if support_upper is None and evidence_status == "VALID":
        high = getattr(closed_loop_evidence, "response_ratio_high", None)
        if type(high) in (int, float) and math.isfinite(float(high)):
            support_upper = (
                float(high)
                * math.degrees(MAX_STEER_EFF)
                * float(STEER_COMMAND_LIMIT)
            )
    required_steer = turn.get("max_required_steer_deg")
    support_margin = (
        None
        if support_lower is None or required_steer is None
        else round(float(support_lower) - float(required_steer), 6)
    )
    evidence_provenance = {
        "timestamp": getattr(closed_loop_evidence, "captured_at", None),
        "source_id": getattr(closed_loop_evidence, "source_id", None),
        "source_episode_id": getattr(
            closed_loop_evidence, "source_episode_id", None
        ),
        "source_telemetry_ref": getattr(
            closed_loop_evidence, "source_telemetry_ref", None
        ),
        "quality": getattr(closed_loop_evidence, "quality", None),
        "provenance": list(
            getattr(closed_loop_evidence, "provenance", ()) or ()
        ),
        "context_revision": getattr(
            closed_loop_evidence, "context_revision", None
        ),
        "high_command_sample_count": getattr(
            closed_loop_evidence, "high_command_sample_count", None
        ),
        "response_ratio_low": getattr(
            closed_loop_evidence, "response_ratio_low", None
        ),
        "response_ratio_median": getattr(
            closed_loop_evidence, "response_ratio_median", None
        ),
        "response_ratio_high": getattr(
            closed_loop_evidence, "response_ratio_high", None
        ),
    }
    candidate_meta: dict[str, Mapping[str, Any]] = {}
    for item in selection.get("candidates") or ():
        if isinstance(item, Mapping) and item.get("candidate_id") is not None:
            candidate_meta[str(item.get("candidate_id"))] = item
    enriched_states: list[dict[str, Any]] = []
    for raw_row in selection.get("candidate_states") or ():
        if not isinstance(raw_row, Mapping):
            continue
        row = dict(raw_row)
        meta = candidate_meta.get(str(row.get("candidate_id"))) or {}
        for field in (
            "planning_state",
            "directions",
            "execution_supported",
            "required_steer_deg",
            "min_radius_m",
            "min_obstacle_clearance_m",
            "terminal_boundary_clearance_m",
            "terminal_footprint_inside_bay",
            "route_length_m",
            "direction_planning_audit",
            "tracking_preview",
        ):
            if field not in row and field in meta:
                row[field] = meta[field]
        if row.get("planning_state") is None:
            if row.get("state") == "FEASIBLE":
                row["planning_state"] = EntryFeasibilityState.PLANNING_ONLY
            elif row.get("state") in ("UNKNOWN", "PENDING_EVIDENCE"):
                row["planning_state"] = EntryFeasibilityState.NOT_EVALUABLE
            else:
                row["planning_state"] = EntryFeasibilityState.SAFE_STOP
        enriched_states.append(row)
    candidate_states = tuple(enriched_states)
    candidate_evaluation_complete = (
        selection.get("candidate_evaluation_complete") is True
    )
    candidate_count = int(counts.get("generated") or 0)
    has_planning_candidate = any(
        row.get("planning_state")
        in (
            EntryFeasibilityState.PLANNING_ONLY,
            EntryFeasibilityState.PRODUCTION_FEASIBLE,
        )
        or row.get("state") == "FEASIBLE"
        for row in candidate_states
    ) or (
        selection.get("feasibility_state")
        in (
            EntryFeasibilityState.PLANNING_ONLY,
            EntryFeasibilityState.PRODUCTION_FEASIBLE,
        )
    )
    if (
        ok
        and execution_ready
        and evidence_status == "VALID"
        and audit.get("execution_ready") is True
    ):
        feasibility_state = EntryFeasibilityState.PRODUCTION_FEASIBLE
    elif has_planning_candidate:
        feasibility_state = EntryFeasibilityState.PLANNING_ONLY
    elif evidence_status in ("UNAVAILABLE", "INVALID", "ERROR", "EXPIRED"):
        feasibility_state = EntryFeasibilityState.NOT_EVALUABLE
    elif candidate_count > 0:
        feasibility_state = EntryFeasibilityState.SAFE_STOP
    else:
        feasibility_state = EntryFeasibilityState.NOT_EVALUABLE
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
        route_source=selected_route_source,
        alignment_replan_required=selection.get("alignment_replan_required"),
        execution_ready=execution_ready,
        required_command=(reachability or {}).get("required_command"),
        support_envelope_deg=(
            None if support_lower is None else round(float(support_lower), 4)
        ),
        evidence_status=evidence_status,
        reachability=reachability,
        summary_route_source=summary_route_source,
        returned_route_source=returned_route_source,
        reachability_counts=dict(selection.get("reachability_counts") or {}),
        candidate_rejection_reasons=_rejection_diagnostics(selection),
        supported_steering_bounds_deg={
            "lower": (
                None if support_lower is None else round(float(support_lower), 4)
            ),
            "upper": (
                None if support_upper is None else round(float(support_upper), 4)
            ),
        },
        candidate_required_steer_deg=(
            None if required_steer is None else float(required_steer)
        ),
        support_margin_deg=support_margin,
        evidence_timestamp=evidence_provenance["timestamp"],
        evidence_provenance=evidence_provenance,
        candidate_states=candidate_states,
        candidate_evaluation_complete=candidate_evaluation_complete,
        feasibility_state=feasibility_state,
        production_feasible=(
            feasibility_state == EntryFeasibilityState.PRODUCTION_FEASIBLE
        ),
        planning_only=(
            feasibility_state == EntryFeasibilityState.PLANNING_ONLY
        ),
        selected_route_points=(
            tuple((float(p[0]), float(p[1])) for p in selected_route.points)
            if selected_route is not None and selection_selected
            else None
        ),
        selected_route_directions=(
            tuple(str(item) for item in (selected_meta.get("directions") or ()))
            if selected_meta
            else None
        ),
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
    closed_loop_evidence: Any = None,
    evidence_validity: Optional[SteeringEvidenceValidity] = None,
    evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    require_fresh_evidence: bool = False,
    evidence_deadline: Optional[EvidenceDeadline] = None,
    evidence_clock: Optional[Callable[[], datetime]] = None,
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
        closed_loop_evidence=closed_loop_evidence,
        evidence_validity=evidence_validity,
        evidence_expectation=evidence_expectation,
        require_fresh_evidence=require_fresh_evidence,
        evidence_deadline=evidence_deadline,
        evidence_clock=evidence_clock,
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
            closed_loop_evidence=closed_loop_evidence,
            evidence_validity=evidence_validity,
            evidence_expectation=evidence_expectation,
            require_fresh_evidence=require_fresh_evidence,
            evidence_deadline=evidence_deadline,
            evidence_clock=evidence_clock,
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
