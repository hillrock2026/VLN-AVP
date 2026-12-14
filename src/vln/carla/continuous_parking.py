"""Scene-derived continuous parking trajectory planning (CAP-18.03-08-07).

The production approach pipeline answered only one question: *can a short
terminal connector reach an endpoint near the Entry point?*  When the measured
ego pose is far from that line, or its heading is off, every endpoint was
rejected as ``endpoint_unreachable`` even though a real multi-segment path from
the measured pose to a valid staging pose existed (run-27: 57/57 rejected while
``plan_reposition`` found supported paths to the same staging poses).

This module plans the two legs separately and then joins them:

* **acquisition leg** - measured ego pose -> staging pose, from the existing
  multi-gear :func:`vln.carla.reposition_maneuvers.plan_reposition` (forward /
  reverse straights, arcs, S-curves, cusps), with its unchanged footprint,
  boundary, steering and budget gates;
* **entry leg** - staging pose -> Entry arc -> final parking pose, from the
  production Entry route builder and :func:`route_geometry_audit`.

A staging pose is selected by scene geometry, not by a fixed coordinate: it is
sampled north of the measured reference along the target frame and laterally
inside the unchanged Alignment tolerance.  Every candidate reports *why* it
was rejected (entry geometry, Entry steering support, acquisition geometry,
budget, ...), so an ``INFEASIBLE`` result names the failing leg instead of a
single merged ``unreachable``.

Planning and execution readiness are kept separate (CAP-18.03-08-07 §4.4):

* ``planning_feasible`` - both legs pass every geometry/kinematics/budget gate;
* ``execution_ready`` - additionally, when steering evidence is supplied, both
  legs stay inside the measured support envelope.  Without evidence the plan
  is ``UNVERIFIED_SUPPORT``: geometry is feasible but the vehicle capability is
  not claimed.

The module is pure: no CARLA import, no session, no motion, no Kernel call.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.reposition_maneuvers import (
    build_reposition_phases,
    plan_reposition,
)
from vln.carla.underground_carpark_parking import (
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.alignment import AlignmentTarget
from vln.parking.entry import EntryBudget, EntryRoute, EntryTolerances

__all__ = [
    "CONTINUOUS_PLAN_FEASIBLE",
    "CONTINUOUS_PLAN_INFEASIBLE",
    "CONTINUOUS_PLAN_UNVERIFIED_SUPPORT",
    "ContinuousParkingLeg",
    "ContinuousParkingPlan",
    "StagingCandidateCheck",
    "plan_continuous_parking",
    "plan_staging_acquisition",
]

CONTINUOUS_PLAN_FEASIBLE = "FEASIBLE"
CONTINUOUS_PLAN_UNVERIFIED_SUPPORT = "FEASIBLE_SUPPORT_UNVERIFIED"
CONTINUOUS_PLAN_INFEASIBLE = "INFEASIBLE"

#: Default staging sampling: north of the measured reference along the target
#: heading.  The first offsets give the Entry connector room to absorb a lateral
#: offset; the larger offsets match the existing wide staging search.
DEFAULT_LONGITUDINAL_OFFSETS_M = (0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0)
#: Lateral offsets stay inside the unchanged Alignment lateral tolerance.
DEFAULT_LATERAL_OFFSETS_M = (0.0, -0.075, 0.075, -0.15, 0.15)
#: Bound the expensive acquisition search (each plan is a full multi-candidate
#: geometry audit).  Entry-infeasible candidates are rejected first and cheap.
DEFAULT_MAX_ACQUISITION_ATTEMPTS = 6


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


@dataclass(frozen=True)
class ContinuousParkingLeg:
    """One leg of the continuous trajectory, with its own verdict."""

    kind: str
    ok: bool
    start_pose: tuple[float, float, float]
    end_pose: tuple[float, float, float]
    length_m: Optional[float]
    required_steer_deg: Optional[float]
    reasons: tuple[str, ...]
    #: Acquisition leg: the selected multi-gear maneuver / its bounded phases.
    maneuver: Any = None
    phases: tuple[Any, ...] = ()
    gear_sequence: tuple[str, ...] = ()
    #: Entry leg: the production route and its full geometry audit.
    route: Optional[EntryRoute] = None
    audit: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        payload: dict = {
            "kind": self.kind,
            "ok": self.ok,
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
            "length_m": None if self.length_m is None else round(self.length_m, 4),
            "required_steer_deg": (
                None
                if self.required_steer_deg is None
                else round(float(self.required_steer_deg), 4)
            ),
            "reasons": list(self.reasons),
        }
        if self.maneuver is not None:
            payload["maneuver"] = self.maneuver.to_metadata()
            payload["gear_sequence"] = list(self.gear_sequence)
            payload["phase_count"] = len(self.phases)
            payload["phases"] = [
                {
                    "phase_index": phase.phase_index,
                    "direction": phase.direction,
                    "length_m": round(phase.length_m, 4),
                    "start_pose": {
                        "x": round(phase.start_pose[0], 4),
                        "y": round(phase.start_pose[1], 4),
                        "yaw_deg": round(
                            math.degrees(phase.start_pose[2]), 4
                        ),
                    },
                    "end_pose": {
                        "x": round(phase.end_pose[0], 4),
                        "y": round(phase.end_pose[1], 4),
                        "yaw_deg": round(math.degrees(phase.end_pose[2]), 4),
                    },
                }
                for phase in self.phases
            ]
        if self.route is not None:
            payload["route"] = {
                "route_id": self.route.route_id,
                "route_hash": self.route.route_hash,
                "point_count": len(self.route.points),
                "length_m": round(self.route.length_m, 4),
                "points": [
                    [round(point[0], 4), round(point[1], 4)]
                    for point in self.route.points
                ],
            }
            payload["audit"] = {
                "ok": self.audit.get("ok"),
                "reasons": list(self.audit.get("reasons") or ()),
                "turn": self.audit.get("turn"),
                "min_obstacle_clearance_m": self.audit.get(
                    "min_obstacle_clearance_m"
                ),
                "terminal_footprint_inside_bay": self.audit.get(
                    "terminal_footprint_inside_bay"
                ),
                "terminal_boundary_clearance_m": self.audit.get(
                    "terminal_boundary_clearance_m"
                ),
                "corridor_violations": self.audit.get("corridor_violations"),
            }
        return payload


@dataclass(frozen=True)
class StagingCandidateCheck:
    """Why one sampled staging pose was accepted or rejected."""

    staging_pose: tuple[float, float, float]
    longitudinal_m: float
    lateral_m: float
    accepted: bool
    entry_leg: ContinuousParkingLeg
    acquisition_leg: Optional[ContinuousParkingLeg]
    reasons: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "staging_pose": {
                "x": round(self.staging_pose[0], 4),
                "y": round(self.staging_pose[1], 4),
                "yaw_deg": round(math.degrees(self.staging_pose[2]), 4),
            },
            "longitudinal_m": round(self.longitudinal_m, 4),
            "lateral_m": round(self.lateral_m, 4),
            "accepted": self.accepted,
            "entry": self.entry_leg.to_metadata(),
            "acquisition": (
                None
                if self.acquisition_leg is None
                else self.acquisition_leg.to_metadata()
            ),
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class ContinuousParkingPlan:
    """Both legs joined, with planning/execution readiness kept separate."""

    status: str
    planning_feasible: bool
    execution_ready: bool
    support_status: str
    support_envelope_deg: Optional[float]
    staging_pose: Optional[tuple[float, float, float]]
    acquisition: Optional[ContinuousParkingLeg]
    entry: Optional[ContinuousParkingLeg]
    total_length_m: Optional[float]
    reasons: tuple[str, ...]
    candidates: tuple[StagingCandidateCheck, ...] = ()

    @property
    def ok(self) -> bool:
        return self.planning_feasible

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.continuous_parking_plan.v1",
            "status": self.status,
            "planning_feasible": self.planning_feasible,
            "execution_ready": self.execution_ready,
            "support_status": self.support_status,
            "support_envelope_deg": (
                None
                if self.support_envelope_deg is None
                else round(float(self.support_envelope_deg), 4)
            ),
            "staging_pose": (
                None
                if self.staging_pose is None
                else {
                    "x": round(self.staging_pose[0], 4),
                    "y": round(self.staging_pose[1], 4),
                    "yaw_deg": round(math.degrees(self.staging_pose[2]), 4),
                }
            ),
            "acquisition": (
                None if self.acquisition is None else self.acquisition.to_metadata()
            ),
            "entry": None if self.entry is None else self.entry.to_metadata(),
            "total_length_m": (
                None
                if self.total_length_m is None
                else round(float(self.total_length_m), 4)
            ),
            "reasons": list(self.reasons),
            "candidate_count": len(self.candidates),
            "candidates": [item.to_metadata() for item in self.candidates],
        }


def _target_arc(target: AlignmentTarget) -> tuple[tuple[float, float], ...]:
    """Return the production Entry polyline from the Entry point onward.

    The production route builder is run at the measured reference pose; the
    first point at/after ``target.entry_xy`` starts the validated arc.  Using
    the builder (instead of hard-coded arc constants) keeps this generic over
    any target that registers a production Entry route.
    """

    from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS

    builder = ENTRY_ROUTE_BUILDERS.get((target.bay_id, target.slot_node_id))
    if builder is None:
        raise ValueError(
            f"no production Entry route for {target.bay_id!r}/"
            f"{target.slot_node_id!r}"
        )
    route, _audit = builder(
        task_id="continuous-parking",
        actual_pose=(
            float(target.reference_xy[0]),
            float(target.reference_xy[1]),
            float(target.reference_heading_rad),
        ),
        obstacle_points=tuple(target.obstacle_points),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    points = route.points
    entry = (float(target.entry_xy[0]), float(target.entry_xy[1]))
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    arc = tuple(points[entry_index:])
    if len(arc) < 2:
        raise ValueError("production Entry route has no arc after the Entry point")
    return arc


def _entry_leg(
    *,
    target: AlignmentTarget,
    staging_pose: tuple[float, float, float],
    arc: Sequence[Sequence[float]],
    budget: EntryBudget,
) -> ContinuousParkingLeg:
    """Build and audit the production Entry route from the staging pose.

    This is the fixed production route the Entry stage executes (candidate
    zero); the scene-derived adaptive Entry family is selected later by the
    post-Approach staging search, which has the fresh evidence this planner
    deliberately does not require.
    """

    from vln.carla.entry_maneuvers import build_entry_route_from_points
    from vln.carla.entry_route import route_geometry_audit

    points = [(staging_pose[0], staging_pose[1])]
    points.extend((float(point[0]), float(point[1])) for point in arc)
    try:
        route = build_entry_route_from_points(
            task_id="continuous-parking",
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            approach_node_id=str(getattr(target, "approach_node_id", "")),
            start_pose=staging_pose,
            points=points,
            target_pose=PARKING_SLOT_XY,
            target_heading_rad=PARKING_SLOT_HEADING_RAD,
            bay_polygon=target.bay_polygon,
            footprint=target.footprint,
            obstacle_points=target.obstacle_points,
            tolerances=EntryTolerances(),
            budget=budget,
            source="continuous parking Entry leg",
        )
        audit = route_geometry_audit(route)
    except Exception as error:  # noqa: BLE001 - reported as a leg failure
        return ContinuousParkingLeg(
            kind="ENTRY",
            ok=False,
            start_pose=staging_pose,
            end_pose=(PARKING_SLOT_XY[0], PARKING_SLOT_XY[1], PARKING_SLOT_HEADING_RAD),
            length_m=None,
            required_steer_deg=None,
            reasons=(f"entry_route_error:{type(error).__name__}:{error}",),
        )
    turn = audit.get("turn") or {}
    required = turn.get("max_required_steer_deg")
    reasons = tuple(str(reason) for reason in (audit.get("reasons") or ()))
    length = float(route.length_m) if route is not None else None
    if length is not None and length > budget.max_total_distance_m + 1e-9:
        reasons = reasons + (
            f"entry_route_budget:{length:.3f}m>"
            f"{budget.max_total_distance_m:.3f}m",
        )
    return ContinuousParkingLeg(
        kind="ENTRY",
        ok=bool(route is not None and audit.get("ok") and not reasons),
        start_pose=staging_pose,
        end_pose=(PARKING_SLOT_XY[0], PARKING_SLOT_XY[1], PARKING_SLOT_HEADING_RAD),
        length_m=length,
        required_steer_deg=None if required is None else float(required),
        reasons=reasons,
        route=route,
        audit=audit,
    )


def _acquisition_leg(
    *,
    start_pose: tuple[float, float, float],
    staging_pose: tuple[float, float, float],
    target: AlignmentTarget,
    entry_length_m: float,
    telemetry: Mapping[str, Any],
    radius_factors: Sequence[float],
    total_budget_m: Optional[float] = None,
    bootstrap_forward_unmeasured: bool = False,
) -> ContinuousParkingLeg:
    """Plan the multi-segment acquisition from the measured pose."""

    telemetry_data = dict(telemetry)
    if bootstrap_forward_unmeasured:
        # Explicit first-motion bootstrap: the forward response has not been
        # measured yet in this episode.  It is recorded as
        # UNMEASURED_BOOTSTRAP, never as measured support, and is never
        # available to Alignment/Entry planning.
        telemetry_data["bootstrap_forward_unmeasured"] = True
        telemetry_data["bootstrap_scope"] = "path_acquisition"
    budget = (
        float(EntryBudget().max_total_distance_m)
        if total_budget_m is None
        else float(total_budget_m)
    )
    if budget <= 0.15:
        return ContinuousParkingLeg(
            kind="ACQUISITION",
            ok=False,
            start_pose=start_pose,
            end_pose=staging_pose,
            length_m=None,
            required_steer_deg=None,
            reasons=("acquisition_budget_exhausted",),
        )
    plan = plan_reposition(
        start_pose=start_pose,
        goal_pose=staging_pose,
        footprint=target.footprint,
        obstacle_points=target.obstacle_points,
        bay_polygon=target.bay_polygon,
        entry_route_length_m=entry_length_m,
        total_budget_m=budget,
        required_clearance_m=target.tolerances.obstacle_clearance_m,
        boundary_clearance_m=target.tolerances.boundary_clearance_m,
        radius_factors=radius_factors,
        telemetry=telemetry_data,
        prefer_topologies=("FORWARD_S_CURVE",),
    )
    if not plan.ok:
        # Fall back to the complete family (reverse arcs/S-curves, cusps).
        plan = plan_reposition(
            start_pose=start_pose,
            goal_pose=staging_pose,
            footprint=target.footprint,
            obstacle_points=target.obstacle_points,
            bay_polygon=target.bay_polygon,
            entry_route_length_m=entry_length_m,
            total_budget_m=budget,
            required_clearance_m=target.tolerances.obstacle_clearance_m,
            boundary_clearance_m=target.tolerances.boundary_clearance_m,
            radius_factors=radius_factors,
            telemetry=telemetry_data,
        )
    if not plan.ok or plan.selected is None:
        return ContinuousParkingLeg(
            kind="ACQUISITION",
            ok=False,
            start_pose=start_pose,
            end_pose=staging_pose,
            length_m=None,
            required_steer_deg=None,
            reasons=tuple(str(reason) for reason in plan.reasons[:8])
            or ("no_acquisition_plan",),
        )
    selected = plan.selected
    phases = build_reposition_phases(selected.maneuver)
    return ContinuousParkingLeg(
        kind="ACQUISITION",
        ok=True,
        start_pose=start_pose,
        end_pose=staging_pose,
        length_m=float(selected.maneuver.path_length_m),
        required_steer_deg=(
            None
            if selected.required_steer_deg is None
            else float(selected.required_steer_deg)
        ),
        reasons=(),
        maneuver=selected.maneuver,
        phases=phases,
        gear_sequence=tuple(selected.maneuver.gear_sequence),
    )


def plan_continuous_parking(
    *,
    start_pose: Sequence[float],
    target: AlignmentTarget,
    telemetry: Optional[Mapping[str, Any]] = None,
    evidence: Any = None,
    longitudinal_offsets_m: Sequence[float] = DEFAULT_LONGITUDINAL_OFFSETS_M,
    lateral_offsets_m: Sequence[float] = DEFAULT_LATERAL_OFFSETS_M,
    radius_factors: Sequence[float] = (1.1, 1.187, 1.5, 2.0, 2.5),
    max_acquisition_attempts: int = DEFAULT_MAX_ACQUISITION_ATTEMPTS,
    bootstrap_forward_unmeasured: bool = False,
) -> ContinuousParkingPlan:
    """Plan scenario -> staging -> Entry -> final as one continuous trajectory.

    ``evidence`` is the fresh :class:`ClosedLoopEvidence` used to derive the
    support envelope; when present and valid the Entry leg must stay inside it.
    Without evidence the geometry plan is still produced but the result is
    reported as ``FEASIBLE_SUPPORT_UNVERIFIED`` and ``execution_ready`` stays
    false.  ``telemetry`` is the mapping form used by the reposition planner;
    it is derived from ``evidence`` when not passed explicitly.
    """

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw_rad)")
    start = (
        _finite(start_pose[0], "start_pose.x"),
        _finite(start_pose[1], "start_pose.y"),
        _finite(start_pose[2], "start_pose.yaw_rad"),
    )
    if type(max_acquisition_attempts) is not int or max_acquisition_attempts < 1:
        raise ValueError("max_acquisition_attempts must be a positive int")
    telemetry_data = dict(telemetry or {})
    if evidence is not None:
        support = getattr(evidence, "support_envelope_deg", None)
        if "support_envelope_deg" not in telemetry_data and support is not None:
            telemetry_data["support_envelope_deg"] = float(support)
        telemetry_data.setdefault("evidence_valid", True)
    support_value = telemetry_data.get("support_envelope_deg")
    support_envelope = (
        float(support_value)
        if support_value is not None
        and type(support_value) in (int, float)
        and math.isfinite(float(support_value))
        else None
    )
    evidence_valid = telemetry_data.get("evidence_valid") is not False
    if evidence is not None and evidence_valid:
        support_status = "VERIFIED" if support_envelope is not None else "INVALID"
    elif evidence is not None:
        support_status = "INVALID"
    else:
        support_status = "UNVERIFIED"

    forward = target.forward
    left = target.left
    reference = (
        float(target.reference_xy[0]),
        float(target.reference_xy[1]),
    )
    heading = float(target.reference_heading_rad)
    arc = _target_arc(target)
    budget = EntryBudget()

    candidates: list[StagingCandidateCheck] = []
    acquisition_attempts = 0
    for longitudinal in longitudinal_offsets_m:
        for lateral in lateral_offsets_m:
            x = (
                reference[0]
                - forward[0] * float(longitudinal)
                + left[0] * float(lateral)
            )
            y = (
                reference[1]
                - forward[1] * float(longitudinal)
                + left[1] * float(lateral)
            )
            staging = (x, y, heading)
            entry = _entry_leg(
                target=target,
                staging_pose=staging,
                arc=arc,
                budget=budget,
            )
            reasons: list[str] = []
            if not entry.ok:
                reasons.extend(f"entry:{reason}" for reason in entry.reasons)
                candidates.append(
                    StagingCandidateCheck(
                        staging_pose=staging,
                        longitudinal_m=float(longitudinal),
                        lateral_m=float(lateral),
                        accepted=False,
                        entry_leg=entry,
                        acquisition_leg=None,
                        reasons=tuple(reasons),
                    )
                )
                continue
            if (
                support_envelope is not None
                and evidence_valid
                and entry.required_steer_deg is not None
                and entry.required_steer_deg > support_envelope + 1e-9
            ):
                reasons.append(
                    "entry:required_steer_exceeds_support:"
                    f"{entry.required_steer_deg:.3f}>"
                    f"{support_envelope:.3f}"
                )
                candidates.append(
                    StagingCandidateCheck(
                        staging_pose=staging,
                        longitudinal_m=float(longitudinal),
                        lateral_m=float(lateral),
                        accepted=False,
                        entry_leg=entry,
                        acquisition_leg=None,
                        reasons=tuple(reasons),
                    )
                )
                continue
            if acquisition_attempts >= max_acquisition_attempts:
                continue
            acquisition_attempts += 1
            acquisition = _acquisition_leg(
                start_pose=start,
                staging_pose=staging,
                target=target,
                entry_length_m=float(entry.length_m or 0.0),
                telemetry=telemetry_data,
                radius_factors=radius_factors,
                bootstrap_forward_unmeasured=bootstrap_forward_unmeasured,
            )
            if not acquisition.ok:
                reasons.extend(
                    f"acquisition:{reason}" for reason in acquisition.reasons
                )
            candidates.append(
                StagingCandidateCheck(
                    staging_pose=staging,
                    longitudinal_m=float(longitudinal),
                    lateral_m=float(lateral),
                    accepted=acquisition.ok,
                    entry_leg=entry,
                    acquisition_leg=acquisition,
                    reasons=tuple(reasons),
                )
            )
            if acquisition.ok:
                return _finalize(
                    start=start,
                    staging=staging,
                    entry=entry,
                    acquisition=acquisition,
                    candidates=candidates,
                    support_status=support_status,
                    support_envelope=support_envelope,
                    evidence_valid=evidence_valid and evidence is not None,
                )
    return ContinuousParkingPlan(
        status=CONTINUOUS_PLAN_INFEASIBLE,
        planning_feasible=False,
        execution_ready=False,
        support_status=support_status,
        support_envelope_deg=support_envelope,
        staging_pose=None,
        acquisition=None,
        entry=None,
        total_length_m=None,
        reasons=(
            "no_continuous_staging_candidate:"
            + _summarize_rejections(candidates),
        ),
        candidates=tuple(candidates),
    )


def plan_staging_acquisition(
    *,
    start_pose: Sequence[float],
    staging_pose: Sequence[float],
    target: AlignmentTarget,
    entry_length_m: float,
    telemetry: Optional[Mapping[str, Any]] = None,
    radius_factors: Sequence[float] = (1.1, 1.187, 1.5, 2.0, 2.5),
    total_budget_m: Optional[float] = None,
    bootstrap_forward_unmeasured: bool = False,
) -> ContinuousParkingLeg:
    """Re-plan the acquisition to a fixed staging pose from a measured pose.

    Used by the execution loop after a phase hand-off miss: the next segment is
    planned from the real pose, never from the stale planned phase end.
    """

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if len(start_pose) != 3 or len(staging_pose) != 3:
        raise ValueError("start_pose and staging_pose must be (x, y, yaw_rad)")
    start = (
        _finite(start_pose[0], "start_pose.x"),
        _finite(start_pose[1], "start_pose.y"),
        _finite(start_pose[2], "start_pose.yaw_rad"),
    )
    staging = (
        _finite(staging_pose[0], "staging_pose.x"),
        _finite(staging_pose[1], "staging_pose.y"),
        _finite(staging_pose[2], "staging_pose.yaw_rad"),
    )
    return _acquisition_leg(
        start_pose=start,
        staging_pose=staging,
        target=target,
        entry_length_m=float(entry_length_m),
        telemetry=dict(telemetry or {}),
        radius_factors=radius_factors,
        total_budget_m=total_budget_m,
        bootstrap_forward_unmeasured=bootstrap_forward_unmeasured,
    )


def _summarize_rejections(
    candidates: Sequence[StagingCandidateCheck],
) -> str:
    if not candidates:
        return "no candidates generated"
    counts: dict[str, int] = {}
    for candidate in candidates:
        for reason in candidate.reasons:
            key = reason.split(":", 1)[0]
            counts[key] = counts.get(key, 0) + 1
    return ", ".join(
        f"{key}={value}" for key, value in sorted(counts.items())
    )


def _finalize(
    *,
    start: tuple[float, float, float],
    staging: tuple[float, float, float],
    entry: ContinuousParkingLeg,
    acquisition: ContinuousParkingLeg,
    candidates: Sequence[StagingCandidateCheck],
    support_status: str,
    support_envelope: Optional[float],
    evidence_valid: bool,
) -> ContinuousParkingPlan:
    total = float(entry.length_m or 0.0) + float(acquisition.length_m or 0.0)
    if evidence_valid and support_envelope is not None:
        status = CONTINUOUS_PLAN_FEASIBLE
        execution_ready = True
    else:
        status = CONTINUOUS_PLAN_UNVERIFIED_SUPPORT
        execution_ready = False
    return ContinuousParkingPlan(
        status=status,
        planning_feasible=True,
        execution_ready=execution_ready,
        support_status=support_status,
        support_envelope_deg=support_envelope,
        staging_pose=staging,
        acquisition=acquisition,
        entry=entry,
        total_length_m=total,
        reasons=(),
        candidates=tuple(candidates),
    )