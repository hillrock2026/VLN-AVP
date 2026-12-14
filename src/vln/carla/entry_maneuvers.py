"""CAP-16-01-03-01: scene-derived multi-candidate Entry maneuver planning.

The production Entry route has historically been exactly one maneuver per
bound bay (a straight to ``park_entry``, the validated 3.56 m right arc and a
final straight). CAP-16-01-02A run-04 showed the failure mode that leaves no
alternative: the Alignment final pose was 0.063 m west of the entry point, the
straight connector met the arc with a 7.635 deg kink, and the route audit
rejected it at 47.774 deg required steer (> 45 deg) even though the arc itself
needs only 40.121 deg and the same pose was feasible before Alignment moved.

This module extends the existing Entry planner instead of replacing it:

* :data:`vln.carla.entry_scene.ENTRY_ROUTE_BUILDERS` stays the fixed profile
  route (used by joint/approach evidence);
* :data:`vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS` returns the *selected*
  production Entry route, generated from the measured scene and the real pose;
* every candidate is a production :class:`~vln.parking.entry.EntryRoute`
  validated by the existing :func:`~vln.carla.entry_route.route_geometry_audit`
  (45 deg steering limit, footprint/corridor, bay terminal, obstacle guard);
* the existing scene maneuver family
  (:mod:`vln.carla.scene_entry_maneuvers`) is reused for mouth/Dubins/lead-in
  forward alternatives and for reverse candidates, which are generated and
  audited but can never be selected while the production Entry driver is
  forward-only;
* if no candidate is feasible, the real rejection reasons are preserved and an
  explicit Alignment replanning requirement is emitted. The current Ego pose
  is never changed here.

The module is pure: no CARLA, no motion, no Kernel. Candidate selection is not
an execution authorization; the existing Alignment completion, Entry
authorization and Agent-Kernel single-use permit remain the only permission
path.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from datetime import datetime
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    EVIDENCE_QUALITY_REAL,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    STATUS_BLOCKED,
    STATUS_FEASIBLE_ACTUATOR,
    STATUS_FEASIBLE_CLOSED_LOOP,
    STATUS_FEASIBLE_GEOMETRY,
    STATUS_INFEASIBLE,
    STATUS_UNKNOWN,
    SteeringEvidenceExpectation,
    SteeringEvidenceValidity,
    SteeringEvidenceValidityPolicy,
    evaluate_entry_reachability,
    evaluate_steering_evidence_validity,
)
from vln.carla.entry_route import build_segments, route_geometry_audit
from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    path_curvature_at_s,
    turn_metrics,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    cumulative_lengths,
    wrap_angle,
)
from vln.parking.entry import (
    EntryBudget,
    EntryGeometryError,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

__all__ = [
    "ENTRY_CANDIDATE_VALIDATED",
    "ENTRY_CANDIDATE_REJECTED",
    "ENTRY_CANDIDATE_UNKNOWN",
    "ENTRY_CANDIDATE_NOT_EXECUTABLE",
    "ENTRY_SELECTION_SELECTED",
    "ENTRY_SELECTION_INFEASIBLE",
    "ENTRY_SELECTION_UNKNOWN",
    "MAX_ARC_INSERTIONS",
    "ENTRY_RECOVERY_SCHEMA",
    "RECOVERY_COMMAND_CLAMP",
    "RECOVERY_OBSERVED_RESPONSE",
    "RECOVERY_GEOMETRIC",
    "RECOVERY_SWEPT_PATH",
    "RECOVERY_BLOCKED_EVIDENCE",
    "RECOVERY_NOT_TRIGGERED",
    "RECOVERY_GENERATED",
    "RECOVERY_EXHAUSTED",
    "RECOVERY_SELECTED",
    "EntryRecoveryEvidence",
    "derive_entry_recovery_evidence",
    "EntryCandidate",
    "EntryCandidateSelection",
    "build_entry_route_from_points",
    "generate_entry_candidates",
    "select_entry_route",
    "ProductionEntryQualification",
    "qualify_production_entry_route",
    "preview_hard_reasons_from_audit",
    "ENTRY_STAGING_SEARCH_SCHEMA",
    "DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS",
    "STAGING_DISPOSITION_NOT_GENERATED",
    "STAGING_DISPOSITION_OUTSIDE_SEARCH_DOMAIN",
    "STAGING_DISPOSITION_ORDERED_AFTER_BUDGET",
    "STAGING_DISPOSITION_DUPLICATE",
    "STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED",
    "STAGING_DISPOSITION_ENTRY_SELECTOR_ACCEPTED",
    "STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED",
    "STAGING_DISPOSITION_SELECTED",
    "find_executable_entry_staging_pose",
]

ENTRY_CANDIDATE_VALIDATED = "VALIDATED"
ENTRY_CANDIDATE_REJECTED = "REJECTED"
ENTRY_CANDIDATE_UNKNOWN = "UNKNOWN"
ENTRY_CANDIDATE_NOT_EXECUTABLE = "NOT_EXECUTABLE"

ENTRY_RECOVERY_SCHEMA = "vln.cap18_01c04_01.entry_recovery.v1"
RECOVERY_COMMAND_CLAMP = "COMMAND_CLAMP_RELIEF"
RECOVERY_OBSERVED_RESPONSE = "OBSERVED_STEERING_RESPONSE_RELIEF"
RECOVERY_GEOMETRIC = "GEOMETRIC_REACHABILITY_RELIEF"
RECOVERY_SWEPT_PATH = "SWEPT_PATH_CLEARANCE_RELIEF"
RECOVERY_BLOCKED_EVIDENCE = "BLOCKED_INVALID_VEHICLE_EVIDENCE"
#: Forward Dubins words used by the bounded recovery round (L/S and an S-curve).
RECOVERY_DUBINS_WORDS = ("LSL", "RSR", "LSR", "LRL")
RECOVERY_NOT_TRIGGERED = "NOT_TRIGGERED"
RECOVERY_GENERATED = "GENERATED"
RECOVERY_EXHAUSTED = "EXHAUSTED"
RECOVERY_SELECTED = "SELECTED"

ENTRY_SELECTION_SELECTED = "SELECTED"
ENTRY_SELECTION_INFEASIBLE = "INFEASIBLE"
ENTRY_SELECTION_UNKNOWN = "UNKNOWN"

#: Bounded insertion search along the validated production arc. One candidate
#: per arc sample keeps the selected insertion at the boundary-crossing point
#: instead of jumping over it; longer arcs are strided down to this count.
MAX_ARC_INSERTIONS = 48

#: The existing production Entry driver is a low-speed path tracker with a
#: modest heading gain. A route whose first tangent differs from the stopped
#: vehicle heading by more than this is not trackable from rest: the measured
#: straight cut-in started 13.1 deg off and crossed the 0.5 m route-deviation
#: gate. This is a planner/controller compatibility bound, not a change to any
#: production safety threshold.
ENTRY_MAX_START_HEADING_ERROR_DEG = 5.0

#: Bounded tangent-insertion search: a short straight along the current
#: heading (so the stopped vehicle starts on the route tangent) followed by a
#: smooth cubic connector to a later validated-arc point.
TANGENT_LEAD_DISTANCES_M = (0.5, 0.6, 0.7, 0.8)
#: Connector control-arm fractions. The generator keeps the best fraction per
#: (lead, insertion sample) by production audit demand, so the coarse grid can
#: be search-friendly without returning every combination as a candidate.
TANGENT_CONNECTOR_FRACTIONS = (0.25, 0.30, 0.35, 0.40, 0.45)
MAX_TANGENT_INSERTIONS = 12

#: Planner margin below the production route-deviation gate for the tracking
#: preview. The production gate stays 0.50 m; a route predicted within 0.10 m
#: of it is not selected, because the preview is a deterministic model rather
#: than the CARLA execution feedback.
ENTRY_TRACKING_PREVIEW_MARGIN_M = 0.10
#: Run-05 measured 16.1 deg of local tracker heading lag at the
#: clearance-critical pose (planned tangent -146.1 deg, executed -130.0 deg).
#: The ideal kinematic preview does not reproduce that lag, so the preview
#: checks the footprint under this measured heading envelope as well.
ENTRY_TRACKING_HEADING_ALLOWANCE_DEG = 16.0

#: Preview-only hard limit mirroring the accepted CAP-16-01-03-03A bay
#: boundary guard. The guard threshold itself is unchanged; a candidate whose
#: deterministic preview already exceeds it is not eligible for selection.
ENTRY_PREVIEW_WALL_LIMIT_M = 0.75

#: Route-level endpoint identity checks. The candidate route must end at the
#: declared target pose and its final chord must point along the target
#: heading; this is separate from the tracking preview's final pose (the
#: terminal correction can recover residual heading).
ENTRY_ENDPOINT_POSITION_TOLERANCE_M = 0.05

#: Execution capability of the existing production Entry driver: a forward
#: path-tracking controller only. Reverse maneuvers are generated and audited
#: for evidence but cannot be selected (see
#: ``vln.carla.scene_approach_planning.ENTRY_EXECUTABLE_DIRECTIONS``).
DIRECTION_FORWARD = "FORWARD"
MANEUVER_PRODUCTION_ROUTE = "PRODUCTION_ROUTE"
ENTRY_EXECUTABLE_DIRECTIONS = frozenset({DIRECTION_FORWARD})

_FAMILY_ORDER = {
    MANEUVER_PRODUCTION_ROUTE: 0,
    "ARC_INSERTION": 1,
    "ARC_ADAPTIVE": 1,
    "ARC_LINE_ARC": 1,
    "MULTI_ARC": 2,
    "LEAD_IN_EXTENDED": 3,
    "MOUTH_ALIGNED": 2,
    "LEAD_IN_DUBINS": 3,
    "DUBINS_DIRECT": 4,
    "APPROACH_POSE": 4,
    "REVERSE_DUBINS": 8,
    "FORWARD_CUSP_REVERSE": 9,
}
_MAX_CANDIDATE_REASONS = 6


@dataclass(frozen=True)
class EntryRecoveryEvidence:
    """Rejection evidence that conditions the next Entry generation round."""

    parent_candidate_id: str
    trigger_reasons: tuple[str, ...]
    strategies: tuple[str, ...]
    required_command: Optional[float]
    required_steer_deg: Optional[float]
    max_commandable_steer_deg: float
    support_envelope_deg: Optional[float]
    target_steer_deg: Optional[float]
    target_radius_m: Optional[float]
    evidence_quality: str
    evidence_refs: tuple[str, ...]
    valid: bool
    invalid_reason: Optional[str] = None
    command_target_steer_deg: Optional[float] = None
    command_target_radius_m: Optional[float] = None
    observed_target_steer_deg: Optional[float] = None
    observed_target_radius_m: Optional[float] = None
    evidence_validity: Optional[dict] = None
    suppressed_strategies: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if type(self.parent_candidate_id) is not str or not (
            self.parent_candidate_id.strip()
        ):
            raise ValueError("parent_candidate_id must be non-blank")
        if not self.strategies:
            raise ValueError("recovery evidence needs at least one strategy")
        for name in ("max_commandable_steer_deg",):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive finite")
        for name in (
            "required_command",
            "required_steer_deg",
            "support_envelope_deg",
            "target_steer_deg",
            "target_radius_m",
            "command_target_steer_deg",
            "command_target_radius_m",
            "observed_target_steer_deg",
            "observed_target_radius_m",
        ):
            value = getattr(self, name)
            if value is not None and (
                type(value) not in (int, float)
                or not math.isfinite(float(value))
            ):
                raise ValueError(f"{name} must be finite or None")

    def to_metadata(self) -> dict:
        return {
            "schema": ENTRY_RECOVERY_SCHEMA + ".evidence",
            "parent_candidate_id": self.parent_candidate_id,
            "trigger_reasons": list(self.trigger_reasons),
            "strategies": list(self.strategies),
            "required_command": (
                None
                if self.required_command is None
                else round(float(self.required_command), 5)
            ),
            "required_steer_deg": (
                None
                if self.required_steer_deg is None
                else round(float(self.required_steer_deg), 4)
            ),
            "max_commandable_steer_deg": round(
                float(self.max_commandable_steer_deg), 4
            ),
            "support_envelope_deg": (
                None
                if self.support_envelope_deg is None
                else round(float(self.support_envelope_deg), 4)
            ),
            "target_steer_deg": (
                None
                if self.target_steer_deg is None
                else round(float(self.target_steer_deg), 4)
            ),
            "target_radius_m": (
                None
                if self.target_radius_m is None
                else round(float(self.target_radius_m), 4)
            ),
            "command_target_steer_deg": (
                None
                if self.command_target_steer_deg is None
                else round(float(self.command_target_steer_deg), 4)
            ),
            "command_target_radius_m": (
                None
                if self.command_target_radius_m is None
                else round(float(self.command_target_radius_m), 4)
            ),
            "observed_target_steer_deg": (
                None
                if self.observed_target_steer_deg is None
                else round(float(self.observed_target_steer_deg), 4)
            ),
            "observed_target_radius_m": (
                None
                if self.observed_target_radius_m is None
                else round(float(self.observed_target_radius_m), 4)
            ),
            "evidence_quality": self.evidence_quality,
            "evidence_refs": list(self.evidence_refs),
            "valid": bool(self.valid),
            "invalid_reason": self.invalid_reason,
            "evidence_validity": self.evidence_validity,
            "suppressed_strategies": list(self.suppressed_strategies),
        }


def _recovery_reasons(reachability: Mapping[str, Any]) -> tuple[str, ...]:
    return tuple(
        str(item) for item in (reachability.get("reasons") or ())
    )


def _recovery_structural_failure_reason(
    validity: SteeringEvidenceValidity,
) -> str:
    reasons = set(validity.reasons)
    if reasons & {
        "evidence_vehicle_mismatch",
        "evidence_map_mismatch",
        "evidence_source_episode_mismatch",
    }:
        return "recovery_vehicle_response_evidence_mismatch"
    return "recovery_vehicle_response_evidence_invalid"


def _recovery_freshness_failure_reason(
    validity: SteeringEvidenceValidity,
) -> str:
    reasons = set(validity.reasons)
    if reasons & {"evidence_expired", "evidence_captured_at_future"}:
        return "recovery_vehicle_response_evidence_expired"
    return "recovery_vehicle_response_evidence_freshness_unknown"


def derive_entry_recovery_evidence(
    parent: "EntryCandidate",
    *,
    closed_loop_evidence: Any = None,
    evidence_mode: str = EVIDENCE_MODE_LIVE,
    evidence_policy: Optional[SteeringEvidenceValidityPolicy] = None,
    evidence_now_utc: Optional[datetime] = None,
    evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    evidence_validity: Optional[SteeringEvidenceValidity] = None,
) -> EntryRecoveryEvidence:
    """Turn one candidate's real rejection audit into a generation strategy.

    Command-clamp and observed-response limits stay independent: each reason
    contributes its own strategy, while the search radius uses the tighter of
    the two limits. Invalid/synthetic/mismatched vehicle evidence can never
    drive an observed-response recovery; it fails closed for that strategy.

    A real record that is only stale (or has no usable capture time) suppresses
    the observed-response strategy but leaves the independent command-clamp
    branch intact. Identity/provenance failures remain a whole-recovery block.
    """

    if not isinstance(parent, EntryCandidate):
        raise TypeError("parent must be an EntryCandidate")
    reachability = dict(parent.audit.get("reachability") or {})
    reasons = list(_recovery_reasons(reachability))
    reasons.extend(
        str(item)
        for item in parent.reasons
        if str(item) not in reasons
    )
    strategies: list[str] = []
    command_rejected = (
        reachability.get("command_mapping_status") == "INFEASIBLE"
        or any(
            reason.startswith("required_command_exceeds_clamp:")
            for reason in reasons
        )
    )
    observed_rejected = (
        reachability.get("closed_loop_status") == "INFEASIBLE"
        or any(
            reason.startswith(
                "required_steer_exceeds_observed_response:"
            )
            for reason in reasons
        )
    )
    geometric_rejected = (
        reachability.get("geometric_status") == "INFEASIBLE"
    )
    swept_rejected = any(
        reason.startswith(
            (
                "obstacle_clearance",
                "corridor",
                "terminal_boundary",
                "terminal_footprint",
                "planned_wall_penetration",
                "min_radius_below_limit",
            )
        )
        for reason in reasons
    )
    if command_rejected:
        strategies.append(RECOVERY_COMMAND_CLAMP)
    if observed_rejected:
        strategies.append(RECOVERY_OBSERVED_RESPONSE)
    if geometric_rejected:
        strategies.append(RECOVERY_GEOMETRIC)
    if swept_rejected:
        strategies.append(RECOVERY_SWEPT_PATH)
    if not strategies:
        strategies.append(RECOVERY_GEOMETRIC)

    max_steer_deg = float(math.degrees(MAX_STEER_EFF))
    max_commandable = max_steer_deg * float(STEER_COMMAND_LIMIT)
    support_raw = reachability.get("support_envelope_deg")
    support = (
        float(support_raw)
        if type(support_raw) in (int, float)
        and math.isfinite(float(support_raw))
        else None
    )
    quality = str(reachability.get("evidence_quality") or "MISSING")
    refs = tuple(str(item) for item in (reachability.get("evidence_refs") or ()))

    evidence = closed_loop_evidence or PRODUCTION_CLOSED_LOOP_EVIDENCE
    validity = evidence_validity or evaluate_steering_evidence_validity(
        evidence,
        mode=evidence_mode,
        policy=evidence_policy,
        now_utc=evidence_now_utc,
        expectation=evidence_expectation,
    )
    valid = True
    invalid_reason = None
    suppressed: list[str] = []
    if observed_rejected:
        if quality != EVIDENCE_QUALITY_REAL or not refs:
            valid = False
            invalid_reason = "recovery_vehicle_response_evidence_invalid"
        elif not validity.structural_ok:
            # Synthetic / mismatched / incomplete provenance: fail the whole
            # observed branch, exactly as before.
            valid = False
            invalid_reason = _recovery_structural_failure_reason(validity)
        elif not validity.valid:
            # The record is real and identity-correct but stale, has no usable
            # capture time, or the live identity is unavailable. Suppress only
            # the observed-response branch; command clamp is independent.
            remaining = [
                strategy
                for strategy in strategies
                if strategy != RECOVERY_OBSERVED_RESPONSE
            ]
            if remaining:
                strategies = remaining
                suppressed.append(RECOVERY_OBSERVED_RESPONSE)
            else:
                valid = False
                invalid_reason = _recovery_freshness_failure_reason(validity)

    target_steer = None
    target_radius = None
    command_target_steer = None
    command_target_radius = None
    observed_target_steer = None
    observed_target_radius = None
    if valid:
        command_target_steer = max_commandable
        command_target_radius = float(WHEELBASE) / math.tan(
            math.radians(command_target_steer)
        )
        if RECOVERY_OBSERVED_RESPONSE in strategies:
            if support is None:
                valid = False
                invalid_reason = "recovery_observed_response_support_missing"
            else:
                observed_target_steer = min(max_commandable, support)
                observed_target_radius = float(WHEELBASE) / math.tan(
                    math.radians(observed_target_steer)
                )
                target_steer = observed_target_steer
        if target_steer is None and RECOVERY_COMMAND_CLAMP in strategies:
            target_steer = command_target_steer
        if target_steer is None and (
            RECOVERY_SWEPT_PATH in strategies or RECOVERY_GEOMETRIC in strategies
        ):
            required = reachability.get("required_steer_deg")
            target_steer = (
                float(required)
                if type(required) in (int, float)
                and math.isfinite(float(required))
                else max_commandable
            )
        if target_steer is not None:
            # A search bound only: every generated route is re-audited.
            target_steer = max(1e-3, min(target_steer, max_steer_deg))
            target_radius = float(WHEELBASE) / math.tan(
                math.radians(target_steer)
            )
    return EntryRecoveryEvidence(
        parent_candidate_id=parent.candidate_id,
        trigger_reasons=tuple(dict.fromkeys(reasons)),
        strategies=tuple(dict.fromkeys(strategies)),
        required_command=(
            float(reachability["required_command"])
            if type(reachability.get("required_command")) in (int, float)
            else None
        ),
        required_steer_deg=(
            float(reachability["required_steer_deg"])
            if type(reachability.get("required_steer_deg")) in (int, float)
            else None
        ),
        max_commandable_steer_deg=max_commandable,
        support_envelope_deg=support,
        target_steer_deg=target_steer,
        target_radius_m=target_radius,
        command_target_steer_deg=command_target_steer,
        command_target_radius_m=command_target_radius,
        observed_target_steer_deg=observed_target_steer,
        observed_target_radius_m=observed_target_radius,
        evidence_quality=quality,
        evidence_refs=refs,
        valid=valid,
        invalid_reason=invalid_reason,
        evidence_validity=validity.to_metadata(),
        suppressed_strategies=tuple(suppressed),
    )


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _dedupe(points: Sequence[Sequence[float]]) -> list[tuple[float, float]]:
    result: list[tuple[float, float]] = []
    for point in points:
        if len(point) != 2:
            raise ValueError("route points must be (x, y) pairs")
        x, y = float(point[0]), float(point[1])
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("route coordinates must be finite")
        if not result or math.hypot(x - result[-1][0], y - result[-1][1]) > 1e-6:
            result.append((x, y))
    return result


@dataclass(frozen=True)
class _RouteTarget:
    bay_id: str
    slot_node_id: str
    approach_node_id: str
    bay_polygon: tuple[tuple[float, float], ...]
    footprint: Footprint
    obstacle_points: tuple[tuple[float, float], ...]


def build_entry_route_from_points(
    *,
    task_id: str,
    bay_id: str,
    slot_node_id: str,
    approach_node_id: str,
    start_pose: Sequence[float],
    points: Sequence[Sequence[float]],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    source: str,
) -> EntryRoute:
    """Build one production EntryRoute from a sampled polyline.

    Uses the production segmenter, route hash and geometry audit contract;
    only the polyline differs from the fixed profile route.
    """

    if type(task_id) is not str or not task_id.strip():
        raise ValueError("task_id must be a non-blank str")
    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    route_points = tuple(_dedupe(points))
    if len(route_points) < 2:
        raise EntryGeometryError("entry route needs two distinct points")
    cumulative = tuple(cumulative_lengths(route_points))
    if cumulative[-1] <= 1e-6:
        raise EntryGeometryError("entry route has zero length")
    terminal = (float(target_pose[0]), float(target_pose[1]))
    heading = _finite(target_heading_rad, "target_heading_rad")
    segments = build_segments(
        route_points,
        cumulative,
        max_segment_distance_m=budget.max_segment_distance_m,
        target_heading_rad=heading,
    )
    route_hash = entry_route_hash(
        points=route_points,
        segments=segments,
        target_pose=terminal,
        target_heading_rad=heading,
        bay_id=str(bay_id),
        slot_node_id=str(slot_node_id),
        approach_node_id=str(approach_node_id),
    )
    return EntryRoute(
        task_id=task_id,
        bay_id=str(bay_id),
        slot_node_id=str(slot_node_id),
        approach_node_id=str(approach_node_id),
        start_pose=tuple(float(value) for value in start_pose),
        points=route_points,
        cumulative=cumulative,
        segments=segments,
        target_pose=terminal,
        target_heading_rad=heading,
        bay_polygon=tuple(
            (float(point[0]), float(point[1])) for point in bay_polygon
        ),
        footprint=footprint,
        obstacle_points=tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        ),
        tolerances=tolerances,
        route_hash=route_hash,
        route_id=f"{bay_id}-entry-{route_hash[:12]}",
        source=str(source),
    )


@dataclass(frozen=True)
class EntryCandidate:
    """One generated, audited Entry candidate (never an authorization)."""

    candidate_id: str
    family: str
    status: str
    reasons: tuple[str, ...]
    execution_supported: bool
    route: Optional[EntryRoute]
    audit: dict
    directions: tuple[str, ...] = (DIRECTION_FORWARD,)
    gear_transitions: int = 0
    selected: bool = False
    parent_candidate_id: Optional[str] = None
    recovery_strategy: Optional[str] = None
    rejection_evidence: Optional[dict] = None
    geometry_delta: Optional[dict] = None

    def __post_init__(self) -> None:
        if self.status not in (
            ENTRY_CANDIDATE_VALIDATED,
            ENTRY_CANDIDATE_REJECTED,
            ENTRY_CANDIDATE_UNKNOWN,
            ENTRY_CANDIDATE_NOT_EXECUTABLE,
        ):
            raise ValueError(f"unknown candidate status {self.status!r}")
        if self.status in (
            ENTRY_CANDIDATE_VALIDATED,
            ENTRY_CANDIDATE_UNKNOWN,
        ) and self.route is None:
            raise ValueError("candidate status requires a built route")

    @property
    def required_steer_deg(self) -> Optional[float]:
        return (self.audit.get("turn") or {}).get("max_required_steer_deg")

    @property
    def min_radius_m(self) -> Optional[float]:
        return (self.audit.get("turn") or {}).get("min_radius_m")

    @property
    def min_clearance_m(self) -> Optional[float]:
        return self.audit.get("min_obstacle_clearance_m")

    @property
    def route_length_m(self) -> Optional[float]:
        return None if self.route is None else round(self.route.length_m, 4)

    def rank_key(self) -> tuple:
        """Transparent selection order over validated, executable candidates.

        Clearance first (lower risk), then steering demand, gear complexity,
        distance and segment count; family and id only break exact ties.
        """

        clearance = self.min_clearance_m
        steer = self.required_steer_deg
        return (
            0.0 if clearance is None else -float(clearance),
            0.0 if steer is None else float(steer),
            int(self.gear_transitions),
            0.0 if self.route is None else float(self.route.length_m),
            0 if self.route is None else len(self.route.segments),
            _FAMILY_ORDER.get(self.family, 7),
            self.candidate_id,
        )

    def to_metadata(self, *, include_points: bool = False) -> dict:
        route = self.route
        return {
            "candidate_id": self.candidate_id,
            "family": self.family,
            "status": self.status,
            "selected": self.selected,
            "reasons": list(self.reasons),
            "execution_supported": self.execution_supported,
            "directions": list(self.directions),
            "gear_transitions": int(self.gear_transitions),
            "route_id": None if route is None else route.route_id,
            "route_hash": None if route is None else route.route_hash,
            "route_source": None if route is None else route.source,
            "route_length_m": self.route_length_m,
            "segment_count": None if route is None else len(route.segments),
            "required_steer_deg": self.required_steer_deg,
            "min_radius_m": self.min_radius_m,
            "max_tangent_discontinuity_deg": self.audit.get(
                "max_tangent_discontinuity_deg"
            ),
            "max_curvature_m1": self.audit.get("max_curvature_m1"),
            "min_curvature_radius_m": self.audit.get(
                "min_curvature_radius_m"
            ),
            "curvature_variation_m1": self.audit.get(
                "curvature_variation_m1"
            ),
            "local_curvature_required_steer_deg": self.audit.get(
                "local_curvature_required_steer_deg"
            ),
            "planned_max_wall_penetration_m": self.audit.get(
                "planned_max_wall_penetration_m"
            ),
            "min_obstacle_clearance_m": self.min_clearance_m,
            "terminal_boundary_clearance_m": self.audit.get(
                "terminal_boundary_clearance_m"
            ),
            "terminal_footprint_inside_bay": self.audit.get(
                "terminal_footprint_inside_bay"
            ),
            "geometry_reasons": list(self.audit.get("reasons") or ()),
            "reachability": self.audit.get("reachability"),
            "scene_maneuver": self.audit.get("scene_maneuver"),
            "tracking_preview": self.audit.get("tracking_preview"),
            "parent_candidate_id": self.parent_candidate_id,
            "recovery_strategy": self.recovery_strategy,
            "rejection_evidence": self.rejection_evidence,
            "geometry_delta": self.geometry_delta,
            **(
                {
                    "points": [
                        [round(point[0], 6), round(point[1], 6)]
                        for point in route.points
                    ]
                }
                if include_points and route is not None
                else {}
            ),
        }


@dataclass(frozen=True)
class EntryCandidateSelection:
    """Generated candidates and the one selected production Entry route."""

    status: str
    candidates: tuple[EntryCandidate, ...]
    selected: Optional[EntryCandidate] = None
    reasons: tuple[str, ...] = ()
    alignment_replan_required: Optional[dict] = None
    obstacle_evidence_present: bool = False
    source: str = "vln.carla.entry_maneuvers"
    #: True only when the selected candidate reaches FEASIBLE_CLOSED_LOOP.
    #: A planning-selected route may still be actuator/closed-loop unproven.
    execution_ready: bool = False
    selected_reachability: Optional[dict] = None
    recovery: Optional[dict] = None

    def __post_init__(self) -> None:
        if self.status not in (
            ENTRY_SELECTION_SELECTED,
            ENTRY_SELECTION_INFEASIBLE,
            ENTRY_SELECTION_UNKNOWN,
        ):
            raise ValueError(f"unknown selection status {self.status!r}")
        if (self.status == ENTRY_SELECTION_SELECTED) != (
            self.selected is not None
        ):
            raise ValueError("only a SELECTED result carries a selected candidate")
        if self.status != ENTRY_SELECTION_SELECTED and not self.reasons:
            raise ValueError("an unselected result must carry a reason")

    def counts(self) -> dict:
        return {
            "generated": len(self.candidates),
            "validated": sum(
                1
                for item in self.candidates
                if item.status == ENTRY_CANDIDATE_VALIDATED
            ),
            "rejected": sum(
                1
                for item in self.candidates
                if item.status == ENTRY_CANDIDATE_REJECTED
            ),
            "unknown": sum(
                1
                for item in self.candidates
                if item.status == ENTRY_CANDIDATE_UNKNOWN
            ),
            "not_executable": sum(
                1
                for item in self.candidates
                if item.status == ENTRY_CANDIDATE_NOT_EXECUTABLE
            ),
        }

    def family_counts(self) -> dict:
        counts: dict[str, int] = {}
        for item in self.candidates:
            counts[item.family] = counts.get(item.family, 0) + 1
        return dict(sorted(counts.items()))

    def reachability_counts(self) -> dict:
        counts: dict[str, int] = {}
        for item in self.candidates:
            reachability = item.audit.get("reachability") or {}
            status = str(
                reachability.get("overall_reachability") or "MISSING"
            )
            counts[status] = counts.get(status, 0) + 1
        return dict(sorted(counts.items()))

    def execution_ready_count(self) -> int:
        count = 0
        for item in self.candidates:
            reachability = item.audit.get("reachability") or {}
            # Fail-closed: only the explicit boolean True counts.
            if reachability.get("execution_ready") is True and (
                reachability.get("overall_reachability")
                == STATUS_FEASIBLE_CLOSED_LOOP
            ):
                count += 1
        return count

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.entry_candidate_selection.v1",
            "status": self.status,
            "source": self.source,
            "obstacle_evidence_present": self.obstacle_evidence_present,
            "executable_directions": sorted(ENTRY_EXECUTABLE_DIRECTIONS),
            "counts": self.counts(),
            "family_counts": self.family_counts(),
            "reachability_counts": self.reachability_counts(),
            "execution_ready_count": self.execution_ready_count(),
            "selected_candidate_id": (
                None if self.selected is None else self.selected.candidate_id
            ),
            "selected": (
                None
                if self.selected is None
                else self.selected.to_metadata()
            ),
            "execution_ready": bool(self.execution_ready),
            "selected_reachability": self.selected_reachability,
            "reasons": list(self.reasons),
            "alignment_replan_required": self.alignment_replan_required,
            "recovery": self.recovery,
            "candidates": [item.to_metadata() for item in self.candidates],
        }


def _start_compatibility(
    route: EntryRoute, start_pose: Sequence[float]
) -> Optional[str]:
    """Can the stopped production Entry driver start on this route?

    The route must start at the measured pose and its first tangent must be
    close to the vehicle heading; otherwise the low-gain path tracker spends
    the first metres recovering lateral error and can cross the production
    route-deviation gate.
    """

    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    first = route.points[0]
    offset = math.hypot(
        first[0] - float(start_pose[0]), first[1] - float(start_pose[1])
    )
    if offset > 0.05 + 1e-9:
        return f"entry_route_start_offset:{offset:.3f}"
    second = route.points[1]
    tangent = math.atan2(second[1] - first[1], second[0] - first[0])
    heading_error_deg = abs(
        math.degrees(wrap_angle(tangent - float(start_pose[2])))
    )
    if heading_error_deg > ENTRY_MAX_START_HEADING_ERROR_DEG + 1e-9:
        return (
            "entry_route_start_heading_error:"
            f"{heading_error_deg:.3f}>{ENTRY_MAX_START_HEADING_ERROR_DEG:.1f}"
        )
    return None


def _planned_max_wall_penetration(route: EntryRoute) -> Optional[float]:
    """Deepest planned-pose wall penetration along the route (03A model).

    Returns ``None`` when the directional boundary model cannot classify the
    route (UNKNOWN); callers must not treat that as a pass. The planned pose
    is the route centreline plus its tangent, not a tracking prediction.
    """

    from vln.carla.bay_boundary import (
        entry_bay_boundary_for_route,
        evaluate_footprint_wall_penetration,
    )

    model = entry_bay_boundary_for_route(route)
    if model.fail_closed_reason is not None:
        return None
    deepest = 0.0
    steps = int(math.floor(route.length_m / 0.10)) + 1
    for index in range(steps + 1):
        s = min(route.length_m, index * 0.10)
        x, y = route.point_at_s(s)
        yaw = route.tangent_at_s(s)
        penetration = evaluate_footprint_wall_penetration(
            x, y, yaw, route.footprint, model
        )
        if penetration.reference_inside:
            deepest = max(deepest, penetration.depth_m)
    return round(float(deepest), 4)


def _geometry_delta(
    parent: Optional["EntryCandidate"], route: Optional[EntryRoute]
) -> Optional[dict]:
    """Measured geometric difference from the recovery parent."""

    if parent is None or route is None or parent.route is None:
        return None
    turn = route_geometry_audit(route).get("turn") or {}
    parent_reach = parent.audit.get("reachability") or {}
    steer = turn.get("max_required_steer_deg")
    parent_steer = parent_reach.get("required_steer_deg")
    radius = turn.get("min_radius_m")
    parent_radius = parent_reach.get("min_curvature_radius_m")
    length_delta = float(route.length_m) - float(parent.route.length_m)
    steer_delta = (
        None
        if steer is None or parent_steer is None
        else float(steer) - float(parent_steer)
    )
    radius_delta = (
        None
        if radius is None or parent_radius is None
        else float(radius) - float(parent_radius)
    )
    changed = route.route_hash != parent.route.route_hash
    substantive = changed and (
        abs(length_delta) > 0.05
        or (steer_delta is not None and abs(steer_delta) > 0.05)
        or (radius_delta is not None and abs(radius_delta) > 0.05)
    )
    return {
        "parent_route_hash": parent.route.route_hash,
        "route_hash": route.route_hash,
        "route_hash_changed": bool(changed),
        "length_delta_m": round(length_delta, 4),
        "required_steer_delta_deg": (
            None if steer_delta is None else round(steer_delta, 4)
        ),
        "min_radius_delta_m": (
            None if radius_delta is None else round(radius_delta, 4)
        ),
        "substantive": bool(substantive),
    }


def _candidate_from_route(
    *,
    candidate_id: str,
    family: str,
    route: EntryRoute,
    start_pose: Sequence[float],
    obstacle_evidence_present: bool,
    execution_supported: bool,
    directions: Sequence[str],
    gear_transitions: int,
    budget: Optional[EntryBudget] = None,
    scene_maneuver: Optional[dict] = None,
    parent_candidate: Optional["EntryCandidate"] = None,
    recovery_strategy: Optional[str] = None,
    rejection_evidence: Optional[dict] = None,
) -> EntryCandidate:
    audit = dict(route_geometry_audit(route))
    # A measured straight Entry has infinite radius, not a 0 m arc. The
    # existing hard guard requires a numeric minimum radius, so normalise only
    # routes explicitly declared straight by their measured descriptor.
    if route.geometry_status == "straight" and audit.get(
        "min_curvature_radius_m"
    ) is None:
        audit["min_curvature_radius_m"] = 1e9
        turn = dict(audit.get("turn") or {})
        if turn.get("min_radius_m") is None:
            turn["min_radius_m"] = 1e9
            audit["turn"] = turn
    audit["planned_max_wall_penetration_m"] = _planned_max_wall_penetration(route)
    # Layered actuator reachability is independent of the geometry audit: a
    # route can be geometrically valid and still be impossible for the frozen
    # 45 deg / +/-0.9 command law or unproven by the real response evidence.
    audit["reachability"] = evaluate_entry_reachability(route).to_metadata()
    if scene_maneuver is not None:
        audit["scene_maneuver"] = dict(scene_maneuver)
    reasons: list[str] = []
    start_reason = _start_compatibility(route, start_pose)
    if not obstacle_evidence_present:
        status = ENTRY_CANDIDATE_UNKNOWN
        reasons.append("clearance_evidence_missing")
    elif audit.get("min_obstacle_clearance_m") is None:
        status = ENTRY_CANDIDATE_UNKNOWN
        reasons.append("clearance_not_measured")
    elif not audit.get("ok"):
        status = ENTRY_CANDIDATE_REJECTED
        reasons.extend(str(item) for item in audit.get("reasons") or ())
    elif start_reason is not None:
        status = ENTRY_CANDIDATE_REJECTED
        reasons.append(start_reason)
    elif budget is not None and route.length_m > (
        float(budget.max_total_distance_m) + 1e-9
    ):
        status = ENTRY_CANDIDATE_REJECTED
        reasons.append(
            "route_length_exceeds_budget:"
            f"{route.length_m:.3f}>{budget.max_total_distance_m:.3f}"
        )
    elif (
        budget is not None
        and len(route.segments) > int(budget.effective_route_max_segments)
    ):
        status = ENTRY_CANDIDATE_REJECTED
        reasons.append(
            "route_segments_exceed_budget:"
            f"{len(route.segments)}>{budget.effective_route_max_segments}"
        )
    elif (
        audit.get("local_curvature_required_steer_deg") is not None
        and float(audit["local_curvature_required_steer_deg"])
        > math.degrees(MAX_STEER_EFF) + 1e-9
    ):
        status = ENTRY_CANDIDATE_REJECTED
        reasons.append(
            "local_curvature_required_steer_exceeds_limit:"
            f"{audit['local_curvature_required_steer_deg']}"
        )
    elif not execution_supported:
        status = ENTRY_CANDIDATE_NOT_EXECUTABLE
        reasons.append(
            "entry_direction_not_executable:" + "/".join(directions or ())
        )
    else:
        status = ENTRY_CANDIDATE_VALIDATED
    return EntryCandidate(
        candidate_id=candidate_id,
        family=family,
        status=status,
        reasons=tuple(reasons[:_MAX_CANDIDATE_REASONS]),
        execution_supported=bool(execution_supported),
        route=route,
        audit=audit,
        directions=tuple(directions),
        gear_transitions=int(gear_transitions),
        parent_candidate_id=(
            None if parent_candidate is None else parent_candidate.candidate_id
        ),
        recovery_strategy=recovery_strategy,
        rejection_evidence=rejection_evidence,
        geometry_delta=_geometry_delta(parent_candidate, route),
    )


def _arc_insertion_candidates(
    *,
    task_id: str,
    target: _RouteTarget,
    start_pose: tuple[float, float, float],
    production_points: Sequence[Sequence[float]],
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    obstacle_evidence_present: bool,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    max_insertions: int,
) -> list[EntryCandidate]:
    """Straight cut-in to a later point of the validated production arc.

    The first route point is the measured Ego pose; the straight connector
    enters the validated arc at sample ``j`` and the rest of the arc (plus the
    final straight) is executed unchanged. This is the family that fixes a
    connector/arc junction kink without inventing a new curve.
    """

    points = _dedupe(production_points)
    if len(points) < 3:
        return []
    entry = (float(entry_xy[0]), float(entry_xy[1]))
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    if (
        math.hypot(
            points[entry_index][0] - entry[0],
            points[entry_index][1] - entry[1],
        )
        > 0.05
    ):
        return []
    arc = points[entry_index:]
    if len(arc) < 3:
        return []
    indices = list(range(1, len(arc) - 1))
    if len(indices) > max_insertions:
        stride = math.ceil(len(indices) / max_insertions)
        indices = indices[::stride]
        if indices[-1] != len(arc) - 2:
            indices.append(len(arc) - 2)
    cumulative = cumulative_lengths(arc)
    candidates: list[EntryCandidate] = []
    for index in indices:
        arc_s = float(cumulative[index])
        path = [(float(start_pose[0]), float(start_pose[1]))]
        path.extend((float(x), float(y)) for x, y in arc[index:])
        route = build_entry_route_from_points(
            task_id=task_id,
            bay_id=target.bay_id,
            slot_node_id=target.slot_node_id,
            approach_node_id=target.approach_node_id,
            start_pose=start_pose,
            points=path,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=target.bay_polygon,
            footprint=target.footprint,
            obstacle_points=target.obstacle_points,
            tolerances=tolerances,
            budget=budget,
            source=(
                "scene-derived Entry maneuver ARC_INSERTION "
                f"s{arc_s:.2f} (cut-in onto the validated production arc)"
            ),
        )
        candidates.append(
            _candidate_from_route(
                candidate_id=f"ARC_INSERTION_s{arc_s:.2f}",
                family="ARC_INSERTION",
                route=route,
                start_pose=start_pose,
                obstacle_evidence_present=obstacle_evidence_present,
                execution_supported=True,
                directions=(DIRECTION_FORWARD,),
                gear_transitions=0,
                budget=budget,
            )
        )
    return candidates


def _scene_family_candidates(
    *,
    task_id: str,
    target: _RouteTarget,
    start_pose: tuple[float, float, float],
    production_points: Sequence[Sequence[float]],
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    obstacle_evidence_present: bool,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    wheelbase_m: float,
    max_steer_rad: float,
    max_maneuvers: int,
    include_reverse: bool,
    radius_factors: Sequence[float] = (1.1, 1.5),
) -> list[EntryCandidate]:
    # Lazy import: the scene maneuver family pulls in the north-W6 connector
    # modules, which import this Entry scene module transitively. Importing it
    # at module load would create a cycle; the family is only needed when a
    # caller actually generates candidates.
    from vln.carla.scene_entry_maneuvers import (
        EntryManeuverGeometry,
        build_entry_maneuver_route,
        derive_entry_maneuvers,
    )

    maneuvers = derive_entry_maneuvers(
        entry_start_pose=start_pose,
        terminal_pose=target_pose,
        terminal_heading_rad=target_heading_rad,
        bay_polygon=target.bay_polygon,
        entry_xy=entry_xy,
        wheelbase_m=wheelbase_m,
        max_steer_rad=max_steer_rad,
        production_points=(),
        max_route_length_m=budget.max_total_distance_m,
        radius_factors=tuple(radius_factors),
        max_maneuvers=max_maneuvers,
        include_reverse=bool(include_reverse),
    )
    candidates: list[EntryCandidate] = []
    for maneuver in maneuvers:
        if not isinstance(maneuver, EntryManeuverGeometry):
            continue
        directions = tuple(maneuver.motion_directions)
        execution_supported = all(
            direction in ENTRY_EXECUTABLE_DIRECTIONS for direction in directions
        )
        try:
            route, _audit = build_entry_maneuver_route(
                target,
                maneuver,
                task_id=task_id,
                tolerances=tolerances,
                budget=budget,
            )
        except (EntryGeometryError, TypeError, ValueError) as error:
            candidates.append(
                EntryCandidate(
                    candidate_id=maneuver.maneuver_id,
                    family=maneuver.strategy,
                    status=ENTRY_CANDIDATE_REJECTED,
                    reasons=(
                        f"entry_route_build_failed:"
                        f"{type(error).__name__}:{error}",
                    ),
                    execution_supported=execution_supported,
                    route=None,
                    audit={},
                    directions=directions,
                    gear_transitions=maneuver.gear_transitions,
                )
            )
            continue
        candidates.append(
            _candidate_from_route(
                candidate_id=maneuver.maneuver_id,
                family=maneuver.strategy,
                route=route,
                start_pose=start_pose,
                obstacle_evidence_present=obstacle_evidence_present,
                execution_supported=execution_supported,
                directions=directions,
                gear_transitions=maneuver.gear_transitions,
                budget=budget,
            )
        )
    return candidates


def _scene_reachable_candidates(
    *,
    task_id: str,
    target: _RouteTarget,
    start_pose: tuple[float, float, float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    obstacle_evidence_present: bool,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    wheelbase_m: float,
    max_steer_rad: float,
    max_maneuvers: int,
) -> list[EntryCandidate]:
    """CAP-16-02-03-01: radius-adaptive arcs, multi-arc and approach poses.

    The geometry (radius ladder, lead lengths, approach poses) is derived from
    the measured scene/vehicle inputs inside
    :mod:`vln.carla.entry_maneuver_extension`; every generated polyline is then
    built with the production route builder and audited by the existing route
    audit and layered reachability.  Nothing here widens a limit.
    """

    from vln.carla.entry_maneuver_extension import generate_scene_maneuvers
    from vln.carla.route_control import STEER_COMMAND_LIMIT

    maneuvers = generate_scene_maneuvers(
        start_pose=start_pose,
        target_pose=target_pose,
        target_heading_rad=target_heading_rad,
        bay_polygon=target.bay_polygon,
        footprint=target.footprint,
        obstacle_points=target.obstacle_points,
        wheelbase_m=float(wheelbase_m),
        max_steer_rad=float(max_steer_rad),
        command_limit=float(STEER_COMMAND_LIMIT),
        max_total_length_m=float(budget.max_total_distance_m),
        max_maneuvers=int(max_maneuvers),
    )
    candidates: list[EntryCandidate] = []
    for maneuver in maneuvers:
        try:
            route = build_entry_route_from_points(
                task_id=task_id,
                bay_id=target.bay_id,
                slot_node_id=target.slot_node_id,
                approach_node_id=target.approach_node_id,
                start_pose=start_pose,
                points=maneuver.points,
                target_pose=target_pose,
                target_heading_rad=target_heading_rad,
                bay_polygon=target.bay_polygon,
                footprint=target.footprint,
                obstacle_points=target.obstacle_points,
                tolerances=tolerances,
                budget=budget,
                source=(
                    f"scene-derived reachable Entry maneuver "
                    f"{maneuver.maneuver_id} ({maneuver.family})"
                ),
            )
        except (EntryGeometryError, TypeError, ValueError) as error:
            candidates.append(
                EntryCandidate(
                    candidate_id=maneuver.maneuver_id,
                    family=maneuver.family,
                    status=ENTRY_CANDIDATE_REJECTED,
                    reasons=(
                        f"entry_route_build_failed:"
                        f"{type(error).__name__}:{error}",
                    ),
                    execution_supported=True,
                    route=None,
                    audit={"scene_maneuver": maneuver.to_metadata()},
                    directions=(DIRECTION_FORWARD,),
                    gear_transitions=0,
                )
            )
            continue
        candidates.append(
            _candidate_from_route(
                candidate_id=maneuver.maneuver_id,
                family=maneuver.family,
                route=route,
                start_pose=start_pose,
                obstacle_evidence_present=obstacle_evidence_present,
                execution_supported=True,
                directions=(DIRECTION_FORWARD,),
                gear_transitions=0,
                budget=budget,
                scene_maneuver=maneuver.to_metadata(),
            )
        )
    return candidates


def _budget_rejected_recovery_candidate(
    *,
    candidate_id: str,
    strategy: str,
    evidence: EntryRecoveryEvidence,
    parent: EntryCandidate,
    path_length_m: float,
    budget: EntryBudget,
) -> EntryCandidate:
    """Record the production budget rejection without later validators.

    The total-distance budget is an independent hard production constraint.
    A route already above it can never be selected, so the expensive clearance
    sweep is not run; the reason and geometry delta stay fully traceable.
    """

    parent_length = 0.0 if parent.route is None else parent.route.length_m
    if strategy == RECOVERY_COMMAND_CLAMP:
        target_steer = evidence.command_target_steer_deg
    elif strategy == RECOVERY_OBSERVED_RESPONSE:
        target_steer = evidence.observed_target_steer_deg
    else:
        target_steer = evidence.target_steer_deg
    radius_m = float(WHEELBASE) / math.tan(
        math.radians(float(target_steer or math.degrees(MAX_STEER_EFF)))
    )
    required_steer_deg = math.degrees(math.atan(float(WHEELBASE) / radius_m))
    required_command = required_steer_deg / float(
        math.degrees(MAX_STEER_EFF)
    )
    return EntryCandidate(
        candidate_id=candidate_id,
        family="RECOVERY_DUBINS",
        status=ENTRY_CANDIDATE_REJECTED,
        reasons=(
            "route_length_exceeds_budget:"
            f"{path_length_m:.3f}>{float(budget.max_total_distance_m):.3f}",
        ),
        execution_supported=True,
        route=None,
        audit={
            "budget_precheck": {
                "path_length_m": round(path_length_m, 4),
                "max_total_distance_m": float(budget.max_total_distance_m),
                "validator": "vln.parking.entry.EntryBudget",
            },
            "turn": {
                "wheelbase_m": float(WHEELBASE),
                "max_steer_deg": float(math.degrees(MAX_STEER_EFF)),
                "min_radius_m": round(radius_m, 4),
                "max_required_steer_deg": round(required_steer_deg, 4),
            },
            "max_curvature_m1": round(1.0 / radius_m, 6),
            "min_curvature_radius_m": round(radius_m, 4),
            "curvature_variation_m1": None,
            "min_obstacle_clearance_m": None,
            "swept_path_clearance": {
                "status": "NOT_EVALUATED_BUDGET_REJECTED",
                "reason": "route length already exceeds the production budget",
            },
            "reachability": {
                "required_steer_deg": round(required_steer_deg, 4),
                "required_command": round(required_command, 5),
                "min_curvature_radius_m": round(radius_m, 4),
                "overall_reachability": STATUS_INFEASIBLE,
                "execution_ready": False,
                "reasons": [
                    "route_length_exceeds_budget:"
                    f"{path_length_m:.3f}>"
                    f"{float(budget.max_total_distance_m):.3f}"
                ],
            },
        },
        directions=(DIRECTION_FORWARD,),
        gear_transitions=0,
        parent_candidate_id=parent.candidate_id,
        recovery_strategy=strategy,
        rejection_evidence=evidence.to_metadata(),
        geometry_delta={
            "parent_route_hash": (
                None if parent.route is None else parent.route.route_hash
            ),
            "route_hash": None,
            "route_hash_changed": True,
            "length_delta_m": round(path_length_m - parent_length, 4),
            "required_steer_delta_deg": None,
            "min_radius_delta_m": None,
            "substantive": True,
            "budget_precheck_only": True,
        },
    )


def _evidence_conditioned_candidates(
    *,
    task_id: str,
    target: _RouteTarget,
    start_pose: tuple[float, float, float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    obstacle_evidence_present: bool,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    evidence: EntryRecoveryEvidence,
    parent: EntryCandidate,
) -> list[EntryCandidate]:
    """Generate larger-radius geometry from the real rejection evidence.

    This is the production recovery round. It does not accept anything: every
    route is built with the production builder and re-audited by the existing
    geometry/reachability/clearance validators in ``_candidate_from_route``.
    """

    if not evidence.valid or evidence.target_radius_m is None:
        return []
    from vln.carla.entry_maneuver_extension import sample_primitives_points
    from vln.carla.north_w6_alternative_connector import dubins_candidate
    from vln.carla.north_w6_connector_search import Pose2D

    r_min = float(WHEELBASE) / math.tan(float(MAX_STEER_EFF))
    groups: list[tuple[str, float]] = []
    if (
        RECOVERY_COMMAND_CLAMP in evidence.strategies
        and evidence.command_target_radius_m is not None
    ):
        groups.append(
            (RECOVERY_COMMAND_CLAMP, float(evidence.command_target_radius_m))
        )
    if (
        RECOVERY_OBSERVED_RESPONSE in evidence.strategies
        and evidence.observed_target_radius_m is not None
    ):
        groups.append(
            (
                RECOVERY_OBSERVED_RESPONSE,
                float(evidence.observed_target_radius_m),
            )
        )
    if not groups and evidence.target_radius_m is not None:
        groups.append(
            ("+".join(evidence.strategies), float(evidence.target_radius_m))
        )
    start = Pose2D(float(start_pose[0]), float(start_pose[1]), float(start_pose[2]))
    target_pose_2d = Pose2D(
        float(target_pose[0]), float(target_pose[1]), float(target_heading_rad)
    )
    candidates: list[EntryCandidate] = []
    seen_ids: set[str] = set()
    for group_strategy, raw_base in groups:
        base = max(float(raw_base), r_min * 1.02)
        cap = max(base, min(
            float(budget.max_total_distance_m),
            base * 1.25,
        ))
        radii = sorted(
            {
                round(base * factor, 4)
                for factor in (1.0, 1.10, 1.25)
                if base * factor <= cap + 1e-6
            }
        )
        for radius in radii:
            for word in RECOVERY_DUBINS_WORDS:
                maneuver = dubins_candidate(
                    start, target_pose_2d, radius, word
                )
                if maneuver is None:
                    continue
                candidate_id = (
                    f"RECOVERY_{group_strategy}_DUBINS_{word}_R{radius:.3f}"
                )
                if candidate_id in seen_ids:
                    continue
                seen_ids.add(candidate_id)
                if maneuver.path_length_m > float(
                    budget.max_total_distance_m
                ) + 1e-6:
                    candidates.append(
                        _budget_rejected_recovery_candidate(
                            candidate_id=candidate_id,
                            strategy=group_strategy,
                            evidence=evidence,
                            parent=parent,
                            path_length_m=float(maneuver.path_length_m),
                            budget=budget,
                        )
                    )
                    continue
                points = sample_primitives_points(maneuver.primitives)
                try:
                    route = build_entry_route_from_points(
                        task_id=task_id,
                        bay_id=target.bay_id,
                        slot_node_id=target.slot_node_id,
                        approach_node_id=target.approach_node_id,
                        start_pose=start_pose,
                        points=points,
                        target_pose=target_pose,
                        target_heading_rad=target_heading_rad,
                        bay_polygon=target.bay_polygon,
                        footprint=target.footprint,
                        obstacle_points=target.obstacle_points,
                        tolerances=tolerances,
                        budget=budget,
                        source=(
                            "evidence-conditioned Entry recovery "
                            f"{group_strategy} Dubins {word} R{radius:.3f}"
                        ),
                    )
                except (EntryGeometryError, TypeError, ValueError):
                    continue
                if (
                    parent.route is not None
                    and route.route_hash == parent.route.route_hash
                ):
                    continue
                candidates.append(
                    _candidate_from_route(
                        candidate_id=candidate_id,
                        family="RECOVERY_DUBINS",
                        route=route,
                        start_pose=start_pose,
                        obstacle_evidence_present=obstacle_evidence_present,
                        execution_supported=True,
                        directions=(DIRECTION_FORWARD,),
                        gear_transitions=0,
                        budget=budget,
                        parent_candidate=parent,
                        recovery_strategy=group_strategy,
                        rejection_evidence=evidence.to_metadata(),
                    )
                )
    return candidates


def generate_entry_candidates(
    *,
    task_id: str,
    start_pose: Sequence[float],
    production_route: EntryRoute,
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    max_insertions: int = MAX_ARC_INSERTIONS,
    max_tangent_insertions: int = MAX_TANGENT_INSERTIONS,
    max_scene_maneuvers: int = 120,
    include_reverse: bool = True,
    include_tangent: bool = True,
    include_scene_reachable: Optional[bool] = None,
    max_reachable_maneuvers: int = 160,
    radius_factors: Sequence[float] = (1.1, 1.5),
) -> tuple[EntryCandidate, ...]:
    """Generate the bounded, deterministic Entry candidate family."""

    if not isinstance(production_route, EntryRoute):
        raise TypeError("production_route must be an EntryRoute")
    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    start = tuple(_finite(value, "start_pose") for value in start_pose)
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    obstacle_evidence_present = bool(tuple(obstacle_points))
    target = _RouteTarget(
        bay_id=production_route.bay_id,
        slot_node_id=production_route.slot_node_id,
        approach_node_id=production_route.approach_node_id,
        bay_polygon=tuple(
            (float(point[0]), float(point[1])) for point in bay_polygon
        ),
        footprint=footprint,
        obstacle_points=tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        ),
    )
    candidates: list[EntryCandidate] = []
    # 1. The existing validated production route is always candidate zero, so
    #    a feasible production route can never be replaced by an alternative.
    candidates.append(
        _candidate_from_route(
            candidate_id=MANEUVER_PRODUCTION_ROUTE,
            family=MANEUVER_PRODUCTION_ROUTE,
            route=production_route,
            start_pose=start,
            obstacle_evidence_present=obstacle_evidence_present,
            execution_supported=True,
            directions=(DIRECTION_FORWARD,),
            gear_transitions=0,
            budget=budget,
        )
    )
    # 2. Straight cut-in to a later sample of the validated production arc.
    candidates.extend(
        _arc_insertion_candidates(
            task_id=task_id,
            target=target,
            start_pose=start,
            production_points=production_route.points,
            entry_xy=entry_xy,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            obstacle_evidence_present=obstacle_evidence_present,
            tolerances=tolerances,
            budget=budget,
            max_insertions=max_insertions,
        )
    )
    # 3. Heading lead-in + smooth connector onto the validated arc. This is
    #    generated only when the cheap production/straight families did not
    #    already yield a trackable candidate (the selector stages the call).
    if include_tangent:
        candidates.extend(
            _tangent_insertion_candidates(
                task_id=task_id,
                target=target,
                start_pose=start,
                production_points=production_route.points,
                entry_xy=entry_xy,
                target_pose=target_pose,
                target_heading_rad=target_heading_rad,
                obstacle_evidence_present=obstacle_evidence_present,
                tolerances=tolerances,
                budget=budget,
                max_insertions=max_tangent_insertions,
            )
        )
    # 4. The existing scene-derived forward/reverse maneuver family.
    if max_scene_maneuvers > 0:
        candidates.extend(
            _scene_family_candidates(
                task_id=task_id,
                target=target,
                start_pose=start,
                production_points=production_route.points,
                entry_xy=entry_xy,
                target_pose=target_pose,
                target_heading_rad=target_heading_rad,
                obstacle_evidence_present=obstacle_evidence_present,
                tolerances=tolerances,
                budget=budget,
                wheelbase_m=float(wheelbase_m),
                max_steer_rad=float(max_steer_rad),
                max_maneuvers=int(max_scene_maneuvers),
                include_reverse=bool(include_reverse),
                radius_factors=tuple(radius_factors),
            )
        )
    # 5. Radius-adaptive arcs, multi-arc S-curves, extended lead-ins and
    #    alternative approach poses, all derived from the measured scene and
    #    vehicle limits. Defaults on only for the full (stage-2) search so the
    #    bounded Alignment replan probe stays cheap.
    generate_reachable = (
        bool(max_scene_maneuvers > 0)
        if include_scene_reachable is None
        else bool(include_scene_reachable)
    )
    # Without clearance evidence every candidate is UNKNOWN regardless of
    # geometry, so extra families cannot change the outcome; skip them to keep
    # the no-evidence path cheap.
    if include_scene_reachable is None and not obstacle_evidence_present:
        generate_reachable = False
    if generate_reachable:
        candidates.extend(
            _scene_reachable_candidates(
                task_id=task_id,
                target=target,
                start_pose=start,
                target_pose=target_pose,
                target_heading_rad=target_heading_rad,
                obstacle_evidence_present=obstacle_evidence_present,
                tolerances=tolerances,
                budget=budget,
                wheelbase_m=float(wheelbase_m),
                max_steer_rad=float(max_steer_rad),
                max_maneuvers=int(max_reachable_maneuvers),
            )
        )
    return tuple(candidates)


def _alignment_replan_requirement(
    *,
    task_id: str,
    current_pose: Sequence[float],
    alignment_target: Any,
    production_route: EntryRoute,
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    wheelbase_m: float,
    max_steer_rad: float,
    max_insertions: int,
    max_poses: int,
) -> Optional[dict]:
    """Bounded search for an Alignment terminal pose with a feasible Entry.

    This is evidence only. It never moves the vehicle and never changes the
    Alignment result; the caller must treat it as a replanning requirement.

    The search uses the measured Alignment reference/region and this planner's
    own candidate family, so a suggested pose is one that actually yields a
    validated, executable Entry route.
    """

    reference = getattr(alignment_target, "reference_xy", None)
    heading = getattr(alignment_target, "reference_heading_rad", None)
    if reference is None or heading is None:
        return None
    reference = (float(reference[0]), float(reference[1]))
    heading = float(heading)
    points = _dedupe(production_route.points)
    entry = (float(entry_xy[0]), float(entry_xy[1]))
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    arc = points[entry_index:]
    if len(arc) < 3:
        return None
    tol = getattr(alignment_target, "tolerances", None)
    lateral_limit = float(getattr(tol, "lateral_m", 0.15))
    heading_limit = float(getattr(tol, "heading_deg", 2.0))
    # Lateral offsets within the measured acceptance, and longitudinal
    # positions from the staging line up-route (where run-04 was feasible).
    lateral_offsets = [
        -lateral_limit,
        -0.5 * lateral_limit,
        0.0,
        0.5 * lateral_limit,
        lateral_limit,
    ]
    longitudinal_offsets = [0.0, 0.05, 0.10, 0.15, 0.20]
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    feasible: list[dict] = []
    checked = 0
    for longitudinal in longitudinal_offsets:
        for lateral in lateral_offsets:
            if checked >= max_poses:
                break
            # Positive lateral is left of the heading. Positive longitudinal
            # moves up-route (opposite the target heading).
            x = (
                reference[0]
                + left[0] * lateral
                - forward[0] * longitudinal
            )
            y = (
                reference[1]
                + left[1] * lateral
                - forward[1] * longitudinal
            )
            pose = (x, y, heading)
            checked += 1
            try:
                pose_production = build_entry_route_from_points(
                    task_id=task_id,
                    bay_id=production_route.bay_id,
                    slot_node_id=production_route.slot_node_id,
                    approach_node_id=production_route.approach_node_id,
                    start_pose=pose,
                    points=[(x, y), *arc],
                    target_pose=target_pose,
                    target_heading_rad=target_heading_rad,
                    bay_polygon=bay_polygon,
                    footprint=footprint,
                    obstacle_points=obstacle_points,
                    tolerances=tolerances,
                    budget=budget,
                    source=(
                        "production Entry route re-evaluated at an Alignment "
                        "replan candidate pose"
                    ),
                )
                candidates = generate_entry_candidates(
                    task_id=task_id,
                    start_pose=pose,
                    production_route=pose_production,
                    entry_xy=entry_xy,
                    target_pose=target_pose,
                    target_heading_rad=target_heading_rad,
                    bay_polygon=bay_polygon,
                    footprint=footprint,
                    obstacle_points=obstacle_points,
                    tolerances=tolerances,
                    budget=budget,
                    wheelbase_m=wheelbase_m,
                    max_steer_rad=max_steer_rad,
                    max_insertions=max(4, min(int(max_insertions), 16)),
                    max_tangent_insertions=12,
                    max_scene_maneuvers=0,
                    include_reverse=False,
                )
            except (EntryGeometryError, TypeError, ValueError):
                continue
            selected = _select(
                candidates,
                start_pose=pose,
                tolerances=tolerances,
                budget=budget,
                prefer_execution_ready=True,
            )
            if selected.status != ENTRY_SELECTION_SELECTED:
                continue
            if (
                selected.selected.required_command is not None
                and selected.selected.required_command
                > STEER_COMMAND_LIMIT + 1e-9
            ):
                continue
            feasible.append(
                {
                    "pose": {
                        "x": round(x, 4),
                        "y": round(y, 4),
                        "yaw_deg": round(math.degrees(heading), 4),
                    },
                    "lateral_offset_m": round(lateral, 4),
                    "up_route_offset_m": round(longitudinal, 4),
                    "candidate_id": selected.selected.candidate_id,
                    "required_steer_deg": selected.selected.required_steer_deg,
                    "min_obstacle_clearance_m": (
                        selected.selected.min_clearance_m
                    ),
                    "distance_from_current_m": round(
                        math.hypot(
                            x - float(current_pose[0]),
                            y - float(current_pose[1]),
                        ),
                        4,
                    ),
                }
            )
        if checked >= max_poses:
            break
    if not feasible:
        return {
            "required": True,
            "reason": "no_feasible_alignment_terminal_pose_found",
            "current_pose": {
                "x": round(float(current_pose[0]), 4),
                "y": round(float(current_pose[1]), 4),
                "yaw_deg": round(math.degrees(float(current_pose[2])), 4),
            },
            "checked_pose_count": checked,
            "heading_tolerance_deg": heading_limit,
            "lateral_tolerance_m": lateral_limit,
            "examples": [],
        }
    feasible.sort(key=lambda item: item["distance_from_current_m"])
    best = feasible[0]
    return {
        "required": True,
        "reason": "entry_requires_a_different_alignment_terminal_pose",
        "current_pose": {
            "x": round(float(current_pose[0]), 4),
            "y": round(float(current_pose[1]), 4),
            "yaw_deg": round(math.degrees(float(current_pose[2])), 4),
        },
        "suggested_pose": best["pose"],
        "suggested_candidate_id": best["candidate_id"],
        "suggested_required_steer_deg": best["required_steer_deg"],
        "suggested_min_obstacle_clearance_m": best[
            "min_obstacle_clearance_m"
        ],
        "delta_from_current_m": best["distance_from_current_m"],
        "checked_pose_count": checked,
        "feasible_pose_count": len(feasible),
        "heading_tolerance_deg": heading_limit,
        "lateral_tolerance_m": lateral_limit,
        "examples": feasible[:5],
        "note": (
            "evidence only: the Ego pose is unchanged; apply this by replanning "
            "the Alignment terminal pose through the existing production chain"
        ),
    }




ENTRY_STAGING_SEARCH_SCHEMA = "vln.carla.entry_staging_search.v1"

#: Explicit per-pose dispositions for staging discovery diagnostics.
STAGING_DISPOSITION_NOT_GENERATED = "NOT_GENERATED"
STAGING_DISPOSITION_OUTSIDE_SEARCH_DOMAIN = "OUTSIDE_SEARCH_DOMAIN"
STAGING_DISPOSITION_ORDERED_AFTER_BUDGET = "ORDERED_AFTER_BUDGET"
STAGING_DISPOSITION_DUPLICATE = "DUPLICATE"
STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED = "ENTRY_SELECTOR_REJECTED"
STAGING_DISPOSITION_ENTRY_SELECTOR_ACCEPTED = "ENTRY_SELECTOR_ACCEPTED"
STAGING_DISPOSITION_JOINT_QUALIFICATION_REJECTED = "JOINT_QUALIFICATION_REJECTED"
STAGING_DISPOSITION_SELECTED = "SELECTED"

#: Bounded production scene-reachable family probe used only to order the
#: broad-phase staging search. It never authorizes a pose: the authoritative
#: production Entry selector is still invoked for every selected pose.
DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS = 16

PRODUCTION_ENTRY_QUALIFICATION_SCHEMA = (
    "vln.carla.production_entry_qualification.v1"
)


@dataclass(frozen=True)
class ProductionEntryQualification:
    """Verdict of the *same* production selector the Entry stage executes.

    A staging pose is only Entry-compatible when this selector, from that pose
    and with the live closed-loop evidence, returns a selected route that
    passes the production start-compatibility, tracking-preview, clearance and
    closed-loop reachability gates. A separate candidate family or a missing
    preview is never accepted as evidence.
    """

    ok: bool
    reasons: tuple[str, ...]
    pose: tuple[float, float, float]
    route: Optional[EntryRoute] = None
    audit: dict = field(default_factory=dict)
    selected: Optional[dict] = None
    candidate_id: Optional[str] = None
    family: Optional[str] = None
    required_steer_deg: Optional[float] = None
    required_command: Optional[float] = None
    support_envelope_deg: Optional[float] = None
    overall_reachability: Optional[str] = None
    execution_ready: bool = False
    min_obstacle_clearance_m: Optional[float] = None
    route_length_m: Optional[float] = None
    start_offset_m: Optional[float] = None
    start_heading_error_deg: Optional[float] = None
    tracking_preview: Optional[dict] = None
    margins: dict = field(default_factory=dict)
    selector_source: str = ""

    def to_metadata(self) -> dict:
        return {
            "schema": PRODUCTION_ENTRY_QUALIFICATION_SCHEMA,
            "ok": bool(self.ok),
            "reasons": list(self.reasons),
            "selector_source": self.selector_source,
            "pose": {
                "x": round(self.pose[0], 6),
                "y": round(self.pose[1], 6),
                "yaw_deg": round(math.degrees(self.pose[2]), 6),
            },
            "candidate_id": self.candidate_id,
            "family": self.family,
            "route_hash": None if self.route is None else self.route.route_hash,
            "route_length_m": self.route_length_m,
            "required_steer_deg": self.required_steer_deg,
            "required_command": self.required_command,
            "support_envelope_deg": self.support_envelope_deg,
            "overall_reachability": self.overall_reachability,
            "execution_ready": bool(self.execution_ready),
            "min_obstacle_clearance_m": self.min_obstacle_clearance_m,
            "start_offset_m": self.start_offset_m,
            "start_heading_error_deg": self.start_heading_error_deg,
            "tracking_preview": self.tracking_preview,
            "margins": dict(self.margins),
        }


def qualify_production_entry_route(
    *,
    task_id: str,
    start_pose: Sequence[float],
    entry_route_selector: Callable[..., tuple[EntryRoute, Mapping[str, Any]]],
    obstacle_points: Sequence[Sequence[float]] = (),
    closed_loop_evidence: Any = None,
    evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    require_tracking_preview: bool = True,
    include_alignment_replan: bool = False,
    selector_source: str = "",
) -> ProductionEntryQualification:
    """Qualify one pose with the production Entry selector.

    ``entry_route_selector`` is the same callable the Entry stage uses
    (``ENTRY_ROUTE_SELECTORS`` / ``select_profile_entry_route``). The selected
    route, not a separately generated candidate, is what must pass.
    """

    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    pose = (
        float(start_pose[0]),
        float(start_pose[1]),
        float(start_pose[2]),
    )
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    obstacles = tuple(
        (float(point[0]), float(point[1])) for point in obstacle_points
    )
    try:
        route, raw_audit = entry_route_selector(
            task_id=task_id,
            actual_pose=pose,
            obstacle_points=obstacles,
            tolerances=tolerances,
            budget=budget,
            recover_from_rejection=True,
            recovery_closed_loop_evidence=closed_loop_evidence,
            recovery_evidence_expectation=evidence_expectation,
            include_alignment_replan=bool(include_alignment_replan),
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return ProductionEntryQualification(
            ok=False,
            reasons=(f"production_selector_error:{type(error).__name__}:{error}",),
            pose=pose,
            selector_source=selector_source,
        )
    audit = dict(raw_audit) if isinstance(raw_audit, Mapping) else {}
    selection = audit.get("candidate_selection")
    selection = selection if isinstance(selection, Mapping) else {}
    selected = selection.get("selected")
    selected = selected if isinstance(selected, Mapping) else {}
    selection_status = selection.get("status")
    reachability = audit.get("reachability")
    reachability = reachability if isinstance(reachability, Mapping) else {}
    turn = audit.get("turn")
    turn = turn if isinstance(turn, Mapping) else {}
    preview = audit.get("tracking_preview")
    preview = preview if isinstance(preview, Mapping) else None

    reasons: list[str] = []
    if route is None:
        reasons.append("production_route_missing")
    if selection_status != ENTRY_SELECTION_SELECTED or not selected:
        reasons.append(f"production_selector_not_selected:{selection_status}")
        reasons.extend(
            str(item) for item in (selection.get("reasons") or ())[:6]
        )
    if audit.get("ok") is not True:
        reasons.append("production_route_audit_not_ok")
        reasons.extend(str(item) for item in (audit.get("reasons") or ())[:6])
    execution_ready = audit.get("execution_ready") is True
    if not execution_ready:
        reasons.append("production_route_not_execution_ready")
        reasons.extend(
            str(item)
            for item in (
                audit.get("execution_reasons")
                or reachability.get("reasons")
                or ()
            )[:6]
        )
    overall = reachability.get("overall_reachability")
    if overall != STATUS_FEASIBLE_CLOSED_LOOP:
        reasons.append(f"production_reachability:{overall}")
    start_offset_m: Optional[float] = None
    start_heading_error_deg: Optional[float] = None
    if route is not None and len(route.points) >= 2:
        first = route.points[0]
        start_offset_m = math.hypot(
            first[0] - pose[0], first[1] - pose[1]
        )
        tangent = math.atan2(
            route.points[1][1] - first[1],
            route.points[1][0] - first[0],
        )
        start_heading_error_deg = abs(
            math.degrees(wrap_angle(tangent - pose[2]))
        )
        start_reason = _start_compatibility(route, pose)
        if start_reason is not None:
            reasons.append(start_reason)
    else:
        reasons.append("production_route_points_missing")
    clearance = audit.get("min_obstacle_clearance_m")
    if clearance is None:
        reasons.append("production_clearance_not_measured")
    elif float(clearance) < tolerances.obstacle_clearance_m - 1e-9:
        reasons.append(
            "production_clearance:"
            f"{clearance}<{tolerances.obstacle_clearance_m}"
        )
    if audit.get("terminal_footprint_inside_bay") is False:
        reasons.append("production_terminal_footprint_outside_bay")
    if int(audit.get("corridor_violations") or 0) > 0:
        reasons.append(
            f"production_corridor_violations:{audit.get('corridor_violations')}"
        )
    if require_tracking_preview and preview is None:
        reasons.append("tracking_preview_missing")
    if preview is not None:
        if preview.get("ok") is not True:
            reasons.append(
                "tracking_preview_not_trackable:"
                f"max_cross={preview.get('max_cross_track_m')},"
                f"reached={preview.get('reached_route_end')}"
            )
        if route is not None:
            reasons.extend(
                preview_hard_reasons_from_audit(
                    route, audit, preview, tolerances
                )
            )

    margins: dict = {}
    if preview is not None:
        preview_clearance = preview.get("min_obstacle_clearance_m")
        if preview_clearance is not None:
            margins["preview_clearance_margin_m"] = round(
                float(preview_clearance) - tolerances.obstacle_clearance_m, 6
            )
        cross = preview.get("max_cross_track_m")
        if cross is not None:
            margins["preview_cross_track_margin_m"] = round(
                tolerances.route_deviation_m - float(cross), 6
            )
    if clearance is not None:
        margins["route_clearance_margin_m"] = round(
            float(clearance) - tolerances.obstacle_clearance_m, 6
        )
    if start_heading_error_deg is not None:
        margins["start_heading_margin_deg"] = round(
            ENTRY_MAX_START_HEADING_ERROR_DEG - start_heading_error_deg, 6
        )
    if start_offset_m is not None:
        margins["start_offset_margin_m"] = round(0.05 - start_offset_m, 6)
    required_steer = turn.get("max_required_steer_deg")
    if required_steer is not None:
        margins["steer_margin_deg"] = round(
            math.degrees(MAX_STEER_EFF) - float(required_steer), 6
        )
    support = reachability.get("support_envelope_deg")
    if support is not None and required_steer is not None:
        margins["support_margin_deg"] = round(
            float(support) - float(required_steer), 6
        )

    return ProductionEntryQualification(
        ok=not reasons,
        reasons=tuple(dict.fromkeys(reasons)),
        pose=pose,
        route=route,
        audit=audit,
        selected=selected or None,
        candidate_id=(
            None
            if selected.get("candidate_id") is None
            else str(selected.get("candidate_id"))
        ),
        family=(
            None
            if selected.get("family") is None
            else str(selected.get("family"))
        ),
        required_steer_deg=(
            None if required_steer is None else float(required_steer)
        ),
        required_command=reachability.get("required_command"),
        support_envelope_deg=support,
        overall_reachability=overall,
        execution_ready=execution_ready,
        min_obstacle_clearance_m=(
            None if clearance is None else float(clearance)
        ),
        route_length_m=(
            None if route is None else round(float(route.length_m), 6)
        ),
        start_offset_m=(
            None if start_offset_m is None else round(start_offset_m, 6)
        ),
        start_heading_error_deg=(
            None
            if start_heading_error_deg is None
            else round(start_heading_error_deg, 6)
        ),
        tracking_preview=dict(preview) if preview is not None else None,
        margins=margins,
        selector_source=selector_source,
    )


def _screen_staging_pose(
    *,
    task_id: str,
    pose: tuple[float, float, float],
    production_route: EntryRoute,
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    closed_loop_evidence: Any,
    validity: SteeringEvidenceValidity,
    max_scene_maneuvers: int,
    max_reachable_maneuvers: int,
    require_tracking_preview: bool,
) -> dict:
    """Broad-phase screen only; it never authorizes a pose.

    The screen returns a priority assessment for the authoritative selector.
    A missing cheap candidate is not a final rejection: the production
    selector's Stage-2 evidence-conditioned recovery family may still produce
    an executable route.
    """

    x, y, yaw = pose
    points = _dedupe(production_route.points)
    entry = (float(entry_xy[0]), float(entry_xy[1]))
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    arc = points[entry_index:]
    reasons: list[str] = []
    try:
        pose_production = build_entry_route_from_points(
            task_id=task_id,
            bay_id=production_route.bay_id,
            slot_node_id=production_route.slot_node_id,
            approach_node_id=production_route.approach_node_id,
            start_pose=pose,
            points=[(x, y), *arc],
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
            source="Entry staging-pose broad-phase screen",
        )
        candidates = generate_entry_candidates(
            task_id=task_id,
            start_pose=pose,
            production_route=pose_production,
            entry_xy=entry_xy,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
            max_insertions=8,
            max_scene_maneuvers=max_scene_maneuvers,
            max_reachable_maneuvers=max_reachable_maneuvers,
            include_reverse=True,
            # The cheap screen is a priority probe only. The authoritative
            # selector regenerates tangent/scene/reachable/recovery families.
            include_tangent=False,
            include_scene_reachable=bool(max_reachable_maneuvers > 0),
            radius_factors=(1.1, 1.5, 2.0, 2.5),
        )
    except (EntryGeometryError, TypeError, ValueError) as error:
        return {
            "generation_error": f"{type(error).__name__}:{error}",
            "validated_count": 0,
            "ready": False,
            "best": None,
            "gap": None,
            "reasons": [f"candidate_generation:{type(error).__name__}"],
        }

    validated_count = 0
    gap: Optional[dict] = None
    best: Optional[dict] = None
    best_key: Optional[tuple] = None
    for candidate in candidates:
        if (
            candidate.route is None
            or candidate.status != ENTRY_CANDIDATE_VALIDATED
        ):
            continue
        validated_count += 1
        audit = candidate.audit or {}
        clearance = audit.get("min_obstacle_clearance_m")
        if clearance is None or float(clearance) < (
            tolerances.obstacle_clearance_m - 1e-9
        ):
            reasons.append(
                f"{candidate.candidate_id}:clearance:{clearance}"
            )
            continue
        if audit.get("terminal_footprint_inside_bay") is False:
            reasons.append(f"{candidate.candidate_id}:terminal_outside_bay")
            continue
        if int(audit.get("corridor_violations") or 0) > 0:
            reasons.append(
                f"{candidate.candidate_id}:corridor:"
                f"{audit.get('corridor_violations')}"
            )
            continue
        reach = evaluate_entry_reachability(
            candidate.route,
            closed_loop_evidence=closed_loop_evidence,
            evidence_validity=validity,
        )
        if not reach.execution_ready:
            if reach.overall_reachability == STATUS_UNKNOWN:
                gap = {
                    "candidate_id": candidate.candidate_id,
                    "family": candidate.family,
                    "required_steer_deg": reach.required_steer_deg,
                    "overall_reachability": reach.overall_reachability,
                    "reasons": list(reach.reasons),
                }
            reasons.append(
                f"{candidate.candidate_id}:reachability:"
                f"{reach.overall_reachability}"
            )
            continue
        preview: Optional[dict] = None
        if require_tracking_preview:
            preview = _tracking_preview(
                candidate.route,
                pose,
                tolerances=tolerances,
                budget=budget,
            )
            preview_reasons = _preview_hard_reasons(
                candidate, preview, tolerances
            )
            if not preview["ok"] or preview_reasons:
                reasons.append(
                    f"{candidate.candidate_id}:preview:"
                    + ",".join(
                        preview_reasons or ["entry_route_not_trackable"]
                    )
                )
                continue
        margins: dict = {}
        if preview is not None:
            preview_clearance = preview.get("min_obstacle_clearance_m")
            if preview_clearance is not None:
                margins["preview_clearance_margin_m"] = round(
                    float(preview_clearance)
                    - tolerances.obstacle_clearance_m,
                    6,
                )
            cross = preview.get("max_cross_track_m")
            if cross is not None:
                margins["preview_cross_track_margin_m"] = round(
                    tolerances.route_deviation_m - float(cross), 6
                )
        margins["route_clearance_margin_m"] = round(
            float(clearance) - tolerances.obstacle_clearance_m, 6
        )
        steer = reach.required_steer_deg
        if steer is not None:
            margins["steer_margin_deg"] = round(
                math.degrees(MAX_STEER_EFF) - float(steer), 6
            )
        key = (
            -float(margins.get("preview_clearance_margin_m", -1e9)),
            -float(margins.get("preview_cross_track_margin_m", -1e9)),
            -float(margins.get("route_clearance_margin_m", -1e9)),
            -float(margins.get("steer_margin_deg", -1e9)),
            float(steer if steer is not None else 1e9),
            candidate.candidate_id,
        )
        if best_key is None or key < best_key:
            best_key = key
            best = {
                "candidate_id": candidate.candidate_id,
                "family": candidate.family,
                "required_steer_deg": steer,
                "required_command": reach.required_command,
                "overall_reachability": reach.overall_reachability,
                "support_envelope_deg": reach.support_envelope_deg,
                "min_obstacle_clearance_m": clearance,
                "route_length_m": round(float(candidate.route.length_m), 6),
                "route_hash": getattr(candidate.route, "route_hash", None),
                "tracking_preview": preview,
                "margins": margins,
            }
    return {
        "generation_error": None,
        "validated_count": validated_count,
        "ready": best is not None,
        "best": best,
        "gap": gap,
        "reasons": reasons[:12],
    }


def _stratified_pose_order(
    records: Sequence[Mapping[str, Any]],
    *,
    outer_first: bool = False,
) -> list[dict]:
    """Round-robin poses across spatial/direction strata.

    A bounded selector budget must sample distinct regions and directions, not
    just the nearest cluster. Each stratum is ordered by the cheap priority;
    strata are visited round-robin so the first pass covers every region that
    the declared grid contains.
    """

    if not records:
        return []

    def _stratum(record: Mapping[str, Any]) -> tuple[int, int, int]:
        longitudinal = float(record.get("longitudinal_offset_m") or 0.0)
        lateral = float(record.get("lateral_offset_m") or 0.0)
        heading = float(record.get("heading_offset_deg") or 0.0)
        longitudinal_band = (
            0 if longitudinal <= 0.5 else (1 if longitudinal <= 2.0 else 2)
        )
        # Five lateral bands so the outer offsets (+/-0.6, +/-1.0) are distinct
        # strata from the centre +/-0.3. With a 3-band split the centre offset
        # always won the in-band priority and the outer bands were never
        # selector-invoked within a 20-call budget.
        if lateral <= -0.45:
            lateral_band = 0
        elif lateral <= -0.15:
            lateral_band = 1
        elif lateral < 0.15:
            lateral_band = 2
        elif lateral < 0.45:
            lateral_band = 3
        else:
            lateral_band = 4
        heading_band = -1 if heading < -0.05 else (1 if heading > 0.05 else 0)
        return (longitudinal_band, lateral_band, heading_band)

    strata: dict[tuple[int, int, int], list[dict]] = {}
    for record in records:
        strata.setdefault(_stratum(record), []).append(dict(record))
    for bucket in strata.values():
        bucket.sort(key=lambda item: item["priority"])
    # Visit strata symmetrically about the centre. The cheap-ready group starts
    # at the centre (nearest, most likely feasible); the non-ready group starts
    # at the outer lateral bands so the bounded budget deliberately samples a
    # different region instead of repeating the centre.
    def _lateral_order(lateral_band: int) -> int:
        distance_from_centre = abs(lateral_band - 2)
        return -distance_from_centre if outer_first else distance_from_centre

    keys = sorted(
        strata,
        key=lambda key: (
            min(item["tier"] for item in strata[key]),
            key[0],
            _lateral_order(key[1]),
            key[1],
            key[2],
        ),
    )
    order: list[dict] = []
    cursor = {key: 0 for key in keys}
    while True:
        progressed = False
        for key in keys:
            index = cursor[key]
            if index < len(strata[key]):
                order.append(strata[key][index])
                cursor[key] = index + 1
                progressed = True
        if not progressed:
            break
    return order


def _fair_pose_order(records: Sequence[Mapping[str, Any]]) -> list[dict]:
    """Deterministic fair ordering across compatibility, heading and position.

    The cheap screen tier is the Entry-compatibility grouping; each tier, each
    heading group and each spatial position is visited round-robin so no
    grouping or ordering policy can permanently starve another. Within a tier,
    spatial cells nearest the declared search-domain centre are visited first
    as a deterministic diversity prior; the cheap compatibility priority is
    the tie-break inside each cell. This function only orders poses; it never
    removes one.
    """

    if not records:
        return []
    items = [dict(record) for record in records]

    def _mid_half(values: Sequence[float]) -> tuple[float, float]:
        low = min(values)
        high = max(values)
        return (low + high) / 2.0, max((high - low) / 2.0, 1e-9)

    lats = [float(item.get("lateral_offset_m") or 0.0) for item in items]
    lons = [float(item.get("longitudinal_offset_m") or 0.0) for item in items]
    hdgs = [float(item.get("heading_offset_deg") or 0.0) for item in items]
    lat_mid, lat_half = _mid_half(lats)
    lon_mid, lon_half = _mid_half(lons)
    hdg_mid, hdg_half = _mid_half(hdgs)

    def _priority(item: Mapping[str, Any]) -> tuple:
        value = item.get("priority")
        return tuple(value) if isinstance(value, (tuple, list)) else (float("inf"),)

    tiers: dict[int, list[dict]] = {}
    for item in items:
        try:
            tier = int(item.get("tier", 3))
        except (TypeError, ValueError):
            tier = 3
        tiers.setdefault(tier, []).append(item)

    def _tier_order(tier_items: Sequence[dict]) -> list[dict]:
        heading_groups: dict[float, list[dict]] = {}
        for item in tier_items:
            heading = round(float(item.get("heading_offset_deg") or 0.0), 6)
            heading_groups.setdefault(heading, []).append(item)

        def _heading_key(heading: float) -> tuple:
            return (
                abs(heading - hdg_mid) / hdg_half,
                heading,
            )

        group_orders: dict[float, list[dict]] = {}
        for heading, group in heading_groups.items():
            cells: dict[tuple[float, float], list[dict]] = {}
            for item in group:
                cell = (
                    round(float(item.get("longitudinal_offset_m") or 0.0), 6),
                    round(float(item.get("lateral_offset_m") or 0.0), 6),
                )
                cells.setdefault(cell, []).append(item)
            for bucket in cells.values():
                bucket.sort(key=_priority)

            def _cell_key(cell: tuple[float, float]) -> tuple:
                lon, lat = cell
                return (
                    ((lat - lat_mid) / lat_half) ** 2
                    + ((lon - lon_mid) / lon_half) ** 2,
                    abs(lat - lat_mid),
                    abs(lon - lon_mid),
                    lon,
                    lat,
                )

            ordered: list[dict] = []
            for cell in sorted(cells, key=_cell_key):
                ordered.extend(cells[cell])
            group_orders[heading] = ordered

        headings = sorted(group_orders, key=_heading_key)
        out: list[dict] = []
        cursor = {heading: 0 for heading in headings}
        while True:
            progressed = False
            for heading in headings:
                index = cursor[heading]
                if index < len(group_orders[heading]):
                    out.append(group_orders[heading][index])
                    cursor[heading] = index + 1
                    progressed = True
            if not progressed:
                break
        return out

    tier_orders = {tier: _tier_order(group) for tier, group in tiers.items()}
    ordered_tiers = sorted(tier_orders)
    order: list[dict] = []
    cursor = {tier: 0 for tier in ordered_tiers}
    while True:
        progressed = False
        for tier in ordered_tiers:
            index = cursor[tier]
            if index < len(tier_orders[tier]):
                order.append(tier_orders[tier][index])
                cursor[tier] = index + 1
                progressed = True
        if not progressed:
            break
    return order


def find_executable_entry_staging_pose(
    *,
    task_id: str,
    current_pose: Sequence[float],
    production_route: EntryRoute,
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    alignment_reference_xy: Sequence[float],
    alignment_reference_heading_rad: float,
    closed_loop_evidence: Any,
    entry_route_selector: Callable[..., tuple[EntryRoute, Mapping[str, Any]]],
    entry_route_selector_source: str = "",
    evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    evidence_validity: Optional[SteeringEvidenceValidity] = None,
    lateral_offsets: Sequence[float] = (-2.0, -1.0, 0.0, 1.0, 2.0),
    longitudinal_offsets: Sequence[float] = (0.0, 1.0, 2.0, 3.0, 4.0, 5.0),
    heading_offsets_deg: Sequence[float] = (0.0,),
    max_poses: int = 30,
    max_scene_maneuvers: int = 120,
    max_reachable_maneuvers: int = 160,
    compatibility_probe_maneuvers: int = DEFAULT_STAGING_COMPATIBILITY_PROBE_MANEUVERS,
    max_selector_invocations: int = 16,
    stop_on_first: bool = False,
    max_candidates: Optional[int] = 10,
    require_tracking_preview: bool = True,
    pose_priority: Optional[Callable[[Sequence[float]], Sequence[float]]] = None,
) -> dict:
    """Discover a staging pose that the production Entry selector executes.

    The cheap family screen is a bounded broad-phase prioritizer. It does not
    finally reject a pose merely because its candidate set omits the
    production Stage-2 evidence-conditioned recovery family: up to
    ``max_selector_invocations`` poses (highest cheap priority first) are
    submitted to the authoritative selector, which regenerates every
    production family including recovery and re-runs start compatibility,
    tracking preview, clearance, corridor, terminal and closed-loop checks.

    The result distinguishes a fully searched domain with no candidate
    (``NO_EXECUTABLE_STAGING``), incomplete evidence (``EVIDENCE_INSUFFICIENT``)
    and a bounded search that ran out of pose/selector budget
    (``SEARCH_BUDGET_EXHAUSTED``). A bounded result is never reported as global
    scene infeasibility.
    """

    validity = evidence_validity
    if validity is None:
        validity = evaluate_steering_evidence_validity(
            closed_loop_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=evidence_expectation,
        )
    reference = (
        float(alignment_reference_xy[0]),
        float(alignment_reference_xy[1]),
    )
    heading = float(alignment_reference_heading_rad)
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    if type(compatibility_probe_maneuvers) is not int or compatibility_probe_maneuvers < 0:
        raise ValueError("compatibility_probe_maneuvers must be a non-negative int")
    probe_maneuvers = int(compatibility_probe_maneuvers)
    effective_reachable_maneuvers = max(
        int(max_reachable_maneuvers), probe_maneuvers
    )
    domain_pose_count = (
        len(tuple(longitudinal_offsets))
        * len(tuple(lateral_offsets))
        * len(tuple(heading_offsets_deg))
    )
    if not getattr(validity, "live_eligible", False):
        return {
            "schema": ENTRY_STAGING_SEARCH_SCHEMA,
            "status": "EVIDENCE_INSUFFICIENT",
            "selected": None,
            "poses_checked": 0,
            "executable_pose_count": 0,
            "candidates": [],
            "rejections": [
                {
                    "stage": "evidence",
                    "selector_invoked": False,
                    "reasons": list(getattr(validity, "reasons", ()) or ()),
                }
            ],
            "selector_invocations": 0,
            "selector_source": entry_route_selector_source,
            "require_tracking_preview": bool(require_tracking_preview),
            "search_bounds": {
                "max_poses": int(max_poses),
                "domain_pose_count": domain_pose_count,
                "poses_enumerated": 0,
                "max_selector_invocations": int(max_selector_invocations),
                "selector_invocations": 0,
            },
            "completeness_claim": (
                "not attempted: steering evidence is not live-eligible"
            ),
            "evidence": {
                "source_id": getattr(closed_loop_evidence, "source_id", None),
                "captured_at": getattr(
                    closed_loop_evidence, "captured_at", None
                ),
                "support_envelope_deg": getattr(
                    closed_loop_evidence, "support_envelope_deg", None
                ),
                "response_ratio_low": getattr(
                    closed_loop_evidence, "response_ratio_low", None
                ),
                "response_ratio_high": getattr(
                    closed_loop_evidence, "response_ratio_high", None
                ),
                "max_observed_command": getattr(
                    closed_loop_evidence, "max_observed_command", None
                ),
                "validity": validity.to_metadata(),
            },
            "evidence_validity": validity.to_metadata(),
        }

    points = _dedupe(production_route.points)
    entry = (float(entry_xy[0]), float(entry_xy[1]))
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    arc = points[entry_index:]
    if len(arc) < 3:
        return {
            "schema": ENTRY_STAGING_SEARCH_SCHEMA,
            "status": "NO_PRODUCTION_ARC",
            "selected": None,
            "poses_checked": 0,
            "candidates": [],
            "rejections": [],
            "search_bounds": {
                "max_poses": int(max_poses),
                "domain_pose_count": domain_pose_count,
                "poses_enumerated": 0,
                "max_selector_invocations": int(max_selector_invocations),
                "selector_invocations": 0,
            },
            "evidence_validity": validity.to_metadata(),
        }

    checked = 0
    pose_records: list[dict] = []
    diagnostics: list[dict] = []
    seen_pose_keys: dict[tuple, dict] = {}
    declared_combinations = [
        (float(longitudinal), float(lateral), float(heading_offset))
        for longitudinal in longitudinal_offsets
        for lateral in lateral_offsets
        for heading_offset in heading_offsets_deg
    ]
    for longitudinal, lateral, heading_offset in declared_combinations:
        if checked >= max_poses:
            diagnostics.append(
                {
                    "pose": {
                        "x": round(
                            reference[0]
                            + left[0] * lateral
                            - forward[0] * longitudinal,
                            4,
                        ),
                        "y": round(
                            reference[1]
                            + left[1] * lateral
                            - forward[1] * longitudinal,
                            4,
                        ),
                        "yaw_deg": round(
                            math.degrees(
                                heading + math.radians(heading_offset)
                            ),
                            4,
                        ),
                    },
                    "longitudinal_offset_m": longitudinal,
                    "lateral_offset_m": lateral,
                    "heading_offset_deg": heading_offset,
                    "disposition": STAGING_DISPOSITION_NOT_GENERATED,
                    "selector_invoked": False,
                    "reasons": [f"max_poses_limit:{checked}/{int(max_poses)}"],
                }
            )
            continue
        checked += 1
        yaw = heading + math.radians(heading_offset)
        x = (
            reference[0]
            + left[0] * lateral
            - forward[0] * longitudinal
        )
        y = (
            reference[1]
            + left[1] * lateral
            - forward[1] * longitudinal
        )
        pose = (x, y, yaw)
        pose_key = (round(x, 6), round(y, 6), round(yaw, 9))
        if pose_key in seen_pose_keys:
            original = seen_pose_keys[pose_key]
            diagnostics.append(
                {
                    "pose": {
                        "x": round(x, 4),
                        "y": round(y, 4),
                        "yaw_deg": round(math.degrees(yaw), 4),
                    },
                    "longitudinal_offset_m": longitudinal,
                    "lateral_offset_m": lateral,
                    "heading_offset_deg": heading_offset,
                    "disposition": STAGING_DISPOSITION_DUPLICATE,
                    "duplicate_of": original["pose_meta"],
                    "selector_invoked": False,
                    "reasons": ["duplicate_staging_pose_merged"],
                }
            )
            continue
        screen = _screen_staging_pose(
            task_id=task_id,
            pose=pose,
            production_route=production_route,
            entry_xy=entry_xy,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
            closed_loop_evidence=closed_loop_evidence,
            validity=validity,
            max_scene_maneuvers=max_scene_maneuvers,
            max_reachable_maneuvers=effective_reachable_maneuvers,
            require_tracking_preview=require_tracking_preview,
        )
        best = screen.get("best") or {}
        margins = best.get("margins") or {}
        if screen["ready"]:
            tier = 0
        elif screen["validated_count"] > 0:
            tier = 1
        elif screen["generation_error"] is not None:
            tier = 2
        else:
            tier = 3
        distance = math.hypot(
            x - float(current_pose[0]), y - float(current_pose[1])
        )
        heading_delta = abs(
            math.degrees(
                wrap_angle(yaw - float(current_pose[2]))
            )
        )
        # Cheap geometry prior (mirrors the production
        # ``staging_pose_preference``): a pose on the measured heading
        # line behind the vehicle connects with the validated
        # zero-steer reverse-straight leg. This keeps the non-ready
        # ordering from collapsing to pure distance.
        current_yaw = float(current_pose[2])
        dx_to_current = x - float(current_pose[0])
        dy_to_current = y - float(current_pose[1])
        lateral_to_current = abs(
            -dx_to_current * math.sin(current_yaw)
            + dy_to_current * math.cos(current_yaw)
        )
        behind_current = -(
            dx_to_current * math.cos(current_yaw)
            + dy_to_current * math.sin(current_yaw)
        )
        straight_prior = (
            0
            if behind_current >= 0.5
            and lateral_to_current <= 0.05
            and heading_delta <= 0.5
            else 1
        )
        extra_priority: tuple[float, ...] = ()
        if pose_priority is not None:
            try:
                extra_priority = tuple(
                    float(value) for value in pose_priority(pose)
                )
            except Exception:  # noqa: BLE001 - a cheap screen may not veto
                extra_priority = ()
        record = {
            "pose": pose,
            "pose_meta": {
                "x": round(x, 4),
                "y": round(y, 4),
                "yaw_deg": round(math.degrees(yaw), 4),
            },
            "tier": tier,
            "longitudinal_offset_m": float(longitudinal),
            "lateral_offset_m": float(lateral),
            "heading_offset_deg": float(heading_offset),
            "distance_from_current_m": round(distance, 4),
            "heading_delta_deg": round(heading_delta, 4),
            "screen": screen,
            "priority": (
                tier,
                *extra_priority,
                -float(margins.get("preview_clearance_margin_m", -1e9)),
                -float(margins.get("preview_cross_track_margin_m", -1e9)),
                -float(margins.get("route_clearance_margin_m", -1e9)),
                -float(margins.get("steer_margin_deg", -1e9)),
                straight_prior,
                heading_delta,
                distance,
            ),
        }
        pose_records.append(record)
        seen_pose_keys[pose_key] = record

    # Fair, deterministic ordering: compatibility tier, heading and spatial
    # position are round-robin interleaved so no group or policy can starve
    # another. The cheap screen remains a prioritizer, never a veto.
    pose_records.sort(key=lambda item: item["priority"])
    selector_order = _fair_pose_order(pose_records)
    feasible: list[dict] = []
    gap: list[dict] = []
    rejections: list[dict] = []
    selector_invocations = 0
    for record in selector_order:
        record["selector_invoked"] = False
        if selector_invocations >= max_selector_invocations:
            record["disposition"] = STAGING_DISPOSITION_ORDERED_AFTER_BUDGET
            record["disposition_reasons"] = [
                "selector_budget_exhausted:"
                f"{selector_invocations}/{max_selector_invocations}"
            ]
            rejections.append(
                {
                    "pose": record["pose_meta"],
                    "stage": "selector_budget",
                    "selector_invoked": False,
                    "disposition": STAGING_DISPOSITION_ORDERED_AFTER_BUDGET,
                    "cheap_ready": bool(record["screen"]["ready"]),
                    "cheap_candidate_id": (
                        (record["screen"]["best"] or {}).get("candidate_id")
                    ),
                    "reasons": [
                        "selector_budget_exhausted:"
                        f"{selector_invocations}/{max_selector_invocations}"
                    ],
                }
            )
            continue
        selector_invocations += 1
        record["selector_invoked"] = True
        qualification = qualify_production_entry_route(
            task_id=task_id,
            start_pose=record["pose"],
            entry_route_selector=entry_route_selector,
            obstacle_points=obstacle_points,
            closed_loop_evidence=closed_loop_evidence,
            evidence_expectation=evidence_expectation,
            tolerances=tolerances,
            budget=budget,
            require_tracking_preview=require_tracking_preview,
            include_alignment_replan=False,
            selector_source=entry_route_selector_source,
        )
        screen_gap = record["screen"].get("gap")
        if screen_gap is not None:
            gap.append({"pose": record["pose_meta"], **screen_gap})
        if not qualification.ok:
            record["disposition"] = STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED
            record["disposition_reasons"] = list(qualification.reasons)[:10]
            rejections.append(
                {
                    "pose": record["pose_meta"],
                    "stage": "production_entry",
                    "selector_invoked": True,
                    "disposition": STAGING_DISPOSITION_ENTRY_SELECTOR_REJECTED,
                    "cheap_ready": bool(record["screen"]["ready"]),
                    "cheap_candidate_id": (
                        (record["screen"]["best"] or {}).get("candidate_id")
                    ),
                    "cheap_reasons": list(record["screen"]["reasons"]),
                    "production_candidate_id": qualification.candidate_id,
                    "reasons": list(qualification.reasons)[:10],
                }
            )
            continue
        record["disposition"] = STAGING_DISPOSITION_ENTRY_SELECTOR_ACCEPTED
        feasible.append(
            {
                "pose": record["pose_meta"],
                "disposition": STAGING_DISPOSITION_ENTRY_SELECTOR_ACCEPTED,
                "candidate_id": qualification.candidate_id,
                "family": qualification.family,
                "required_steer_deg": qualification.required_steer_deg,
                "required_command": qualification.required_command,
                "overall_reachability": (
                    qualification.overall_reachability
                ),
                "execution_ready": bool(qualification.execution_ready),
                "support_envelope_deg": qualification.support_envelope_deg,
                "min_obstacle_clearance_m": (
                    qualification.min_obstacle_clearance_m
                ),
                "route_length_m": qualification.route_length_m,
                "production_route_hash": (
                    None
                    if qualification.route is None
                    else getattr(qualification.route, "route_hash", None)
                ),
                "cheap_candidate_id": (
                    (record["screen"]["best"] or {}).get("candidate_id")
                ),
                "cheap_ready": bool(record["screen"]["ready"]),
                "distance_from_current_m": record["distance_from_current_m"],
                "heading_delta_deg": record["heading_delta_deg"],
                "longitudinal_offset_m": record["longitudinal_offset_m"],
                "lateral_offset_m": record["lateral_offset_m"],
                "heading_offset_deg": record["heading_offset_deg"],
                "tracking_preview": qualification.tracking_preview,
                "predicted_executed_clearance_m": (
                    None
                    if qualification.tracking_preview is None
                    else qualification.tracking_preview.get(
                        "min_obstacle_clearance_m"
                    )
                ),
                "margins": dict(qualification.margins),
                "start_offset_m": qualification.start_offset_m,
                "start_heading_error_deg": (
                    qualification.start_heading_error_deg
                ),
                "reasons": [],
            }
        )
        if stop_on_first:
            break

    def _margin(item: Mapping[str, Any], key: str) -> float:
        value = (item.get("margins") or {}).get(key)
        return -1e9 if value is None else float(value)

    feasible.sort(
        key=lambda item: (
            -_margin(item, "preview_clearance_margin_m"),
            -_margin(item, "preview_cross_track_margin_m"),
            -_margin(item, "route_clearance_margin_m"),
            -_margin(item, "start_heading_margin_deg"),
            -_margin(item, "start_offset_margin_m"),
            -_margin(item, "steer_margin_deg"),
            item["distance_from_current_m"],
            abs(float(item["heading_delta_deg"])),
            str(item["candidate_id"]),
        )
    )
    gap.sort(
        key=lambda item: (
            float(item.get("required_steer_deg") or 1e9),
            str(item.get("candidate_id")),
        )
    )
    uninvoked = len(pose_records) - selector_invocations
    domain_exhausted = (
        checked >= domain_pose_count and uninvoked == 0
    )
    evidence_rejection = any(
        rejection.get("selector_invoked") is True
        and any(
            "evidence" in str(reason)
            or "telemetry" in str(reason)
            for reason in (rejection.get("reasons") or ())
        )
        for rejection in rejections
    )
    if feasible:
        status = "EXECUTABLE_STAGING_FOUND"
        selected = feasible[0]
        selected["disposition"] = STAGING_DISPOSITION_SELECTED
        for record in selector_order:
            if record["pose_meta"] == selected["pose"]:
                record["disposition"] = STAGING_DISPOSITION_SELECTED
                break
    elif not domain_exhausted:
        status = "SEARCH_BUDGET_EXHAUSTED"
        selected = None
    elif gap or evidence_rejection:
        status = "EVIDENCE_INSUFFICIENT"
        selected = None
    else:
        status = "NO_EXECUTABLE_STAGING"
        selected = None
    evidence = {
        "source_id": getattr(closed_loop_evidence, "source_id", None),
        "captured_at": getattr(closed_loop_evidence, "captured_at", None),
        "support_envelope_deg": getattr(
            closed_loop_evidence, "support_envelope_deg", None
        ),
        "response_ratio_low": getattr(
            closed_loop_evidence, "response_ratio_low", None
        ),
        "response_ratio_high": getattr(
            closed_loop_evidence, "response_ratio_high", None
        ),
        "max_observed_command": getattr(
            closed_loop_evidence, "max_observed_command", None
        ),
        "validity": validity.to_metadata(),
    }
    if max_candidates is not None:
        if type(max_candidates) is not int or max_candidates < 1:
            raise ValueError("max_candidates must be a positive int or None")
        returned = feasible[:max_candidates]
        truncated = len(feasible) > len(returned)
    else:
        returned = list(feasible)
        truncated = False
    pose_dispositions = [
        {
            "pose": record["pose_meta"],
            "longitudinal_offset_m": record["longitudinal_offset_m"],
            "lateral_offset_m": record["lateral_offset_m"],
            "heading_offset_deg": record["heading_offset_deg"],
            "tier": record["tier"],
            "selector_invoked": bool(record.get("selector_invoked", False)),
            "disposition": record.get(
                "disposition", STAGING_DISPOSITION_ORDERED_AFTER_BUDGET
            ),
            "reasons": list(record.get("disposition_reasons") or ())[:6],
        }
        for record in selector_order
    ]
    pose_dispositions.extend(diagnostics)
    disposition_counts: dict[str, int] = {}
    for item in pose_dispositions:
        key = str(item.get("disposition"))
        disposition_counts[key] = disposition_counts.get(key, 0) + 1
    return {
        "schema": ENTRY_STAGING_SEARCH_SCHEMA,
        "status": status,
        "selected": selected,
        "poses_checked": checked,
        "executable_pose_count": len(feasible),
        "evidence_gap_count": len(gap),
        "candidates": returned,
        "candidates_returned": len(returned),
        "candidate_capacity": max_candidates,
        "candidates_truncated": truncated,
        "evidence_gap_candidates": gap[:10],
        "rejections": rejections,
        "rejected_pose_count": len(rejections),
        "selector_invocations": selector_invocations,
        "selector_source": entry_route_selector_source,
        "require_tracking_preview": bool(require_tracking_preview),
        "pose_dispositions": pose_dispositions,
        "disposition_counts": disposition_counts,
        "outside_search_domain_candidate_rows": [],
        "search_bounds": {
            "max_poses": int(max_poses),
            "domain_pose_count": domain_pose_count,
            "poses_enumerated": checked,
            "max_selector_invocations": int(max_selector_invocations),
            "selector_invocations": selector_invocations,
            "uninvoked_pose_count": uninvoked,
            "domain_exhausted": bool(domain_exhausted),
            "max_candidates": max_candidates,
            "compatibility_probe_maneuvers": probe_maneuvers,
            "effective_reachable_maneuvers": effective_reachable_maneuvers,
        },
        "completeness_claim": (
            "fully searched declared grid within the stated selector budget"
            if domain_exhausted
            else "bounded search only; not a global scene-infeasibility proof"
        ),
        "evidence": evidence,
        "note": (
            "planning/evidence only; the current pose is unchanged and no "
            "Kernel session or motion is authorized by this result"
        ),
    }

def _bezier_samples(
    p0: tuple[float, float],
    p1: tuple[float, float],
    p2: tuple[float, float],
    p3: tuple[float, float],
    count: int,
) -> tuple[tuple[float, float], ...]:
    points = []
    for index in range(count + 1):
        t = index / float(count)
        u = 1.0 - t
        points.append(
            (
                u * u * u * p0[0]
                + 3.0 * u * u * t * p1[0]
                + 3.0 * u * t * t * p2[0]
                + t * t * t * p3[0],
                u * u * u * p0[1]
                + 3.0 * u * u * t * p1[1]
                + 3.0 * u * t * t * p2[1]
                + t * t * t * p3[1],
            )
        )
    return tuple(points)


def _connector_geometry_key(route, fraction: float) -> tuple:
    """Lightweight fraction-selection key (no obstacle/corridor sweep).

    The full production audit is still run for the chosen fraction. This key
    only compares the connector's kinematic demand so the local fraction search
    does not audit every combination with the full route sweep.
    """

    turn = turn_metrics(
        route.points,
        wheelbase=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    step = 0.10
    count = int(math.floor(route.length_m / step)) + 1
    values = [
        path_curvature_at_s(
            route.points, route.cumulative, min(route.length_m, i * step)
        )
        for i in range(count + 1)
    ]
    max_curvature = max((abs(v) for v in values), default=0.0)
    variation = max(
        (abs(values[i] - values[i - 1]) for i in range(1, len(values))),
        default=0.0,
    )
    return (
        0 if turn.get("kinematically_feasible") else 1,
        float(turn.get("max_required_steer_deg") or 1e9),
        float(turn.get("max_turn_deg") or 1e9),
        float(max_curvature),
        float(variation),
        fraction,
    )


def _tangent_insertion_candidates(
    *,
    task_id: str,
    target: _RouteTarget,
    start_pose: tuple[float, float, float],
    production_points: Sequence[Sequence[float]],
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    obstacle_evidence_present: bool,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    max_insertions: int,
) -> list[EntryCandidate]:
    """Lead-in along the current heading + smooth connector onto the arc.

    A straight cut-in from a stopped vehicle whose heading differs from the
    first route tangent is not trackable by the production low-gain Entry
    driver. This family first drives a short straight along the measured
    heading (so the route starts tangent to the vehicle), then a cubic
    connector whose end tangent is the validated arc tangent at the insertion
    sample. Every sample is audited by the production route audit.
    """

    points = _dedupe(production_points)
    if len(points) < 3:
        return []
    entry = (float(entry_xy[0]), float(entry_xy[1]))
    entry_index = min(
        range(len(points)),
        key=lambda index: math.hypot(
            points[index][0] - entry[0], points[index][1] - entry[1]
        ),
    )
    arc = points[entry_index:]
    if len(arc) < 3:
        return []
    lo, hi = 4, len(arc) - 2
    if hi < lo:
        return []
    count = min(int(max_insertions), hi - lo + 1)
    if count <= 1:
        indices = [lo]
    else:
        indices = sorted(
            {
                lo + int(round((hi - lo) * step / (count - 1)))
                for step in range(count)
            }
        )
    cumulative = cumulative_lengths(arc)
    start_heading = float(start_pose[2])
    heading_vec = (math.cos(start_heading), math.sin(start_heading))
    candidates: list[EntryCandidate] = []
    for lead in TANGENT_LEAD_DISTANCES_M:
        lead_end = (
            float(start_pose[0]) + heading_vec[0] * lead,
            float(start_pose[1]) + heading_vec[1] * lead,
        )
        for index in indices:
            target_x, target_y = arc[index]
            arc_s = float(cumulative[index])
            if index >= len(arc) - 1:
                arc_heading = float(target_heading_rad)
            else:
                nxt = arc[index + 1]
                arc_heading = math.atan2(
                    nxt[1] - target_y, nxt[0] - target_x
                )
            chord = math.hypot(target_x - lead_end[0], target_y - lead_end[1])
            if chord <= 0.20:
                continue
            best = None
            for fraction in TANGENT_CONNECTOR_FRACTIONS:
                reach = chord * fraction
                p1 = (
                    lead_end[0] + reach * heading_vec[0],
                    lead_end[1] + reach * heading_vec[1],
                )
                p2 = (
                    target_x - reach * math.cos(arc_heading),
                    target_y - reach * math.sin(arc_heading),
                )
                connector = _bezier_samples(
                    lead_end, p1, p2, (target_x, target_y), 40
                )
                path = [(float(start_pose[0]), float(start_pose[1])), lead_end]
                path.extend(connector[1:])
                path.extend(
                    (float(x), float(y)) for x, y in arc[index + 1:]
                )
                route = build_entry_route_from_points(
                    task_id=task_id,
                    bay_id=target.bay_id,
                    slot_node_id=target.slot_node_id,
                    approach_node_id=target.approach_node_id,
                    start_pose=start_pose,
                    points=path,
                    target_pose=target_pose,
                    target_heading_rad=target_heading_rad,
                    bay_polygon=target.bay_polygon,
                    footprint=target.footprint,
                    obstacle_points=target.obstacle_points,
                    tolerances=tolerances,
                    budget=budget,
                    source=(
                        "scene-derived Entry maneuver ARC_INSERTION_TANGENT "
                        f"L{lead:.2f}_s{arc_s:.2f}_f{fraction:.2f} "
                        "(heading lead-in + smooth connector onto the "
                        "validated production arc)"
                    ),
                )
                key = _connector_geometry_key(route, fraction)
                if best is None or key < best[0]:
                    best = (key, fraction, route)
            if best is None:
                continue
            _key, fraction, route = best
            candidates.append(
                _candidate_from_route(
                    candidate_id=(
                        f"ARC_INSERTION_TANGENT_L{lead:.2f}_s{arc_s:.2f}"
                        f"_f{fraction:.2f}"
                    ),
                    family="ARC_INSERTION_TANGENT",
                    route=route,
                    start_pose=start_pose,
                    obstacle_evidence_present=obstacle_evidence_present,
                    execution_supported=True,
                    directions=(DIRECTION_FORWARD,),
                    gear_transitions=0,
                    budget=budget,
                )
            )
    return candidates


def _tracking_preview(
    route: EntryRoute,
    start_pose: Sequence[float],
    *,
    tolerances: EntryTolerances,
    budget: EntryBudget,
) -> dict:
    """Preview the existing production Entry tracker on one route (no CARLA).

    This is the same ``entry_segment_command`` law and low-speed kinematic
    response the Entry stage uses, evaluated from the measured start pose. It
    exists to reject routes that pass the geometric audit but cannot be tracked
    from rest without crossing the production route-deviation gate.
    """

    from vln.carla.bay_boundary import (
        entry_bay_boundary_for_route,
        evaluate_footprint_wall_penetration,
    )
    from vln.carla.entry_control import entry_segment_command
    from vln.carla.route_control import project_to_path

    if len(start_pose) != 3:
        raise ValueError("start_pose must be (x, y, yaw)")
    dt = 0.05
    steer_lag_s = 0.20
    accel_mps2 = 1.5
    brake_mps2 = 3.0
    speed_cap = float(budget.speed_cap_mps)
    x = float(start_pose[0])
    y = float(start_pose[1])
    yaw = float(start_pose[2])
    speed = 0.0
    steer = 0.0
    s = 0.0
    segment_index = 0
    max_cross = 0.0
    max_wall = 0.0
    max_steer = 0.0
    boundary_model = entry_bay_boundary_for_route(route)
    sim_seconds = 0.0
    reached = False
    min_obstacle: Optional[float] = None
    worst_obstacle: Optional[dict] = None

    def _measure_obstacle(px, py, pyaw, ps):
        nonlocal min_obstacle, worst_obstacle
        obstacles = tuple(getattr(route, "obstacle_points", ()) or ())
        if not obstacles:
            return
        allowance = math.radians(ENTRY_TRACKING_HEADING_ALLOWANCE_DEG)
        for offset in (0.0, allowance, -allowance):
            measured = footprint_clearance(
                px, py, pyaw + offset, route.footprint, obstacles
            )
            value = measured.get("min_clearance_m")
            if value is not None and (
                min_obstacle is None or float(value) < min_obstacle
            ):
                min_obstacle = float(value)
                worst_obstacle = {
                    "x": round(px, 4),
                    "y": round(py, 4),
                    "yaw_deg": round(math.degrees(pyaw), 4),
                    "heading_offset_deg": round(
                        math.degrees(offset), 4
                    ),
                    "route_s": round(ps, 4),
                    "obstacle": measured.get("worst_obstacle"),
                }

    _measure_obstacle(x, y, yaw, s)
    max_steps = int(3.0 * route.length_m / max(speed_cap * dt, 1e-9)) + 1200
    for _ in range(max_steps):
        s, _, _, cross = project_to_path(
            route.points, route.cumulative, x, y, s, window_m=30.0
        )
        _measure_obstacle(x, y, yaw, s)
        if s < route.length_m - 0.5:
            max_cross = max(max_cross, abs(cross))
        if s >= route.length_m - 0.02:
            reached = True
            break
        while (
            segment_index + 1 < len(route.segments)
            and s >= route.segments[segment_index].end_s - 1e-9
        ):
            segment_index += 1
        command = entry_segment_command(
            route,
            route.segments[segment_index],
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            s=s,
            cross_track_m=abs(cross),
            speed_cap_mps=speed_cap,
        )
        steer += (command.command.steer - steer) * min(1.0, dt / steer_lag_s)
        max_steer = max(max_steer, abs(command.command.steer))
        penetration = evaluate_footprint_wall_penetration(
            x, y, yaw, route.footprint, boundary_model
        )
        if penetration.reference_inside:
            max_wall = max(max_wall, penetration.depth_m)
        if command.command.brake > 0.0:
            speed = max(0.0, speed - brake_mps2 * command.command.brake * dt)
        else:
            speed = min(
                speed_cap, speed + accel_mps2 * command.command.throttle * dt
            )
        yaw += speed / WHEELBASE * math.tan(steer * MAX_STEER_EFF) * dt
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        sim_seconds += dt
    _measure_obstacle(x, y, yaw, s)
    ok = bool(reached) and max_cross <= (
        tolerances.route_deviation_m
        - ENTRY_TRACKING_PREVIEW_MARGIN_M
        + 1e-9
    )
    return {
        "schema": "vln.carla.entry_tracking_preview.v1",
        "ok": ok,
        "reached_route_end": bool(reached),
        "max_cross_track_m": round(max_cross, 4),
        "max_wall_penetration_m": round(max_wall, 4),
        "max_abs_command_steer": round(max_steer, 4),
        "min_obstacle_clearance_m": (
            None if min_obstacle is None else round(min_obstacle, 4)
        ),
        "worst_obstacle_pose": worst_obstacle,
        "end_position_error_m": round(
            math.hypot(
                route.target_pose[0] - x, route.target_pose[1] - y
            ),
            4,
        ),
        "end_heading_error_deg": round(
            math.degrees(
                wrap_angle(route.target_heading_rad - yaw)
            ),
            4,
        ),
        "route_deviation_m": float(tolerances.route_deviation_m),
        "planner_margin_m": ENTRY_TRACKING_PREVIEW_MARGIN_M,
        "sim_seconds": round(sim_seconds, 2),
        "end_pose": {
            "x": round(x, 4),
            "y": round(y, 4),
            "yaw_deg": round(math.degrees(yaw), 4),
            "speed_mps": round(speed, 4),
        },
        "semantics": (
            "deterministic preview of the existing production Entry tracker; "
            "not a CARLA execution result"
        ),
    }


def _geometry_preview_order_key(candidate: EntryCandidate) -> tuple:
    """Order candidates for previewing by geometry, not one scalar metric."""

    turn = candidate.audit.get("turn") or {}
    clearance = candidate.min_clearance_m
    steer = candidate.required_steer_deg
    variation = candidate.audit.get("curvature_variation_m1")
    return (
        float(candidate.audit.get("max_tangent_discontinuity_deg") or 1e9),
        1e9 if steer is None else float(steer),
        1e9 if variation is None else float(variation),
        0.0 if clearance is None else -float(clearance),
        candidate.rank_key(),
    )


_REACHABILITY_TIER = {
    STATUS_FEASIBLE_CLOSED_LOOP: 0,
    STATUS_FEASIBLE_ACTUATOR: 1,
    STATUS_UNKNOWN: 2,
    STATUS_FEASIBLE_GEOMETRY: 2,
    STATUS_INFEASIBLE: 3,
    STATUS_BLOCKED: 3,
}


def _reachability_tier(candidate: EntryCandidate) -> int:
    """Ordering tier: proven-executable < actuator-only < unproven < blocked."""

    reachability = candidate.audit.get("reachability") or {}
    return _REACHABILITY_TIER.get(reachability.get("overall_reachability"), 2)


def _joint_selection_key(
    candidate: EntryCandidate, preview: Mapping[str, Any]
) -> tuple:
    """Joint geometry/tracking order over one eligible candidate.

    Hard safety constraints are applied before this key (see
    :func:`_preview_hard_reasons`), so no weight can trade a failed constraint
    for a better score. Tangent continuity comes first because the real
    CAP-16-01-03-03B run showed a 10.56 deg cut-in kink defeats the production
    tracker even when the preview cross-track is low.
    """

    turn = candidate.audit.get("turn") or {}
    steer = candidate.required_steer_deg
    curvature = candidate.audit.get("max_curvature_m1")
    variation = candidate.audit.get("curvature_variation_m1")
    clearance = candidate.min_clearance_m
    return (
        _reachability_tier(candidate),
        float(candidate.audit.get("max_tangent_discontinuity_deg") or 1e9),
        1e9 if steer is None else float(steer),
        1e9 if variation is None else float(variation),
        1e9 if curvature is None else float(curvature),
        float(preview["max_cross_track_m"]),
        float(preview.get("max_wall_penetration_m") or 0.0),
        0.0 if clearance is None else -float(clearance),
        candidate.rank_key(),
    )


def preview_hard_reasons_from_audit(
    route: EntryRoute,
    audit: Mapping[str, Any],
    preview: Mapping[str, Any],
    tolerances: EntryTolerances,
) -> tuple[str, ...]:
    """Hard safety/endpoint checks over one audited production route.

    Shared by the candidate selector and by the staging-pose qualification so
    the two cannot drift apart.
    """

    reasons: list[str] = []
    limit_radius = WHEELBASE / math.tan(MAX_STEER_EFF)
    turn = audit.get("turn") or {}
    min_radius = turn.get("min_radius_m")
    if min_radius is None:
        min_radius = audit.get("min_curvature_radius_m")
    if min_radius is None or float(min_radius) + 1e-9 < limit_radius:
        reasons.append(
            f"min_radius_below_limit:{min_radius}<{limit_radius:.3f}"
        )
    steer = turn.get("max_required_steer_deg")
    if steer is None or float(steer) > math.degrees(MAX_STEER_EFF) + 1e-9:
        reasons.append(
            f"required_steer_exceeds_limit:{steer}>{math.degrees(MAX_STEER_EFF):.3f}"
        )
    local_steer = audit.get("local_curvature_required_steer_deg")
    if local_steer is None or float(local_steer) > (
        math.degrees(MAX_STEER_EFF) + 1e-9
    ):
        reasons.append(
            "local_curvature_required_steer_exceeds_limit:"
            f"{local_steer}>{math.degrees(MAX_STEER_EFF):.3f}"
        )
    if route is None:
        reasons.append("route_missing")
        return tuple(reasons)
    end_error = math.hypot(
        route.points[-1][0] - route.target_pose[0],
        route.points[-1][1] - route.target_pose[1],
    )
    if end_error > ENTRY_ENDPOINT_POSITION_TOLERANCE_M + 1e-9:
        reasons.append(
            "route_endpoint_position:"
            f"{end_error:.4f}>{ENTRY_ENDPOINT_POSITION_TOLERANCE_M}"
        )
    final_chord = math.atan2(
        route.points[-1][1] - route.points[-2][1],
        route.points[-1][0] - route.points[-2][0],
    )
    endpoint_heading_error = abs(
        math.degrees(wrap_angle(route.target_heading_rad - final_chord))
    )
    if endpoint_heading_error > tolerances.heading_deg + 1e-9:
        reasons.append(
            "route_endpoint_heading:"
            f"{endpoint_heading_error:.4f}>{tolerances.heading_deg}"
        )
    planned_wall = audit.get("planned_max_wall_penetration_m")
    if planned_wall is not None and float(planned_wall) > (
        ENTRY_PREVIEW_WALL_LIMIT_M + 1e-9
    ):
        reasons.append(
            "planned_wall_penetration:"
            f"{planned_wall}>{ENTRY_PREVIEW_WALL_LIMIT_M}"
        )
    preview_clearance = preview.get("min_obstacle_clearance_m")
    if preview_clearance is not None and float(preview_clearance) < (
        tolerances.obstacle_clearance_m - 1e-9
    ):
        reasons.append(
            "preview_obstacle_clearance:"
            f"{preview_clearance}<{tolerances.obstacle_clearance_m}"
        )
    return tuple(reasons)


def _preview_hard_reasons(
    candidate: EntryCandidate,
    preview: Mapping[str, Any],
    tolerances: EntryTolerances,
) -> tuple[str, ...]:
    """Hard safety/endpoint checks applied before any joint ranking."""

    if candidate.route is None:
        return ("route_missing",)
    return preview_hard_reasons_from_audit(
        candidate.route, candidate.audit, preview, tolerances
    )


def _candidate_execution_ready(candidate: EntryCandidate) -> bool:
    reachability = candidate.audit.get("reachability") or {}
    return bool(
        reachability.get("overall_reachability")
        == STATUS_FEASIBLE_CLOSED_LOOP
        and reachability.get("execution_ready") is True
    )


def _with_evidence_validity(
    candidates: Sequence[EntryCandidate],
    *,
    evidence: Any,
    validity: Optional[SteeringEvidenceValidity],
) -> tuple[EntryCandidate, ...]:
    """Re-audit candidate reachability against the live evidence validity.

    The builder audits always use the production evidence. In a live recovery
    round a stale/mismatched record must not leave a stale
    ``FEASIBLE_CLOSED_LOOP`` behind, so the audit is recomputed with the
    validity gate. Offline replay with the production object keeps the
    historical audit untouched.
    """

    if validity is None:
        return tuple(candidates)
    live_blocked = (
        validity.mode == EVIDENCE_MODE_LIVE and not validity.live_eligible
    )
    if not live_blocked and evidence is PRODUCTION_CLOSED_LOOP_EVIDENCE:
        # The builder audit is already correct; only attach the validity
        # metadata so the selected candidate carries its provenance.
        metadata = validity.to_metadata()
        annotated: list[EntryCandidate] = []
        for candidate in candidates:
            reachability = (candidate.audit or {}).get("reachability")
            if candidate.route is None or not isinstance(reachability, dict):
                annotated.append(candidate)
                continue
            audit = dict(candidate.audit)
            reachability = dict(reachability)
            reachability["evidence_validity"] = metadata
            audit["reachability"] = reachability
            annotated.append(replace(candidate, audit=audit))
        return tuple(annotated)
    updated: list[EntryCandidate] = []
    for candidate in candidates:
        if candidate.route is None:
            updated.append(candidate)
            continue
        reachability = evaluate_entry_reachability(
            candidate.route,
            closed_loop_evidence=evidence,
            evidence_validity=validity,
        ).to_metadata()
        audit = dict(candidate.audit)
        audit["reachability"] = reachability
        updated.append(replace(candidate, audit=audit))
    return tuple(updated)


def _select(
    candidates: Sequence[EntryCandidate],
    *,
    start_pose: Sequence[float],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    alignment_replan: bool = False,
    alignment_replan_requirement: Optional[dict] = None,
    prefer_execution_ready: bool = False,
) -> EntryCandidateSelection:
    validated = [
        candidate
        for candidate in candidates
        if candidate.status == ENTRY_CANDIDATE_VALIDATED
        and candidate.execution_supported
    ]
    production = next(
        (
            candidate
            for candidate in validated
            if candidate.candidate_id == MANEUVER_PRODUCTION_ROUTE
        ),
        None,
    )
    others = [item for item in validated if item is not production]
    family_groups: dict[str, list[EntryCandidate]] = {}
    for item in others:
        family_groups.setdefault(item.family, []).append(item)
    preview_order: list[EntryCandidate] = []
    if production is not None:
        preview_order.append(production)
    for family in sorted(family_groups):
        group = sorted(
            family_groups[family], key=_geometry_preview_order_key
        )
        preview_order.extend(group[:5])
    previews: dict[str, dict] = {}
    trackable: list[EntryCandidate] = []
    hard_rejections: dict[str, tuple[str, ...]] = {}
    for candidate in preview_order:
        preview = _tracking_preview(
            candidate.route,
            start_pose,
            tolerances=tolerances,
            budget=budget,
        )
        previews[candidate.candidate_id] = preview
        if not preview["ok"]:
            continue
        reasons = _preview_hard_reasons(candidate, preview, tolerances)
        if reasons:
            hard_rejections[candidate.candidate_id] = reasons
            continue
        trackable.append(candidate)
    selected: Optional[EntryCandidate] = None
    if (
        production is not None
        and production in trackable
        and (
            not prefer_execution_ready
            or _candidate_execution_ready(production)
        )
    ):
        # The validated production profile route is never replaced when it is
        # already trackable and passes the joint hard constraints. In an
        # evidence-conditioned recovery round it must also be execution-ready.
        selected = production
    elif trackable:
        pool = (
            [
                item
                for item in trackable
                if _candidate_execution_ready(item)
            ]
            if prefer_execution_ready
            else trackable
        )
        if pool:
            selected = min(
                pool,
                key=lambda item: _joint_selection_key(
                    item, previews[item.candidate_id]
                ),
            )
    marked_candidates = []
    for item in candidates:
        audit = item.audit
        if item.candidate_id in previews:
            audit = dict(item.audit)
            audit["tracking_preview"] = previews[item.candidate_id]
        marked_candidates.append(
            EntryCandidate(
                candidate_id=item.candidate_id,
                family=item.family,
                status=item.status,
                reasons=item.reasons,
                execution_supported=item.execution_supported,
                route=item.route,
                audit=audit,
                directions=item.directions,
                gear_transitions=item.gear_transitions,
                selected=(
                    selected is not None
                    and item.candidate_id == selected.candidate_id
                ),
                parent_candidate_id=item.parent_candidate_id,
                recovery_strategy=item.recovery_strategy,
                rejection_evidence=item.rejection_evidence,
                geometry_delta=item.geometry_delta,
            )
        )
    marked = tuple(marked_candidates)
    if selected is not None:
        selected_meta = next(
            item
            for item in marked
            if item.candidate_id == selected.candidate_id
        )
        selected_reachability = selected_meta.audit.get("reachability")
        execution_ready = bool(
            isinstance(selected_reachability, dict)
            and selected_reachability.get("overall_reachability")
            == STATUS_FEASIBLE_CLOSED_LOOP
        )
        return EntryCandidateSelection(
            status=ENTRY_SELECTION_SELECTED,
            candidates=marked,
            selected=selected_meta,
            execution_ready=execution_ready,
            selected_reachability=selected_reachability,
        )
    unknown = [
        candidate
        for candidate in candidates
        if candidate.status == ENTRY_CANDIDATE_UNKNOWN
    ]
    reasons = ["no_feasible_executable_entry_candidate"]
    for candidate_id, preview in previews.items():
        if not preview["ok"]:
            reasons.append(
                f"{candidate_id}:entry_route_not_trackable:"
                f"max_cross={preview['max_cross_track_m']},"
                f"reached={preview['reached_route_end']}"
            )
        elif candidate_id in hard_rejections:
            reasons.append(
                f"{candidate_id}:joint_hard_constraint:"
                + ",".join(hard_rejections[candidate_id])
            )
    for candidate in candidates[:_MAX_CANDIDATE_REASONS]:
        for reason in candidate.reasons[:2]:
            reasons.append(f"{candidate.candidate_id}:{reason}")
    if unknown:
        status = ENTRY_SELECTION_UNKNOWN
        reasons.insert(0, "entry_clearance_evidence_incomplete")
    else:
        status = ENTRY_SELECTION_INFEASIBLE
    if prefer_execution_ready and selected is None:
        reasons.insert(0, "entry_recovery_no_execution_ready_candidate")
    return EntryCandidateSelection(
        status=status,
        candidates=marked,
        reasons=tuple(dict.fromkeys(reasons)),
        alignment_replan_required=(
            alignment_replan_requirement if alignment_replan else None
        ),
    )


def _merge_candidates(*groups: Sequence[EntryCandidate]) -> tuple[EntryCandidate, ...]:
    merged: dict[str, EntryCandidate] = {}
    for group in groups:
        for candidate in group:
            existing = merged.get(candidate.candidate_id)
            if existing is None or (
                candidate.recovery_strategy is not None
                and existing.recovery_strategy is None
            ):
                merged[candidate.candidate_id] = candidate
    return tuple(merged.values())


def _recovery_metadata(
    *,
    evidence: EntryRecoveryEvidence,
    parent: EntryCandidate,
    generated: Sequence[EntryCandidate],
    selection: EntryCandidateSelection,
    original_status: str,
    original_selected_id: Optional[str],
    closed_loop_evidence: Any = None,
    evidence_validity: Optional[SteeringEvidenceValidity] = None,
) -> dict:
    substantive = [
        candidate
        for candidate in generated
        if (candidate.geometry_delta or {}).get("substantive") is True
    ]
    validated = [
        candidate
        for candidate in generated
        if candidate.status == ENTRY_CANDIDATE_VALIDATED
    ]
    execution_ready = [
        candidate
        for candidate in generated
        if candidate.status == ENTRY_CANDIDATE_VALIDATED
        and _candidate_execution_ready(candidate)
    ]
    return {
        "schema": ENTRY_RECOVERY_SCHEMA,
        "status": (
            RECOVERY_SELECTED
            if selection.selected is not None
            else RECOVERY_EXHAUSTED
        ),
        "parent_candidate_id": parent.candidate_id,
        "original_selection_status": original_status,
        "original_selected_candidate_id": original_selected_id,
        "rejection_evidence": evidence.to_metadata(),
        "evidence_mode": (
            None if evidence_validity is None else evidence_validity.mode
        ),
        "live_eligible": (
            None
            if evidence_validity is None
            else bool(evidence_validity.live_eligible)
        ),
        "evidence_validity": (
            None
            if evidence_validity is None
            else evidence_validity.to_metadata()
        ),
        "strategies": list(evidence.strategies),
        "generated_count": len(generated),
        "substantive_geometry_count": len(substantive),
        "validated_count": len(validated),
        "execution_ready_count": len(execution_ready),
        "selected_candidate_id": (
            None if selection.selected is None else selection.selected.candidate_id
        ),
        "candidate_ids": [item.candidate_id for item in generated],
        "candidate_outcomes": [
            {
                "candidate_id": item.candidate_id,
                "status": item.status,
                "reasons": list(item.reasons),
                "route_length_m": item.route_length_m,
                "required_steer_deg": item.required_steer_deg,
                "min_radius_m": item.min_radius_m,
                "min_obstacle_clearance_m": item.min_clearance_m,
                "overall_reachability": (
                    (item.audit.get("reachability") or {}).get(
                        "overall_reachability"
                    )
                ),
                "geometry_delta": item.geometry_delta,
            }
            for item in generated
        ],
        "vehicle_response_evidence": {
            "source_id": getattr(closed_loop_evidence, "source_id", ""),
            "quality": evidence.evidence_quality,
            "vehicle": getattr(closed_loop_evidence, "vehicle", ""),
            "vehicle_id": getattr(closed_loop_evidence, "vehicle_id", ""),
            "map_name": getattr(closed_loop_evidence, "map_name", ""),
            "captured_at": getattr(closed_loop_evidence, "captured_at", None),
            "source_episode_id": getattr(
                closed_loop_evidence, "source_episode_id", None
            ),
            "source_telemetry_ref": getattr(
                closed_loop_evidence, "source_telemetry_ref", None
            ),
            "measurement_method": getattr(
                closed_loop_evidence, "measurement_method", None
            ),
            "support_envelope_deg": (
                getattr(closed_loop_evidence, "support_envelope_deg", None)
                if getattr(closed_loop_evidence, "support_envelope_deg", None)
                is not None
                else evidence.support_envelope_deg
            ),
            "validity_policy": getattr(
                closed_loop_evidence, "validity_policy", None
            ),
            "speed_range_mps": list(
                getattr(closed_loop_evidence, "speed_range_mps", ())
            ),
            "sample_count": getattr(closed_loop_evidence, "sample_count", 0),
            "high_command_sample_count": getattr(
                closed_loop_evidence, "high_command_sample_count", 0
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
            "provenance": list(evidence.evidence_refs),
            "scope_notes": getattr(closed_loop_evidence, "scope_notes", ""),
            "live_eligible": (
                None
                if evidence_validity is None
                else bool(evidence_validity.live_eligible)
            ),
            "evidence_validity": (
                None
                if evidence_validity is None
                else evidence_validity.to_metadata()
            ),
        },
        "validators": [
            "vln.carla.entry_route.route_geometry_audit",
            "vln.carla.entry_reachability.evaluate_entry_reachability",
            "vln.carla.entry_maneuvers._tracking_preview",
            "vln.parking.entry.EntryBudget",
            "route obstacle clearance/corridor checks",
        ],
    }


def select_entry_route(
    *,
    task_id: str,
    start_pose: Sequence[float],
    production_route: EntryRoute,
    entry_xy: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    max_insertions: int = MAX_ARC_INSERTIONS,
    max_tangent_insertions: int = MAX_TANGENT_INSERTIONS,
    max_scene_maneuvers: int = 120,
    include_reverse: bool = True,
    alignment_target: Any = None,
    include_alignment_replan: bool = True,
    max_replan_poses: int = 12,
    recover_from_rejection: bool = False,
    recovery_closed_loop_evidence: Any = None,
    recovery_evidence_mode: str = EVIDENCE_MODE_LIVE,
    recovery_evidence_policy: Optional[SteeringEvidenceValidityPolicy] = None,
    recovery_evidence_now_utc: Optional[datetime] = None,
    recovery_evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
) -> EntryCandidateSelection:
    """Generate, validate and select one production Entry route.

    ``recover_from_rejection`` enables the CAP-18.01C-04-01 production recovery
    round. It consumes the selected candidate's real rejection audit, generates
    different geometry from that evidence and re-runs every existing validator.
    It never selects a candidate that is not ``execution_ready`` and never
    relaxes a threshold. Without the flag the historical behaviour is unchanged.

    CAP-18.01C-04-02A: in ``live`` mode every candidate audit is recomputed with
    the live evidence validity, so a stale/mismatched record cannot yield
    ``FEASIBLE_CLOSED_LOOP`` or an execution-ready recovery. ``offline`` mode is
    the explicit research/replay path and still reports ``live_eligible=False``.
    """

    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    common = dict(
        task_id=task_id,
        start_pose=start_pose,
        production_route=production_route,
        entry_xy=entry_xy,
        target_pose=target_pose,
        target_heading_rad=target_heading_rad,
        bay_polygon=bay_polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        wheelbase_m=wheelbase_m,
        max_steer_rad=max_steer_rad,
        max_insertions=max_insertions,
    )
    # Stage 1: the existing production route and the cheap straight cut-in.
    core = generate_entry_candidates(
        **common,
        max_scene_maneuvers=0,
        include_reverse=False,
        include_tangent=False,
    )
    recovery_evidence = (
        recovery_closed_loop_evidence or PRODUCTION_CLOSED_LOOP_EVIDENCE
    )
    recovery_validity: Optional[SteeringEvidenceValidity] = None
    if recover_from_rejection:
        recovery_validity = evaluate_steering_evidence_validity(
            recovery_evidence,
            mode=recovery_evidence_mode,
            policy=recovery_evidence_policy,
            now_utc=recovery_evidence_now_utc,
            expectation=recovery_evidence_expectation,
        )
        # Gate stage-1 readiness before it can trigger the early
        # "not triggered" return below.
        core = _with_evidence_validity(
            core,
            evidence=recovery_evidence,
            validity=recovery_validity,
        )
    selection = _select(
        core,
        start_pose=start_pose,
        tolerances=tolerances,
        budget=budget,
    )

    if not recover_from_rejection:
        if not (
            selection.status == ENTRY_SELECTION_SELECTED
            and selection.selected is not None
            and selection.selected.candidate_id == MANEUVER_PRODUCTION_ROUTE
        ):
            candidates = generate_entry_candidates(
                **common,
                max_tangent_insertions=max_tangent_insertions,
                max_scene_maneuvers=max_scene_maneuvers,
                include_reverse=include_reverse,
                include_tangent=True,
            )
            selection = _select(
                candidates,
                start_pose=start_pose,
                tolerances=tolerances,
                budget=budget,
            )
        if (
            selection.status != ENTRY_SELECTION_SELECTED
            and include_alignment_replan
            and alignment_target is not None
        ):
            requirement = _alignment_replan_requirement(
                task_id=task_id,
                current_pose=start_pose,
                alignment_target=alignment_target,
                production_route=production_route,
                entry_xy=entry_xy,
                target_pose=target_pose,
                target_heading_rad=target_heading_rad,
                bay_polygon=bay_polygon,
                footprint=footprint,
                obstacle_points=obstacle_points,
                tolerances=tolerances,
                budget=budget,
                wheelbase_m=float(wheelbase_m),
                max_steer_rad=float(max_steer_rad),
                max_insertions=int(max_insertions),
                max_poses=int(max_replan_poses),
            )
            selection = replace(
                selection, alignment_replan_required=requirement
            )
        return replace(
            selection,
            obstacle_evidence_present=bool(tuple(obstacle_points)),
            source=selection.source,
        )

    # Stage 2: evidence-conditioned recovery. It runs even when stage 1
    # selected a trackable production route, because trackability is not
    # execution readiness.
    original_status = selection.status
    original_selected_id = (
        None if selection.selected is None else selection.selected.candidate_id
    )
    if selection.execution_ready:
        return replace(
            selection,
            obstacle_evidence_present=bool(tuple(obstacle_points)),
            recovery={
                "schema": ENTRY_RECOVERY_SCHEMA,
                "status": RECOVERY_NOT_TRIGGERED,
                "reason": "initial_selection_is_execution_ready",
            },
        )
    parent = selection.selected
    if parent is None:
        parent = next(
            (
                candidate
                for candidate in core
                if candidate.candidate_id == MANEUVER_PRODUCTION_ROUTE
            ),
            core[0] if core else None,
        )
    if parent is None:
        return replace(
            selection,
            obstacle_evidence_present=bool(tuple(obstacle_points)),
            recovery={
                "schema": ENTRY_RECOVERY_SCHEMA,
                "status": RECOVERY_EXHAUSTED,
                "reason": "no_parent_candidate_for_recovery",
            },
        )
    evidence = derive_entry_recovery_evidence(
        parent,
        closed_loop_evidence=recovery_evidence,
        evidence_mode=recovery_evidence_mode,
        evidence_policy=recovery_evidence_policy,
        evidence_now_utc=recovery_evidence_now_utc,
        evidence_expectation=recovery_evidence_expectation,
        evidence_validity=recovery_validity,
    )
    if not evidence.valid:
        blocked = replace(
            selection,
            status=ENTRY_SELECTION_INFEASIBLE,
            selected=None,
            reasons=tuple(
                dict.fromkeys(
                    (
                        "entry_recovery_blocked_invalid_vehicle_evidence",
                        *selection.reasons,
                    )
                )
            ),
            recovery={
                "schema": ENTRY_RECOVERY_SCHEMA,
                "status": RECOVERY_BLOCKED_EVIDENCE,
                "parent_candidate_id": parent.candidate_id,
                "original_selection_status": original_status,
                "original_selected_candidate_id": original_selected_id,
                "rejection_evidence": evidence.to_metadata(),
                "reason": evidence.invalid_reason,
            },
        )
        return replace(
            blocked, obstacle_evidence_present=bool(tuple(obstacle_points))
        )

    stage2 = generate_entry_candidates(
        **common,
        max_tangent_insertions=max_tangent_insertions,
        max_scene_maneuvers=max_scene_maneuvers,
        include_reverse=include_reverse,
        include_tangent=True,
        # CAP-18.03-08-05: the evidence-conditioned recovery must search the
        # same large-radius scene family the wide staging search found. The
        # extra radii are a search-space extension at the unchanged command
        # clamp, not a threshold change.
        radius_factors=(1.1, 1.5, 2.0, 2.5),
    )
    target = _RouteTarget(
        bay_id=production_route.bay_id,
        slot_node_id=production_route.slot_node_id,
        approach_node_id=production_route.approach_node_id,
        bay_polygon=tuple(
            (float(point[0]), float(point[1])) for point in bay_polygon
        ),
        footprint=footprint,
        obstacle_points=tuple(
            (float(point[0]), float(point[1])) for point in obstacle_points
        ),
    )
    recovery_candidates = _evidence_conditioned_candidates(
        task_id=task_id,
        target=target,
        start_pose=tuple(float(value) for value in start_pose),
        target_pose=target_pose,
        target_heading_rad=target_heading_rad,
        obstacle_evidence_present=bool(tuple(obstacle_points)),
        tolerances=tolerances,
        budget=budget,
        evidence=evidence,
        parent=parent,
    )
    stage2 = _with_evidence_validity(
        stage2,
        evidence=recovery_evidence,
        validity=recovery_validity,
    )
    recovery_candidates = _with_evidence_validity(
        recovery_candidates,
        evidence=recovery_evidence,
        validity=recovery_validity,
    )
    combined = _merge_candidates(stage2, recovery_candidates)
    recovered = _select(
        combined,
        start_pose=start_pose,
        tolerances=tolerances,
        budget=budget,
        prefer_execution_ready=True,
    )
    if recovered.selected is None and include_alignment_replan and alignment_target is not None:
        requirement = _alignment_replan_requirement(
            task_id=task_id,
            current_pose=start_pose,
            alignment_target=alignment_target,
            production_route=production_route,
            entry_xy=entry_xy,
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
            wheelbase_m=float(wheelbase_m),
            max_steer_rad=float(max_steer_rad),
            max_insertions=int(max_insertions),
            max_poses=int(max_replan_poses),
        )
        recovered = replace(recovered, alignment_replan_required=requirement)
    metadata = _recovery_metadata(
        evidence=evidence,
        parent=parent,
        generated=recovery_candidates,
        selection=recovered,
        original_status=original_status,
        original_selected_id=original_selected_id,
        closed_loop_evidence=recovery_evidence,
        evidence_validity=recovery_validity,
    )
    return replace(
        recovered,
        obstacle_evidence_present=bool(tuple(obstacle_points)),
        source=recovered.source,
        recovery=metadata,
    )
