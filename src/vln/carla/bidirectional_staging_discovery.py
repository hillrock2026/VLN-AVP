"""CAP-SIM-LOOP-12-WP2-R1 Phase B/D: bidirectional staging discovery.

The production forward-only discovery path is preserved unchanged in
:mod:`vln.carla.forward_staging_discovery`.  This module adds a bidirectional
sibling that generates forward, reverse-only and mixed-direction restaging
candidates from the same staging pose domain, evaluates every maneuver with
:mod:`vln.carla.reverse_staging_evaluation`, and only reports a candidate ready
when both the restaging maneuver and the production Entry route from its
endpoint pass.  Reverse/mixed candidates are always planning-only and never
execution-ready.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.entry_maneuvers import (
    ENTRY_MAX_START_HEADING_ERROR_DEG,
    _smooth_adaptive_precheck,
    _start_compatibility,
    qualify_production_entry_route,
)
from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    evaluate_steering_evidence_validity,
)
from vln.carla.evidence_deadline import (
    deadline_snapshot,
    evidence_deadline_scope,
    raise_if_active_deadline_expired,
)
from vln.carla.forward_staging_discovery import (
    _generate_pose_records as _fsd_generate_pose_records,
    _no_forward_classification,
    _pose_meta,
    _evidence_fingerprint,
    FORWARD_FEASIBLE,
    GEOMETRICALLY_INFEASIBLE,
    REVERSE_REQUIRED,
    REVERSE_UNMEASURED,
    UNKNOWN as FSD_UNKNOWN,
    EXECUTION_SUPPORT_INSUFFICIENT,
)
from vln.carla.parking_geometry import (
    footprint_clearance,
    footprint_polygon_clearance,
    turn_metrics,
)
from vln.carla.performance_instrumentation import (
    fingerprint_payload,
    record_operation,
    traced_operation,
)
from vln.carla.reposition_maneuvers import (
    DEFAULT_ALIGNMENT_BUDGET_M,
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    MAX_STEER_EFF,
    WHEELBASE,
    RepositionManeuver,
    TurnRadiusSupport,
    _DEFAULT_RADIUS_FACTORS,
    derive_forward_only_reposition_maneuvers,
    derive_reposition_maneuvers,
)
from vln.carla.route_control import STEER_COMMAND_LIMIT
from vln.carla.reverse_staging_evaluation import (
    DIRECTION_CLASS_FORWARD_ONLY,
    DIRECTION_CLASS_MIXED,
    DIRECTION_CLASS_REVERSE_ONLY,
    EVALUATION_FEASIBLE,
    EVALUATION_INFEASIBLE,
    EVALUATION_UNKNOWN,
    apply_entry_route_budget,
    evaluate_reposition_candidate,
    maneuver_direction_class,
    obstacle_geometry_metadata,
)
from vln.carla.reverse_staging_profile import (
    PROFILE_MODE_LIVE,
    PROFILE_MODE_OFFLINE_REPLAY,
    ReverseStagingProfile,
    ReverseStagingProfileUse,
    validate_reverse_staging_profile,
)
from vln.carla.route_control import wrap_angle
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA",
    "ENTRY_STATUS_EXECUTION_READY",
    "ENTRY_STATUS_PLANNING_ONLY",
    "ENTRY_STATUS_INFEASIBLE",
    "ENTRY_STATUS_UNKNOWN",
    "CANDIDATE_DISPOSITION_READY",
    "CANDIDATE_DISPOSITION_PLANNING_ONLY",
    "CANDIDATE_DISPOSITION_ENTRY_INFEASIBLE",
    "CANDIDATE_DISPOSITION_ENTRY_UNKNOWN",
    "CANDIDATE_DISPOSITION_RESTAGING_INFEASIBLE",
    "CANDIDATE_DISPOSITION_RESTAGING_UNKNOWN",
    "discover_bidirectional_staging_pose",
]

BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA = (
    "vln.carla.bidirectional_staging_discovery.v1"
)

ENTRY_STATUS_EXECUTION_READY = "ENTRY_EXECUTION_READY"
ENTRY_STATUS_PLANNING_ONLY = "ENTRY_PLANNING_ONLY"
ENTRY_STATUS_INFEASIBLE = "ENTRY_INFEASIBLE"
ENTRY_STATUS_UNKNOWN = "ENTRY_UNKNOWN"

CANDIDATE_DISPOSITION_READY = "READY"
CANDIDATE_DISPOSITION_PLANNING_ONLY = "PLANNING_ONLY_NOT_EXECUTION_READY"
CANDIDATE_DISPOSITION_ENTRY_INFEASIBLE = "ENTRY_INFEASIBLE"
CANDIDATE_DISPOSITION_ENTRY_UNKNOWN = "ENTRY_UNKNOWN"
CANDIDATE_DISPOSITION_RESTAGING_INFEASIBLE = "RESTAGING_INFEASIBLE"
CANDIDATE_DISPOSITION_RESTAGING_UNKNOWN = "RESTAGING_UNKNOWN"

_MIN_RADIUS_M = WHEELBASE / math.tan(MAX_STEER_EFF)
_DEFAULT_MAX_GENERATED_PER_POSE = 100
_DEFAULT_MAX_EVALUATED_PER_POSE = 12
_generate_pose_records = _fsd_generate_pose_records


def _now_utc() -> datetime:
    return datetime.now(timezone.utc)


def _ensure_utc(value: Any) -> Any:
    if isinstance(value, str):
        try:
            value = datetime.fromisoformat(value.replace("Z", "+00:00"))
        except ValueError:
            return value
    if value is not None and getattr(value, "tzinfo", None) is None:
        value = value.replace(tzinfo=timezone.utc)
    return value


def _pose_key(pose: Sequence[float]) -> str:
    return (
        f"{float(pose[0]):.4f},{float(pose[1]):.4f},"
        f"{math.degrees(float(pose[2])):.4f}"
    )


def _forward_supported_radii(
    *,
    forward_support_envelope_deg: Optional[float],
    forward_support_status: Optional[str],
    forward_evidence_valid: bool,
) -> tuple[tuple[float, ...], list[dict]]:
    notes: list[dict] = []
    if not forward_evidence_valid:
        notes.append(
            {
                "status": "REJECTED",
                "reason": "forward_evidence_invalid",
            }
        )
        return (), notes
    declared = (
        forward_support_status
        if forward_support_status is not None
        else (
            "MEASURED_AND_SUPPORTED"
            if forward_support_envelope_deg is not None
            else "UNMEASURED"
        )
    )
    if declared != "MEASURED_AND_SUPPORTED" or forward_support_envelope_deg is None:
        notes.append(
            {
                "status": "REJECTED",
                "reason": f"forward_support_unavailable:{declared}",
            }
        )
        return (), notes
    envelope = float(forward_support_envelope_deg)
    max_steer_deg = math.degrees(MAX_STEER_EFF)
    commandable_deg = max_steer_deg * STEER_COMMAND_LIMIT
    radii: list[float] = []
    for factor in _DEFAULT_RADIUS_FACTORS:
        radius = float(factor) * _MIN_RADIUS_M
        required_steer_deg = math.degrees(
            math.atan(WHEELBASE * (1.0 / radius))
        )
        record = {
            "radius_factor": float(factor),
            "radius_m": round(radius, 6),
            "required_steer_deg": round(required_steer_deg, 4),
        }
        if required_steer_deg > envelope + 1e-9:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": "forward_radius_exceeds_support_envelope",
                    "support_envelope_deg": round(envelope, 4),
                }
            )
        elif required_steer_deg > max_steer_deg + 1e-6:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": "forward_radius_below_physical_minimum",
                    "physical_max_steer_deg": round(max_steer_deg, 4),
                }
            )
        elif required_steer_deg > commandable_deg + 1e-9:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": "forward_radius_exceeds_command_clamp",
                    "commandable_steer_deg": round(commandable_deg, 4),
                }
            )
        else:
            radii.append(radius)
            record["status"] = "USED_AS_SUPPORTED_FORWARD_RADIUS"
        notes.append(record)
    return tuple(radii), notes


def _reverse_measured_radii(
    profile: ReverseStagingProfile,
) -> tuple[tuple[float, ...], tuple[float, ...], list[dict]]:
    """Map exact measured reverse points to motion-space turn radii.

    Positive profile curvature is a positive/LEFT steering command.  Because
    the vehicle moves backwards, the same world yaw change corresponds to the
    opposite motion-space turn: vehicle LEFT curvature is motion-space RIGHT.
    """

    motion_left: list[float] = []
    motion_right: list[float] = []
    notes: list[dict] = []
    for point in profile.points:
        command = float(point.steering_command)
        curvature = float(point.curvature_1_per_m)
        record: dict[str, Any] = {
            "steering_command": round(command, 9),
            "side": point.side,
            "vehicle_curvature_1_per_m": round(curvature, 9),
            "steering_bin": point.steering_bin,
            "sample_count": int(point.sample_count),
            "motion_count": int(point.motion_count),
        }
        if abs(command) <= 1e-9:
            record.update(
                {
                    "status": "STRAIGHT_NO_STEERING_RESPONSE",
                    "reason": "zero_command_requires_no_steering_response",
                }
            )
            notes.append(record)
            continue
        if abs(curvature) <= 1e-9:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": "non_positive_measured_curvature",
                }
            )
            notes.append(record)
            continue
        radius = 1.0 / abs(curvature)
        record["radius_m"] = round(radius, 6)
        expected_side = "LEFT" if command > 0.0 else "RIGHT"
        sign_ok = (
            (expected_side == "LEFT" and curvature > 0.0)
            or (expected_side == "RIGHT" and curvature < 0.0)
        )
        if point.side != expected_side or not sign_ok:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": (
                        "measured_command_response_side_conflict:"
                        f"{point.side}!={expected_side}"
                    ),
                }
            )
            notes.append(record)
            continue
        if abs(command) > STEER_COMMAND_LIMIT + 1e-9:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": (
                        f"measured_command_exceeds_clamp:"
                        f"{command:.6g}>{STEER_COMMAND_LIMIT}"
                    ),
                }
            )
            notes.append(record)
            continue
        if radius < _MIN_RADIUS_M - 1e-6:
            record.update(
                {
                    "status": "REJECTED",
                    "reason": "below_physical_minimum_turning_radius",
                    "physical_min_radius_m": round(_MIN_RADIUS_M, 6),
                }
            )
            notes.append(record)
            continue
        motion_turn = "R" if curvature > 0.0 else "L"
        record["motion_space_turn"] = motion_turn
        record["radius_factor"] = round(radius / _MIN_RADIUS_M, 9)
        record["status"] = "USED_EXACT_MEASURED_RADIUS"
        if motion_turn == "L":
            motion_left.append(radius)
        else:
            motion_right.append(radius)
        notes.append(record)
    return tuple(motion_left), tuple(motion_right), notes


def _measured_radius_factors(profile: ReverseStagingProfile) -> tuple[tuple[float, ...], list[dict]]:
    factors: set[float] = set()
    notes: list[dict] = []
    for point in profile.points:
        if abs(point.steering_command) <= 1e-9:
            continue
        curvature = abs(float(point.curvature_1_per_m))
        if curvature <= 1e-9:
            notes.append(
                {
                    "steering_command": point.steering_command,
                    "status": "REJECTED",
                    "reason": "non_positive_measured_curvature",
                }
            )
            continue
        radius = 1.0 / curvature
        if radius < _MIN_RADIUS_M - 1e-6:
            notes.append(
                {
                    "steering_command": point.steering_command,
                    "measured_curvature_1_per_m": round(curvature, 9),
                    "radius_m": round(radius, 6),
                    "status": "REJECTED",
                    "reason": "below_physical_minimum_turning_radius",
                    "physical_min_radius_m": round(_MIN_RADIUS_M, 6),
                }
            )
            continue
        factor = radius / _MIN_RADIUS_M
        if factor <= 1.0 + 1e-9:
            notes.append(
                {
                    "steering_command": point.steering_command,
                    "measured_curvature_1_per_m": round(curvature, 9),
                    "radius_m": round(radius, 6),
                    "status": "REJECTED",
                    "reason": "radius_factor_not_above_one",
                }
            )
            continue
        factors.add(round(factor, 9))
        notes.append(
            {
                "steering_command": point.steering_command,
                "measured_curvature_1_per_m": round(curvature, 9),
                "radius_m": round(radius, 6),
                "radius_factor": round(factor, 9),
                "status": "USED_AS_DISCRETE_PLANNING_RADIUS",
            }
        )
    return tuple(sorted(factors)), notes


def _canonical_number(value: Any) -> Any:
    number = float(value)
    if not math.isfinite(number):
        return str(number)
    return round(number, 9)


def _candidate_id(
    pose_key: str,
    class_key: str,
    maneuver: RepositionManeuver,
) -> str:
    payload = {
        "schema": "vln.carla.bidirectional_staging_candidate.v1",
        "pose_key": pose_key,
        "candidate_class": class_key,
        "maneuver_id": maneuver.maneuver_id,
        "topology": maneuver.topology,
        "directions": list(maneuver.directions),
        "gear_sequence": list(maneuver.gear_sequence),
        "start_pose": [_canonical_number(value) for value in maneuver.start_pose],
        "goal_pose": [_canonical_number(value) for value in maneuver.goal_pose],
        "radius_m": (
            None
            if maneuver.radius_m is None
            else _canonical_number(maneuver.radius_m)
        ),
        "cusp_poses": [
            [_canonical_number(value) for value in pose]
            for pose in maneuver.cusp_poses
        ],
        "primitives": [
            {
                "kind": primitive.kind,
                "length_m": _canonical_number(primitive.length_m),
                "delta_psi_rad": _canonical_number(primitive.delta_psi_rad),
                "radius_m": (
                    None
                    if primitive.radius_m is None
                    else _canonical_number(primitive.radius_m)
                ),
                "start": [
                    _canonical_number(primitive.start.x),
                    _canonical_number(primitive.start.y),
                    _canonical_number(primitive.start.yaw_rad),
                ],
                "end": [
                    _canonical_number(primitive.end.x),
                    _canonical_number(primitive.end.y),
                    _canonical_number(primitive.end.yaw_rad),
                ],
            }
            for primitive in maneuver.primitives
        ],
    }
    digest = hashlib.sha256(
        json.dumps(
            payload,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
        ).encode("utf-8")
    ).hexdigest()
    return (
        f"{class_key}:{maneuver.topology}:{pose_key}:{digest[:16]}"
    )


def _diverse_maneuvers(
    maneuvers: Sequence[RepositionManeuver],
    *,
    limit: int,
) -> tuple[list[RepositionManeuver], dict]:
    by_key: dict[tuple[str, str], list[RepositionManeuver]] = {}
    for maneuver in maneuvers:
        key = (maneuver_direction_class(maneuver), maneuver.topology)
        by_key.setdefault(key, []).append(maneuver)
    for key in by_key:
        by_key[key].sort(
            key=lambda item: (
                float(item.path_length_m),
                item.maneuver_id,
            )
        )
    selected: list[RepositionManeuver] = []
    keys = sorted(by_key)
    cursor = {key: 0 for key in keys}
    while len(selected) < int(limit):
        progressed = False
        for key in keys:
            index = cursor[key]
            if index >= len(by_key[key]):
                continue
            if len(selected) >= int(limit):
                break
            selected.append(by_key[key][index])
            cursor[key] = index + 1
            progressed = True
        if not progressed:
            break
    return selected, {
        "generated_total": len(maneuvers),
        "evaluated_total": len(selected),
        "groups": {
            f"{key[0]}:{key[1]}": len(value)
            for key, value in by_key.items()
        },
    }


def _entry_kinematic_precheck(
    production_route: Any,
    entry_xy: Sequence[float],
    pose: Sequence[float],
    closed_loop_evidence: Any,
) -> Optional[dict]:
    """Broad-phase fixed-route heading/steer check before the Entry selector.

    It only summarises the fixed profile connector + production arc kinematics
    so an impossible starting pose is visible at candidate-generation time;
    the authoritative Entry selector still decides alternative route families.
    """

    if production_route is None or not hasattr(production_route, "points"):
        return None
    try:
        route_points = tuple(
            (float(point[0]), float(point[1]))
            for point in production_route.points
        )
        entry = (float(entry_xy[0]), float(entry_xy[1]))
        pose_values = tuple(float(value) for value in pose[:3])
    except (TypeError, ValueError, IndexError):
        return None
    if len(route_points) < 3 or len(pose_values) != 3:
        return None
    entry_index = min(
        range(len(route_points)),
        key=lambda index: math.hypot(
            route_points[index][0] - entry[0],
            route_points[index][1] - entry[1],
        ),
    )
    arc = route_points[entry_index:]
    if len(arc) < 2:
        return None
    path: list[tuple[float, float]] = []
    for point in ((pose_values[0], pose_values[1]), *arc):
        if path and math.hypot(
            point[0] - path[-1][0], point[1] - path[-1][1]
        ) <= 1e-6:
            continue
        path.append(point)
    if len(path) < 2:
        return None
    dx = path[1][0] - path[0][0]
    dy = path[1][1] - path[0][1]
    segment = math.hypot(dx, dy)
    heading_error = (
        0.0
        if segment <= 1e-9
        else abs(
            math.degrees(
                wrap_angle(math.atan2(dy, dx) - pose_values[2])
            )
        )
    )
    turn = turn_metrics(
        path,
        wheelbase=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    max_steer = float(turn.get("max_required_steer_deg") or 0.0)
    required_command = max_steer / math.degrees(MAX_STEER_EFF)
    support = getattr(closed_loop_evidence, "support_envelope_deg", None)
    reasons: list[str] = []
    if heading_error > ENTRY_MAX_START_HEADING_ERROR_DEG + 1e-9:
        reasons.append(
            "entry_start_heading_incompatible:"
            f"{heading_error:.3f}>{ENTRY_MAX_START_HEADING_ERROR_DEG:.1f}"
        )
    if not bool(turn.get("kinematically_feasible")):
        reasons.append(
            f"entry_required_steer_exceeds_limit:{max_steer:.3f}>"
            f"{math.degrees(MAX_STEER_EFF):.3f}"
        )
    if required_command > STEER_COMMAND_LIMIT + 1e-9:
        reasons.append(
            "entry_required_command_exceeds_clamp:"
            f"{required_command:.5f}>{STEER_COMMAND_LIMIT:.3f}"
        )
    return {
        "schema": (
            "vln.carla.bidirectional_staging_discovery."
            "entry_kinematic_precheck.v1"
        ),
        "fixed_route_points_source": "production_route_arc_suffix",
        "start_heading_error_deg": round(heading_error, 3),
        "max_required_steer_deg": round(max_steer, 3),
        "required_command": round(required_command, 5),
        "support_envelope_deg": support,
        "heading_compatible": bool(
            heading_error <= ENTRY_MAX_START_HEADING_ERROR_DEG + 1e-9
        ),
        "steering_within_45_deg": bool(
            bool(turn.get("kinematically_feasible"))
        ),
        "steering_within_command_clamp": bool(
            required_command <= STEER_COMMAND_LIMIT + 1e-9
        ),
        "feasible_fixed_route_kinematics": not reasons,
        "reasons": reasons,
        "non_claim": (
            "fixed-route broad-phase kinematics only; alternative Entry "
            "families and the authoritative selector are still evaluated"
        ),
    }


def _evaluate_entry_endpoint(
    *,
    task_id: str,
    pose: tuple[float, float, float],
    entry_route_selector: Callable[..., Any],
    obstacle_points: Sequence[Sequence[float]],
    closed_loop_evidence: Any,
    evidence_expectation: Any,
    tolerances: EntryTolerances,
    budget: EntryBudget,
    require_tracking_preview: bool,
    selector_source: str,
    qualification_fn: Callable[..., Any],
    obstacle_geometry_missing: bool,
    footprint: Any = None,
    dynamic_obstacle_constraint: Any = None,
) -> dict:
    if obstacle_geometry_missing:
        return {
            "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA + ".entry",
            "status": ENTRY_STATUS_UNKNOWN,
            "ok": False,
            "execution_ready": False,
            "start_compatibility": {
                "checked": False,
                "ok": False,
                "reasons": ["entry_obstacle_geometry_missing"],
            },
            "reasons": ["entry_obstacle_geometry_missing"],
            "invoked": False,
        }
    try:
        qualification = qualification_fn(
            task_id=task_id,
            start_pose=pose,
            entry_route_selector=entry_route_selector,
            obstacle_points=tuple(obstacle_points),
            closed_loop_evidence=closed_loop_evidence,
            evidence_expectation=evidence_expectation,
            tolerances=tolerances,
            budget=budget,
            require_tracking_preview=bool(require_tracking_preview),
            include_alignment_replan=False,
            selector_source=selector_source,
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return {
            "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA + ".entry",
            "status": ENTRY_STATUS_UNKNOWN,
            "ok": False,
            "execution_ready": False,
            "start_compatibility": {
                "checked": False,
                "ok": False,
                "reasons": [
                    f"entry_qualification_error:{type(error).__name__}:{error}"
                ],
            },
            "reasons": [
                f"entry_qualification_error:{type(error).__name__}:{error}"
            ],
            "invoked": True,
        }
    route = getattr(qualification, "route", None)
    start_reasons: list[str] = []
    checked = False
    if route is not None and hasattr(route, "points"):
        try:
            start_reason = _start_compatibility(route, pose)
            checked = True
            if start_reason is not None:
                start_reasons.append(f"entry_start_compatibility:{start_reason}")
        except Exception as error:  # noqa: BLE001
            checked = True
            start_reasons.append(
                f"entry_start_compatibility_error:{type(error).__name__}:{error}"
            )
    else:
        start_reasons.append(
            "entry_start_compatibility_unchecked_route_missing"
        )
    qualification_reasons = [
        str(item) for item in (getattr(qualification, "reasons", ()) or ())
    ]
    dynamic_check = None
    dynamic_reasons: list[str] = []
    if (
        dynamic_obstacle_constraint is not None
        and route is not None
        and footprint is not None
    ):
        dynamic_check = dynamic_obstacle_constraint.check_route(
            route,
            footprint,
            required_clearance_m=float(tolerances.obstacle_clearance_m),
            scope="entry_route",
            candidate_id=getattr(qualification, "candidate_id", None),
        )
        if dynamic_check.get("status") != "CLEAR":
            dynamic_reasons = list(
                dynamic_check.get("reasons")
                or ("dynamic_obstacle_conflict",)
            )
    reasons = list(
        dict.fromkeys(
            [*qualification_reasons, *start_reasons, *dynamic_reasons]
        )
    )
    ok = (
        bool(getattr(qualification, "ok", False))
        and not start_reasons
        and not dynamic_reasons
    )
    execution_ready = bool(
        ok
        and getattr(qualification, "execution_ready", False)
        and not start_reasons
    )
    overall = getattr(qualification, "overall_reachability", None)
    if execution_ready:
        status = ENTRY_STATUS_EXECUTION_READY
    elif ok:
        status = ENTRY_STATUS_PLANNING_ONLY
    elif (
        dynamic_check is not None
        and dynamic_check.get("status") == "CONFLICT"
    ):
        status = ENTRY_STATUS_INFEASIBLE
    elif (
        dynamic_check is not None
        and dynamic_check.get("status") == "UNKNOWN"
    ) or overall == "UNKNOWN" or any(
        token in " ".join(reasons).lower()
        for token in ("unknown", "evidence_missing", "unavailable", "conflict")
    ):
        status = ENTRY_STATUS_UNKNOWN
    else:
        status = ENTRY_STATUS_INFEASIBLE
    return {
        "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA + ".entry",
        "status": status,
        "ok": ok,
        "execution_ready": execution_ready,
        "overall_reachability": overall,
        "required_steer_deg": getattr(qualification, "required_steer_deg", None),
        "support_envelope_deg": getattr(
            qualification, "support_envelope_deg", None
        ),
        "min_obstacle_clearance_m": getattr(
            qualification, "min_obstacle_clearance_m", None
        ),
        "route_length_m": getattr(qualification, "route_length_m", None),
        "tracking_preview": (
            dict(qualification.tracking_preview)
            if isinstance(getattr(qualification, "tracking_preview", None), Mapping)
            else None
        ),
        "start_existing_compatibility": {
            "checked": checked,
            "ok": not start_reasons,
            "reasons": list(start_reasons),
            "start_offset_m": getattr(qualification, "start_offset_m", None),
            "start_heading_error_deg": getattr(
                qualification, "start_heading_error_deg", None
            ),
        },
        "reasons": reasons,
        "dynamic_obstacle_check": dynamic_check,
        "invoked": True,
    }


def _finalize_candidate_disposition(
    candidate: dict,
    *,
    entry: Mapping[str, Any],
) -> dict:
    restaging_status = candidate.get("status")
    entry_status = entry.get("status")
    evaluation_feasible = restaging_status == EVALUATION_FEASIBLE
    is_forward_only = (
        candidate.get("direction_class") == DIRECTION_CLASS_FORWARD_ONLY
    )
    if not evaluation_feasible:
        disposition = (
            CANDIDATE_DISPOSITION_RESTAGING_UNKNOWN
            if restaging_status == EVALUATION_UNKNOWN
            else CANDIDATE_DISPOSITION_RESTAGING_INFEASIBLE
        )
        execution_ready = False
    elif entry_status == ENTRY_STATUS_UNKNOWN:
        disposition = CANDIDATE_DISPOSITION_ENTRY_UNKNOWN
        execution_ready = False
    elif entry_status != ENTRY_STATUS_EXECUTION_READY:
        disposition = CANDIDATE_DISPOSITION_ENTRY_INFEASIBLE
        execution_ready = False
    elif is_forward_only:
        disposition = CANDIDATE_DISPOSITION_READY
        execution_ready = True
    else:
        disposition = CANDIDATE_DISPOSITION_PLANNING_ONLY
        execution_ready = False
    final = dict(candidate)
    candidate_dynamic = candidate.get("dynamic_obstacle_check") or {}
    entry_dynamic = entry.get("dynamic_obstacle_check") or {}
    dynamic_reasons = list(
        dict.fromkeys(
            [
                *(
                    (candidate_dynamic.get("reasons") or ())
                    if isinstance(candidate_dynamic, Mapping)
                    else ()
                ),
                *(
                    (entry_dynamic.get("reasons") or ())
                    if isinstance(entry_dynamic, Mapping)
                    else ()
                ),
            ]
        )
    )
    dynamic_evidence_ids = sorted(
        {
            *(
                (candidate_dynamic.get("evidence_ids") or ())
                if isinstance(candidate_dynamic, Mapping)
                else ()
            ),
            *(
                (entry_dynamic.get("evidence_ids") or ())
                if isinstance(entry_dynamic, Mapping)
                else ()
            ),
        }
    )
    final.update(
        {
            "entry_evaluation": dict(entry),
            "entry_status": entry_status,
            "disposition": disposition,
            "execution_ready": bool(execution_ready),
            "reverse_execution_ready": False,
            "staging_execution_ready": False,
            "planning_ready": bool(evaluation_feasible and entry_status == ENTRY_STATUS_EXECUTION_READY),
            "dynamic_obstacle_rejection_reasons": dynamic_reasons,
            "dynamic_obstacle_consumed_evidence_ids": dynamic_evidence_ids,
        }
    )
    return final


def discover_bidirectional_staging_pose(
    *,
    task_id: str,
    current_pose: Sequence[float],
    production_route: Any = None,
    entry_xy: Sequence[float] = (0.0, 0.0),
    target_pose: Sequence[float] = (0.0, 0.0),
    target_heading_rad: float = 0.0,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Any,
    obstacle_points: Sequence[Sequence[float]],
    tolerances: Optional[EntryTolerances] = None,
    budget: Optional[EntryBudget] = None,
    boundary_clearance_m: Optional[float] = None,
    closed_loop_evidence: Any = None,
    evidence_expectation: Any = None,
    evidence_validity: Any = None,
    entry_route_selector: Optional[Callable[..., Any]] = None,
    entry_route_selector_source: str = "ENTRY_ROUTE_SELECTORS",
    alignment_reference_xy: Sequence[float] = (-4.0, -17.19),
    alignment_reference_heading_rad: float = -math.pi / 2.0,
    lateral_offsets: Sequence[float] = (-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0),
    longitudinal_offsets: Sequence[float] = (0.0, 0.5, 1.0, 2.0, 3.0),
    heading_offsets_deg: Sequence[float] = (0.0, -3.0, 3.0),
    region_y_min: Optional[float] = None,
    region_y_max: Optional[float] = None,
    max_candidates: Optional[int] = None,
    max_selector_invocations: int = 20,
    require_tracking_preview: bool = True,
    evidence_deadline: Any = None,
    evidence_clock: Optional[Callable[[], Any]] = None,
    performance_recorder: Any = None,
    reverse_profile: Optional[ReverseStagingProfile] = None,
    reverse_profile_mode: str = PROFILE_MODE_LIVE,
    reverse_profile_now_utc: Optional[datetime] = None,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_vehicle_type_id: Optional[str] = None,
    allow_offline_evidence: bool = False,
    obstacle_geometry_source: Optional[str] = None,
    entry_qualification_fn: Optional[Callable[..., Any]] = None,
    max_generated_per_pose: int = _DEFAULT_MAX_GENERATED_PER_POSE,
    max_evaluated_per_pose: int = _DEFAULT_MAX_EVALUATED_PER_POSE,
    include_reeds_shepp: bool = False,
    preview_uncertainty_sigma: float = 1.0,
    max_poses: Optional[int] = None,
    dynamic_obstacle_constraint: Any = None,
) -> dict:
    """Discover forward, reverse-only and mixed staging candidates."""

    started = time.monotonic()
    current_pose = (
        float(current_pose[0]),
        float(current_pose[1]),
        float(current_pose[2]),
    )
    if len(bay_polygon) < 3:
        raise ValueError("bay_polygon needs at least three points")
    tolerances = tolerances or EntryTolerances()
    budget = budget or EntryBudget()
    boundary_required = float(
        boundary_clearance_m
        if boundary_clearance_m is not None
        else 0.10
    )
    obstacle_provenance = obstacle_geometry_metadata(
        obstacle_points, source=obstacle_geometry_source
    )
    obstacle_geometry_missing = obstacle_provenance["status"] != "PROVIDED"
    qualification_fn = entry_qualification_fn or qualify_production_entry_route
    clock = evidence_clock

    def _now():
        if clock is not None:
            return clock()
        return _now_utc()

    started_now = _now()

    def _deadline_expired() -> bool:
        if evidence_deadline is None:
            return False
        try:
            return bool(evidence_deadline.expired(_ensure_utc(_now())))
        except Exception:  # noqa: BLE001 - fail closed
            return True

    if evidence_validity is None:
        evidence_validity = evaluate_steering_evidence_validity(
            closed_loop_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=evidence_expectation,
        )
    forward_usable = bool(
        getattr(evidence_validity, "live_eligible", False)
        or (
            allow_offline_evidence
            and getattr(evidence_validity, "valid", False)
        )
    )
    forward_support_envelope = getattr(
        closed_loop_evidence, "support_envelope_deg", None
    )
    forward_support_status = (
        "MEASURED_AND_SUPPORTED"
        if forward_support_envelope is not None
        else "UNMEASURED"
    )
    forward_evidence_provenance = {
        "schema": "vln.carla.bidirectional_staging_discovery.forward_evidence.v1",
        "source_id": getattr(closed_loop_evidence, "source_id", None),
        "captured_at": getattr(closed_loop_evidence, "captured_at", None),
        "support_envelope_deg": forward_support_envelope,
        "quality": getattr(closed_loop_evidence, "quality", None),
        "live_eligible": bool(
            getattr(evidence_validity, "live_eligible", False)
        ),
        "valid": bool(getattr(evidence_validity, "valid", False)),
        "offline_replay_allowed": bool(allow_offline_evidence),
        "fingerprint": _evidence_fingerprint(
            closed_loop_evidence, evidence_validity
        ),
    }

    profile_use: Optional[ReverseStagingProfileUse] = None
    if reverse_profile is not None:
        profile_use = validate_reverse_staging_profile(
            reverse_profile,
            mode=reverse_profile_mode,
            now_utc=reverse_profile_now_utc or _ensure_utc(_now()),
            expected_vehicle_configuration_hash=expected_vehicle_configuration_hash,
            expected_vehicle_type_id=expected_vehicle_type_id,
        )

    if _deadline_expired():
        return {
            "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA,
            "status": "UNKNOWN",
            "decision": "SAFE_STOP",
            "forward_only": False,
            "bidirectional": True,
            "candidates": [],
            "pose_dispositions": [],
            "reasons": ["evidence_expired_before_bidirectional_staging_search"],
            "selection": {"selected": None, "selected_planning": None},
        }
    if not forward_usable:
        return {
            "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA,
            "status": "UNKNOWN",
            "decision": "SAFE_STOP",
            "forward_only": False,
            "bidirectional": True,
            "candidates": [],
            "pose_dispositions": [],
            "reasons": ["forward_closed_loop_evidence_not_live_eligible"],
            "forward_evidence": forward_evidence_provenance,
            "reverse_profile": (
                None if reverse_profile is None else reverse_profile.to_metadata()
            ),
            "reverse_profile_use": (
                None if profile_use is None else profile_use.to_metadata()
            ),
            "obstacle_geometry": obstacle_provenance,
            "selection": {"selected": None, "selected_planning": None},
        }
    if entry_route_selector is None:
        return {
            "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA,
            "status": "UNKNOWN",
            "decision": "SAFE_STOP",
            "forward_only": False,
            "bidirectional": True,
            "candidates": [],
            "pose_dispositions": [],
            "reasons": ["entry_route_selector_unavailable"],
            "obstacle_geometry": obstacle_provenance,
            "selection": {"selected": None, "selected_planning": None},
        }

    pose_records = _generate_pose_records(
        current_pose=current_pose,
        target_pose=target_pose,
        target_heading_rad=target_heading_rad,
        reference_xy=alignment_reference_xy,
        reference_heading_rad=alignment_reference_heading_rad,
        lateral_offsets=lateral_offsets,
        longitudinal_offsets=longitudinal_offsets,
        heading_offsets_deg=heading_offsets_deg,
        region_y_min=region_y_min,
        region_y_max=region_y_max,
    )
    domain_pose_count = len(pose_records)
    for original_index, record in enumerate(pose_records):
        record["generation_index"] = original_index
        record["entry_kinematic_precheck"] = _entry_kinematic_precheck(
            production_route,
            entry_xy,
            record["pose"],
            closed_loop_evidence,
        )
        record["adaptive_entry_precheck"] = _smooth_adaptive_precheck(
            start_pose=record["pose"],
            target_pose=target_pose,
            target_heading_rad=target_heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            tolerances=tolerances,
            budget=budget,
        )
    prechecks = [
        record.get("entry_kinematic_precheck") for record in pose_records
    ]
    if production_route is not None and any(prechecks):
        pose_records.sort(
            key=lambda record: (
                0
                if (record.get("adaptive_entry_precheck") or {}).get(
                    "feasible"
                )
                else 1
                if (record.get("entry_kinematic_precheck") or {}).get(
                    "feasible_fixed_route_kinematics"
                )
                else 2,
                int(record.get("generation_index") or 0),
            )
        )
    if max_poses is not None:
        pose_records = pose_records[: int(max_poses)]
    for index, record in enumerate(pose_records):
        record["index"] = index
        record["direction_class"] = None
        record["classification"] = FSD_UNKNOWN
        record["disposition"] = "NOT_EVALUATED"
        record["reasons"] = []
        record["pose_clearances"] = None
        record["candidates"] = []
    poses_enumerated = len(pose_records)
    per_direction_evaluation_limit = max(
        1,
        int(max_generated_per_pose),
        int(max_evaluated_per_pose),
    )

    profile_usable = bool(
        reverse_profile is not None
        and profile_use is not None
        and profile_use.usable
    )
    measured_factors: tuple[float, ...] = ()
    measured_radius_notes: list[dict] = []
    reverse_motion_left_radii: tuple[float, ...] = ()
    reverse_motion_right_radii: tuple[float, ...] = ()
    if reverse_profile is not None:
        measured_factors, _legacy_notes = _measured_radius_factors(
            reverse_profile
        )
        (
            reverse_motion_left_radii,
            reverse_motion_right_radii,
            measured_radius_notes,
        ) = _reverse_measured_radii(reverse_profile)
    forward_supported_radii, forward_support_notes = _forward_supported_radii(
        forward_support_envelope_deg=forward_support_envelope,
        forward_support_status=forward_support_status,
        forward_evidence_valid=forward_usable,
    )
    turn_support = TurnRadiusSupport(
        forward_motion_left_m=forward_supported_radii,
        forward_motion_right_m=forward_supported_radii,
        reverse_motion_left_m=reverse_motion_left_radii,
        reverse_motion_right_m=reverse_motion_right_radii,
    )
    reverse_common_radii = turn_support.common_radii(DIRECTION_REVERSE)
    forward_common_radii = turn_support.common_radii(DIRECTION_FORWARD)
    measured_support_inventory = {
        "schema": (
            "vln.carla.bidirectional_staging_discovery."
            "measured_support_inventory.v1"
        ),
        "semantics": {
            "vehicle_frame": (
                "x forward, y left, yaw CCW; vehicle curvature is "
                "delta_yaw_rad / signed_longitudinal_displacement"
            ),
            "curvature_sign": (
                "positive vehicle curvature == positive/LEFT steering command; "
                "in reverse signed_longitudinal_displacement is negative"
            ),
            "reverse_motion_space_mapping": (
                "reverse motion-space left turn (delta_psi_rad > 0) has "
                "negative vehicle curvature == RIGHT steering command; "
                "motion-space right turn == LEFT steering command"
            ),
            "exact_matching": (
                "discrete measured points only; no interpolation, no "
                "extrapolation, no left/right averaging"
            ),
        },
        "reverse": {
            "available": reverse_profile is not None,
            "usable": profile_usable,
            "profile_id": (
                None if reverse_profile is None else reverse_profile.profile_id
            ),
            "qualification_status": (
                None
                if reverse_profile is None
                else reverse_profile.qualification_status
            ),
            "vehicle_configuration_hash": (
                None
                if reverse_profile is None
                else reverse_profile.vehicle_configuration_hash
            ),
            "vehicle_type_id": (
                None if reverse_profile is None else reverse_profile.vehicle_type_id
            ),
            "unmeasured_steer_bins": (
                []
                if reverse_profile is None
                else list(reverse_profile.unmeasured_steer_bins)
            ),
            "measured_points": measured_radius_notes,
            "steering_commands": (
                []
                if reverse_profile is None
                else [round(float(p.steering_command), 9) for p in reverse_profile.points]
            ),
            "reverse_motion_left_radii_m": [
                round(float(value), 9) for value in reverse_motion_left_radii
            ],
            "reverse_motion_right_radii_m": [
                round(float(value), 9) for value in reverse_motion_right_radii
            ],
            "common_opposite_turn_radii_m": [
                round(float(value), 9) for value in reverse_common_radii
            ],
        },
        "forward": {
            "support_status": forward_support_status,
            "support_envelope_deg": forward_support_envelope,
            "evidence_valid": bool(forward_usable),
            "evidence_provenance": forward_evidence_provenance,
            "radius_candidates": forward_support_notes,
            "supported_radii_m": [
                round(float(value), 9) for value in forward_supported_radii
            ],
            "common_opposite_turn_radii_m": [
                round(float(value), 9) for value in forward_common_radii
            ],
        },
    }

    all_candidates: list[dict] = []
    pose_dispositions: list[dict] = []
    max_candidates_limit = max_candidates
    forward_generated_total = 0
    reverse_mixed_generated_total = 0

    for record in pose_records:
        pose = record["pose"]
        pose_key = _pose_key(pose)
        if _deadline_expired():
            record["classification"] = FSD_UNKNOWN
            record["disposition"] = "UNEVALUATED_EVIDENCE_EXPIRED"
            record["reasons"] = ["evidence_expired_during_bidirectional_search"]
            pose_dispositions.append(
                {
                    "pose": record["pose_meta"],
                    "staging_family": record.get("staging_family"),
                    "classification": record["classification"],
                    "disposition": record["disposition"],
                    "reasons": list(record["reasons"]),
                    "pose_clearances": None,
                    "candidate_counts": {
                        "forward": 0,
                        "reverse": 0,
                        "mixed": 0,
                    },
                    "entry_status": "NOT_EVALUATED",
                    "dispositions": [],
                }
            )
            continue
        if region_y_min is not None and pose[1] < float(region_y_min) - 1e-9:
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = GEOMETRICALLY_INFEASIBLE
            record["reasons"] = ["outside_alignment_region_south_boundary"]
            pose_dispositions.append(
                {
                    "pose": record["pose_meta"],
                    "staging_family": record.get("staging_family"),
                    "classification": record["classification"],
                    "disposition": record["disposition"],
                    "reasons": list(record["reasons"]),
                    "pose_clearances": None,
                    "candidate_counts": {"forward": 0, "reverse": 0, "mixed": 0},
                    "entry_status": "NOT_EVALUATED",
                    "dispositions": [],
                }
            )
            continue

        obstacle_at_pose = footprint_clearance(
            pose[0], pose[1], pose[2], footprint, obstacle_points
        ).get("min_clearance_m")
        boundary_at_pose = footprint_polygon_clearance(
            pose[0], pose[1], pose[2], footprint, bay_polygon
        ).get("min_clearance_m")
        pose_clearances = {
            "min_obstacle_clearance_m": obstacle_at_pose,
            "min_boundary_clearance_m": boundary_at_pose,
            "obstacle_geometry_status": obstacle_provenance["status"],
        }
        record["pose_clearances"] = pose_clearances
        if obstacle_at_pose is None:
            # Missing obstacle geometry must not be turned into a pose-clear
            # pass; candidate evaluation below keeps the clearance UNKNOWN and
            # the final status SAFE_STOP.  We still evaluate geometry/topology
            # so the exact blocker remains traceable.
            pose_clearances["status"] = "UNKNOWN_OBSTACLE_GEOMETRY"
        elif float(obstacle_at_pose) < float(
            tolerances.obstacle_clearance_m
        ) - 1e-9:
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = "GEOMETRICALLY_INFEASIBLE"
            record["reasons"] = ["staging_pose_obstacle_clearance"]
            pose_dispositions.append(
                {
                    "pose": record["pose_meta"],
                    "staging_family": record.get("staging_family"),
                    "classification": record["classification"],
                    "disposition": record["disposition"],
                    "reasons": list(record["reasons"]),
                    "pose_clearances": pose_clearances,
                    "candidate_counts": {"forward": 0, "reverse": 0, "mixed": 0},
                    "entry_status": "NOT_EVALUATED",
                    "dispositions": [],
                }
            )
            continue
        if (
            boundary_at_pose is None
            or float(boundary_at_pose)
            < boundary_required - 1e-9
        ):
            record["classification"] = GEOMETRICALLY_INFEASIBLE
            record["disposition"] = GEOMETRICALLY_INFEASIBLE
            record["reasons"] = ["staging_pose_boundary_clearance"]
            pose_dispositions.append(
                {
                    "pose": record["pose_meta"],
                    "staging_family": record.get("staging_family"),
                    "classification": record["classification"],
                    "disposition": record["disposition"],
                    "reasons": list(record["reasons"]),
                    "pose_clearances": pose_clearances,
                    "candidate_counts": {"forward": 0, "reverse": 0, "mixed": 0},
                    "entry_status": "NOT_EVALUATED",
                    "dispositions": [],
                }
            )
            continue
        if dynamic_obstacle_constraint is not None:
            dynamic_pose_check = dynamic_obstacle_constraint.check_poses(
                [pose],
                footprint,
                required_clearance_m=float(tolerances.obstacle_clearance_m),
                scope="staging_pose",
                candidate_id=(
                    f"pose:{pose[0]:.4f},{pose[1]:.4f},"
                    f"{math.degrees(pose[2]):.4f}"
                ),
            )
            record["dynamic_pose_check"] = dynamic_pose_check
            if dynamic_pose_check.get("status") != "CLEAR":
                record["classification"] = (
                    FSD_UNKNOWN
                    if dynamic_pose_check.get("status") == "UNKNOWN"
                    else GEOMETRICALLY_INFEASIBLE
                )
                record["disposition"] = record["classification"]
                record["reasons"] = list(
                    dynamic_pose_check.get("reasons")
                    or ("dynamic_obstacle_conflict",)
                )[:10]
                pose_dispositions.append(
                    {
                        "pose": record["pose_meta"],
                        "staging_family": record.get("staging_family"),
                        "classification": record["classification"],
                        "disposition": record["disposition"],
                        "reasons": list(record["reasons"]),
                        "pose_clearances": pose_clearances,
                        "dynamic_pose_check": dynamic_pose_check,
                        "candidate_counts": {
                            "forward": 0,
                            "reverse": 0,
                            "mixed": 0,
                        },
                        "entry_status": "NOT_EVALUATED",
                        "dispositions": [],
                    }
                )
                continue

        maneuvers: list[tuple[str, RepositionManeuver]] = []
        try:
            forward_maneuvers = derive_forward_only_reposition_maneuvers(
                start_pose=current_pose,
                goal_pose=pose,
                max_path_length_m=float(budget.max_total_distance_m),
                turn_support=turn_support,
            )
        except Exception as error:  # noqa: BLE001
            record["classification"] = FSD_UNKNOWN
            record["disposition"] = "FORWARD_MANEUVER_GENERATION_ERROR"
            record["reasons"] = [
                f"forward_maneuver_generation_error:"
                f"{type(error).__name__}:{error}"
            ]
            forward_maneuvers = ()

        forward_generated_total += len(forward_maneuvers)
        forward_evaluated = forward_maneuvers[
            : max(1, int(max_generated_per_pose))
        ]
        record["forward_maneuver_generation"] = {
            "generated_total": len(forward_maneuvers),
            "evaluated_total": len(forward_evaluated),
            "evaluation_limit": per_direction_evaluation_limit,
            "support_aligned": True,
        }
        for maneuver in forward_evaluated:
            maneuvers.append(("forward", maneuver))

        reverse_generated_meta: dict = {
            "generated_total": 0,
            "evaluated_total": 0,
            "groups": {},
        }
        reverse_maneuvers: list[RepositionManeuver] = []
        if profile_usable:
            radius_factors = (
                measured_factors
                if measured_factors
                else tuple(_DEFAULT_RADIUS_FACTORS)
            )
            try:
                generated = derive_reposition_maneuvers(
                    start_pose=current_pose,
                    goal_pose=pose,
                    radius_factors=radius_factors,
                    max_path_length_m=float(budget.max_total_distance_m),
                    max_candidates=int(max_generated_per_pose),
                    include_reeds_shepp=bool(include_reeds_shepp),
                    turn_support=turn_support,
                )
            except Exception as error:  # noqa: BLE001
                generated = ()
                record.setdefault("generation_errors", []).append(
                    f"reposition_maneuver_generation_error:"
                    f"{type(error).__name__}:{error}"
                )
            generated_rm = [
                maneuver
                for maneuver in generated
                if maneuver_direction_class(maneuver)
                in (DIRECTION_CLASS_REVERSE_ONLY, DIRECTION_CLASS_MIXED)
            ]
            reverse_generated_meta["generated_total_before_filter"] = len(generated)
            reverse_mixed_generated_total += len(generated_rm)
            reverse_maneuvers, reverse_generated_meta = _diverse_maneuvers(
                generated_rm, limit=per_direction_evaluation_limit
            )
            reverse_generated_meta["evaluation_limit"] = (
                per_direction_evaluation_limit
            )
            reverse_generated_meta["generated_total_before_filter"] = len(generated)
            for maneuver in reverse_maneuvers:
                class_key = (
                    "reverse"
                    if maneuver_direction_class(maneuver)
                    == DIRECTION_CLASS_REVERSE_ONLY
                    else "mixed"
                )
                maneuvers.append((class_key, maneuver))
        record["reverse_maneuver_generation"] = reverse_generated_meta

        pose_candidates: list[dict] = []
        for class_key, maneuver in maneuvers:
            candidate_id = _candidate_id(pose_key, class_key, maneuver)
            evaluation = evaluate_reposition_candidate(
                maneuver,
                profile=reverse_profile,
                profile_use=profile_use,
                forward_support_envelope_deg=forward_support_envelope,
                forward_support_status=forward_support_status,
                forward_evidence_valid=forward_usable,
                forward_evidence_provenance=forward_evidence_provenance,
                footprint=footprint,
                obstacle_points=obstacle_points,
                bay_polygon=bay_polygon,
                tolerances=tolerances,
                budget=budget,
                boundary_clearance_m=boundary_required,
                total_budget_m=float(budget.max_total_distance_m),
                alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
                entry_route_length_m=None,
                obstacle_geometry_source=obstacle_geometry_source,
                require_preview=bool(require_tracking_preview),
                preview_uncertainty_sigma=preview_uncertainty_sigma,
                dynamic_obstacle_constraint=dynamic_obstacle_constraint,
            )
            evaluation["candidate_id"] = candidate_id
            evaluation["pose"] = dict(record["pose_meta"])
            evaluation["pose_key"] = pose_key
            evaluation["staging_family"] = record.get("staging_family")
            evaluation["candidate_class"] = class_key
            evaluation["maneuver"] = maneuver.to_metadata()
            evaluation["start_offset_m"] = round(
                math.hypot(
                    pose[0] - current_pose[0],
                    pose[1] - current_pose[1],
                ),
                4,
            )
            evaluation["heading_delta_deg"] = round(
                math.degrees(
                    abs(wrap_angle(pose[2] - current_pose[2]))
                ),
                4,
            )
            evaluation["entry_kinematic_precheck"] = record.get(
                "entry_kinematic_precheck"
            )
            evaluation["adaptive_entry_precheck"] = record.get(
                "adaptive_entry_precheck"
            )
            pose_candidates.append(evaluation)

        # Entry endpoint evaluation: one call per pose that generated at least
        # one restaging maneuver.  A planning candidate is never READY without
        # an Entry execution-ready endpoint.
        if pose_candidates:
            entry = _evaluate_entry_endpoint(
                task_id=task_id,
                pose=pose,
                entry_route_selector=entry_route_selector,
                obstacle_points=obstacle_points,
                closed_loop_evidence=closed_loop_evidence,
                evidence_expectation=evidence_expectation,
                tolerances=tolerances,
                budget=budget,
                require_tracking_preview=bool(require_tracking_preview),
                selector_source=entry_route_selector_source,
                qualification_fn=qualification_fn,
                obstacle_geometry_missing=obstacle_geometry_missing,
                footprint=footprint,
                dynamic_obstacle_constraint=dynamic_obstacle_constraint,
            )
            entry_length = entry.get("route_length_m")
            finalized = []
            for candidate in pose_candidates:
                candidate_with_budget = apply_entry_route_budget(
                    candidate,
                    entry_route_length_m=entry_length,
                    total_budget_m=float(budget.max_total_distance_m),
                    alignment_budget_m=float(DEFAULT_ALIGNMENT_BUDGET_M),
                )
                candidate_with_budget["maneuver"] = candidate["maneuver"]
                candidate_with_budget["pose"] = candidate["pose"]
                candidate_with_budget["pose_key"] = candidate["pose_key"]
                candidate_with_budget["staging_family"] = candidate[
                    "staging_family"
                ]
                candidate_with_budget["candidate_class"] = candidate[
                    "candidate_class"
                ]
                candidate_with_budget["candidate_id"] = candidate[
                    "candidate_id"
                ]
                finalized.append(
                    _finalize_candidate_disposition(
                        candidate_with_budget, entry=entry
                    )
                )
        else:
            entry = {
                "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA + ".entry",
                "status": "NOT_EVALUATED",
                "ok": False,
                "execution_ready": False,
                "reasons": ["no_bidirectional_restaging_candidate_generated"],
                "invoked": False,
            }
            finalized = []

        for candidate in finalized:
            all_candidates.append(candidate)
            record["candidates"].append(candidate["candidate_id"])
        record["entry_evaluation"] = entry

        counts = {"forward": 0, "reverse": 0, "mixed": 0}
        for candidate in finalized:
            counts[candidate["candidate_class"]] = (
                counts.get(candidate["candidate_class"], 0) + 1
            )
        record["candidate_counts"] = counts
        if not finalized:
            if forward_maneuvers:
                record["classification"] = GEOMETRICALLY_INFEASIBLE
                record["disposition"] = "NO_BIDIRECTIONAL_CANDIDATE_EVALUATED"
                record["reasons"] = ["no_bidirectional_candidate_candidates"]
            elif profile_usable:
                record["classification"] = "NO_BIDIRECTIONAL_CONNECTION"
                record["disposition"] = "NO_BIDIRECTIONAL_CANDIDATE_GENERATED"
                record["reasons"] = [
                    "no_forward_reverse_or_mixed_maneuver_within_budget"
                ]
            else:
                classification, reason = _no_forward_classification(
                    current_pose, pose
                )
                record["classification"] = classification
                record["disposition"] = classification
                record["reasons"] = [reason]
        else:
            statuses = {candidate["status"] for candidate in finalized}
            dispositions = {candidate["disposition"] for candidate in finalized}
            if CANDIDATE_DISPOSITION_READY in dispositions:
                record["classification"] = FORWARD_FEASIBLE
                record["disposition"] = CANDIDATE_DISPOSITION_READY
                record["reasons"] = []
            elif CANDIDATE_DISPOSITION_PLANNING_ONLY in dispositions:
                record["classification"] = "BIDIRECTIONAL_PLANNING_FEASIBLE"
                record["disposition"] = CANDIDATE_DISPOSITION_PLANNING_ONLY
                record["reasons"] = []
            elif EVALUATION_UNKNOWN in statuses:
                record["classification"] = FSD_UNKNOWN
                record["disposition"] = (
                    CANDIDATE_DISPOSITION_RESTAGING_UNKNOWN
                )
                record["reasons"] = list(
                    dict.fromkeys(
                        reason
                        for candidate in finalized
                        for reason in (candidate.get("reasons") or ())
                    )
                )[:10]
            elif EVALUATION_FEASIBLE not in statuses:
                record["classification"] = EXECUTION_SUPPORT_INSUFFICIENT
                record["disposition"] = (
                    CANDIDATE_DISPOSITION_RESTAGING_INFEASIBLE
                )
                record["reasons"] = list(
                    dict.fromkeys(
                        reason
                        for candidate in finalized
                        for reason in (candidate.get("reasons") or ())
                    )
                )[:10]
            elif entry.get("status") == ENTRY_STATUS_UNKNOWN:
                record["classification"] = FSD_UNKNOWN
                record["disposition"] = CANDIDATE_DISPOSITION_ENTRY_UNKNOWN
                record["reasons"] = list(
                    entry.get("reasons") or ()
                )[:10]
            elif entry.get(
                "status"
            ) in (ENTRY_STATUS_INFEASIBLE, ENTRY_STATUS_PLANNING_ONLY):
                record["classification"] = "ENTRY_ENDPOINT_NOT_READY"
                record["disposition"] = CANDIDATE_DISPOSITION_ENTRY_INFEASIBLE
                record["reasons"] = list(entry.get("reasons") or ())
            else:
                record["classification"] = EXECUTION_SUPPORT_INSUFFICIENT
                record["disposition"] = (
                    CANDIDATE_DISPOSITION_RESTAGING_INFEASIBLE
                )
                record["reasons"] = list(
                    dict.fromkeys(
                        reason
                        for candidate in finalized
                        for reason in (candidate.get("reasons") or ())
                    )
                )[:10]

        pose_dispositions.append(
            {
                "pose": record["pose_meta"],
                "staging_family": record.get("staging_family"),
                "classification": record["classification"],
                "disposition": record["disposition"],
                "reasons": list(record.get("reasons") or ())[:10],
                "pose_clearances": record.get("pose_clearances"),
                "dynamic_pose_check": record.get("dynamic_pose_check"),
                "entry_kinematic_precheck": record.get(
                    "entry_kinematic_precheck"
                ),
                "adaptive_entry_precheck": record.get(
                    "adaptive_entry_precheck"
                ),
                "candidate_counts": record.get("candidate_counts"),
                "reverse_maneuver_generation": record.get(
                    "reverse_maneuver_generation"
                ),
                "entry_status": entry.get("status"),
                "entry_reasons": list(entry.get("reasons") or ())[:10],
                "candidate_dispositions": [
                    {
                        "candidate_id": candidate["candidate_id"],
                        "direction_class": candidate["direction_class"],
                        "topology": candidate["topology"],
                        "status": candidate["status"],
                        "disposition": candidate["disposition"],
                        "execution_ready": candidate["execution_ready"],
                        "dynamic_obstacle_rejection_reasons": list(
                            candidate.get(
                                "dynamic_obstacle_rejection_reasons", ()
                            )
                        ),
                        "dynamic_obstacle_consumed_evidence_ids": list(
                            candidate.get(
                                "dynamic_obstacle_consumed_evidence_ids", ()
                            )
                        ),
                        "topology_continuity_ok": bool(
                            (candidate.get("topology_continuity") or {}).get(
                                "ok"
                            )
                        ),
                        "reasons": list(candidate.get("reasons") or ())[:10],
                        "warnings": list(candidate.get("warnings") or ())[:10],
                    }
                    for candidate in finalized
                ],
            }
        )

    ready_candidates = [
        candidate
        for candidate in all_candidates
        if candidate.get("disposition") == CANDIDATE_DISPOSITION_READY
    ]
    planning_candidates = [
        candidate
        for candidate in all_candidates
        if candidate.get("disposition")
        == CANDIDATE_DISPOSITION_PLANNING_ONLY
    ]

    def _rank(candidate: Mapping[str, Any]) -> tuple:
        return (
            float(candidate.get("path_length_m") or 1e9),
            candidate.get("candidate_id") or "",
        )

    ready_sorted = sorted(ready_candidates, key=_rank)
    planning_sorted = sorted(planning_candidates, key=_rank)
    selected = ready_sorted[0] if ready_sorted else None
    selected_planning = (
        planning_sorted[0]
        if planning_sorted
        else (ready_sorted[0] if ready_sorted else None)
    )
    if max_candidates_limit is not None:
        selected_planning = None if selected_planning is None else selected_planning
        returned = planning_sorted[: int(max_candidates_limit)]
    else:
        returned = planning_sorted

    if selected is not None:
        status = "EXECUTABLE_STAGING_FOUND"
        decision = "STAGING_READY"
        termination = "forward_executable_staging_found"
    elif selected_planning is not None:
        status = "PLANNING_CANDIDATES_FOUND_NOT_EXECUTABLE"
        decision = "PLANNING_ONLY_SAFE_STOP"
        termination = "planning_candidates_only_not_execution_ready"
    elif obstacle_geometry_missing:
        status = "UNKNOWN"
        decision = "SAFE_STOP"
        termination = "obstacle_geometry_missing"
    elif all(
        row.get("disposition")
        in (
            CANDIDATE_DISPOSITION_RESTAGING_UNKNOWN,
            CANDIDATE_DISPOSITION_ENTRY_UNKNOWN,
        )
        or row.get("disposition") == "UNEVALUATED_EVIDENCE_EXPIRED"
        for row in pose_dispositions
        if row.get("disposition") != GEOMETRICALLY_INFEASIBLE
    ) and pose_dispositions:
        status = "UNKNOWN"
        decision = "SAFE_STOP"
        termination = "evidence_insufficient"
    else:
        status = "NO_FEASIBLE_STAGING"
        decision = "SAFE_STOP"
        termination = "no_bidirectional_feasible_staging_candidate"

    direction_counts = {
        DIRECTION_CLASS_FORWARD_ONLY: 0,
        DIRECTION_CLASS_REVERSE_ONLY: 0,
        DIRECTION_CLASS_MIXED: 0,
    }
    status_counts: dict[str, int] = {}
    disposition_counts: dict[str, int] = {}
    topology_counts: dict[str, int] = {}
    for candidate in all_candidates:
        direction_counts[candidate["direction_class"]] = (
            direction_counts.get(candidate["direction_class"], 0) + 1
        )
        status_counts[candidate["status"]] = (
            status_counts.get(candidate["status"], 0) + 1
        )
        disposition_counts[candidate["disposition"]] = (
            disposition_counts.get(candidate["disposition"], 0) + 1
        )
        topology_counts[candidate["topology"]] = (
            topology_counts.get(candidate["topology"], 0) + 1
        )
    pose_disposition_counts: dict[str, int] = {}
    for row in pose_dispositions:
        key = str(row.get("disposition"))
        pose_disposition_counts[key] = pose_disposition_counts.get(key, 0) + 1
    candidate_ids = [candidate["candidate_id"] for candidate in all_candidates]
    unique_ids = sorted(set(candidate_ids))
    duplicate_ids = sorted(
        {
            candidate_id
            for candidate_id in candidate_ids
            if candidate_ids.count(candidate_id) > 1
        }
    )
    topology_continuity_counts: dict[str, int] = {}
    for candidate in all_candidates:
        continuity = candidate.get("topology_continuity") or {}
        key = "VALID" if continuity.get("ok") else "INVALID"
        topology_continuity_counts[key] = (
            topology_continuity_counts.get(key, 0) + 1
        )

    finished = _now()
    elapsed_s = round(time.monotonic() - started, 3)
    result = {
        "schema": BIDIRECTIONAL_STAGING_DISCOVERY_SCHEMA,
        "status": status,
        "decision": decision,
        "termination_reason": termination,
        "forward_only": False,
        "bidirectional": True,
        "dynamic_obstacle_constraint": (
            None
            if dynamic_obstacle_constraint is None
            else dynamic_obstacle_constraint.consumption_summary()
        ),
        "poses_checked": poses_enumerated,
        "poses_enumerated": poses_enumerated,
        "evaluated_pose_count": sum(
            1
            for row in pose_dispositions
            if str(row.get("disposition") or "").startswith("UNEVALUATED")
            is False
        ),
        "unevaluated_pose_count": sum(
            1
            for row in pose_dispositions
            if str(row.get("disposition") or "").startswith("UNEVALUATED")
        ),
        "candidate_count": len(all_candidates),
        "candidate_id_uniqueness": {
            "total": len(candidate_ids),
            "unique": len(unique_ids),
            "all_unique": len(unique_ids) == len(candidate_ids),
            "duplicate_ids": duplicate_ids[:20],
            "duplicate_id_count": len(duplicate_ids),
        },
        "candidate_generation_counts": {
            "forward_generated_total": forward_generated_total,
            "reverse_mixed_generated_total": reverse_mixed_generated_total,
            "evaluated_candidate_total": len(all_candidates),
        },
        "topology_continuity_counts": topology_continuity_counts,
        "direction_counts": direction_counts,
        "candidate_status_counts": status_counts,
        "candidate_disposition_counts": disposition_counts,
        "topology_counts": topology_counts,
        "pose_disposition_counts": pose_disposition_counts,
        "candidates": all_candidates,
        "planning_candidates_returned": returned,
        "selected": selected,
        "selected_planning": selected_planning,
        "pose_dispositions": pose_dispositions,
        "reverse_profile": (
            None if reverse_profile is None else reverse_profile.to_metadata()
        ),
        "reverse_profile_use": (
            None if profile_use is None else profile_use.to_metadata()
        ),
        "reverse_measured_radius_factors": list(measured_factors),
        "reverse_measured_radius_notes": measured_radius_notes,
        "measured_support_inventory": measured_support_inventory,
        "forward_evidence": forward_evidence_provenance,
        "obstacle_geometry": obstacle_provenance,
        "execution_ready": bool(selected is not None),
        "reverse_execution_ready": False,
        "staging_execution_ready": False,
        "started_utc": (
            started_now.astimezone(timezone.utc).isoformat()
            if isinstance(started_now, datetime)
            else str(started_now)
        ),
        "finished_utc": (
            finished.astimezone(timezone.utc).isoformat()
            if isinstance(finished, datetime)
            else str(finished)
        ),
        "elapsed_s": elapsed_s,
        "search_bounds": {
            "domain_pose_count": domain_pose_count,
            "poses_enumerated": poses_enumerated,
            "max_poses": None if max_poses is None else int(max_poses),
            "max_generated_per_pose": int(max_generated_per_pose),
            "max_evaluated_per_pose": int(max_evaluated_per_pose),
            "per_direction_evaluation_limit": int(
                per_direction_evaluation_limit
            ),
            "include_reeds_shepp": bool(include_reeds_shepp),
        },
        "evidence_deadline": (
            deadline_snapshot(
                evidence_deadline, _ensure_utc(_now())
            )
            if evidence_deadline is not None
            else None
        ),
        "reverse_profile_mode": reverse_profile_mode,
        "offline_replay": bool(
            reverse_profile_mode == PROFILE_MODE_OFFLINE_REPLAY
            or allow_offline_evidence
        ),
        "non_claims": [
            "Planning only; no CARLA, Agent-Kernel or parking.move execution occurred.",
            "Reverse/mixed candidates are never execution-ready; reverse preview is a planning model.",
            "Missing obstacle geometry is UNKNOWN/SAFE_STOP, never a clearance pass.",
            "Sampled footprint/hull clearance is not full swept-volume validation.",
        ],
    }
    return result
