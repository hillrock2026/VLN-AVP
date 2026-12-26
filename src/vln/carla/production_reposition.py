"""CAP-SIM-LOOP-13-WP4-A6-B: production reposition from calibration to Alignment.

The production calibration experiment ends on a measured pose that is no
longer the Alignment staging pose.  The existing ``reposition_maneuvers``
planner already derives and evaluates pose-to-pose Forward / Reverse /
combined candidates with the production steering, clearance, swept-hull,
bay-boundary, dynamic-obstacle and budget rules.  This module is the thin
production wrapper that:

* requires a real post-calibration CARLA state (never a cached or predicted
  pose) and the existing Alignment target reference pose;
* requires a live-eligible Steering Evidence record and its measured forward
  support envelope; reverse steering remains unmeasured by the recorder
  contract, so only a zero-steer reverse straight can qualify;
* plans through :func:`vln.carla.reposition_maneuvers.plan_reposition` with
  the unchanged production clearance, budget and Alignment terminal
  tolerances;
* emits a complete, traceable decision record (every candidate, why it was
  rejected, predicted terminal pose/error, swept-hull clearance, evidence and
  scene versions); and
* fails closed with an explicit reason when no executable candidate exists.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.reposition_maneuvers import (
    DEFAULT_ALIGNMENT_BUDGET_M,
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    REASON_EVIDENCE_STALE,
    REPOSITION_STATUS_FEASIBLE,
    REPOSITION_STATUS_INFEASIBLE,
    REPOSITION_STATUS_SEARCH_EXHAUSTED,
    REPOSITION_STATUS_UNKNOWN,
    RepositionCandidate,
    RepositionPlan,
    build_reposition_phases,
    plan_reposition,
    sample_maneuver,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    WHEELBASE,
    wrap_angle,
)
from vln.parking.entry import EntryBudget

__all__ = [
    "PRODUCTION_REPOSITION_PLAN_SCHEMA",
    "ProductionRepositionResult",
    "START_SPEED_INVALID",
    "START_SPEED_MISSING",
    "START_VEHICLE_NOT_STOPPED",
    "check_production_start_speed",
    "plan_production_reposition",
    "production_reposition_target",
]

PRODUCTION_REPOSITION_PLAN_SCHEMA = "vln.carla.production_reposition_plan.v1"

START_SPEED_MISSING = "START_SPEED_MISSING"
START_SPEED_INVALID = "START_SPEED_INVALID"
START_VEHICLE_NOT_STOPPED = "START_VEHICLE_NOT_STOPPED"

_FORBIDDEN_START_SOURCE_TOKENS = (
    "predicted",
    "cached",
    "pre_calibration",
    "calibration_request",
    "validation_only",
)
_FORBIDDEN_GOAL_SOURCE_TOKENS = (
    "validation_only",
    "forced_endpoint",
    "predicted",
    "fabricated",
)


def _finite(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


@dataclass(frozen=True)
class ProductionRepositionResult:
    """Planning result plus the executable :class:`RepositionPlan`."""

    status: str
    reasons: tuple[str, ...]
    plan: Optional[RepositionPlan]
    metadata: Mapping[str, Any]

    @property
    def ok(self) -> bool:
        return bool(
            self.status == REPOSITION_STATUS_FEASIBLE
            and self.plan is not None
            and self.plan.ok
            and self.metadata.get("ok") is True
        )

    def to_metadata(self) -> dict[str, Any]:
        return dict(self.metadata)


@dataclass(frozen=True)
class ProductionStartSpeedCheck:
    """Fail-closed verdict on the start-state speed evidence."""

    ok: bool
    speed_mps: Optional[float]
    reason_code: Optional[str]
    reason: Optional[str]
    detail: Optional[str]

    def to_metadata(self) -> dict[str, Any]:
        return {
            "ok": bool(self.ok),
            "speed_mps": self.speed_mps,
            "reason_code": self.reason_code,
            "detail": self.detail,
        }


def _resolve_start_speed(
    start_state: Mapping[str, Any],
) -> tuple[Optional[float], Optional[str], Optional[str]]:
    if not isinstance(start_state, Mapping):
        return None, START_SPEED_MISSING, "start_state_not_mapping"
    if "speed" not in start_state:
        return None, START_SPEED_MISSING, "field_absent"
    raw = start_state.get("speed")
    if raw is None:
        return None, START_SPEED_MISSING, "value_none"
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        return None, START_SPEED_INVALID, f"not_a_number:{type(raw).__name__}"
    value = float(raw)
    if not math.isfinite(value):
        return None, START_SPEED_INVALID, f"not_finite:{value!r}"
    if value < 0.0:
        return None, START_SPEED_INVALID, f"negative:{value}"
    return value, None, None


def check_production_start_speed(
    start_state: Mapping[str, Any],
    *,
    stop_speed_mps: float,
) -> ProductionStartSpeedCheck:
    """Require trusted start-speed evidence and a stopped vehicle.

    Production planning must never treat a missing or unparseable speed as
    zero: absence of speed evidence is a refusal, not a stopped vehicle.
    """

    stop_speed = _finite(stop_speed_mps, "stop_speed_mps")
    if stop_speed < 0.0:
        raise ValueError("stop_speed_mps must be non-negative")
    speed, code, detail = _resolve_start_speed(start_state)
    if code == START_SPEED_MISSING:
        return ProductionStartSpeedCheck(
            ok=False,
            speed_mps=None,
            reason_code=code,
            reason=(
                f"{START_SPEED_MISSING}:"
                f"production_reposition_start_speed_missing:{detail}"
            ),
            detail=detail,
        )
    if code == START_SPEED_INVALID:
        return ProductionStartSpeedCheck(
            ok=False,
            speed_mps=None,
            reason_code=code,
            reason=(
                f"{START_SPEED_INVALID}:"
                f"production_reposition_start_speed_invalid:{detail}"
            ),
            detail=detail,
        )
    assert speed is not None
    if speed >= stop_speed:
        return ProductionStartSpeedCheck(
            ok=False,
            speed_mps=speed,
            reason_code=START_VEHICLE_NOT_STOPPED,
            reason=(
                f"{START_VEHICLE_NOT_STOPPED}:"
                f"production_reposition_start_not_stopped:{speed}>={stop_speed}"
            ),
            detail=f"{speed}>={stop_speed}",
        )
    return ProductionStartSpeedCheck(
        ok=True,
        speed_mps=speed,
        reason_code=None,
        reason=None,
        detail=None,
    )


def production_reposition_target(
    target: Any,
    *,
    obstacle_points: Sequence[Sequence[float]],
    scene_snapshot_id: str,
) -> Any:
    """Copy the measured target with fresh live obstacle evidence only.

    Identity, reference pose, bay polygon, footprint and every tolerance stay
    unchanged; only the obstacle point set and provenance are refreshed.
    """

    points: list[tuple[float, float]] = []
    for index, point in enumerate(obstacle_points):
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            raise ValueError(f"obstacle_points[{index}] must be an (x, y) pair")
        points.append(
            (
                _finite(point[0], f"obstacle_points[{index}].x"),
                _finite(point[1], f"obstacle_points[{index}].y"),
            )
        )
    if not points:
        raise ValueError("fresh live obstacle points are required")
    updates = {
        "obstacle_points": tuple(points),
        "source": (
            f"{getattr(target, 'source', 'measured_scene_geometry')} | "
            f"production reposition live obstacles from {scene_snapshot_id}; "
            "identity/reference/bay polygon/tolerances unchanged"
        ),
    }
    try:
        return replace(target, **updates)
    except Exception:  # noqa: BLE001 - SimpleNamespace fixture fallback
        data = dict(getattr(target, "__dict__", {}))
        data.update(updates)
        return SimpleNamespace(**data)


def _validity_metadata(validity: object) -> dict[str, Any]:
    if validity is None:
        return {}
    to_metadata = getattr(validity, "to_metadata", None)
    if callable(to_metadata):
        try:
            value = to_metadata()
            if isinstance(value, Mapping):
                return dict(value)
        except Exception:  # noqa: BLE001 - evidence must not crash planner
            pass
    if isinstance(validity, Mapping):
        return dict(validity)
    return {
        key: getattr(validity, key)
        for key in (
            "valid",
            "live_eligible",
            "structural_ok",
            "freshness_ok",
            "reasons",
            "captured_at",
            "age_s",
            "max_age_s",
            "source_id",
            "source_episode_id",
        )
        if hasattr(validity, key)
    }


def _live_eligible(validity: object) -> bool:
    if validity is None:
        return False
    if isinstance(validity, Mapping):
        return validity.get("live_eligible") is True
    return getattr(validity, "live_eligible", False) is True


def _start_state_metadata(
    start_state: Mapping[str, Any], start_source: str
) -> dict[str, Any]:
    if not isinstance(start_state, Mapping):
        raise ValueError("start_state must be a mapping")
    if type(start_source) is not str or not start_source.strip():
        raise ValueError("start_source must be a non-blank str")
    lowered = start_source.lower()
    for token in _FORBIDDEN_START_SOURCE_TOKENS:
        if token in lowered:
            raise ValueError(
                f"start_source {start_source!r} is not a real live pose source"
            )
    x = _finite(start_state.get("x"), "start_state.x")
    y = _finite(start_state.get("y"), "start_state.y")
    yaw = start_state.get("yaw_rad")
    if yaw is None and start_state.get("yaw_deg") is not None:
        yaw = math.radians(_finite(start_state["yaw_deg"], "start_state.yaw_deg"))
    yaw_rad = _finite(yaw, "start_state.yaw_rad")
    return {
        "x": x,
        "y": y,
        "yaw_rad": yaw_rad,
        "yaw_deg": round(math.degrees(yaw_rad), 4),
        "speed_mps": None,
        "frame": start_state.get("frame"),
        "sim_time": start_state.get("sim_time"),
        "source": start_source,
    }


def _goal_metadata(
    target: Any,
    goal_source: str,
    *,
    goal_pose: Optional[Sequence[float]] = None,
    goal_id: Optional[str] = None,
) -> dict[str, Any]:
    if type(goal_source) is not str or not goal_source.strip():
        raise ValueError("goal_source must be a non-blank str")
    lowered = goal_source.lower()
    for token in _FORBIDDEN_GOAL_SOURCE_TOKENS:
        if token in lowered:
            raise ValueError(f"goal_source {goal_source!r} is forbidden")
    target_source = str(getattr(target, "source", "") or "")
    for token in _FORBIDDEN_GOAL_SOURCE_TOKENS:
        if token in target_source.lower():
            raise ValueError(
                "target source contains a validation-only/fabricated endpoint marker"
            )
    if goal_pose is not None:
        if len(goal_pose) != 3:
            raise ValueError("goal_pose must be (x, y, yaw_rad)")
        x = _finite(goal_pose[0], "goal_pose.x")
        y = _finite(goal_pose[1], "goal_pose.y")
        yaw = _finite(goal_pose[2], "goal_pose.yaw_rad")
    else:
        reference = getattr(target, "reference_xy", None)
        if not isinstance(reference, (tuple, list)) or len(reference) != 2:
            raise ValueError("target.reference_xy must be (x, y)")
        heading = getattr(target, "reference_heading_rad", None)
        x = _finite(reference[0], "target.reference_xy[0]")
        y = _finite(reference[1], "target.reference_xy[1]")
        yaw = _finite(heading, "target.reference_heading_rad")
    return {
        "x": x,
        "y": y,
        "yaw_rad": yaw,
        "yaw_deg": round(math.degrees(yaw), 4),
        "source": goal_source,
        "candidate_id": None if goal_id is None else str(goal_id),
        "target_source": target_source,
    }


def _reposition_maneuver_directional_demand(
    maneuver: Any, wheelbase_m: float
) -> dict:
    forward_left = 0.0
    forward_right = 0.0
    reverse_arc = False
    for primitive in getattr(maneuver, "primitives", ()) or ():
        try:
            required = float(primitive.required_steer_deg(float(wheelbase_m)))
        except Exception:  # noqa: BLE001
            continue
        if required <= 1e-9:
            continue
        gear = str(getattr(primitive, "gear", "FORWARD")).upper()
        steer_direction = str(
            getattr(primitive, "steer_direction", "STRAIGHT")
        ).upper()
        if gear == "REVERSE":
            reverse_arc = True
            continue
        if steer_direction == "LEFT":
            forward_left = max(forward_left, required)
        elif steer_direction == "RIGHT":
            forward_right = max(forward_right, required)
    return {
        "forward_left_required_steer_deg": round(forward_left, 4),
        "forward_right_required_steer_deg": round(forward_right, 4),
        "reverse_arc_unmapped_for_directional_evidence": bool(reverse_arc),
    }


def _directional_maneuver_check(
    maneuver: Any,
    *,
    steering_evidence: Any,
    wheelbase_m: float,
) -> Optional[dict]:
    directional = getattr(steering_evidence, "directional_evidence", None)
    if directional is None:
        return None
    from vln.carla.entry_reachability import (
        LAYER_FEASIBLE,
        LAYER_INFEASIBLE,
        LAYER_UNKNOWN,
        MOTION_FORWARD,
        TURN_LEFT,
        TURN_RIGHT,
        SteeringModel,
        directional_required_steer_support,
    )

    model = SteeringModel.from_production()
    demands = _reposition_maneuver_directional_demand(
        maneuver, wheelbase_m
    )
    resolutions: dict[str, Any] = {}
    statuses: list[str] = []
    reasons: list[str] = []
    for turn, key in (
        (TURN_LEFT, "forward_left"),
        (TURN_RIGHT, "forward_right"),
    ):
        required = float(demands[f"{key}_required_steer_deg"])
        resolution = directional_required_steer_support(
            steering_evidence,
            motion_mode=MOTION_FORWARD,
            turn_direction=turn,
            required_steer_deg=required,
            model=model,
        )
        resolutions[key] = {
            "status": resolution["status"],
            "required_steer_deg": required,
            "support_envelope_deg": resolution.get("support_envelope_deg"),
            "reasons": list(resolution.get("reasons") or ()),
        }
        if required > 1e-9:
            statuses.append(resolution["status"])
            reasons.extend(
                str(item) for item in (resolution.get("reasons") or ())
            )
    if demands.get("reverse_arc_unmapped_for_directional_evidence"):
        statuses.append(LAYER_UNKNOWN)
        reasons.append(
            "reverse_arc_directional_steering_evidence_unknown:"
            "reverse_steering_sign_unmeasured"
        )
    if any(item == LAYER_INFEASIBLE for item in statuses):
        status = LAYER_INFEASIBLE
    elif any(item == LAYER_UNKNOWN for item in statuses):
        status = LAYER_UNKNOWN
    else:
        status = LAYER_FEASIBLE
    return {
        "status": status,
        "demands": demands,
        "resolutions": resolutions,
        "reasons": list(dict.fromkeys(reasons)),
    }


def _terminal_errors(
    goal: Mapping[str, Any],
    points: Sequence[Sequence[float]],
    predicted_yaw_rad: float,
) -> dict[str, float]:
    gx, gy, gyaw = float(goal["x"]), float(goal["y"]), float(goal["yaw_rad"])
    px, py = float(points[-1][0]), float(points[-1][1])
    forward = (math.cos(gyaw), math.sin(gyaw))
    left = (-math.sin(gyaw), math.cos(gyaw))
    dx, dy = px - gx, py - gy
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    heading = math.degrees(wrap_angle(predicted_yaw_rad - gyaw))
    return {
        "longitudinal_m": round(longitudinal, 4),
        "lateral_m": round(lateral, 4),
        "heading_deg": round(heading, 4),
        "position_error_m": round(math.hypot(dx, dy), 4),
    }


def _candidate_metadata(
    candidate: RepositionCandidate,
    goal: Mapping[str, Any],
) -> dict[str, Any]:
    maneuver = candidate.maneuver
    rows = sample_maneuver(maneuver)
    predicted_yaw = float(rows[-1][3])
    terminal = _terminal_errors(goal, maneuver.points, predicted_yaw)
    telemetry = dict(candidate.telemetry)
    segments: list[dict[str, Any]] = []
    for primitive_index, (direction, primitive) in enumerate(
        zip(maneuver.directions, maneuver.primitives)
    ):
        if segments and segments[-1]["direction"] == direction:
            segments[-1]["primitive_count"] += 1
            segments[-1]["end_primitive_index"] = primitive_index + 1
            segments[-1]["length_m"] = round(
                segments[-1]["length_m"] + float(primitive.length_m), 4
            )
        else:
            segments.append(
                {
                    "direction": direction,
                    "start_primitive_index": primitive_index,
                    "end_primitive_index": primitive_index + 1,
                    "primitive_count": 1,
                    "length_m": round(float(primitive.length_m), 4),
                }
            )
    return {
        "maneuver_id": maneuver.maneuver_id,
        "topology": maneuver.topology,
        "gear_sequence": list(maneuver.gear_sequence),
        "directions": list(maneuver.directions),
        "segments": segments,
        "gear_transitions": maneuver.gear_transitions,
        "primitive_count": len(maneuver.primitives),
        "radius_m": (
            None if maneuver.radius_m is None else round(maneuver.radius_m, 4)
        ),
        "path_length_m": round(maneuver.path_length_m, 4),
        "cusp_count": len(maneuver.cusp_poses),
        "feasible": bool(candidate.feasible),
        "reason_code": candidate.reason_code,
        "reasons": list(candidate.reasons),
        "predicted_terminal_pose": {
            "x": round(float(maneuver.points[-1][0]), 4),
            "y": round(float(maneuver.points[-1][1]), 4),
            "yaw_rad": round(predicted_yaw, 6),
            "yaw_deg": round(math.degrees(predicted_yaw), 4),
        },
        "terminal_error_m": terminal,
        "endpoint_position_error_m": round(candidate.endpoint_position_error_m, 4),
        "endpoint_heading_error_deg": round(
            candidate.endpoint_heading_error_deg, 4
        ),
        "required_steer_deg": candidate.required_steer_deg,
        "min_radius_m": candidate.min_radius_m,
        "swept_hull": {
            "obstacle_clearance_m": candidate.min_obstacle_clearance_m,
            "boundary_clearance_m": candidate.min_boundary_clearance_m,
            "dynamic_obstacle_check": (
                None
                if candidate.dynamic_obstacle_check is None
                else dict(candidate.dynamic_obstacle_check)
            ),
        },
        "steering_support": {
            "forward_required_steer_deg": telemetry.get(
                "forward_required_steer_deg"
            ),
            "forward_steer_status": telemetry.get("forward_steer_status"),
            "reverse_required_steer_deg": telemetry.get(
                "reverse_required_steer_deg"
            ),
            "reverse_steer_status": telemetry.get("reverse_steer_status"),
            "support_ok": telemetry.get("support_ok"),
            "support_reason": telemetry.get("support_reason"),
        },
        "budget": {
            "total_budget_m": round(candidate.total_budget_m, 4),
            "remaining_budget_m": round(candidate.remaining_budget_m, 4),
        },
    }


def _result(
    *,
    status: str,
    reasons: Sequence[str],
    plan: Optional[RepositionPlan],
    start: Mapping[str, Any],
    goal: Mapping[str, Any],
    target: Any,
    evidence_id: Optional[str],
    evidence_captured_at: Optional[str],
    evidence_validity: Mapping[str, Any],
    support_envelope_deg: Optional[float],
    scene_evidence: Mapping[str, Any],
    constraints: Mapping[str, Any],
    candidates: Sequence[Mapping[str, Any]] = (),
    selected: Optional[Mapping[str, Any]] = None,
) -> dict[str, Any]:
    reason_list = list(dict.fromkeys(str(item) for item in reasons))
    return {
        "schema": PRODUCTION_REPOSITION_PLAN_SCHEMA,
        "status": status,
        "ok": status == REPOSITION_STATUS_FEASIBLE and selected is not None,
        "reasons": reason_list,
        "failure_reason": None if selected is not None else (
            reason_list[0] if reason_list else "no_executable_candidate"
        ),
        "start": dict(start),
        "goal": dict(goal),
        "candidate_count": len(candidates),
        "candidates": [dict(item) for item in candidates],
        "selected": None if selected is None else dict(selected),
        "evidence": {
            "evidence_id": evidence_id,
            "captured_at": evidence_captured_at,
            "support_envelope_deg": support_envelope_deg,
            "validity": dict(evidence_validity),
        },
        "scene_evidence": dict(scene_evidence),
        "constraints": dict(constraints),
        "dynamic_constraint_provided": bool(
            constraints.get("dynamic_constraint_provided")
        ),
        "search_space": (
            {}
            if plan is None
            else dict(plan.search_space)
        ),
    }


def plan_production_reposition(
    *,
    start_state: Mapping[str, Any],
    start_source: str,
    target: Any,
    steering_evidence: object,
    evidence_validity: object,
    entry_route_length_m: Optional[float],
    scene_evidence: Optional[Mapping[str, Any]] = None,
    dynamic_obstacle_constraint: Any = None,
    require_dynamic_constraint: bool = True,
    goal_source: str = "alignment_target_reference",
    goal_pose: Optional[Sequence[float]] = None,
    goal_id: Optional[str] = None,
    total_budget_m: Optional[float] = None,
    alignment_budget_m: float = DEFAULT_ALIGNMENT_BUDGET_M,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    radius_factors: Optional[Sequence[float]] = None,
    max_candidates: int = 640,
    geometry_evaluation_only: bool = False,
) -> ProductionRepositionResult:
    """Plan a production reposition from the real pose to Alignment staging."""

    tolerances = getattr(target, "tolerances", None)
    if tolerances is None:
        raise ValueError("target tolerances are required")
    footprint = getattr(target, "footprint", None)
    if footprint is None:
        raise ValueError("target footprint is required")
    obstacle_points = tuple(getattr(target, "obstacle_points", ()) or ())
    bay_polygon = tuple(getattr(target, "bay_polygon", ()) or ())
    if not obstacle_points:
        raise ValueError("fresh obstacle points are required")
    if len(bay_polygon) < 3:
        raise ValueError("target bay_polygon is required")
    scene = dict(scene_evidence or {})
    constraints = {
        "tolerances": tolerances.to_metadata(),
        "obstacle_clearance_m": float(tolerances.obstacle_clearance_m),
        "boundary_clearance_m": float(tolerances.boundary_clearance_m),
        "total_budget_m": float(
            EntryBudget().max_total_distance_m
            if total_budget_m is None
            else total_budget_m
        ),
        "alignment_budget_m": float(alignment_budget_m),
        "wheelbase_m": float(wheelbase_m),
        "max_steer_rad": float(max_steer_rad),
        "entry_route_length_m": entry_route_length_m,
        "endpoint_position_tol_m": float(tolerances.longitudinal_m),
        "endpoint_heading_tol_deg": float(tolerances.heading_deg),
        "dynamic_constraint_provided": dynamic_obstacle_constraint is not None,
        "geometry_evaluation_only": bool(geometry_evaluation_only),
    }
    try:
        start = _start_state_metadata(start_state, start_source)
        goal = _goal_metadata(
            target,
            goal_source,
            goal_pose=goal_pose,
            goal_id=goal_id,
        )
    except ValueError as error:
        return ProductionRepositionResult(
            status=REPOSITION_STATUS_INFEASIBLE,
            reasons=(f"production_reposition_input_invalid:{error}",),
            plan=None,
            metadata=_result(
                status=REPOSITION_STATUS_INFEASIBLE,
                reasons=(f"production_reposition_input_invalid:{error}",),
                plan=None,
                start={},
                goal={},
                target=target,
                evidence_id=getattr(steering_evidence, "source_id", None),
                evidence_captured_at=getattr(
                    steering_evidence, "captured_at", None
                ),
                evidence_validity=_validity_metadata(evidence_validity),
                support_envelope_deg=getattr(
                    steering_evidence, "support_envelope_deg", None
                ),
                scene_evidence=scene,
                constraints=constraints,
            ),
        )

    validity_meta = _validity_metadata(evidence_validity)
    evidence_id = getattr(steering_evidence, "source_id", None)
    evidence_captured_at = getattr(steering_evidence, "captured_at", None)
    support_envelope = getattr(steering_evidence, "support_envelope_deg", None)

    stop_speed = float(getattr(tolerances, "stop_speed_mps", 0.05))
    speed_check = check_production_start_speed(
        start_state, stop_speed_mps=stop_speed
    )
    start["speed_mps"] = speed_check.speed_mps
    start["speed_evidence"] = speed_check.to_metadata()

    def _refuse(reason: str) -> ProductionRepositionResult:
        metadata = _result(
            status=REPOSITION_STATUS_INFEASIBLE,
            reasons=(reason,),
            plan=None,
            start=start,
            goal=goal,
            target=target,
            evidence_id=evidence_id,
            evidence_captured_at=evidence_captured_at,
            evidence_validity=validity_meta,
            support_envelope_deg=support_envelope,
            scene_evidence=scene,
            constraints=constraints,
        )
        return ProductionRepositionResult(
            status=REPOSITION_STATUS_INFEASIBLE,
            reasons=(reason,),
            plan=None,
            metadata=metadata,
        )

    if not speed_check.ok:
        return _refuse(str(speed_check.reason))
    if require_dynamic_constraint is not True:
        return _refuse(
            "production_reposition_dynamic_constraint_mandatory:"
            "require_dynamic_constraint_must_be_true"
        )
    if not _live_eligible(evidence_validity) and not geometry_evaluation_only:
        reasons = list(validity_meta.get("reasons") or ())
        return _refuse(
            "production_reposition_evidence_invalid:"
            + (",".join(str(item) for item in reasons) or "not_live_eligible")
        )
    if support_envelope is None and not geometry_evaluation_only:
        return _refuse(
            "production_reposition_evidence_unavailable:"
            "forward_support_envelope_missing"
        )
    if entry_route_length_m is None:
        return _refuse(
            "production_reposition_entry_route_unavailable:"
            "entry_route_length_missing"
        )
    try:
        entry_route_length = _finite(
            entry_route_length_m, "entry_route_length_m"
        )
    except ValueError as error:
        return _refuse(f"production_reposition_input_invalid:{error}")
    if entry_route_length <= 0.0:
        return _refuse(
            "production_reposition_entry_route_unavailable:"
            "entry_route_length_must_be_positive"
        )
    if dynamic_obstacle_constraint is None:
        return _refuse(
            "production_reposition_dynamic_constraint_missing:"
            "fresh_occupancy_and_dynamic_actor_state_required"
        )
    telemetry = {
        "evidence_valid": True,
        "support_envelope_deg": (
            None if support_envelope is None else float(support_envelope)
        ),
        "forward_support_status": (
            "MEASURED_AND_SUPPORTED"
            if support_envelope is not None
            else "UNMEASURED"
        ),
        "reverse_support_status": "UNMEASURED_BY_RECORDER_CONTRACT",
        "reverse_support_envelope_deg": None,
        "source_id": evidence_id,
        "captured_at": evidence_captured_at,
        "geometry_evaluation_only": bool(geometry_evaluation_only),
    }
    plan_kwargs: dict[str, Any] = dict(
        start_pose=(start["x"], start["y"], start["yaw_rad"]),
        goal_pose=(goal["x"], goal["y"], goal["yaw_rad"]),
        footprint=footprint,
        obstacle_points=obstacle_points,
        bay_polygon=bay_polygon,
        entry_route_length_m=entry_route_length,
        total_budget_m=float(constraints["total_budget_m"]),
        alignment_budget_m=float(alignment_budget_m),
        required_clearance_m=float(tolerances.obstacle_clearance_m),
        boundary_clearance_m=float(tolerances.boundary_clearance_m),
        wheelbase_m=float(wheelbase_m),
        max_steer_rad=float(max_steer_rad),
        telemetry=telemetry,
        endpoint_position_tol_m=float(tolerances.longitudinal_m),
        endpoint_heading_tol_deg=float(tolerances.heading_deg),
        max_candidates=int(max_candidates),
        dynamic_obstacle_constraint=dynamic_obstacle_constraint,
        geometry_evaluation_only=bool(geometry_evaluation_only),
    )
    if radius_factors is not None:
        plan_kwargs["radius_factors"] = tuple(
            float(value) for value in radius_factors
        )
    plan = plan_reposition(**plan_kwargs)
    directional_selected_audit = None
    directional_present = (
        getattr(steering_evidence, "directional_evidence", None) is not None
    )
    if directional_present and plan.candidates and geometry_evaluation_only:
        directional_selected_audit = (
            _directional_maneuver_check(
                plan.selected.maneuver,
                steering_evidence=steering_evidence,
                wheelbase_m=float(wheelbase_m),
            )
            if plan.selected is not None
            else None
        )
    elif directional_present and plan.candidates:
        def _directional_ok(candidate: RepositionCandidate) -> Optional[dict]:
            return _directional_maneuver_check(
                candidate.maneuver,
                steering_evidence=steering_evidence,
                wheelbase_m=float(wheelbase_m),
            )

        selected_check = (
            _directional_ok(plan.selected)
            if plan.selected is not None
            else None
        )
        if selected_check is None or selected_check.get("status") != "FEASIBLE":
            viable: list[RepositionCandidate] = []
            for candidate in plan.candidates:
                if not candidate.feasible:
                    continue
                check = _directional_ok(candidate)
                if check is None or check.get("status") != "FEASIBLE":
                    continue
                try:
                    terminal = _terminal_errors(
                        goal,
                        candidate.maneuver.points,
                        float(sample_maneuver(candidate.maneuver)[-1][3]),
                    )
                except Exception:  # noqa: BLE001
                    continue
                if (
                    abs(terminal["longitudinal_m"])
                    > float(tolerances.longitudinal_m) + 1e-6
                    or abs(terminal["lateral_m"])
                    > float(tolerances.lateral_m) + 1e-6
                    or abs(terminal["heading_deg"])
                    > float(tolerances.heading_deg) + 1e-6
                ):
                    continue
                viable.append(candidate)
            if viable:
                viable.sort(
                    key=lambda candidate: (
                        float(candidate.maneuver.path_length_m),
                        float(candidate.required_steer_deg or 0.0),
                    )
                )
                plan = replace(
                    plan,
                    selected=viable[0],
                    status=REPOSITION_STATUS_FEASIBLE,
                    reasons=(),
                )
                directional_selected_audit = _directional_ok(viable[0])
            else:
                failed_reasons: list[str] = []
                if selected_check is not None:
                    failed_reasons.extend(selected_check.get("reasons") or ())
                if not failed_reasons:
                    failed_reasons = [
                        "production_reposition_directional_evidence_unsupported"
                    ]
                reason = (
                    "production_reposition_directional_steering_evidence_"
                    "unsupported:" + ",".join(failed_reasons[:4])
                )
                metadata = _result(
                    status=REPOSITION_STATUS_INFEASIBLE,
                    reasons=(reason,),
                    plan=plan,
                    start=start,
                    goal=goal,
                    target=target,
                    evidence_id=evidence_id,
                    evidence_captured_at=evidence_captured_at,
                    evidence_validity=validity_meta,
                    support_envelope_deg=support_envelope,
                    scene_evidence=scene,
                    constraints=constraints,
                    candidates=[
                        _candidate_metadata(candidate, goal)
                        for candidate in plan.candidates
                    ],
                    selected=None,
                )
                metadata["directional_selected_audit"] = selected_check
                return ProductionRepositionResult(
                    status=REPOSITION_STATUS_INFEASIBLE,
                    reasons=(reason,),
                    plan=None,
                    metadata=metadata,
                )
        else:
            directional_selected_audit = selected_check
    candidate_items = [
        _candidate_metadata(candidate, goal) for candidate in plan.candidates
    ]

    def _select(
        selected_candidate: Optional[RepositionCandidate],
    ) -> Optional[Mapping[str, Any]]:
        if selected_candidate is None:
            return None
        item = {
            item_meta["maneuver_id"]: item_meta
            for item_meta in candidate_items
        }
        summary = dict(item.get(selected_candidate.maneuver.maneuver_id, {}))
        if not summary:
            summary = _candidate_metadata(selected_candidate, goal)
        summary["maneuver"] = selected_candidate.maneuver.to_metadata()
        summary["phases"] = [
            phase.to_metadata()
            for phase in build_reposition_phases(
                selected_candidate.maneuver
            )
        ]
        return summary

    selected_item = None
    reasons = list(plan.reasons)
    if plan.ok and plan.selected is not None:
        try:
            terminal = _terminal_errors(
                goal,
                plan.selected.maneuver.points,
                float(sample_maneuver(plan.selected.maneuver)[-1][3]),
            )
        except Exception as error:  # noqa: BLE001 - fail closed
            return _refuse(
                "production_reposition_terminal_check_failed:"
                f"{type(error).__name__}:{error}"
            )
        if (
            abs(terminal["longitudinal_m"])
            > float(tolerances.longitudinal_m) + 1e-6
            or abs(terminal["lateral_m"]) > float(tolerances.lateral_m) + 1e-6
            or abs(terminal["heading_deg"])
            > float(tolerances.heading_deg) + 1e-6
        ):
            reason = (
                "production_reposition_terminal_out_of_tolerance:"
                f"lon={terminal['longitudinal_m']},lat={terminal['lateral_m']},"
                f"head={terminal['heading_deg']}"
            )
            metadata = _result(
                status=REPOSITION_STATUS_INFEASIBLE,
                reasons=(reason,),
                plan=plan,
                start=start,
                goal=goal,
                target=target,
                evidence_id=evidence_id,
                evidence_captured_at=evidence_captured_at,
                evidence_validity=validity_meta,
                support_envelope_deg=support_envelope,
                scene_evidence=scene,
                constraints=constraints,
                candidates=candidate_items,
                selected=None,
            )
            return ProductionRepositionResult(
                status=REPOSITION_STATUS_INFEASIBLE,
                reasons=(reason,),
                plan=None,
                metadata=metadata,
            )
        selected_item = _select(plan.selected)
        status = REPOSITION_STATUS_FEASIBLE
    else:
        status = plan.status
        if status == REPOSITION_STATUS_FEASIBLE:
            status = REPOSITION_STATUS_INFEASIBLE
        reasons = reasons or ["no_executable_reposition_candidate"]
        selected_item = None
    metadata = _result(
        status=status,
        reasons=reasons,
        plan=plan,
        start=start,
        goal=goal,
        target=target,
        evidence_id=evidence_id,
        evidence_captured_at=evidence_captured_at,
        evidence_validity=validity_meta,
        support_envelope_deg=support_envelope,
        scene_evidence=scene,
        constraints=constraints,
        candidates=candidate_items,
        selected=selected_item,
    )
    if directional_selected_audit is not None:
        metadata["directional_selected_audit"] = directional_selected_audit
    return ProductionRepositionResult(
        status=status,
        reasons=tuple(reasons),
        plan=plan if status == REPOSITION_STATUS_FEASIBLE else None,
        metadata=metadata,
    )
