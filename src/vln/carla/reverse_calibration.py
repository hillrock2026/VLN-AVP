"""CAP-SIM-LOOP-10-WP1: independent reverse calibration evidence.

This module builds a reverse-specific evidence record from the existing
per-tick telemetry envelope (``vln.carla.steering_telemetry``).  It never
imports ``carla``, never creates a session/permit/HMAC token and never moves a
vehicle.

Deliberate separation from forward steering evidence:

* ``direction`` is derived from the *actual* vehicle feedback (pose change and
  velocity projected on the vehicle heading), never from the steering sign and
  never from the reverse command/gear flag alone.
* Reverse evidence is never filled in from forward telemetry.  A forward
  sample stays ``direction=FORWARD`` and is excluded by the reverse
  qualification.
* Missing fields remain ``None`` and make the sample invalid; nothing is
  defaulted to zero and ``UNKNOWN`` never becomes ``PASS``.
* ``actual_curvature`` is only computed when valid motion data supports it:
  measured displacement and speed must exceed explicit thresholds.  Otherwise
  curvature is ``None`` and the sample is ``INSUFFICIENT_EVIDENCE``.
* Provenance scope is path-specific and must not be conflated:

  - the existing live ``simulation.motion`` path
    (``vln.simulation_motion``) already stamps records/transactions with
    explicit ``simulation_development`` provenance (``runtime_mode``,
    ``simulation_development=true``, ``production_evidence_allowed=false``);
    this module accepts that provenance;
  - the production ``parking.move`` path produces production provenance and
    is rejected fail-closed by ``require_simulation_development=True``.

* For ``INVALID`` samples ``actual_curvature`` is ``None`` (never usable by a
  downstream statistic); the raw computed value is preserved only as a
  labelled raw field in ``actual_displacement.raw_curvature_1_per_m`` together
  with ``invalidation_reason``.

Curvature sign convention (documented so a reader never assumes the forward
model): ``actual_curvature = delta_yaw_rad / signed_longitudinal_displacement``
where ``signed_longitudinal_displacement`` is the displacement projected on the
mid-tick vehicle heading (positive forward, negative reverse).  No expected
reverse steering sign is assumed; response signs are measured later by the
analysis/qualification modules.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
)
from vln.runtime_mode import RunMode

__all__ = [
    "REVERSE_CALIBRATION_EVIDENCE_SCHEMA",
    "STEERING_COMMAND_UNIT",
    "DIRECTION_FORWARD",
    "DIRECTION_REVERSE",
    "DIRECTION_UNKNOWN",
    "MOTION_STATIONARY",
    "VALIDITY_VALID",
    "VALIDITY_PARTIAL",
    "VALIDITY_INVALID",
    "VALIDITY_INSUFFICIENT_EVIDENCE",
    "FRESHNESS_FRESH",
    "FRESHNESS_STALE",
    "FRESHNESS_UNKNOWN",
    "FRESHNESS_FUTURE",
    "PAIRING_COMPLETE",
    "PAIRING_INCOMPLETE",
    "PAIRING_MISMATCH",
    "PAIRING_MISSING",
    "ReverseCalibrationConfig",
    "ReverseCalibrationEvidence",
    "extract_reverse_evidence",
    "extract_reverse_evidence_set",
    "reverse_evidence_from_transactions",
    "evaluate_evidence_freshness",
    "verify_direction_from_feedback",
]

REVERSE_CALIBRATION_EVIDENCE_SCHEMA = "vln.carla.reverse_calibration.evidence.v1"

STEERING_COMMAND_UNIT = "normalized CARLA VehicleControl.steer"

DIRECTION_UNKNOWN = "UNKNOWN"
MOTION_STATIONARY = "STATIONARY"

VALIDITY_VALID = "VALID"
VALIDITY_PARTIAL = "PARTIAL"
VALIDITY_INVALID = "INVALID"
VALIDITY_INSUFFICIENT_EVIDENCE = "INSUFFICIENT_EVIDENCE"

FRESHNESS_FRESH = "FRESH"
FRESHNESS_STALE = "STALE"
FRESHNESS_UNKNOWN = "UNKNOWN"
FRESHNESS_FUTURE = "FUTURE"

PAIRING_COMPLETE = "COMPLETE"
PAIRING_INCOMPLETE = "INCOMPLETE"
PAIRING_MISMATCH = "MISMATCH"
PAIRING_MISSING = "MISSING"

#: Same unchanged production steering evidence TTL (1800 s).  Never widened.
PRODUCTION_EVIDENCE_TTL_S = 1800.0


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _finite_int(value: Any) -> Optional[int]:
    number = _finite(value)
    if number is None or not number.is_integer():
        return None
    return int(number)


def _bool(value: Any) -> Optional[bool]:
    return value if isinstance(value, bool) else None


def _actor_id(value: Any) -> Optional[int]:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value if value >= 0 else None
    return _finite_int(value)


def _text(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and value.strip() else None


def _mapping(value: Any) -> Optional[Mapping[str, Any]]:
    return value if isinstance(value, Mapping) else None


def _round(value: Optional[float], digits: int = 9) -> Optional[float]:
    return None if value is None else round(float(value), digits)


def wrap_deg(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


def wrap_rad(value: float) -> float:
    return (float(value) + math.pi) % (2.0 * math.pi) - math.pi


def _parse_utc(value: Any) -> Optional[datetime]:
    if not isinstance(value, str) or not value.strip():
        return None
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        parsed = datetime.fromisoformat(text)
    except ValueError:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


@dataclass(frozen=True)
class ReverseCalibrationConfig:
    """Explicit, fail-closed measurement thresholds for reverse evidence."""

    stationary_speed_mps: float = 0.02
    min_motion_speed_mps: float = 0.03
    min_direction_displacement_m: float = 0.002
    min_curvature_displacement_m: float = 0.005
    min_curvature_speed_mps: float = 0.05
    expected_frame_step: int = 1
    steer_zero_tol: float = 0.01
    yaw_zero_tol_deg: float = 0.01
    tracking_error_tolerance: float = 0.10
    max_feedback_gap_s: float = 0.50
    evidence_ttl_s: float = PRODUCTION_EVIDENCE_TTL_S
    max_future_skew_s: float = 60.0
    require_simulation_development: bool = True

    def __post_init__(self) -> None:
        for name in (
            "stationary_speed_mps",
            "min_motion_speed_mps",
            "min_direction_displacement_m",
            "min_curvature_displacement_m",
            "min_curvature_speed_mps",
            "steer_zero_tol",
            "yaw_zero_tol_deg",
            "tracking_error_tolerance",
            "max_feedback_gap_s",
            "evidence_ttl_s",
            "max_future_skew_s",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite number")
            if not math.isfinite(float(value)) or float(value) < 0.0:
                raise ValueError(f"{name} must be a non-negative finite number")
        if type(self.expected_frame_step) is not int or self.expected_frame_step < 1:
            raise ValueError("expected_frame_step must be an integer >= 1")

    def to_metadata(self) -> dict:
        return {
            "stationary_speed_mps": self.stationary_speed_mps,
            "min_motion_speed_mps": self.min_motion_speed_mps,
            "min_direction_displacement_m": self.min_direction_displacement_m,
            "min_curvature_displacement_m": self.min_curvature_displacement_m,
            "min_curvature_speed_mps": self.min_curvature_speed_mps,
            "expected_frame_step": self.expected_frame_step,
            "steer_zero_tol": self.steer_zero_tol,
            "yaw_zero_tol_deg": self.yaw_zero_tol_deg,
            "tracking_error_tolerance": self.tracking_error_tolerance,
            "max_feedback_gap_s": self.max_feedback_gap_s,
            "evidence_ttl_s": self.evidence_ttl_s,
            "max_future_skew_s": self.max_future_skew_s,
            "require_simulation_development": self.require_simulation_development,
        }


@dataclass(frozen=True)
class ReverseCalibrationEvidence:
    """One reverse calibration command/feedback pair with full provenance."""

    schema: str
    calibration_id: str
    simulation_run_id: Optional[str]
    maneuver_id: Optional[str]
    vehicle_actor_id: Optional[int]
    direction: str
    gear_state: Mapping[str, Any]
    steering_command: Optional[float]
    steering_command_unit: str
    normalized_steering: Optional[float]
    command_timestamp: Optional[float]
    feedback_timestamp: Optional[float]
    simulation_timestamp: Mapping[str, Any]
    vehicle_position: Mapping[str, Any]
    vehicle_yaw: Mapping[str, Any]
    vehicle_velocity: Mapping[str, Any]
    actual_displacement: Mapping[str, Any]
    actual_yaw_change: Optional[float]
    actual_curvature: Optional[float]
    tracking_error: Mapping[str, Any]
    command_feedback_pairing: Mapping[str, Any]
    evidence_provenance: Mapping[str, Any]
    evidence_freshness: Mapping[str, Any]
    sample_validity: str
    invalidation_reason: tuple[str, ...]
    maneuver_id_synthesized: Optional[bool] = None
    maneuver_id_source: Optional[str] = None

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema,
            "calibration_id": self.calibration_id,
            "simulation_run_id": self.simulation_run_id,
            "maneuver_id": self.maneuver_id,
            "maneuver_id_synthesized": self.maneuver_id_synthesized,
            "maneuver_id_source": self.maneuver_id_source,
            "vehicle_actor_id": self.vehicle_actor_id,
            "direction": self.direction,
            "gear_state": dict(self.gear_state),
            "steering_command": self.steering_command,
            "steering_command_unit": self.steering_command_unit,
            "normalized_steering": self.normalized_steering,
            "command_timestamp": self.command_timestamp,
            "feedback_timestamp": self.feedback_timestamp,
            "simulation_timestamp": dict(self.simulation_timestamp),
            "vehicle_position": dict(self.vehicle_position),
            "vehicle_yaw": dict(self.vehicle_yaw),
            "vehicle_velocity": dict(self.vehicle_velocity),
            "actual_displacement": dict(self.actual_displacement),
            "actual_yaw_change": self.actual_yaw_change,
            "actual_curvature": self.actual_curvature,
            "tracking_error": dict(self.tracking_error),
            "command_feedback_pairing": dict(self.command_feedback_pairing),
            "evidence_provenance": dict(self.evidence_provenance),
            "evidence_freshness": dict(self.evidence_freshness),
            "sample_validity": self.sample_validity,
            "invalidation_reason": list(self.invalidation_reason),
        }


# ---------------------------------------------------------------------------
# Freshness
# ---------------------------------------------------------------------------


def evaluate_evidence_freshness(
    captured_utc: Any,
    *,
    now_utc: Optional[datetime] = None,
    ttl_s: float = PRODUCTION_EVIDENCE_TTL_S,
    max_future_skew_s: float = 60.0,
) -> dict:
    """Evaluate evidence age against the unchanged production TTL."""

    checked = (
        datetime.now(timezone.utc)
        if now_utc is None
        else (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    )
    payload: dict[str, Any] = {
        "schema": "vln.carla.reverse_calibration.freshness.v1",
        "captured_utc": captured_utc if isinstance(captured_utc, str) else None,
        "checked_at_utc": checked.isoformat(),
        "age_s": None,
        "ttl_s": float(ttl_s),
        "status": FRESHNESS_UNKNOWN,
        "reasons": [],
    }
    if not isinstance(captured_utc, str) or not captured_utc.strip():
        payload["reasons"].append("captured_timestamp_missing")
        return payload
    parsed = _parse_utc(captured_utc)
    if parsed is None:
        payload["reasons"].append("captured_timestamp_invalid")
        return payload
    age_s = (checked - parsed).total_seconds()
    payload["age_s"] = _round(age_s, 6)
    if age_s < -float(max_future_skew_s):
        payload["status"] = FRESHNESS_FUTURE
        payload["reasons"].append("captured_timestamp_future")
        return payload
    if age_s > float(ttl_s):
        payload["status"] = FRESHNESS_STALE
        payload["reasons"].append("evidence_expired")
        return payload
    payload["status"] = FRESHNESS_FRESH
    return payload


# ---------------------------------------------------------------------------
# Direction verification from actual vehicle feedback
# ---------------------------------------------------------------------------


def verify_direction_from_feedback(
    *,
    pre_x: Optional[float],
    pre_y: Optional[float],
    pre_yaw_deg: Optional[float],
    post_x: Optional[float],
    post_y: Optional[float],
    post_yaw_deg: Optional[float],
    velocity_world: Optional[Mapping[str, Any]],
    pre_speed_mps: Optional[float],
    config: ReverseCalibrationConfig,
) -> dict:
    """Derive motion direction strictly from vehicle feedback.

    A sample is only ``FORWARD``/``REVERSE`` when the measured displacement
    along the mid-tick heading and the measured velocity projection agree on
    the sign and both exceed the explicit motion thresholds.  Otherwise the
    direction stays ``UNKNOWN``.  Steering sign and reverse command/gear are
    not inputs to this function.
    """

    result: dict[str, Any] = {
        "direction": DIRECTION_UNKNOWN,
        "motion_state": "UNKNOWN",
        "displacement_m": None,
        "signed_longitudinal_m": None,
        "delta_yaw_deg": None,
        "direction_from_displacement": DIRECTION_UNKNOWN,
        "direction_from_velocity": DIRECTION_UNKNOWN,
        "longitudinal_velocity_mps": None,
        "speed_horizontal_mps": None,
        "reasons": [],
        "method": (
            "signed longitudinal displacement = dx*cos(mid_yaw) + "
            "dy*sin(mid_yaw); velocity projected on mid-tick heading; "
            "both signs and thresholds must agree"
        ),
    }
    reasons: list[str] = result["reasons"]

    values = (
        pre_x,
        pre_y,
        pre_yaw_deg,
        post_x,
        post_y,
        post_yaw_deg,
    )
    if any(value is None for value in values):
        reasons.append("pose_missing")
        return result

    dx = float(post_x) - float(pre_x)
    dy = float(post_y) - float(pre_y)
    displacement = math.hypot(dx, dy)
    delta_yaw_deg = wrap_deg(float(post_yaw_deg) - float(pre_yaw_deg))
    yaw_mid_rad = math.radians(float(pre_yaw_deg) + 0.5 * delta_yaw_deg)
    heading_x = math.cos(yaw_mid_rad)
    heading_y = math.sin(yaw_mid_rad)
    signed_longitudinal = dx * heading_x + dy * heading_y

    result["displacement_m"] = _round(displacement)
    result["signed_longitudinal_m"] = _round(signed_longitudinal)
    result["delta_yaw_deg"] = _round(delta_yaw_deg)

    vx = vy = None
    if isinstance(velocity_world, Mapping):
        vx = _finite(velocity_world.get("x"))
        vy = _finite(velocity_world.get("y"))
    if vx is None or vy is None:
        reasons.append("velocity_missing")
        return result
    speed = math.hypot(vx, vy)
    v_long = vx * heading_x + vy * heading_y
    result["speed_horizontal_mps"] = _round(speed)
    result["longitudinal_velocity_mps"] = _round(v_long)

    pre_speed = pre_speed_mps if pre_speed_mps is not None else 0.0
    motion_band = max(pre_speed, speed)
    disp_ok = displacement >= config.min_direction_displacement_m
    vel_ok = motion_band >= config.min_motion_speed_mps

    if not disp_ok and not vel_ok:
        result["motion_state"] = MOTION_STATIONARY
        reasons.append("vehicle_stationary")
        return result
    if not disp_ok:
        result["motion_state"] = "INSUFFICIENT_DISPLACEMENT"
        reasons.append("displacement_below_direction_threshold")
        return result
    if not vel_ok:
        result["motion_state"] = "INSUFFICIENT_SPEED"
        reasons.append("speed_below_motion_threshold")
        return result
    if abs(signed_longitudinal) < config.min_direction_displacement_m:
        result["motion_state"] = "LATERAL_OR_NOISE"
        reasons.append("no_longitudinal_motion")
        return result
    if abs(v_long) < config.min_motion_speed_mps:
        result["motion_state"] = "VELOCITY_NOT_LONGITUDINAL"
        reasons.append("velocity_displacement_direction_conflict")
        return result

    disp_direction = (
        DIRECTION_FORWARD if signed_longitudinal > 0.0 else DIRECTION_REVERSE
    )
    vel_direction = DIRECTION_FORWARD if v_long > 0.0 else DIRECTION_REVERSE
    result["direction_from_displacement"] = disp_direction
    result["direction_from_velocity"] = vel_direction
    if disp_direction != vel_direction:
        result["motion_state"] = "DIRECTION_CONFLICT"
        reasons.append("direction_sign_conflict")
        return result
    result["direction"] = disp_direction
    result["motion_state"] = "MOVING"
    return result


# ---------------------------------------------------------------------------
# Pairing / command / feedback extraction
# ---------------------------------------------------------------------------


def _evaluate_pairing(
    *,
    record: Mapping[str, Any],
    context: Mapping[str, Any],
    interval: Mapping[str, Any],
    response: Mapping[str, Any],
    config: ReverseCalibrationConfig,
) -> tuple[dict, list[str], dict]:
    reasons: list[str] = []
    missing: list[str] = []
    mismatch: list[str] = []

    response_status = response.get("status")
    if response_status != "COMPLETE":
        mismatch.append("response_state_not_complete")
    response_errors = response.get("errors")
    if isinstance(response_errors, (list, tuple)) and response_errors:
        mismatch.append("response_state_errors")

    pre_frame = _finite_int(context.get("pre_frame"))
    pre_sim = _finite(context.get("pre_sim_time_s"))
    start_frame = _finite_int(interval.get("interval_start_frame"))
    end_frame = _finite_int(interval.get("interval_end_frame"))
    start_sim = _finite(interval.get("interval_start_sim_time_s"))
    end_sim = _finite(interval.get("interval_end_sim_time_s"))
    resp_frame = _finite_int(response.get("frame"))
    resp_sim = _finite(response.get("sim_time_s"))
    dt = _finite(interval.get("interval_sim_seconds"))
    monotonic_ns = _finite_int(interval.get("command_submission_monotonic_ns"))

    if pre_sim is None:
        missing.append("command_timestamp_missing")
    if resp_sim is None or end_sim is None:
        missing.append("feedback_timestamp_missing")
    if pre_frame is None or start_frame is None or end_frame is None or resp_frame is None:
        missing.append("pairing_frame_missing")
    if start_sim is None:
        missing.append("interval_start_sim_time_missing")

    if pre_frame is not None and start_frame is not None and start_frame != pre_frame:
        mismatch.append("interval_start_frame_mismatch")
    if end_frame is not None and resp_frame is not None and end_frame != resp_frame:
        mismatch.append("interval_end_frame_mismatch")
    if start_frame is not None and end_frame is not None:
        if end_frame <= start_frame:
            mismatch.append("frame_non_monotonic")
        elif end_frame - start_frame != config.expected_frame_step:
            mismatch.append("frame_gap")
    if start_sim is not None and pre_sim is not None and not math.isclose(
        start_sim, pre_sim, abs_tol=1e-6
    ):
        mismatch.append("interval_start_sim_time_mismatch")
    if end_sim is not None and resp_sim is not None and not math.isclose(
        end_sim, resp_sim, abs_tol=1e-6
    ):
        mismatch.append("interval_end_sim_time_mismatch")
    if dt is None or dt <= 0.0:
        mismatch.append("interval_sim_time_invalid")
    if (
        pre_sim is not None
        and resp_sim is not None
        and not resp_sim > pre_sim
    ):
        mismatch.append("sim_time_non_monotonic")
    if (
        dt is not None
        and pre_sim is not None
        and resp_sim is not None
        and dt > 0.0
        and not math.isclose(dt, resp_sim - pre_sim, abs_tol=1e-6)
    ):
        mismatch.append("interval_sim_seconds_mismatch")
    if dt is not None and dt > config.max_feedback_gap_s:
        mismatch.append("feedback_loss")

    if missing:
        status = PAIRING_INCOMPLETE
    elif mismatch:
        status = PAIRING_MISMATCH
    else:
        status = PAIRING_COMPLETE

    record_transaction = _mapping(record.get("transaction")) or {}
    pairing = {
        "status": status,
        "missing": missing,
        "mismatch": mismatch,
        "request_id": _text(record_transaction.get("request_id")),
        "command_context_frame": pre_frame,
        "command_interval_start_frame": start_frame,
        "command_interval_end_frame": end_frame,
        "feedback_frame": resp_frame,
        "command_timestamp_s": _round(pre_sim),
        "feedback_timestamp_s": _round(resp_sim),
        "interval_sim_seconds": _round(dt),
        "command_submission_monotonic_ns": monotonic_ns,
        "expected_frame_step": config.expected_frame_step,
        "pairing_semantics": (
            "command computed from command_context and applied to the "
            "command_interval tick; response_state is the post-tick snapshot "
            "of the same tick"
        ),
        "reasons": list(dict.fromkeys(missing + mismatch)),
    }
    times = {
        "pre_frame": pre_frame,
        "start_frame": start_frame,
        "end_frame": end_frame,
        "response_frame": resp_frame,
        "pre_sim": pre_sim,
        "start_sim": start_sim,
        "end_sim": end_sim,
        "resp_sim": resp_sim,
        "dt": dt,
        "monotonic_ns": monotonic_ns,
    }
    return pairing, pairing["reasons"], times


def _transaction_provenance(
    *,
    record: Mapping[str, Any],
    transaction_context: Optional[Mapping[str, Any]],
    response: Mapping[str, Any],
    config: ReverseCalibrationConfig,
) -> tuple[dict, list[str]]:
    reasons: list[str] = []
    record_tx = _mapping(record.get("transaction"))
    context_tx = (
        transaction_context if isinstance(transaction_context, Mapping) else None
    )
    transaction: dict[str, Any] = {}
    if record_tx is not None:
        transaction.update(record_tx)
    if context_tx is not None:
        # Identity fields from the enclosing transaction are authoritative; a
        # present record block must agree with them.
        for key, expected in context_tx.items():
            if key in transaction and key in ("request_id", "intent_id", "session_id"):
                observed = transaction.get(key)
                if (
                    isinstance(observed, str)
                    and observed.strip()
                    and isinstance(expected, str)
                    and expected.strip()
                    and observed != expected
                ):
                    reasons.append("transaction_identity_mismatch")
            elif key not in transaction:
                transaction[key] = expected
    if not transaction:
        reasons.append("transaction_provenance_missing")

    request_id = _text(transaction.get("request_id"))
    intent_id = _text(transaction.get("intent_id"))
    session_id = _text(transaction.get("session_id"))
    if request_id is None:
        reasons.append("transaction_request_id_missing")
    if intent_id is None:
        reasons.append("transaction_intent_id_missing")
    if session_id is None:
        reasons.append("transaction_session_id_missing")
    if transaction.get("handler_finished") is False:
        reasons.append("transaction_incomplete")
    tx_status = transaction.get("status")
    if isinstance(tx_status, str) and tx_status.strip() and tx_status not in (
        "completed",
        "CONSISTENT",
        "ok",
    ):
        reasons.append("transaction_status_not_completed")

    captured_utc = _text(transaction.get("captured_utc"))
    if captured_utc is None:
        reasons.append("captured_timestamp_missing")

    actor_id = _actor_id(response.get("ego_actor_id"))
    tx_actor = _actor_id(transaction.get("vehicle_actor_id"))
    if actor_id is None:
        reasons.append("vehicle_actor_id_missing")
    elif tx_actor is not None and tx_actor != actor_id:
        reasons.append("vehicle_actor_mismatch")

    mode_markers: list[str] = []
    production_markers: list[str] = []
    simulation_markers: list[str] = []

    def inspect_mapping(mapping: Optional[Mapping[str, Any]]) -> None:
        if not isinstance(mapping, Mapping):
            return
        for key in ("runtime_mode", "run_mode", "evidence_scope", "scope"):
            value = mapping.get(key)
            if isinstance(value, str) and value.strip():
                text = value.strip()
                mode_markers.append(text)
                if text == RunMode.SIMULATION_DEVELOPMENT:
                    simulation_markers.append(f"{key}={text}")
                if text == RunMode.PRODUCTION_EXECUTION or "production" in text.lower():
                    production_markers.append(f"{key}={text}")
        if mapping.get("simulation_development") is True:
            simulation_markers.append("simulation_development=true")
        if mapping.get("simulation_only") is True:
            simulation_markers.append("simulation_only=true")
        if mapping.get("production_evidence_allowed") is True:
            production_markers.append("production_evidence_allowed=true")
        if mapping.get("production_execution") is True:
            production_markers.append("production_execution=true")
        if mapping.get("capability_id") == "simulation.motion":
            simulation_markers.append("capability_id=simulation.motion")
        if mapping.get("authorization_path") == (
            "simulation_development_explicit_motion_boundary"
        ):
            simulation_markers.append("authorization_path=simulation")
        nested = mapping.get("simulation_provenance")
        if isinstance(nested, Mapping):
            inspect_mapping(nested)

    inspect_mapping(transaction)
    inspect_mapping(_mapping(record.get("simulation_provenance")))
    for key in ("runtime_mode", "run_mode", "evidence_scope"):
        value = record.get(key)
        if isinstance(value, str) and value.strip():
            mode_markers.append(value.strip())
            if value.strip() == RunMode.SIMULATION_DEVELOPMENT:
                simulation_markers.append(f"record.{key}={value.strip()}")
            if "production" in value.lower():
                production_markers.append(f"record.{key}={value.strip()}")
    if record.get("simulation_development") is True:
        simulation_markers.append("record.simulation_development=true")
    if record.get("production_evidence_allowed") is True:
        production_markers.append("record.production_evidence_allowed=true")

    if production_markers:
        reasons.append("invalid_provenance:production_scope_claimed")
    if config.require_simulation_development:
        if not simulation_markers:
            reasons.append("invalid_provenance:simulation_development_marker_missing")
        if any(
            marker == RunMode.PRODUCTION_EXECUTION
            for marker in mode_markers
        ) and simulation_markers:
            reasons.append("invalid_provenance:conflicting_scope")

    provenance = {
        "schema": "vln.carla.reverse_calibration.provenance.v1",
        "source": _text(transaction.get("source")) or "live CARLA telemetry envelope",
        "capture_source": _text(transaction.get("capture_source")),
        "request_id": request_id,
        "intent_id": intent_id,
        "session_id": session_id,
        "stage": _text(transaction.get("stage")),
        "run_id": _text(transaction.get("run_id")),
        "calibration_id": _text(transaction.get("calibration_id")),
        "maneuver_id": _text(transaction.get("maneuver_id")),
        "declared_direction": _text(transaction.get("direction")),
        "captured_utc": captured_utc,
        "authorization_path": _text(transaction.get("authorization_path")),
        "vehicle_actor_id": actor_id,
        "vehicle_type_id": _text(transaction.get("vehicle_type_id")),
        "runtime_mode": _text(transaction.get("runtime_mode")),
        "evidence_scope": _text(transaction.get("evidence_scope")),
        "simulation_development": bool(simulation_markers),
        "production_evidence_allowed": (
            True if production_markers else _bool(transaction.get("production_evidence_allowed"))
        ),
        "production_scope_claimed": bool(production_markers),
        "mode_markers": sorted(set(mode_markers)),
        "simulation_markers": sorted(set(simulation_markers)),
        "production_markers": sorted(set(production_markers)),
        "transaction_block_present": record_tx is not None,
        "transaction_context_present": context_tx is not None,
        "recording_schema": _text(record.get("telemetry_schema_version")),
    }
    return provenance, list(dict.fromkeys(reasons))


def _gear_state(
    command: Mapping[str, Any], readback: Mapping[str, Any]
) -> tuple[dict, list[str]]:
    cmd_reverse = _bool(command.get("reverse"))
    rb_reverse = _bool(readback.get("reverse"))
    gear = _finite_int(command.get("gear"))
    if gear is None:
        gear = _finite_int(readback.get("gear"))
    manual = _bool(command.get("manual_gear_shift"))
    reasons: list[str] = []
    command_direction = DIRECTION_UNKNOWN
    status = "OK"
    if cmd_reverse is None and rb_reverse is None:
        status = "MISSING"
        reasons.append("gear_state_missing")
    elif (
        cmd_reverse is not None
        and rb_reverse is not None
        and cmd_reverse != rb_reverse
    ):
        status = "CONFLICT"
        reasons.append("gear_state_conflict")
    else:
        value = cmd_reverse if cmd_reverse is not None else rb_reverse
        command_direction = DIRECTION_REVERSE if value else DIRECTION_FORWARD
    return (
        {
            "command_reverse": cmd_reverse,
            "readback_reverse": rb_reverse,
            "gear_raw": gear,
            "manual_gear_shift": manual,
            "command_direction": command_direction,
            "status": status,
            "note": (
                "gear state is command/control evidence only; actual direction "
                "is verified separately from vehicle feedback"
            ),
        },
        reasons,
    )


def _tracking_error(
    command: Mapping[str, Any],
    readback: Mapping[str, Any],
    *,
    steering_command: Optional[float],
    readback_steer: Optional[float],
    config: ReverseCalibrationConfig,
) -> tuple[dict, list[str]]:
    reasons: list[str] = []
    available = False
    abs_diff = None
    signed_diff = None
    violation = None
    if steering_command is not None and readback_steer is not None:
        available = True
        signed_diff = readback_steer - steering_command
        abs_diff = abs(signed_diff)
        violation = abs_diff > config.tracking_error_tolerance
        if violation:
            reasons.append("tracking_deviation_violation")
    elif readback_steer is None:
        reasons.append("steering_readback_missing")
    return (
        {
            "available": available,
            "command_steer": _round(steering_command),
            "readback_steer": _round(readback_steer),
            "signed_difference": _round(signed_diff),
            "abs_difference": _round(abs_diff),
            "tolerance": config.tracking_error_tolerance,
            "violation": violation,
            "unit": STEERING_COMMAND_UNIT,
            "source": "command.steer vs control_state_readback.steer",
            "note": (
                "readback is the submitted control request, not a measured "
                "physical wheel angle"
            ),
        },
        reasons,
    )


# ---------------------------------------------------------------------------
# Main extraction
# ---------------------------------------------------------------------------


def extract_reverse_evidence(
    record: Mapping[str, Any],
    *,
    calibration_id: Optional[str] = None,
    simulation_run_id: Optional[str] = None,
    maneuver_id: Optional[str] = None,
    expected_vehicle_actor_id: Optional[int] = None,
    config: Optional[ReverseCalibrationConfig] = None,
    now_utc: Optional[datetime] = None,
    transaction_context: Optional[Mapping[str, Any]] = None,
    captured_at_override: Optional[str] = None,
) -> ReverseCalibrationEvidence:
    """Extract one independent reverse evidence record from telemetry.

    Any malformed or incomplete input is reported through ``invalidation_reason``
    and a failing ``sample_validity`` -- this function never uses a default in
    place of a missing measurement.
    """

    cfg = config or ReverseCalibrationConfig()
    if not isinstance(record, Mapping):
        record = {}
    context = _mapping(record.get("command_context")) or {}
    interval = _mapping(record.get("command_interval")) or {}
    response = _mapping(record.get("response_state")) or {}
    command = _mapping(record.get("command")) or {}
    readback = _mapping(record.get("control_state_readback")) or {}

    reasons: list[str] = []

    pairing, pairing_reasons, times = _evaluate_pairing(
        record=record,
        context=context,
        interval=interval,
        response=response,
        config=cfg,
    )
    reasons.extend(pairing_reasons)

    if transaction_context is None and isinstance(record.get("transaction"), Mapping):
        transaction_for_id = record.get("transaction")
    else:
        transaction_for_id = transaction_context
    request_id = None
    if isinstance(transaction_for_id, Mapping):
        request_id = _text(transaction_for_id.get("request_id"))
    pairing["request_id"] = request_id

    # --- steering command --------------------------------------------------
    raw_steer = _finite(command.get("steer"))
    unit_text = _text(command.get("steer_unit"))
    unit = unit_text or "UNKNOWN"
    normalized_steering: Optional[float] = None
    if raw_steer is None:
        reasons.append("steering_command_missing")
    elif unit != STEERING_COMMAND_UNIT:
        reasons.append("steering_command_unit_unknown")
    else:
        normalized_steering = _round(raw_steer)
    readback_steer = _finite(readback.get("steer"))
    tracking, tracking_reasons = _tracking_error(
        command,
        readback,
        steering_command=raw_steer,
        readback_steer=readback_steer,
        config=cfg,
    )
    reasons.extend(tracking_reasons)

    # --- gear state --------------------------------------------------------
    gear_state, gear_reasons = _gear_state(command, readback)
    reasons.extend(gear_reasons)
    command_direction = gear_state["command_direction"]

    # --- actual feedback geometry -----------------------------------------
    transform = _mapping(response.get("transform")) or {}
    pre_x = _finite(context.get("pre_x_m"))
    pre_y = _finite(context.get("pre_y_m"))
    pre_yaw = _finite(context.get("pre_yaw_deg"))
    post_x = _finite(transform.get("x_m"))
    post_y = _finite(transform.get("y_m"))
    post_yaw = _finite(transform.get("yaw_deg"))
    velocity_world = _mapping(response.get("velocity_world_mps"))
    pre_speed = _finite(context.get("pre_speed_mps"))
    direction_info = verify_direction_from_feedback(
        pre_x=pre_x,
        pre_y=pre_y,
        pre_yaw_deg=pre_yaw,
        post_x=post_x,
        post_y=post_y,
        post_yaw_deg=post_yaw,
        velocity_world=velocity_world,
        pre_speed_mps=pre_speed,
        config=cfg,
    )
    motion_reasons = list(direction_info["reasons"])
    direction = direction_info["direction"]
    motion_state = direction_info["motion_state"]

    # Direction conflict with the reverse command: a reverse command with
    # actual forward motion is invalid reverse-calibration evidence.
    if (
        command_direction != DIRECTION_UNKNOWN
        and direction != DIRECTION_UNKNOWN
        and command_direction != direction
    ):
        reasons.append("command_direction_conflict")

    # --- curvature (only from valid motion support) -----------------------
    dt = times["dt"]
    signed_longitudinal = direction_info["signed_longitudinal_m"]
    displacement = direction_info["displacement_m"]
    speed_band = max(pre_speed or 0.0, direction_info["speed_horizontal_mps"] or 0.0)
    raw_curvature: Optional[float] = None
    curvature_status = "UNKNOWN"
    if direction != DIRECTION_UNKNOWN and times["dt"] is not None and times["dt"] > 0.0:
        if (
            displacement is not None
            and signed_longitudinal is not None
            and abs(signed_longitudinal) >= cfg.min_curvature_displacement_m
            and speed_band >= cfg.min_curvature_speed_mps
            and direction_info["delta_yaw_deg"] is not None
        ):
            raw_curvature = _round(
                math.radians(direction_info["delta_yaw_deg"]) / signed_longitudinal
            )
            curvature_status = "COMPUTED"
        else:
            curvature_status = "INSUFFICIENT_MOTION"
    elif direction == DIRECTION_UNKNOWN:
        curvature_status = "DIRECTION_UNKNOWN"

    motion_hard_reasons = {
        "pose_missing",
        "velocity_missing",
        "direction_sign_conflict",
        "displacement_below_direction_threshold",
        "speed_below_motion_threshold",
        "no_longitudinal_motion",
        "velocity_displacement_direction_conflict",
    }
    for reason in motion_reasons:
        if reason in motion_hard_reasons:
            reasons.append(reason)
    insufficient_motion = bool(
        direction == DIRECTION_UNKNOWN
        and any(
            reason in ("vehicle_stationary",)
            for reason in motion_reasons
        )
    ) or (
        direction != DIRECTION_UNKNOWN
        and raw_curvature is None
        and curvature_status == "INSUFFICIENT_MOTION"
    )
    if direction == DIRECTION_UNKNOWN and not any(
        reason in motion_hard_reasons for reason in motion_reasons
    ):
        # Stationary / sub-threshold movement is insufficient, not fabricated.
        for reason in motion_reasons:
            if reason not in reasons:
                reasons.append(reason)
    if direction == DIRECTION_UNKNOWN and command_direction == DIRECTION_REVERSE:
        reasons.append("reverse_command_without_verified_movement")
    if direction != DIRECTION_UNKNOWN and raw_curvature is None:
        reasons.append("insufficient_motion_for_curvature")

    # --- provenance / freshness -------------------------------------------
    provenance, provenance_reasons = _transaction_provenance(
        record=record,
        transaction_context=transaction_context,
        response=response,
        config=cfg,
    )
    reasons.extend(provenance_reasons)
    captured_utc = captured_at_override or provenance.get("captured_utc")
    freshness = evaluate_evidence_freshness(
        captured_utc,
        now_utc=now_utc,
        ttl_s=cfg.evidence_ttl_s,
        max_future_skew_s=cfg.max_future_skew_s,
    )
    if freshness["status"] == FRESHNESS_UNKNOWN:
        reasons.append("evidence_freshness_unknown")
    elif freshness["status"] == FRESHNESS_FUTURE:
        reasons.append("evidence_timestamp_future")

    # --- run event markers -------------------------------------------------
    event_sources = [record]
    if isinstance(transaction_context, Mapping):
        event_sources.append(transaction_context)
    if isinstance(record.get("transaction"), Mapping):
        event_sources.append(record.get("transaction"))
    for source in event_sources:
        if source.get("operator_abort") is True or source.get("abort_requested") is True:
            reasons.append("operator_abort")
        if source.get("feedback_loss") is True or source.get("feedback_lost") is True:
            reasons.append("feedback_loss")

    # --- vehicle actor identity -------------------------------------------
    actor_id = _actor_id(response.get("ego_actor_id"))
    if (
        expected_vehicle_actor_id is not None
        and actor_id is not None
        and actor_id != expected_vehicle_actor_id
    ):
        reasons.append("vehicle_actor_mismatch")

    # --- transaction-declared direction -----------------------------------
    declared_direction = provenance.get("declared_direction")
    if (
        declared_direction in (DIRECTION_FORWARD, DIRECTION_REVERSE)
        and direction != DIRECTION_UNKNOWN
        and declared_direction != direction
    ):
        reasons.append("declared_direction_conflict")

    reasons = list(dict.fromkeys(reasons))
    hard_reasons = [
        reason
        for reason in reasons
        if reason not in (
            "vehicle_stationary",
            "reverse_command_without_verified_movement",
            "insufficient_motion_for_curvature",
        )
        and not reason.startswith("evidence_freshness:")
    ]
    if hard_reasons:
        validity = VALIDITY_INVALID
    elif insufficient_motion or raw_curvature is None:
        validity = VALIDITY_INSUFFICIENT_EVIDENCE
    else:
        validity = VALIDITY_VALID

    # An INVALID sample must never expose a numeric curvature usable by a
    # downstream statistic; keep the raw value labelled in the displacement
    # block and the invalidation reasons.
    actual_curvature = raw_curvature
    if validity == VALIDITY_INVALID:
        actual_curvature = None
        curvature_status = "NOT_USABLE_INVALID_SAMPLE"

    # --- assemble fields ---------------------------------------------------
    run_id = (
        _text(simulation_run_id)
        or provenance.get("run_id")
        or (None if not isinstance(record.get("simulation_run_id"), str) else record.get("simulation_run_id"))
    )
    resolved_calibration_id = (
        _text(calibration_id)
        or provenance.get("calibration_id")
        or (
            f"{request_id}:{times['pre_frame']}->{times['response_frame']}"
            if request_id is not None
            else f"reverse-cal:frame={times['response_frame']}"
        )
    )
    transaction_maneuver_id = provenance.get("maneuver_id")
    record_maneuver_id = _text(record.get("maneuver_id"))
    explicit_maneuver_id = _text(maneuver_id)
    if transaction_maneuver_id is not None:
        resolved_maneuver_id = transaction_maneuver_id
        maneuver_id_synthesized: Optional[bool] = False
        maneuver_id_source = "transaction.maneuver_id"
    elif record_maneuver_id is not None:
        resolved_maneuver_id = record_maneuver_id
        maneuver_id_synthesized = False
        maneuver_id_source = "record.maneuver_id"
    elif explicit_maneuver_id is not None:
        resolved_maneuver_id = explicit_maneuver_id
        maneuver_id_synthesized = False
        maneuver_id_source = "explicit_maneuver_id_argument"
    elif request_id is not None:
        resolved_maneuver_id = request_id
        maneuver_id_synthesized = True
        maneuver_id_source = "request_id_fallback"
    else:
        resolved_maneuver_id = None
        maneuver_id_synthesized = None
        maneuver_id_source = "UNKNOWN_MISSING"
    provenance = dict(provenance)
    provenance["maneuver_id_synthesized"] = maneuver_id_synthesized
    provenance["maneuver_id_source"] = maneuver_id_source

    velocity_payload = {
        "world": (
            {
                "x_mps": _finite(velocity_world.get("x")),
                "y_mps": _finite(velocity_world.get("y")),
                "z_mps": _finite(velocity_world.get("z")),
            }
            if isinstance(velocity_world, Mapping)
            else None
        ),
        "speed_horizontal_mps": _round(direction_info["speed_horizontal_mps"]),
        "pre_speed_mps": _round(pre_speed),
        "longitudinal_mps": _round(direction_info["longitudinal_velocity_mps"]),
        "direction_from_velocity": direction_info["direction_from_velocity"],
    }
    position_payload = {
        "pre": {
            "x_m": _round(pre_x),
            "y_m": _round(pre_y),
        },
        "post": {
            "x_m": _round(post_x),
            "y_m": _round(post_y),
        },
    }
    yaw_payload = {
        "pre_deg": _round(pre_yaw),
        "post_deg": _round(post_yaw),
        "change_deg": _round(direction_info["delta_yaw_deg"]),
        "wrap_applied": True,
    }
    displacement_payload = {
        "delta_x_m": _round(
            None if pre_x is None or post_x is None else post_x - pre_x
        ),
        "delta_y_m": _round(
            None if pre_y is None or post_y is None else post_y - pre_y
        ),
        "distance_m": _round(displacement),
        "signed_longitudinal_m": _round(signed_longitudinal),
        "motion_state": motion_state,
        "direction_from_displacement": direction_info["direction_from_displacement"],
        "direction_from_velocity": direction_info["direction_from_velocity"],
        "curvature_status": curvature_status,
        "curvature_usable": bool(
            validity == VALIDITY_VALID and actual_curvature is not None
        ),
        "raw_curvature_1_per_m": raw_curvature,
        "raw_curvature_note": (
            "raw computed curvature preserved for audit only; not usable by "
            "downstream statistics unless curvature_usable is true"
        ),
        "method": direction_info["method"],
        "thresholds": {
            "min_direction_displacement_m": cfg.min_direction_displacement_m,
            "min_curvature_displacement_m": cfg.min_curvature_displacement_m,
            "min_motion_speed_mps": cfg.min_motion_speed_mps,
            "min_curvature_speed_mps": cfg.min_curvature_speed_mps,
        },
    }
    simulation_timestamp = {
        "start_s": _round(times["pre_sim"]),
        "end_s": _round(times["resp_sim"]),
        "interval_s": _round(times["dt"]),
        "start_frame": times["start_frame"],
        "end_frame": times["response_frame"],
        "command_submission_monotonic_ns": times["monotonic_ns"],
        "captured_utc": captured_utc if isinstance(captured_utc, str) else None,
    }

    return ReverseCalibrationEvidence(
        schema=REVERSE_CALIBRATION_EVIDENCE_SCHEMA,
        calibration_id=str(resolved_calibration_id),
        simulation_run_id=run_id,
        maneuver_id=resolved_maneuver_id,
        vehicle_actor_id=actor_id,
        direction=direction,
        gear_state=gear_state,
        steering_command=_round(raw_steer),
        steering_command_unit=unit,
        normalized_steering=normalized_steering,
        command_timestamp=_round(times["pre_sim"]),
        feedback_timestamp=_round(times["resp_sim"]),
        simulation_timestamp=simulation_timestamp,
        vehicle_position=position_payload,
        vehicle_yaw=yaw_payload,
        vehicle_velocity=velocity_payload,
        actual_displacement=displacement_payload,
        actual_yaw_change=_round(direction_info["delta_yaw_deg"]),
        actual_curvature=actual_curvature,
        tracking_error=tracking,
        command_feedback_pairing=pairing,
        evidence_provenance=provenance,
        evidence_freshness=freshness,
        sample_validity=validity,
        invalidation_reason=tuple(reasons),
        maneuver_id_synthesized=maneuver_id_synthesized,
        maneuver_id_source=maneuver_id_source,
    )


def extract_reverse_evidence_set(
    records: Sequence[Mapping[str, Any]],
    *,
    config: Optional[ReverseCalibrationConfig] = None,
    now_utc: Optional[datetime] = None,
    transaction_context: Optional[Mapping[str, Any]] = None,
    calibration_id: Optional[str] = None,
    simulation_run_id: Optional[str] = None,
    maneuver_id: Optional[str] = None,
    expected_vehicle_actor_id: Optional[int] = None,
) -> tuple[list[ReverseCalibrationEvidence], dict]:
    """Extract a set and fail closed on duplicates, disorder and mixing."""

    cfg = config or ReverseCalibrationConfig()
    samples = [
        extract_reverse_evidence(
            record,
            calibration_id=calibration_id,
            simulation_run_id=simulation_run_id,
            maneuver_id=maneuver_id,
            expected_vehicle_actor_id=expected_vehicle_actor_id,
            config=cfg,
            now_utc=now_utc,
            transaction_context=transaction_context,
        )
        for record in records
    ]
    samples = _apply_set_integrity(samples)
    audit = _set_audit(samples, len(samples))
    return samples, audit


def _invalidate_curvature(
    sample: ReverseCalibrationEvidence,
) -> tuple[Optional[float], dict]:
    """Return (None, displacement_copy) with curvature marked unusable.

    Raw measurement is preserved only in the labelled raw field, never in
    ``actual_curvature``.  The original sample mapping is not mutated.
    """

    displacement = dict(sample.actual_displacement)
    raw = displacement.get("raw_curvature_1_per_m")
    if raw is None and sample.actual_curvature is not None:
        raw = sample.actual_curvature
    displacement["raw_curvature_1_per_m"] = raw
    displacement["curvature_usable"] = False
    displacement["curvature_status"] = "NOT_USABLE_INVALID_SAMPLE"
    return None, displacement


def _add_reason(sample: ReverseCalibrationEvidence, reason: str) -> ReverseCalibrationEvidence:
    reasons = list(sample.invalidation_reason)
    if reason not in reasons:
        reasons.append(reason)
    actual_curvature, displacement = _invalidate_curvature(sample)
    return replace(
        sample,
        sample_validity=VALIDITY_INVALID,
        invalidation_reason=tuple(reasons),
        actual_curvature=actual_curvature,
        actual_displacement=displacement,
    )


def _sample_signature(sample: ReverseCalibrationEvidence) -> tuple:
    provenance = sample.evidence_provenance
    tx = sample.command_feedback_pairing
    return (
        provenance.get("request_id"),
        provenance.get("intent_id"),
        sample.maneuver_id,
        sample.vehicle_actor_id,
        tx.get("command_context_frame"),
        tx.get("feedback_frame"),
        sample.command_timestamp,
        sample.feedback_timestamp,
        sample.steering_command,
    )


def _apply_set_integrity(
    samples: Sequence[ReverseCalibrationEvidence],
) -> list[ReverseCalibrationEvidence]:
    result = list(samples)

    # Duplicates: keep the first, invalidate every repeat.
    seen: dict[tuple, int] = {}
    for index, sample in enumerate(result):
        signature = _sample_signature(sample)
        if signature in seen:
            result[index] = _add_reason(sample, "duplicate_sample")
        else:
            seen[signature] = index

    # Out-of-order timestamps within one maneuver/request group.
    previous: dict[str, ReverseCalibrationEvidence] = {}
    for index, sample in enumerate(result):
        group = str(
            sample.maneuver_id
            or sample.evidence_provenance.get("request_id")
            or "GLOBAL"
        )
        prior = previous.get(group)
        if prior is not None:
            prior_sim = prior.command_timestamp
            current_sim = sample.command_timestamp
            prior_frame = prior.command_feedback_pairing.get("command_context_frame")
            current_frame = sample.command_feedback_pairing.get("command_context_frame")
            bad = False
            if (
                prior_sim is not None
                and current_sim is not None
                and current_sim < prior_sim - 1e-9
            ):
                bad = True
            if (
                isinstance(prior_frame, int)
                and isinstance(current_frame, int)
                and current_frame < prior_frame
            ):
                bad = True
            if bad:
                result[index] = _add_reason(sample, "out_of_order_timestamps")
        previous[group] = sample

    # Mixed forward/reverse directions inside one maneuver/request group.
    directions_by_group: dict[str, set[str]] = {}
    for sample in result:
        group = str(
            sample.maneuver_id
            or sample.evidence_provenance.get("request_id")
            or "GLOBAL"
        )
        if sample.direction in (DIRECTION_FORWARD, DIRECTION_REVERSE):
            directions_by_group.setdefault(group, set()).add(sample.direction)
    mixed_groups = {
        group
        for group, directions in directions_by_group.items()
        if len(directions) > 1
    }
    if mixed_groups:
        for index, sample in enumerate(result):
            group = str(
                sample.maneuver_id
                or sample.evidence_provenance.get("request_id")
                or "GLOBAL"
            )
            if group in mixed_groups:
                result[index] = _add_reason(sample, "mixed_direction_in_maneuver")
    return result


def _set_audit(
    samples: Sequence[ReverseCalibrationEvidence], input_count: int
) -> dict:
    reason_counts: dict[str, int] = {}
    for sample in samples:
        for reason in sample.invalidation_reason:
            reason_counts[reason] = reason_counts.get(reason, 0) + 1
    return {
        "schema": "vln.carla.reverse_calibration.evidence_set_audit.v1",
        "input_records": input_count,
        "samples": len(samples),
        "valid": sum(1 for s in samples if s.sample_validity == VALIDITY_VALID),
        "invalid": sum(1 for s in samples if s.sample_validity == VALIDITY_INVALID),
        "insufficient_evidence": sum(
            1 for s in samples if s.sample_validity == VALIDITY_INSUFFICIENT_EVIDENCE
        ),
        "duplicate_samples": reason_counts.get("duplicate_sample", 0),
        "out_of_order_samples": reason_counts.get("out_of_order_timestamps", 0),
        "mixed_direction_samples": reason_counts.get(
            "mixed_direction_in_maneuver", 0
        ),
        "invalidation_reason_counts": dict(sorted(reason_counts.items())),
    }


def reverse_evidence_from_transactions(
    transactions: Sequence[Mapping[str, Any]],
    *,
    config: Optional[ReverseCalibrationConfig] = None,
    now_utc: Optional[datetime] = None,
    simulation_run_id: Optional[str] = None,
) -> tuple[list[ReverseCalibrationEvidence], dict]:
    """Extract evidence from Kernel-style ``transaction.vehicle.records``."""

    all_samples: list[ReverseCalibrationEvidence] = []
    per_transaction_audit: list[dict] = []
    for transaction in transactions:
        if not isinstance(transaction, Mapping):
            continue
        vehicle = _mapping(transaction.get("vehicle"))
        records = vehicle.get("records") if vehicle is not None else None
        if not isinstance(records, list):
            continue
        records = [item for item in records if isinstance(item, Mapping)]
        if not records:
            continue
        samples, audit = extract_reverse_evidence_set(
            records,
            config=config,
            now_utc=now_utc,
            transaction_context=transaction,
            simulation_run_id=simulation_run_id,
            maneuver_id=_text(transaction.get("maneuver_id")),
        )
        all_samples.extend(samples)
        per_transaction_audit.append(
            {
                "request_id": transaction.get("request_id"),
                "audit": audit,
            }
        )
    audit = _set_audit(all_samples, len(all_samples))
    audit["per_transaction"] = per_transaction_audit
    return all_samples, audit
