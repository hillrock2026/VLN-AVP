"""CAP-SIM-LOOP-10-WP1: controlled reverse calibration protocol (declaration).

Design-only protocol for a future authorized reverse calibration run.  This
module never creates a session/permit/HMAC token, never connects to CARLA and
never executes motion: every output carries ``auto_execute=False`` and
``motion_executed=False``.

Hard protocol constraints (validated, never auto-widened):

* simulation_development scope only, explicit user authorization required;
* initial speed cap <= 0.15 m/s;
* bounded single-motion distance/time and bounded total distance/time;
* left/right steering sampled independently in separate motions;
* every motion requires stop confirmation; initial/final vehicle stopped;
* operator abort, timeout, distance/time limits, feedback-loss detection,
  emergency stop, collision and data-integrity checks are mandatory;
* if a precondition is missing or a runtime guard trips, the protocol refuses
  to start or returns STOP (fail closed).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.carla.operator_abort import read_operator_abort
from vln.carla.reposition_maneuvers import DIRECTION_REVERSE
from vln.carla.reverse_calibration import STEERING_COMMAND_UNIT
from vln.carla.route_control import STEER_COMMAND_LIMIT
from vln.runtime_mode import RunMode

__all__ = [
    "REVERSE_PROTOCOL_SCHEMA",
    "INITIAL_MAX_SPEED_MPS",
    "MAX_SINGLE_MOTION_DISTANCE_M",
    "MAX_TOTAL_MOTION_DISTANCE_M",
    "MAX_TOTAL_SIM_SECONDS",
    "DEFAULT_DT_S",
    "DEFAULT_STOP_SPEED_TOLERANCE_MPS",
    "DEFAULT_MAX_FEEDBACK_GAP_S",
    "ProtocolError",
    "ReverseProtocolStep",
    "ReverseProtocolSpec",
    "build_default_reverse_calibration_protocol",
    "check_vehicle_stopped",
    "evaluate_reverse_calibration_start_preconditions",
    "evaluate_reverse_calibration_runtime_guard",
]

REVERSE_PROTOCOL_SCHEMA = "vln.carla.reverse_calibration_protocol.v1"

INITIAL_MAX_SPEED_MPS = 0.15
MAX_SINGLE_MOTION_DISTANCE_M = 0.30
MAX_TOTAL_MOTION_DISTANCE_M = 1.20
MAX_TOTAL_SIM_SECONDS = 20.0
MIN_STEP_SIM_SECONDS = 0.1
MAX_STEP_SIM_SECONDS = 3.0
DEFAULT_DT_S = 0.05
DEFAULT_STOP_SPEED_TOLERANCE_MPS = 0.02
DEFAULT_MAX_FEEDBACK_GAP_S = 0.25
DEFAULT_MAX_AREA_AGE_S = 300.0
DEFAULT_MAX_STATE_AGE_S = 60.0

_REQUIRED_STOP_CONDITIONS = frozenset(
    {
        "collision",
        "boundary_clearance",
        "obstacle_clearance",
        "safety_stop",
        "operator_abort",
        "time_limit",
        "distance_limit",
        "feedback_loss",
        "emergency_stop",
        "speed_limit",
    }
)


class ProtocolError(ValueError):
    """The reverse calibration protocol declaration is unsafe or incomplete."""


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _text(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and value.strip() else None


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


def _finite_required(value: Any, name: str) -> float:
    number = _finite(value)
    if number is None:
        raise ProtocolError(f"{name} must be a finite number")
    return number


@dataclass(frozen=True)
class ReverseProtocolStep:
    """One bounded reverse motion used for independent steering sampling."""

    step_id: str
    steering_command: float
    speed_cap_mps: float
    max_sim_seconds: float
    max_distance_m: float
    direction: str = DIRECTION_REVERSE
    stop_confirmation_required: bool = True

    def validate(self, index: int) -> None:
        name = self.step_id or f"step{index}"
        if not isinstance(self.step_id, str) or not self.step_id.strip():
            raise ProtocolError(f"step {index} must have a non-blank step_id")
        if self.direction != DIRECTION_REVERSE:
            raise ProtocolError(f"{name}.direction must be REVERSE")
        steer = _finite_required(self.steering_command, f"{name}.steering_command")
        if abs(steer) > STEER_COMMAND_LIMIT + 1e-9:
            raise ProtocolError(
                f"{name}.steering_command={steer} exceeds normalized limit "
                f"{STEER_COMMAND_LIMIT}"
            )
        speed = _finite_required(self.speed_cap_mps, f"{name}.speed_cap_mps")
        if speed <= 0.0 or speed > INITIAL_MAX_SPEED_MPS + 1e-9:
            raise ProtocolError(
                f"{name}.speed_cap_mps={speed} must be in "
                f"(0, {INITIAL_MAX_SPEED_MPS}]"
            )
        seconds = _finite_required(self.max_sim_seconds, f"{name}.max_sim_seconds")
        if not MIN_STEP_SIM_SECONDS <= seconds <= MAX_STEP_SIM_SECONDS:
            raise ProtocolError(
                f"{name}.max_sim_seconds={seconds} must be in "
                f"[{MIN_STEP_SIM_SECONDS}, {MAX_STEP_SIM_SECONDS}]"
            )
        distance = _finite_required(self.max_distance_m, f"{name}.max_distance_m")
        if distance <= 0.0 or distance > MAX_SINGLE_MOTION_DISTANCE_M + 1e-9:
            raise ProtocolError(
                f"{name}.max_distance_m={distance} must be in "
                f"(0, {MAX_SINGLE_MOTION_DISTANCE_M}]"
            )
        if self.stop_confirmation_required is not True:
            raise ProtocolError(
                f"{name}.stop_confirmation_required must be true"
            )

    def to_metadata(self) -> dict:
        return {
            "step_id": self.step_id,
            "direction": self.direction,
            "steering_command": round(float(self.steering_command), 6),
            "steering_command_unit": STEERING_COMMAND_UNIT,
            "speed_cap_mps": round(float(self.speed_cap_mps), 6),
            "max_sim_seconds": round(float(self.max_sim_seconds), 6),
            "max_distance_m": round(float(self.max_distance_m), 6),
            "stop_confirmation_required": True,
        }


@dataclass(frozen=True)
class ReverseProtocolSpec:
    spec_id: str
    description: str
    steps: tuple[ReverseProtocolStep, ...]
    dt_s: float
    stop_conditions: Mapping[str, bool]
    provenance: Mapping[str, Any]

    def validate(self) -> None:
        if not isinstance(self.spec_id, str) or not self.spec_id.strip():
            raise ProtocolError("spec_id must be a non-blank string")
        if not isinstance(self.description, str) or not self.description.strip():
            raise ProtocolError("description must be a non-blank string")
        if not self.steps:
            raise ProtocolError("protocol must contain at least one step")
        dt = _finite_required(self.dt_s, "dt_s")
        if not (0.0 < dt <= 0.1):
            raise ProtocolError("dt_s must be in (0, 0.1]")
        seen: set[str] = set()
        total_distance = 0.0
        total_seconds = 0.0
        has_left = False
        has_right = False
        for index, step in enumerate(self.steps):
            step.validate(index)
            if step.step_id in seen:
                raise ProtocolError(f"duplicate step_id {step.step_id!r}")
            seen.add(step.step_id)
            total_distance += float(step.max_distance_m)
            total_seconds += float(step.max_sim_seconds)
            if float(step.steering_command) > 0.01:
                has_left = True
            if float(step.steering_command) < -0.01:
                has_right = True
        if total_distance > MAX_TOTAL_MOTION_DISTANCE_M + 1e-9:
            raise ProtocolError(
                f"total distance {total_distance} exceeds "
                f"{MAX_TOTAL_MOTION_DISTANCE_M}"
            )
        if total_seconds > MAX_TOTAL_SIM_SECONDS + 1e-9:
            raise ProtocolError(
                f"total sim time {total_seconds} exceeds {MAX_TOTAL_SIM_SECONDS}"
            )
        if not (has_left and has_right):
            raise ProtocolError(
                "protocol must sample left and right steering independently"
            )
        if not isinstance(self.stop_conditions, Mapping):
            raise ProtocolError("stop_conditions must be a mapping")
        missing = _REQUIRED_STOP_CONDITIONS - set(self.stop_conditions)
        if missing:
            raise ProtocolError(
                f"stop_conditions missing required keys: {sorted(missing)}"
            )
        unknown = set(self.stop_conditions) - _REQUIRED_STOP_CONDITIONS
        if unknown:
            raise ProtocolError(
                f"stop_conditions has unknown keys: {sorted(unknown)}"
            )
        disabled = sorted(
            key for key in _REQUIRED_STOP_CONDITIONS
            if self.stop_conditions[key] is not True
        )
        if disabled:
            raise ProtocolError(
                f"stop_conditions must all be true; disabled={disabled}"
            )
        if not isinstance(self.provenance, Mapping):
            raise ProtocolError("provenance must be a mapping")

    @property
    def total_distance_m(self) -> float:
        return sum(float(step.max_distance_m) for step in self.steps)

    @property
    def total_sim_seconds(self) -> float:
        return sum(float(step.max_sim_seconds) for step in self.steps)

    @property
    def max_speed_cap_mps(self) -> float:
        return max(float(step.speed_cap_mps) for step in self.steps)

    def to_metadata(self) -> dict:
        return {
            "schema": REVERSE_PROTOCOL_SCHEMA,
            "spec_id": self.spec_id,
            "description": self.description,
            "steps": [step.to_metadata() for step in self.steps],
            "dt_s": round(float(self.dt_s), 6),
            "totals": {
                "step_count": len(self.steps),
                "total_distance_m": round(self.total_distance_m, 6),
                "total_sim_seconds": round(self.total_sim_seconds, 6),
                "max_speed_cap_mps": round(self.max_speed_cap_mps, 6),
                "max_abs_steering_command": round(
                    max(abs(float(step.steering_command)) for step in self.steps),
                    6,
                ),
            },
            "limits": {
                "initial_max_speed_mps": INITIAL_MAX_SPEED_MPS,
                "max_single_motion_distance_m": MAX_SINGLE_MOTION_DISTANCE_M,
                "max_total_motion_distance_m": MAX_TOTAL_MOTION_DISTANCE_M,
                "max_total_sim_seconds": MAX_TOTAL_SIM_SECONDS,
                "min_step_sim_seconds": MIN_STEP_SIM_SECONDS,
                "max_step_sim_seconds": MAX_STEP_SIM_SECONDS,
                "auto_expand_forbidden": True,
                "auto_speed_increase_forbidden": True,
            },
            "stop_conditions": dict(self.stop_conditions),
            "verification_requirements": [
                "simulation_development isolation",
                "test area checked and extent bounded",
                "initial vehicle state checked and stopped confirmed",
                "every motion followed by stop confirmation",
                "left/right steering sampled independently",
                "operator abort channel available",
                "timeout and distance limit armed",
                "feedback loss detection armed",
                "emergency stop armed",
                "data integrity check of raw paired evidence",
                "raw evidence saved without truncation",
            ],
            "execution": {
                "auto_execute": False,
                "executed": False,
                "creates_session": False,
                "creates_permit": False,
                "creates_hmac_token": False,
                "moves_vehicle": False,
                "motion_executed": False,
                "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                "simulation_development": True,
                "production_authorization": False,
                "production_evidence_allowed": False,
                "requires_explicit_user_authorization": True,
            },
            "provenance": dict(self.provenance),
        }


def build_default_reverse_calibration_protocol(
    *,
    spec_id: str = "cap-sim-loop-10-wp1-reverse-calibration-v1",
    dt_s: float = DEFAULT_DT_S,
    provenance: Optional[Mapping[str, Any]] = None,
) -> ReverseProtocolSpec:
    """Build the bounded declaration-only reverse calibration protocol."""

    steps = (
        ReverseProtocolStep(
            step_id="rev_straight_00",
            steering_command=0.0,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.10,
        ),
        ReverseProtocolStep(
            step_id="rev_left_06",
            steering_command=0.60,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.15,
        ),
        ReverseProtocolStep(
            step_id="rev_right_06",
            steering_command=-0.60,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.15,
        ),
        ReverseProtocolStep(
            step_id="rev_left_09",
            steering_command=0.90,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.15,
        ),
        ReverseProtocolStep(
            step_id="rev_right_09",
            steering_command=-0.90,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.15,
        ),
    )
    spec = ReverseProtocolSpec(
        spec_id=spec_id,
        description=(
            "Controlled low-speed reverse response calibration declaration; "
            "simulation_development only, explicit authorization required."
        ),
        steps=steps,
        dt_s=dt_s,
        stop_conditions={key: True for key in sorted(_REQUIRED_STOP_CONDITIONS)},
        provenance=dict(
            provenance
            or {
                "source": "cap_sim_loop_10_wp1_protocol_design",
                "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                "simulation_development": True,
                "production_evidence_allowed": False,
                "executed": False,
            }
        ),
    )
    spec.validate()
    return spec


def check_vehicle_stopped(
    state: Any,
    *,
    speed_tolerance_mps: float = DEFAULT_STOP_SPEED_TOLERANCE_MPS,
    require_observed: bool = True,
) -> dict:
    """Fail-closed vehicle stopped confirmation from a state snapshot."""

    reasons: list[str] = []
    payload: dict[str, Any] = {
        "confirmed": False,
        "speed_mps": None,
        "speed_tolerance_mps": float(speed_tolerance_mps),
        "observed": None,
        "reasons": reasons,
    }
    if not isinstance(state, Mapping):
        reasons.append("vehicle_state_missing_or_not_mapping")
        return payload
    observed = state.get("observed")
    payload["observed"] = observed if isinstance(observed, bool) else None
    if require_observed and observed is not True:
        reasons.append("vehicle_state_not_observed")
    speed = _finite(state.get("speed_mps"))
    if speed is None:
        speed = _finite(state.get("speed"))
    payload["speed_mps"] = speed
    if speed is None:
        reasons.append("vehicle_speed_missing")
    elif abs(speed) > float(speed_tolerance_mps) + 1e-9:
        reasons.append(
            f"vehicle_not_stopped:{abs(speed):.4f}>{float(speed_tolerance_mps):.4f}"
        )
    payload["confirmed"] = not reasons
    return payload


def _age_ok(
    timestamp_value: Any,
    *,
    now: datetime,
    max_age_s: float,
    name: str,
    reasons: list[str],
) -> bool:
    parsed = _parse_utc(timestamp_value)
    if parsed is None:
        reasons.append(f"{name}_timestamp_missing_or_invalid")
        return False
    age = (now - parsed).total_seconds()
    if age < -60.0:
        reasons.append(f"{name}_timestamp_future")
        return False
    if age > float(max_age_s):
        reasons.append(f"{name}_stale:{age:.1f}>{float(max_age_s):.1f}")
        return False
    return True


def evaluate_reverse_calibration_start_preconditions(
    *,
    spec: ReverseProtocolSpec,
    run_mode: Any,
    explicit_user_authorization: Any,
    test_area: Any,
    initial_state: Any,
    feedback_state: Any,
    operator_channel: Any,
    now_utc: Optional[datetime] = None,
    max_area_age_s: float = DEFAULT_MAX_AREA_AGE_S,
    max_state_age_s: float = DEFAULT_MAX_STATE_AGE_S,
    max_feedback_gap_s: float = DEFAULT_MAX_FEEDBACK_GAP_S,
) -> dict:
    """Refuse to start unless every isolating precondition is positively met."""

    now = (
        datetime.now(timezone.utc)
        if now_utc is None
        else (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    )
    reasons: list[str] = []
    checks: dict[str, Any] = {}
    spec_meta = None
    try:
        if not isinstance(spec, ReverseProtocolSpec):
            raise ProtocolError("spec must be a ReverseProtocolSpec")
        spec.validate()
        spec_meta = spec.to_metadata()
        checks["spec_valid"] = True
    except ProtocolError as error:
        checks["spec_valid"] = False
        reasons.append(f"spec_invalid:{error}")

    mode = getattr(run_mode, "mode", run_mode)
    simulation_ok = mode == RunMode.SIMULATION_DEVELOPMENT
    checks["simulation_development"] = simulation_ok
    if not simulation_ok:
        reasons.append(f"run_mode_not_simulation_development:{mode}")

    auth_ok = explicit_user_authorization is True
    checks["explicit_user_authorization"] = auth_ok
    if not auth_ok:
        reasons.append("explicit_user_authorization_required")

    area = test_area if isinstance(test_area, Mapping) else {}
    area_bools = ("checked", "approved", "swept_area_clear", "boundary_clear", "obstacle_clear")
    area_ok = True
    for key in area_bools:
        if area.get(key) is not True:
            reasons.append(f"test_area_{key}_not_confirmed")
            area_ok = False
    if _text(area.get("source")) is None:
        reasons.append("test_area_source_missing")
        area_ok = False
    if not _age_ok(
        area.get("observed_at_utc"),
        now=now,
        max_age_s=max_area_age_s,
        name="test_area",
        reasons=reasons,
    ):
        area_ok = False
    extent = _finite(area.get("verified_extent_m"))
    if extent is None:
        reasons.append("test_area_extent_missing")
        area_ok = False
    elif spec_meta is not None and extent < spec.total_distance_m - 1e-9:
        reasons.append(
            f"test_area_extent_insufficient:{extent}<{spec.total_distance_m}"
        )
        area_ok = False
    checks["test_area"] = area_ok

    initial = initial_state if isinstance(initial_state, Mapping) else {}
    state_checks = check_vehicle_stopped(initial)
    initial_ok = bool(state_checks["confirmed"])
    if not state_checks["confirmed"]:
        reasons.extend(
            f"initial_state:{reason}" for reason in state_checks["reasons"]
        )
    if initial.get("collision_free") is not True:
        reasons.append("initial_state_collision_free_not_confirmed")
        initial_ok = False
    for key in ("x_m", "y_m", "yaw_deg"):
        if _finite(initial.get(key)) is None:
            reasons.append(f"initial_state_{key}_missing")
            initial_ok = False
    actor_id = initial.get("vehicle_actor_id")
    if (
        isinstance(actor_id, bool)
        or not isinstance(actor_id, int)
        or actor_id < 0
    ):
        reasons.append("initial_state_vehicle_actor_id_missing")
        initial_ok = False
    if not _age_ok(
        initial.get("observed_at_utc"),
        now=now,
        max_age_s=max_state_age_s,
        name="initial_state",
        reasons=reasons,
    ):
        initial_ok = False
    checks["initial_state_stopped_and_valid"] = initial_ok
    checks["vehicle_stopped"] = state_checks

    feedback = feedback_state if isinstance(feedback_state, Mapping) else {}
    feedback_ok = True
    if feedback.get("available") is not True:
        reasons.append("feedback_not_available")
        feedback_ok = False
    if feedback.get("recording") is not True:
        reasons.append("feedback_recording_not_confirmed")
        feedback_ok = False
    if feedback.get("feedback_loss") is True:
        reasons.append("feedback_loss_reported")
        feedback_ok = False
    gap = _finite(feedback.get("last_feedback_age_s"))
    if gap is None:
        gap = _finite(feedback.get("feedback_gap_s"))
    if gap is None:
        reasons.append("feedback_age_missing")
        feedback_ok = False
    elif gap < 0.0 or gap > float(max_feedback_gap_s) + 1e-9:
        reasons.append(
            f"feedback_gap_out_of_bounds:{gap}>{float(max_feedback_gap_s)}"
        )
        feedback_ok = False
    checks["feedback_state"] = feedback_ok

    abort = read_operator_abort(operator_channel)
    abort_ok = bool(abort.get("available") is True and abort.get("abort_requested") is False)
    if not abort.get("available"):
        reasons.append(
            f"operator_abort_channel_unavailable:{abort.get('reason')}"
        )
    if abort.get("abort_requested") is True:
        reasons.append("operator_abort_requested")
    checks["operator_abort_channel"] = abort_ok

    allowed = not reasons
    return {
        "schema": "vln.carla.reverse_calibration.start_preconditions.v1",
        "status": "ALLOWED" if allowed else "REFUSED",
        "allowed": allowed,
        "reasons": list(dict.fromkeys(reasons)),
        "checks": checks,
        "spec": spec_meta,
        "evaluated_at_utc": now.isoformat(),
        "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
        "simulation_development": True,
        "production_authorization": False,
        "auto_expand": False,
        "auto_speed_increase": False,
        "motion_executed": False,
    }


def evaluate_reverse_calibration_runtime_guard(
    *,
    operator_channel: Any,
    elapsed_s: Any,
    max_sim_seconds: Any,
    distance_travelled_m: Any,
    max_distance_m: Any,
    speed_mps: Any,
    max_speed_mps: Any = INITIAL_MAX_SPEED_MPS,
    feedback_gap_s: Any,
    max_feedback_gap_s: Any = DEFAULT_MAX_FEEDBACK_GAP_S,
    emergency_stop_requested: Any = False,
    collision: Any = False,
    feedback_lost: Any = False,
    require_stop_confirmation: bool = False,
    stopped_confirmed: Any = None,
) -> dict:
    """Fail-closed runtime guard for a future authorized calibration session."""

    reasons: list[str] = []

    abort = read_operator_abort(operator_channel)
    if abort.get("available") is not True:
        reasons.append(
            f"operator_abort_channel_unavailable:{abort.get('reason')}"
        )
    elif abort.get("abort_requested") is True:
        reasons.append("operator_abort")

    elapsed = _finite(elapsed_s)
    max_time = _finite(max_sim_seconds)
    if elapsed is None or elapsed < 0.0:
        reasons.append("elapsed_time_invalid")
    if max_time is None or max_time <= 0.0:
        reasons.append("max_sim_seconds_invalid")
    elif max_time > MAX_TOTAL_SIM_SECONDS + 1e-9:
        reasons.append("time_limit_expansion_forbidden")
    if elapsed is not None and max_time is not None and elapsed > max_time + 1e-9:
        reasons.append("timeout")

    distance = _finite(distance_travelled_m)
    max_distance = _finite(max_distance_m)
    if distance is None or distance < 0.0:
        reasons.append("distance_travelled_invalid")
    if max_distance is None or max_distance <= 0.0:
        reasons.append("max_distance_invalid")
    elif max_distance > MAX_TOTAL_MOTION_DISTANCE_M + 1e-9:
        reasons.append("distance_limit_expansion_forbidden")
    if (
        distance is not None
        and max_distance is not None
        and distance > max_distance + 1e-9
    ):
        reasons.append("distance_limit_exceeded")

    speed = _finite(speed_mps)
    max_speed = _finite(max_speed_mps)
    if speed is None or speed < 0.0:
        reasons.append("speed_invalid")
    if max_speed is None or max_speed <= 0.0:
        reasons.append("max_speed_invalid")
    elif max_speed > INITIAL_MAX_SPEED_MPS + 1e-9:
        reasons.append("speed_limit_expansion_forbidden")
    if (
        speed is not None
        and max_speed is not None
        and (speed > max_speed + 1e-9 or speed > INITIAL_MAX_SPEED_MPS + 1e-9)
    ):
        reasons.append("speed_limit_exceeded")

    gap = _finite(feedback_gap_s)
    max_gap = _finite(max_feedback_gap_s)
    if feedback_lost is True:
        reasons.append("feedback_loss")
    elif not isinstance(feedback_lost, bool):
        reasons.append("feedback_lost_flag_invalid")
    if gap is None or gap < 0.0:
        reasons.append("feedback_gap_invalid")
    if max_gap is None or max_gap <= 0.0:
        reasons.append("max_feedback_gap_invalid")
    elif gap is not None and max_gap is not None and gap > max_gap + 1e-9:
        reasons.append("feedback_loss")

    if emergency_stop_requested is True:
        reasons.append("emergency_stop")
    elif not isinstance(emergency_stop_requested, bool):
        reasons.append("emergency_stop_flag_invalid")
    if collision is True:
        reasons.append("collision")
    elif not isinstance(collision, bool):
        reasons.append("collision_flag_invalid")

    if require_stop_confirmation:
        if stopped_confirmed is not True:
            reasons.append("stop_confirmation_missing")
    elif stopped_confirmed is False:
        reasons.append("stop_confirmation_not_confirmed")

    reasons = list(dict.fromkeys(reasons))
    decision = "CONTINUE" if not reasons else "STOP"
    return {
        "schema": "vln.carla.reverse_calibration.runtime_guard.v1",
        "decision": decision,
        "continue_allowed": decision == "CONTINUE",
        "safe_stop_required": decision == "STOP",
        "emergency_stop_required": decision == "STOP",
        "reasons": reasons,
        "operator_abort": abort,
        "checked": {
            "elapsed_s": elapsed,
            "max_sim_seconds": max_time,
            "distance_travelled_m": distance,
            "max_distance_m": max_distance,
            "speed_mps": speed,
            "max_speed_mps": max_speed,
            "feedback_gap_s": gap,
            "max_feedback_gap_s": max_gap,
            "emergency_stop_requested": emergency_stop_requested,
            "collision": collision,
            "feedback_lost": feedback_lost,
            "require_stop_confirmation": bool(require_stop_confirmation),
            "stopped_confirmed": stopped_confirmed,
        },
        "limits": {
            "initial_max_speed_mps": INITIAL_MAX_SPEED_MPS,
            "max_total_motion_distance_m": MAX_TOTAL_MOTION_DISTANCE_M,
            "max_total_sim_seconds": MAX_TOTAL_SIM_SECONDS,
        },
        "motion_executed": False,
    }
