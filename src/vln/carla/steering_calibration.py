"""CAP-18.03-08-42: bounded production steering-evidence acquisition.

The CAP-18.03-08-40E live run produced 379 paired telemetry records but only
low-command steering samples (max |steer| 0.297, zero samples at/above 0.6).
Approach was nearly straight and Alignment was already inside tolerance, so no
motion ever excited the steering response; the existing fail-closed Entry gate
correctly refused to certify the route.  This module adds the missing
capability without relaxing any evidence threshold:

* :func:`qualify_calibration_trajectory` derives a bounded constant-steer
  schedule from the *measured* ego pose and the *current* scene geometry.  It
  checks local free space, swept footprint, obstacle and bay boundary
  clearance, curvature/steering limits, speed/distance/time budgets, heading
  compatibility, endpoint stop-ability and the remaining evidence deadline.
  Candidates are only accepted when the existing ``steering_experiment``
  limits and the 1.8 m calibration distance budget can yield at least the
  existing ``min_usable_samples`` and ``min_high_command_samples``.
* :func:`sanitize_report_for_evidence` / :func:`account_evidence_report`
  inspect the real ``steering_response_analysis`` report and keep explicit
  raw/paired/forward/usable/high-command/left/right and
  ordinary-vs-experiment groups.  Experiment-tagged samples without complete,
  identity-consistent provenance are rejected before the unchanged
  ``closed_loop_evidence_from_analysis`` contract is evaluated.
* :func:`evidence_from_transactions` reuses the existing analyzer and
  evidence builder; it never rewrites the response model.

No CARLA, Kernel, Session, Permit, HMAC or vehicle motion is created here.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.alignment_control import ALIGNMENT_FORWARD_SPEED_CAP_MPS
from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    EVIDENCE_MODE_LIVE,
    SteeringEvidenceExpectation,
    SteeringEvidenceValidityPolicy,
    closed_loop_evidence_from_analysis,
    evaluate_steering_evidence_validity,
)
from vln.carla.north_w6_connector_search import (
    Pose2D,
    arc_primitive,
    sample_primitives,
)
from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
    path_clearance,
    point_in_polygon,
    turn_metrics,
)
from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    RepositionManeuver,
    sample_maneuver,
)
from vln.carla.route_control import (
    MAX_STEER_EFF,
    WHEELBASE,
)
from vln.carla.steering_experiment import (
    HARD_LIMITS,
    MAX_SPEED_CAP_MPS,
    MAX_STEP_SIM_SECONDS,
    MAX_TOTAL_SIM_SECONDS,
    ExperimentStep,
    SteeringExperimentSpec,
)
from vln.carla.steering_response_analysis import (
    TURN_LEFT,
    TURN_RIGHT,
    analyze_transactions,
    load_transactions,
    qualify_motion_phases,
)
from vln.runtime_mode import non_production_evidence_reason

__all__ = [
    "CALIBRATION_SCHEMA",
    "CALIBRATION_MAX_TOTAL_DISTANCE_M",
    "CALIBRATION_MAX_ABS_STEER",
    "CALIBRATION_DT_S",
    "CALIBRATION_MIN_HIGH_COMMAND",
    "CALIBRATION_MIN_HIGH_COMMAND_SAMPLES",
    "CALIBRATION_MIN_USABLE_SAMPLES",
    "CALIBRATION_STOP_EXTENSION_M",
    "CALIBRATION_CONSUMPTION_MARGIN_S",
    "CALIBRATION_STEP_COUNT",
    "CALIBRATION_STEP_SIM_SECONDS",
    "CalibrationError",
    "CalibrationCandidate",
    "CalibrationQualification",
    "build_calibration_candidates",
    "qualify_calibration_trajectory",
    "sanitize_report_for_evidence",
    "account_evidence_report",
    "evaluate_sample_adequacy",
    "evidence_from_transactions",
    "select_calibration_population_report",
    "evaluate_calibration_evidence_qualification",
    "load_forward_evidence_from_run",
]

CALIBRATION_SCHEMA = "vln.carla.steering_calibration.v1"
EVIDENCE_SCHEMA = "vln.carla.steering_evidence_accounting.v1"

#: Existing CAP-18.03-07 entry steering experiment budget.  Never widened.
CALIBRATION_MAX_TOTAL_DISTANCE_M = 1.8
CALIBRATION_MAX_ABS_STEER = 0.9
CALIBRATION_DT_S = 0.05
CALIBRATION_MIN_HIGH_COMMAND = 0.6
CALIBRATION_MIN_HIGH_COMMAND_SAMPLES = 50
CALIBRATION_MIN_USABLE_SAMPLES = 200
#: Bounded stopping corridor checked past the last predicted pose.  Derived
#: from the low production Alignment speed, not a relocation threshold.
CALIBRATION_STOP_EXTENSION_M = 0.05
#: Residual time required after the schedule for the analyzer/consumer.
CALIBRATION_CONSUMPTION_MARGIN_S = 5.0
CALIBRATION_STEP_COUNT = 8
CALIBRATION_STEP_SIM_SECONDS = 1.875
#: Analyzer's own near-zero threshold: below this a sample is not MOVING and
#: therefore cannot be a usable steering-response sample.
_ANALYZER_NEAR_ZERO_SPEED_MPS = 0.10
_STOP_EXTENSION_STEP_M = 0.025
_PROBE_STEP_M = 0.10

_CALIBRATION_STEER_PATTERNS: tuple[tuple[str, tuple[float, ...]], ...] = (
    # 4 LEFT + 4 RIGHT maneuvers, including the RIGHT -0.9 command bin.
    (
        "balanced_left_right",
        (0.70, -0.70, 0.80, -0.80, 0.90, -0.90, 0.85, -0.85),
    ),
    (
        "balanced_right_left",
        (-0.70, 0.70, -0.80, 0.80, -0.90, 0.90, -0.85, 0.85),
    ),
    ("left_only", (0.65, 0.75, 0.85, 0.90, 0.65, 0.75, 0.85, 0.90)),
    (
        "right_only",
        (-0.65, -0.75, -0.85, -0.90, -0.65, -0.75, -0.85, -0.90),
    ),
)


class CalibrationError(ValueError):
    """The calibration schedule cannot be qualified safely."""


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise CalibrationError(f"{name} must be a finite number")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise CalibrationError(f"{name} must be a finite number") from None
    if not math.isfinite(number):
        raise CalibrationError(f"{name} must be a finite number")
    return number


def _stop_conditions() -> dict[str, bool]:
    return {
        "collision": True,
        "boundary_clearance": True,
        "obstacle_clearance": True,
        "safety_stop": True,
        "operator_abort": True,
        "time_limit": True,
        "distance_limit": True,
    }


def _parse_pose(state: Mapping[str, Any]) -> tuple[float, float, float, float]:
    if not isinstance(state, Mapping):
        raise CalibrationError("current_state must be a mapping")
    x = _finite(state.get("x"), "current_state.x")
    y = _finite(state.get("y"), "current_state.y")
    yaw = state.get("yaw_rad")
    if yaw is None and state.get("yaw_deg") is not None:
        yaw = math.radians(_finite(state.get("yaw_deg"), "current_state.yaw_deg"))
    yaw = _finite(yaw, "current_state.yaw_rad")
    speed = _finite(state.get("speed", 0.0), "current_state.speed")
    if speed < 0.0:
        raise CalibrationError("current_state.speed must be non-negative")
    return x, y, yaw, speed


def _target_value(target: Any, name: str, default: Any = None) -> Any:
    if isinstance(target, Mapping):
        return target.get(name, default)
    return getattr(target, name, default)


@dataclass(frozen=True)
class CalibrationCandidate:
    """One dynamically qualified calibration schedule and its predicted path."""

    candidate_id: str
    spec: SteeringExperimentSpec
    maneuver: RepositionManeuver
    points: tuple[tuple[float, float], ...]
    poses: tuple[tuple[float, float, float], ...]
    direction_coverage: Mapping[str, Any]
    budget: Mapping[str, Any]
    speed_cap_mps: float
    predicted_travel_m: float
    predicted_sim_seconds: float
    max_required_steer_deg: float
    min_radius_m: float
    min_obstacle_clearance_m: Optional[float]
    min_boundary_clearance_m: Optional[float]
    stop_extension_m: float
    theoretical_max_samples: int
    expected_samples_at_speed_cap: int
    metadata: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "spec": self.spec.to_metadata(),
            "spec_digest": _spec_digest(self.spec),
            "schedule_digest": _schedule_digest(self.spec),
            "maneuver": self.maneuver.to_metadata(),
            "points": [[round(x, 4), round(y, 4)] for x, y in self.points],
            "poses": [
                [round(x, 4), round(y, 4), round(yaw, 6)]
                for x, y, yaw in self.poses
            ],
            "direction_coverage": dict(self.direction_coverage),
            "budget": dict(self.budget),
            "speed_cap_mps": self.speed_cap_mps,
            "predicted_travel_m": round(self.predicted_travel_m, 4),
            "predicted_sim_seconds": round(self.predicted_sim_seconds, 4),
            "max_required_steer_deg": round(self.max_required_steer_deg, 4),
            "min_radius_m": round(self.min_radius_m, 4),
            "min_obstacle_clearance_m": self.min_obstacle_clearance_m,
            "min_boundary_clearance_m": self.min_boundary_clearance_m,
            "stop_extension_m": round(self.stop_extension_m, 4),
            "theoretical_max_samples": self.theoretical_max_samples,
            "expected_samples_at_speed_cap": self.expected_samples_at_speed_cap,
            "metadata": dict(self.metadata),
        }


@dataclass(frozen=True)
class CalibrationQualification:
    """Fail-closed result of dynamic calibration trajectory qualification."""

    status: str
    reasons: tuple[str, ...]
    candidate: Optional[CalibrationCandidate]
    metadata: Mapping[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.status == "QUALIFIED" and self.candidate is not None

    def to_metadata(self) -> dict:
        return {
            "schema": CALIBRATION_SCHEMA,
            "status": self.status,
            "ok": self.ok,
            "reasons": list(self.reasons),
            "candidate": (
                None if self.candidate is None else self.candidate.to_metadata()
            ),
            "metadata": dict(self.metadata),
        }


# ---------------------------------------------------------------------------
# Dynamic calibration schedule generation / qualification
# ---------------------------------------------------------------------------


def _spec_digest(spec: SteeringExperimentSpec) -> str:
    from vln.carla.steering_experiment_runtime import spec_digest

    return spec_digest(spec)


def _schedule_digest(spec: SteeringExperimentSpec) -> str:
    from vln.carla.steering_experiment_runtime import schedule_digest

    return schedule_digest(spec)


def _arc_for_step(
    pose: tuple[float, float, float],
    steer: float,
    distance_m: float,
) -> tuple[Any, tuple[float, float, float], float]:
    if distance_m <= 0.0:
        raise CalibrationError("predicted step distance must be positive")
    wheel = abs(float(steer)) * float(MAX_STEER_EFF)
    if wheel <= 0.0:
        raise CalibrationError("calibration steer must be non-zero")
    if wheel >= math.pi / 2.0:
        raise CalibrationError("calibration steer exceeds wheel angle limit")
    radius = WHEELBASE / math.tan(wheel)
    delta = math.copysign(distance_m / radius, float(steer))
    primitive = arc_primitive(
        Pose2D(pose[0], pose[1], pose[2]), radius, delta
    )
    end = (primitive.end.x, primitive.end.y, primitive.end.yaw_rad)
    return primitive, end, radius


def _build_candidate(
    *,
    candidate_id: str,
    steer_profile: Sequence[float],
    pose: tuple[float, float, float],
    frame: Optional[int],
    speed_cap_mps: float,
    dt_s: float,
    step_sim_seconds: float,
    step_distance_m: float,
    experiment_id: Optional[str],
    provenance_extra: Optional[Mapping[str, Any]],
) -> CalibrationCandidate:
    steps: list[ExperimentStep] = []
    primitives: list[Any] = []
    current = pose
    min_radius = float("inf")
    for index, steer in enumerate(steer_profile):
        if abs(float(steer)) > CALIBRATION_MAX_ABS_STEER + 1e-9:
            raise CalibrationError("calibration steer exceeds 0.9")
        predicted_distance = min(
            float(step_distance_m), float(speed_cap_mps) * float(step_sim_seconds)
        )
        primitive, current, radius = _arc_for_step(
            current, float(steer), predicted_distance
        )
        primitives.append(primitive)
        min_radius = min(min_radius, radius)
        steps.append(
            ExperimentStep(
                step_id=f"cal_s{index}",
                steer=float(steer),
                speed_cap_mps=float(speed_cap_mps),
                max_sim_seconds=float(step_sim_seconds),
                max_distance_m=float(step_distance_m),
            )
        )
    if frame is None:
        resolved_experiment_id = experiment_id or f"steering-cal-{candidate_id}"
    else:
        resolved_experiment_id = experiment_id or (
            f"steering-cal-{int(frame)}-{candidate_id}"
        )
    provenance = {
        "source": "dynamic_scene_qualified_calibration",
        "candidate_id": candidate_id,
        "start_pose": {
            "x": round(pose[0], 4),
            "y": round(pose[1], 4),
            "yaw_deg": round(math.degrees(pose[2]), 4),
        },
        "frame": None if frame is None else int(frame),
        "calibration_max_total_distance_m": CALIBRATION_MAX_TOTAL_DISTANCE_M,
        "calibration_max_abs_steer": CALIBRATION_MAX_ABS_STEER,
    }
    if provenance_extra:
        provenance.update(dict(provenance_extra))
    spec = SteeringExperimentSpec(
        spec_id=resolved_experiment_id,
        description=(
            "CAP-18.03-08-42 dynamically qualified bounded forward steering "
            "response acquisition schedule"
        ),
        steps=tuple(steps),
        dt_s=float(dt_s),
        stop_conditions=_stop_conditions(),
        provenance=provenance,
        notes=(
            "Forward-only bounded constant-steer schedule; reverse steering "
            "sign remains unverified.",
            "Steer override only; production throttle/brake, collision, "
            "boundary, obstacle, dynamic-safety and stop gates unchanged.",
        ),
    )
    spec.validate()
    total_sim = sum(float(step.max_sim_seconds) for step in spec.steps)
    total_distance = sum(float(step.max_distance_m) for step in spec.steps)
    if total_distance > CALIBRATION_MAX_TOTAL_DISTANCE_M + 1e-9:
        raise CalibrationError(
            f"schedule distance {total_distance} exceeds calibration budget "
            f"{CALIBRATION_MAX_TOTAL_DISTANCE_M}"
        )
    if total_sim > MAX_TOTAL_SIM_SECONDS + 1e-9:
        raise CalibrationError(
            f"schedule time {total_sim} exceeds experiment limit "
            f"{MAX_TOTAL_SIM_SECONDS}"
        )
    if any(float(step.speed_cap_mps) > MAX_SPEED_CAP_MPS + 1e-9 for step in spec.steps):
        raise CalibrationError("schedule speed exceeds experiment limit")
    if any(
        float(step.max_sim_seconds) > MAX_STEP_SIM_SECONDS + 1e-9
        for step in spec.steps
    ):
        raise CalibrationError("schedule step time exceeds experiment limit")
    directions = tuple(DIRECTION_FORWARD for _ in primitives)
    raw_points = sample_primitives(primitives, _PROBE_STEP_M)
    points = tuple(dict.fromkeys((float(s.x), float(s.y)) for s in raw_points))
    if len(points) < 2:
        raise CalibrationError("predicted calibration path has fewer than 2 points")
    end_pose = (primitives[-1].end.x, primitives[-1].end.y, primitives[-1].end.yaw_rad)
    maneuver = RepositionManeuver(
        maneuver_id=f"calibration-{candidate_id}",
        topology="CALIBRATION_FORWARD_ARC_SCHEDULE",
        start_pose=tuple(pose),
        goal_pose=end_pose,
        primitives=tuple(primitives),
        points=points,
        directions=directions,
        radius_m=min_radius,
        notes=("dynamically qualified bounded calibration schedule",),
        gear_sequence=tuple(DIRECTION_FORWARD for _ in primitives),
    )
    sampled_rows = sample_maneuver(maneuver, step_m=_PROBE_STEP_M)
    poses = tuple(
        (float(row[1]), float(row[2]), float(row[3])) for row in sampled_rows
    )
    if not poses:
        raise CalibrationError("predicted calibration poses are empty")
    steer_values = [float(step.steer) for step in spec.steps]
    left_steps = sum(1 for value in steer_values if value > 0.0)
    right_steps = sum(1 for value in steer_values if value < 0.0)
    left_predicted_distance = sum(
        min(float(step.max_distance_m), float(speed_cap_mps) * float(step.max_sim_seconds))
        for step in spec.steps
        if float(step.steer) > 0.0
    )
    right_predicted_distance = sum(
        min(float(step.max_distance_m), float(speed_cap_mps) * float(step.max_sim_seconds))
        for step in spec.steps
        if float(step.steer) < 0.0
    )
    protocol_max_samples = int(math.floor(MAX_TOTAL_SIM_SECONDS / float(dt_s)))
    schedule_max_samples = int(math.floor(total_sim / float(dt_s)))
    # At the speed cap every step covers min(step_distance, cap*time); the
    # number of ticks before the predicted travel budget is spent is bounded
    # by protocol_max_samples and schedule_max_samples.
    predicted_distance_m = sum(
        min(float(step.max_distance_m), float(speed_cap_mps) * float(step.max_sim_seconds))
        for step in spec.steps
    )
    expected_at_cap = min(
        schedule_max_samples,
        int(
            math.floor(
                predicted_distance_m / (float(speed_cap_mps) * float(dt_s)) + 1e-9
            )
        )
        if speed_cap_mps > 0.0
        else 0,
    )
    max_required_steer_deg = max(abs(v) for v in steer_values) * math.degrees(
        MAX_STEER_EFF
    )
    return CalibrationCandidate(
        candidate_id=candidate_id,
        spec=spec,
        maneuver=maneuver,
        points=points,
        poses=poses,
        direction_coverage={
            "left_steps": left_steps,
            "right_steps": right_steps,
            "left_command_bins": sorted(
                {
                    round(value, 3)
                    for value in steer_values
                    if value > 0.0
                }
            ),
            "right_command_bins": sorted(
                {
                    round(value, 3)
                    for value in steer_values
                    if value < 0.0
                }
            ),
            "right_negative_0_9_covered": any(
                abs(float(value) + 0.9) <= 1e-9 for value in steer_values
            ),
            "left_predicted_distance_m": round(left_predicted_distance, 4),
            "right_predicted_distance_m": round(right_predicted_distance, 4),
            "bidirectional": bool(left_steps > 0 and right_steps > 0),
            "bidirectional_claimed": bool(left_steps > 0 and right_steps > 0),
            "coverage": (
                "BIDIRECTIONAL"
                if left_steps > 0 and right_steps > 0
                else ("LEFT_ONLY" if left_steps > 0 else "RIGHT_ONLY")
            ),
        },
        budget={
            "max_total_distance_m": CALIBRATION_MAX_TOTAL_DISTANCE_M,
            "schedule_total_distance_m": round(total_distance, 6),
            "schedule_total_sim_seconds": round(total_sim, 6),
            "predicted_travel_m": round(predicted_distance_m, 6),
            "speed_cap_mps": round(float(speed_cap_mps), 6),
            "max_abs_steer": round(max(abs(v) for v in steer_values), 6),
            "experiment_hard_limits": dict(HARD_LIMITS),
            "within_existing_limits": True,
        },
        speed_cap_mps=float(speed_cap_mps),
        predicted_travel_m=float(predicted_distance_m),
        predicted_sim_seconds=float(total_sim),
        max_required_steer_deg=float(max_required_steer_deg),
        min_radius_m=float(min_radius),
        min_obstacle_clearance_m=None,
        min_boundary_clearance_m=None,
        stop_extension_m=CALIBRATION_STOP_EXTENSION_M,
        theoretical_max_samples=schedule_max_samples,
        expected_samples_at_speed_cap=expected_at_cap,
        metadata={
            "protocol_theoretical_max_samples": protocol_max_samples,
            "schedule_theoretical_max_samples": schedule_max_samples,
            "expected_samples_at_speed_cap": expected_at_cap,
            "steer_profile": list(steer_values),
            "left_maneuvers": int(left_steps),
            "right_maneuvers": int(right_steps),
            "right_negative_0_9_covered": any(
                abs(float(value) + 0.9) <= 1e-9 for value in steer_values
            ),
        },
    )


def build_calibration_candidates(
    *,
    current_state: Mapping[str, Any],
    training_speed_cap_mps: Optional[float] = None,
    dt_s: float = CALIBRATION_DT_S,
    step_sim_seconds: float = CALIBRATION_STEP_SIM_SECONDS,
    step_count: int = CALIBRATION_STEP_COUNT,
    experiment_id: Optional[str] = None,
    provenance_extra: Optional[Mapping[str, Any]] = None,
) -> tuple[CalibrationCandidate, ...]:
    """Derive bounded forward calibration schedules from the measured pose."""

    x, y, yaw, _speed = _parse_pose(current_state)
    speed_cap = _finite(
        ALIGNMENT_FORWARD_SPEED_CAP_MPS
        if training_speed_cap_mps is None
        else training_speed_cap_mps,
        "speed_cap_mps",
    )
    dt = _finite(dt_s, "dt_s")
    sim_seconds = _finite(step_sim_seconds, "step_sim_seconds")
    if speed_cap <= 0.0 or speed_cap > MAX_SPEED_CAP_MPS + 1e-9:
        raise CalibrationError("speed_cap_mps exceeds the experiment limit")
    if speed_cap < _ANALYZER_NEAR_ZERO_SPEED_MPS - 1e-9:
        raise CalibrationError(
            "speed_cap_mps is below the analyzer MOVING-speed threshold"
        )
    if not (0.0 < dt <= 0.1):
        raise CalibrationError("dt_s must be in (0, 0.1]")
    if not (0.1 <= sim_seconds <= MAX_STEP_SIM_SECONDS + 1e-9):
        raise CalibrationError("step_sim_seconds exceeds experiment step limit")
    if type(step_count) is not int or step_count != CALIBRATION_STEP_COUNT:
        raise CalibrationError(
            f"calibration step count must be {CALIBRATION_STEP_COUNT}"
        )
    step_distance = CALIBRATION_MAX_TOTAL_DISTANCE_M / float(step_count)
    frame = current_state.get("frame") if isinstance(current_state, Mapping) else None
    frame_value = frame if isinstance(frame, int) and not isinstance(frame, bool) else None
    candidates: list[CalibrationCandidate] = []
    for name, profile in _CALIBRATION_STEER_PATTERNS:
        trimmed = tuple(float(v) for v in profile[:step_count])
        if len(trimmed) != step_count:
            continue
        candidate = _build_candidate(
            candidate_id=name,
            steer_profile=trimmed,
            pose=(x, y, yaw),
            frame=frame_value,
            speed_cap_mps=speed_cap,
            dt_s=dt,
            step_sim_seconds=sim_seconds,
            step_distance_m=step_distance,
            experiment_id=experiment_id,
            provenance_extra=provenance_extra,
        )
        candidates.append(candidate)
    return tuple(candidates)


def _scene_probe_result(value: Any) -> tuple[bool, list[str], dict]:
    if isinstance(value, Mapping):
        errors = value.get("errors")
        if errors:
            return False, [f"scene_probe_errors:{errors}"], dict(value)
        if isinstance(value.get("ok"), bool):
            if value["ok"]:
                return True, [], dict(value)
            return False, ["scene_probe_blocked"], dict(value)
        if isinstance(value.get("blocked"), bool):
            if not value["blocked"]:
                return True, [], dict(value)
            return False, ["scene_probe_blocked"], dict(value)
        if value.get("status") in ("CLEAR", "OK"):
            return True, [], dict(value)
        return False, ["scene_probe_status_unknown"], dict(value)
    return False, ["scene_probe_unknown_result"], {}


def qualify_calibration_trajectory(
    *,
    current_state: Mapping[str, Any],
    target: Any,
    scene_probe: Optional[Callable[[Sequence[tuple[float, float]]], Any]],
    deadline_remaining_s: Optional[float],
    speed_cap_mps: Optional[float] = None,
    dt_s: float = CALIBRATION_DT_S,
    experiment_id: Optional[str] = None,
    provenance_extra: Optional[Mapping[str, Any]] = None,
    now_utc: Optional[datetime] = None,
) -> CalibrationQualification:
    """Qualify a dynamic calibration trajectory against the live scene.

    Every check is fail-closed.  A missing scene probe, unknown clearance,
    missing deadline, expired deadline, vehicle in motion, insufficient
    theoretical sample count or any geometric violation rejects calibration.
    """

    checked_at = (
        datetime.now(timezone.utc)
        if now_utc is None
        else (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    )
    metadata: dict[str, Any] = {
        "checked_at_utc": checked_at.isoformat(),
        "source": "dynamic_scene_qualification",
        "target_identity": {
            "bay_id": _target_value(target, "bay_id"),
            "target_id": _target_value(target, "target_id"),
            "task_id": _target_value(target, "task_id"),
        },
    }
    reasons: list[str] = []
    try:
        x, y, yaw, speed = _parse_pose(current_state)
    except CalibrationError as error:
        reasons.append(f"pose_invalid:{error}")
        return CalibrationQualification(
            status="REJECTED",
            reasons=tuple(reasons),
            candidate=None,
            metadata=metadata,
        )
    metadata["current_pose"] = {
        "x": round(x, 4),
        "y": round(y, 4),
        "yaw_deg": round(math.degrees(yaw), 4),
        "speed_mps": round(speed, 4),
    }
    if speed > 0.05 + 1e-9:
        reasons.append(f"vehicle_not_stopped:{speed:.4f}>0.05")
    if deadline_remaining_s is None:
        reasons.append("evidence_deadline_unavailable")
        remaining = None
    else:
        try:
            remaining = _finite(deadline_remaining_s, "deadline_remaining_s")
        except CalibrationError as error:
            reasons.append(f"evidence_deadline_invalid:{error}")
            remaining = None
        else:
            if remaining <= 0.0:
                reasons.append(f"evidence_deadline_expired:{remaining:.3f}")
    metadata["deadline_remaining_s"] = remaining
    if not callable(scene_probe):
        reasons.append("scene_probe_unavailable")
    footprint = _target_value(target, "footprint")
    if not isinstance(footprint, Footprint):
        reasons.append("footprint_unavailable")
    bay_polygon = _target_value(target, "bay_polygon")
    try:
        bay_points = tuple(
            (float(point[0]), float(point[1])) for point in (bay_polygon or ())
        )
    except (TypeError, ValueError, IndexError):
        bay_points = ()
    if len(bay_points) < 3:
        reasons.append("bay_polygon_unavailable")
    obstacle_points = _target_value(target, "obstacle_points")
    try:
        obstacles = tuple(
            (float(point[0]), float(point[1])) for point in (obstacle_points or ())
        )
    except (TypeError, ValueError, IndexError):
        obstacles = ()
    if not obstacles:
        reasons.append("obstacle_points_unavailable")
    tolerances = _target_value(target, "tolerances")
    obstacle_clearance = getattr(tolerances, "obstacle_clearance_m", None)
    boundary_clearance = getattr(tolerances, "boundary_clearance_m", None)
    try:
        obstacle_clearance = (
            None
            if obstacle_clearance is None
            else _finite(obstacle_clearance, "obstacle_clearance_m")
        )
        boundary_clearance = (
            None
            if boundary_clearance is None
            else _finite(boundary_clearance, "boundary_clearance_m")
        )
    except CalibrationError as error:
        reasons.append(f"clearance_threshold_invalid:{error}")
        obstacle_clearance = None
        boundary_clearance = None
    if obstacle_clearance is None:
        reasons.append("obstacle_clearance_unavailable")
    if boundary_clearance is None:
        reasons.append("boundary_clearance_unavailable")

    try:
        candidates = build_calibration_candidates(
            current_state=current_state,
            training_speed_cap_mps=speed_cap_mps,
            dt_s=dt_s,
            experiment_id=experiment_id,
            provenance_extra=provenance_extra,
        )
    except CalibrationError as error:
        reasons.append(f"schedule_generation_failed:{error}")
        candidates = ()

    rejections: list[dict] = []
    accepted: Optional[CalibrationCandidate] = None
    selected_meta: dict[str, Any] = {}
    for candidate in candidates:
        candidate_reasons: list[str] = []
        if candidate.theoretical_max_samples < CALIBRATION_MIN_USABLE_SAMPLES:
            candidate_reasons.append(
                "theoretical_samples_insufficient:"
                f"{candidate.theoretical_max_samples}"
                f"<{CALIBRATION_MIN_USABLE_SAMPLES}"
            )
        if candidate.expected_samples_at_speed_cap < CALIBRATION_MIN_USABLE_SAMPLES:
            candidate_reasons.append(
                "expected_samples_at_speed_cap_insufficient:"
                f"{candidate.expected_samples_at_speed_cap}"
                f"<{CALIBRATION_MIN_USABLE_SAMPLES}"
            )
        if candidate.predicted_sim_seconds > MAX_TOTAL_SIM_SECONDS + 1e-9:
            candidate_reasons.append("schedule_total_time_exceeds_limit")
        if candidate.predicted_travel_m > CALIBRATION_MAX_TOTAL_DISTANCE_M + 1e-9:
            candidate_reasons.append("schedule_total_distance_exceeds_budget")
        if candidate.max_required_steer_deg > math.degrees(MAX_STEER_EFF) + 1e-6:
            candidate_reasons.append("steering_angle_exceeds_model_limit")
        if remaining is not None and remaining < (
            candidate.predicted_sim_seconds + CALIBRATION_CONSUMPTION_MARGIN_S
        ):
            candidate_reasons.append(
                "evidence_deadline_insufficient_for_consumption:"
                f"{remaining:.2f}<"
                f"{candidate.predicted_sim_seconds + CALIBRATION_CONSUMPTION_MARGIN_S:.2f}"
            )
        if isinstance(footprint, Footprint) and len(bay_points) >= 3:
            min_boundary: Optional[float] = None
            min_obstacle: Optional[float] = None
            inside_bay = False
            obstacle_inside_footprint = False
            for px, py, pyaw in candidate.poses:
                if point_in_polygon(px, py, bay_points):
                    inside_bay = True
                    break
                boundary = footprint_polygon_clearance(
                    px, py, pyaw, footprint, bay_points
                ).get("min_clearance_m")
                if boundary is not None:
                    boundary = float(boundary)
                    min_boundary = (
                        boundary if min_boundary is None else min(min_boundary, boundary)
                    )
                if obstacles:
                    if any(
                        footprint.contains(px, py, pyaw, ox, oy)
                        for ox, oy in obstacles
                    ):
                        obstacle_inside_footprint = True
                        min_obstacle = 0.0
                        continue
                    obstacle = footprint_clearance(
                        px, py, pyaw, footprint, obstacles
                    ).get("min_clearance_m")
                    if obstacle is not None:
                        obstacle = float(obstacle)
                        min_obstacle = (
                            obstacle
                            if min_obstacle is None
                            else min(min_obstacle, obstacle)
                        )
            if obstacle_inside_footprint:
                candidate_reasons.append("obstacle_inside_swept_footprint")
            if inside_bay:
                candidate_reasons.append("predicted_path_inside_bay")
            if min_boundary is None:
                candidate_reasons.append("boundary_clearance_not_measured")
            elif boundary_clearance is not None and (
                min_boundary < boundary_clearance - 1e-9
            ):
                candidate_reasons.append(
                    f"boundary_clearance:{min_boundary:.4f}"
                    f"<{boundary_clearance:.4f}"
                )
            if min_obstacle is None:
                candidate_reasons.append("obstacle_clearance_not_measured")
            elif obstacle_clearance is not None and (
                min_obstacle < obstacle_clearance - 1e-9
            ):
                candidate_reasons.append(
                    f"obstacle_clearance:{min_obstacle:.4f}"
                    f"<{obstacle_clearance:.4f}"
                )
            # Swept footprint over sampled polyline (the same helper used by
            # reposition maneuver qualification).
            path_clearance_result = path_clearance(
                candidate.points,
                footprint,
                obstacles,
                sample_step_m=_PROBE_STEP_M,
            )
            min_path = path_clearance_result.get("min_clearance_m")
            if min_path is None:
                candidate_reasons.append("path_obstacle_clearance_not_measured")
            elif obstacle_clearance is not None and (
                float(min_path) < obstacle_clearance - 1e-9
            ):
                candidate_reasons.append(
                    f"path_obstacle_clearance:{float(min_path):.4f}"
                    f"<{obstacle_clearance:.4f}"
                )
            turn = turn_metrics(
                candidate.points,
                wheelbase=WHEELBASE,
                max_steer_rad=MAX_STEER_EFF,
            )
            if not turn.get("kinematically_feasible", False):
                candidate_reasons.append("curvature_exceeds_steer_limit")
            # Endpoint stopping corridor: extend straight along final heading.
            end_x, end_y, end_yaw = candidate.poses[-1]
            extension_poses = [(end_x, end_y, end_yaw)]
            extension_points: list[tuple[float, float]] = []
            steps = max(
                1, int(math.ceil(candidate.stop_extension_m / _STOP_EXTENSION_STEP_M))
            )
            for index in range(1, steps + 1):
                distance = candidate.stop_extension_m * index / steps
                ex = end_x + math.cos(end_yaw) * distance
                ey = end_y + math.sin(end_yaw) * distance
                extension_points.append((ex, ey))
                extension_poses.append((ex, ey, end_yaw))
            if extension_points:
                extension_clearance = path_clearance(
                    [(end_x, end_y), *extension_points],
                    footprint,
                    obstacles,
                    sample_step_m=_STOP_EXTENSION_STEP_M,
                ).get("min_clearance_m")
                if extension_clearance is None:
                    candidate_reasons.append(
                        "stop_corridor_obstacle_clearance_not_measured"
                    )
                elif obstacle_clearance is not None and (
                    float(extension_clearance) < obstacle_clearance - 1e-9
                ):
                    candidate_reasons.append(
                        f"stop_corridor_obstacle_clearance:"
                        f"{float(extension_clearance):.4f}"
                        f"<{obstacle_clearance:.4f}"
                    )
                for ex, ey, eyaw in extension_poses:
                    if point_in_polygon(ex, ey, bay_points):
                        candidate_reasons.append("stop_corridor_inside_bay")
                        break
                    if obstacles and any(
                        footprint.contains(ex, ey, eyaw, ox, oy)
                        for ox, oy in obstacles
                    ):
                        candidate_reasons.append(
                            "stop_corridor_obstacle_inside_footprint"
                        )
                        break
                    boundary = footprint_polygon_clearance(
                        ex, ey, eyaw, footprint, bay_points
                    ).get("min_clearance_m")
                    if boundary is not None and boundary_clearance is not None and (
                        float(boundary) < boundary_clearance - 1e-9
                    ):
                        candidate_reasons.append(
                            f"stop_corridor_boundary_clearance:"
                            f"{float(boundary):.4f}<{boundary_clearance:.4f}"
                        )
                        break
            if callable(scene_probe):
                probe_points = list(candidate.points) + extension_points
                try:
                    probe_value = scene_probe(probe_points)
                    probe_ok, probe_reasons, probe_meta = _scene_probe_result(
                        probe_value
                    )
                except Exception as error:  # noqa: BLE001 - fail closed
                    probe_ok = False
                    probe_reasons = [
                        f"scene_probe_exception:{type(error).__name__}:{error}"
                    ]
                    probe_meta = {}
                if not probe_ok:
                    candidate_reasons.extend(probe_reasons)
                selected_meta["scene_probe"] = probe_meta
            # Record clearance values for metadata.
            selected_meta["min_boundary_clearance_m"] = (
                None if min_boundary is None else round(min_boundary, 4)
            )
            selected_meta["min_obstacle_clearance_m"] = (
                None if min_obstacle is None else round(min_obstacle, 4)
            )
        if candidate_reasons:
            rejections.append(
                {
                    "candidate_id": candidate.candidate_id,
                    "reasons": candidate_reasons,
                }
            )
            continue
        min_boundary_val = selected_meta.get("min_boundary_clearance_m")
        min_obstacle_val = selected_meta.get("min_obstacle_clearance_m")
        accepted = CalibrationCandidate(
            candidate_id=candidate.candidate_id,
            spec=candidate.spec,
            maneuver=candidate.maneuver,
            points=candidate.points,
            poses=candidate.poses,
            direction_coverage=candidate.direction_coverage,
            budget=candidate.budget,
            speed_cap_mps=candidate.speed_cap_mps,
            predicted_travel_m=candidate.predicted_travel_m,
            predicted_sim_seconds=candidate.predicted_sim_seconds,
            max_required_steer_deg=candidate.max_required_steer_deg,
            min_radius_m=candidate.min_radius_m,
            min_obstacle_clearance_m=min_obstacle_val,
            min_boundary_clearance_m=min_boundary_val,
            stop_extension_m=candidate.stop_extension_m,
            theoretical_max_samples=candidate.theoretical_max_samples,
            expected_samples_at_speed_cap=candidate.expected_samples_at_speed_cap,
            metadata={**candidate.metadata, **selected_meta},
        )
        break
    metadata["rejections"] = rejections
    metadata["candidates_considered"] = len(candidates)
    metadata["minimum_required_samples"] = {
        "min_usable_samples": CALIBRATION_MIN_USABLE_SAMPLES,
        "min_high_command_samples": CALIBRATION_MIN_HIGH_COMMAND_SAMPLES,
        "min_high_command": CALIBRATION_MIN_HIGH_COMMAND,
    }
    if accepted is None:
        if not candidates:
            reasons.append("no_calibration_candidate")
        else:
            reasons.append("no_qualified_calibration_trajectory")
            for rejection in rejections:
                reasons.extend(
                    str(reason) for reason in rejection.get("reasons") or ()
                )
        return CalibrationQualification(
            status="REJECTED",
            reasons=tuple(dict.fromkeys(reasons)),
            candidate=None,
            metadata=metadata,
        )
    if reasons:
        return CalibrationQualification(
            status="REJECTED",
            reasons=tuple(dict.fromkeys(reasons)),
            candidate=None,
            metadata=metadata,
        )
    metadata["selected_candidate_id"] = accepted.candidate_id
    return CalibrationQualification(
        status="QUALIFIED",
        reasons=(),
        candidate=accepted,
        metadata=metadata,
    )


# ---------------------------------------------------------------------------
# Evidence accounting / provenance sanitisation
# ---------------------------------------------------------------------------

_EXPERIMENT_REQUIRED_STR_TAGS = (
    "experiment_id",
    "step_id",
    "schedule_digest",
    "experiment_spec_digest",
    "vehicle_configuration_hash",
    "session_id",
    "intent_id",
    "request_id",
    "binding_digest",
)


def _mapping(value: Any) -> Optional[Mapping[str, Any]]:
    return value if isinstance(value, Mapping) else None


def _experiment_provenance_reasons(
    sample: Mapping[str, Any],
    *,
    session_id: Optional[str],
    expected_configuration_hash: Optional[str],
    allowed_experiment_ids: Optional[Sequence[str]],
    experimental_request_ids: Optional[Sequence[str]],
    invalid_experiment_request_ids: Optional[Sequence[str]],
) -> list[str]:
    reasons: list[str] = []
    experience = _mapping(sample.get("experiment"))
    provenance = _mapping(sample.get("provenance")) or {}
    transaction = _mapping(sample.get("transaction")) or {}
    request_id = provenance.get("request_id") or transaction.get("request_id")
    if invalid_experiment_request_ids and request_id in set(
        invalid_experiment_request_ids
    ):
        reasons.append("experiment_transaction_invalid_provenance")
    present = bool(experience and experience.get("present"))
    if not present:
        if experimental_request_ids and request_id in set(
            experimental_request_ids
        ):
            reasons.append("experiment_transaction_missing_experiment_tags")
        if session_id:
            observed_session = transaction.get("session_id")
            if (
                isinstance(observed_session, str)
                and observed_session.strip()
                and observed_session != str(session_id)
            ):
                reasons.append("transaction_session_mismatch")
        return reasons
    if experience.get("tag_status") != "COMPLETE":
        reasons.append("experiment_tag_incomplete")
    missing = experience.get("missing_tags") or ()
    if missing:
        reasons.append("experiment_tag_missing_fields:" + ",".join(str(m) for m in missing))
    for key in _EXPERIMENT_REQUIRED_STR_TAGS:
        value = experience.get(key)
        if not isinstance(value, str) or not value.strip():
            reasons.append(f"experiment_tag_missing:{key}")
    if experience.get("configuration_hash_mismatch"):
        reasons.append("experiment_configuration_hash_mismatch")
    if session_id:
        if str(experience.get("session_id") or "") != str(session_id):
            reasons.append("experiment_session_mismatch")
    allowed = None if allowed_experiment_ids is None else set(allowed_experiment_ids)
    if allowed is not None and experience.get("experiment_id") not in allowed:
        reasons.append("experiment_id_not_authorized_for_calibration")
    if expected_configuration_hash:
        if str(experience.get("vehicle_configuration_hash") or "") != str(
            expected_configuration_hash
        ) or str(provenance.get("configuration_hash") or "") != str(
            expected_configuration_hash
        ):
            reasons.append("experiment_configuration_hash_mismatch")
    if transaction.get("status") != "CONSISTENT":
        reasons.append(
            f"experiment_transaction_provenance_{str(transaction.get('status') or 'UNKNOWN').lower()}"
        )
    if experience.get("request_id") != request_id:
        reasons.append("experiment_request_id_mismatch")
    if experience.get("intent_id") != provenance.get("intent_id"):
        reasons.append("experiment_intent_id_mismatch")
    if session_id and transaction.get("session_id") != session_id:
        reasons.append("experiment_transaction_session_mismatch")
    return list(dict.fromkeys(reasons))


def sanitize_report_for_evidence(
    report: Mapping[str, Any],
    *,
    session_id: Optional[str] = None,
    expected_configuration_hash: Optional[str] = None,
    allowed_experiment_ids: Optional[Sequence[str]] = None,
    experimental_request_ids: Optional[Sequence[str]] = None,
    invalid_experiment_request_ids: Optional[Sequence[str]] = None,
) -> tuple[dict, dict]:
    """Return a copy of the analyzer report without invalid experiment samples.

    Ordinary (untagged) samples are untouched.  Any experiment-tagged sample
    whose provenance is incomplete, mismatched or comes from an invalid
    experiment transaction is rejected and recorded in the audit.
    """

    if not isinstance(report, Mapping):
        raise TypeError("report must be a mapping")
    samples = report.get("sample_records")
    if not isinstance(samples, Sequence) or isinstance(samples, (str, bytes)):
        raise ValueError("report has no sample_records")
    kept: list[dict] = []
    rejected: list[dict] = []
    for sample in samples:
        if not isinstance(sample, Mapping):
            continue
        reasons = _experiment_provenance_reasons(
            sample,
            session_id=session_id,
            expected_configuration_hash=expected_configuration_hash,
            allowed_experiment_ids=allowed_experiment_ids,
            experimental_request_ids=experimental_request_ids,
            invalid_experiment_request_ids=invalid_experiment_request_ids,
        )
        if reasons:
            experience = _mapping(sample.get("experiment")) or {}
            rejected.append(
                {
                    "sample_id": sample.get("sample_id"),
                    "request_id": (_mapping(sample.get("provenance")) or {}).get(
                        "request_id"
                    ),
                    "experiment_id": experience.get("experiment_id"),
                    "reasons": reasons,
                }
            )
            continue
        kept.append(dict(sample))
    result = dict(report)
    result["sample_records"] = kept
    audit = {
        "schema": "vln.carla.steering_evidence_provenance_audit.v1",
        "input_samples": len(samples),
        "kept_samples": len(kept),
        "rejected_experiment_samples": len(rejected),
        "rejected": rejected[:50],
        "rejection_reason_counts": _count_reasons(rejected),
        "allowed_experiment_ids": (
            None if allowed_experiment_ids is None else list(allowed_experiment_ids)
        ),
        "session_id": session_id,
    }
    return result, audit


def _count_reasons(rows: Sequence[Mapping[str, Any]]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for row in rows:
        for reason in row.get("reasons") or ():
            key = str(reason).split(":", 1)[0]
            counts[key] = counts.get(key, 0) + 1
    return dict(sorted(counts.items()))


def _quantile(values: Sequence[float], q: float) -> float:
    ordered = sorted(float(value) for value in values)
    if not ordered:
        raise ValueError("quantile requires at least one value")
    if q <= 0.0:
        return ordered[0]
    if q >= 1.0:
        return ordered[-1]
    position = (len(ordered) - 1) * q
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    fraction = position - lower
    return ordered[lower] + (ordered[upper] - ordered[lower]) * fraction


def _count_qualified_group(samples: Sequence[Mapping[str, Any]], min_high_command: float) -> dict:
    usable = [
        sample
        for sample in samples
        if (_mapping(sample.get("usable")) or {}).get("steer_response") is True
    ]
    high = 0
    max_steer = 0.0
    left = 0
    right = 0
    straight = 0
    unknown_turn = 0
    steer_positive = 0
    steer_negative = 0
    high_ratios: list[float] = []
    for sample in usable:
        values = _mapping(sample.get("values")) or {}
        steer_block = _mapping(values.get("steer_reference")) or {}
        steer_value = steer_block.get("value")
        ratio_block = _mapping(values.get("yaw_implied_steer_ratio")) or {}
        ratio_value = ratio_block.get("value")
        if isinstance(steer_value, (int, float)) and not isinstance(steer_value, bool):
            steer = float(steer_value)
            max_steer = max(max_steer, abs(steer))
            if abs(steer) >= float(min_high_command):
                high += 1
                if (
                    isinstance(ratio_value, (int, float))
                    and not isinstance(ratio_value, bool)
                    and math.isfinite(float(ratio_value))
                    and abs(steer) > 1e-9
                ):
                    ratio = abs(float(ratio_value)) / abs(steer)
                    if math.isfinite(ratio) and ratio > 0.0:
                        high_ratios.append(ratio)
            if steer > 0.0:
                steer_positive += 1
            elif steer < 0.0:
                steer_negative += 1
        physics = _mapping(sample.get("physics")) or {}
        turn = physics.get("turn_direction")
        if turn == TURN_LEFT:
            left += 1
        elif turn == TURN_RIGHT:
            right += 1
        elif turn == "STRAIGHT":
            straight += 1
        else:
            unknown_turn += 1
    return {
        "samples": len(samples),
        "usable_steering_response_samples": len(usable),
        "high_command_samples": high,
        "max_abs_command": round(max_steer, 6),
        "left_turn_samples": left,
        "right_turn_samples": right,
        "straight_samples": straight,
        "unknown_turn_samples": unknown_turn,
        "positive_steer_samples": steer_positive,
        "negative_steer_samples": steer_negative,
        "high_command_response_ratio": (
            {
                "n": len(high_ratios),
                "p10": round(_quantile(high_ratios, 0.10), 6),
                "median": round(_quantile(high_ratios, 0.50), 6),
                "p90": round(_quantile(high_ratios, 0.90), 6),
            }
            if high_ratios
            else {"n": 0, "p10": None, "median": None, "p90": None}
        ),
        "direction_coverage": (
            "BIDIRECTIONAL" if left > 0 and right > 0 else
            ("LEFT_ONLY" if left > 0 else ("RIGHT_ONLY" if right > 0 else "NONE"))
        ),
    }


def account_evidence_report(
    report: Mapping[str, Any],
    *,
    max_phase_age_s: Optional[float] = None,
    now_utc: Optional[datetime] = None,
    min_high_command: float = CALIBRATION_MIN_HIGH_COMMAND,
    calibration_experiment_ids: Optional[Sequence[str]] = None,
) -> dict:
    """Explicitly separate every telemetry/sample population and group."""

    samples = report.get("sample_records")
    if not isinstance(samples, Sequence) or isinstance(samples, (str, bytes)):
        samples = []
    qualified, phase_qualification = qualify_motion_phases(
        report,
        require_forward=True,
        max_phase_age_s=max_phase_age_s,
        now_utc=now_utc,
    )
    experiment_samples = [
        sample
        for sample in qualified
        if (_mapping(sample.get("experiment")) or {}).get("present") is True
    ]
    ordinary_samples = [
        sample
        for sample in qualified
        if (_mapping(sample.get("experiment")) or {}).get("present") is not True
    ]
    by_experiment: dict[str, list[dict]] = {}
    for sample in experiment_samples:
        experiment_id = str(
            (_mapping(sample.get("experiment")) or {}).get("experiment_id")
            or "MISSING"
        )
        by_experiment.setdefault(experiment_id, []).append(sample)
    raw_evidence = _mapping(report.get("evidence")) or {}
    accounting = {
        "schema": EVIDENCE_SCHEMA,
        "raw_telemetry_records": raw_evidence.get("records_total"),
        "raw_records_total": raw_evidence.get("records_total"),
        "paired_records": len(samples),
        "paired_records_reported": raw_evidence.get("paired_records"),
        "forward_qualified_samples": len(qualified),
        "phase_qualification": phase_qualification,
        "ordinary_samples": _count_qualified_group(ordinary_samples, min_high_command),
        "experiment_samples": _count_qualified_group(experiment_samples, min_high_command),
        "by_experiment_id": {
            experiment_id: _count_qualified_group(group, min_high_command)
            for experiment_id, group in sorted(by_experiment.items())
        },
        "calibration_experiment_ids": (
            None
            if calibration_experiment_ids is None
            else list(calibration_experiment_ids)
        ),
        "min_high_command": float(min_high_command),
        "groups_disjoint": True,
        "grouping_note": (
            "Ordinary task samples and controlled experiment samples are counted "
            "separately; the existing support envelope pools qualified forward "
            "samples, so the group counts are retained for provenance."
        ),
    }
    if calibration_experiment_ids:
        calibration_samples: list[dict] = []
        for experiment_id in calibration_experiment_ids:
            calibration_samples.extend(by_experiment.get(str(experiment_id), ()))
        accounting["calibration_samples"] = _count_qualified_group(
            calibration_samples, min_high_command
        )
    else:
        accounting["calibration_samples"] = _count_qualified_group(
            [], min_high_command
        )
    return accounting


def evaluate_sample_adequacy(
    accounting: Mapping[str, Any],
    *,
    policy: Optional[SteeringEvidenceValidityPolicy] = None,
    require_calibration_high_command: bool = False,
) -> dict:
    """Check the unchanged analyzer contract counts plus calibration coverage."""

    policy = policy or DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY
    reasons: list[str] = []
    warnings: list[str] = []
    groups = _mapping(accounting.get("by_experiment_id")) or {}
    ordinary = _mapping(accounting.get("ordinary_samples")) or {}
    experiment = _mapping(accounting.get("experiment_samples")) or {}
    calibration = _mapping(accounting.get("calibration_samples")) or {}
    usable_total = int(ordinary.get("usable_steering_response_samples", 0)) + int(
        experiment.get("usable_steering_response_samples", 0)
    )
    high_total = int(ordinary.get("high_command_samples", 0)) + int(
        experiment.get("high_command_samples", 0)
    )
    if usable_total < int(policy.min_sample_count):
        reasons.append(
            f"usable_samples_insufficient:{usable_total}<{policy.min_sample_count}"
        )
    if high_total < int(policy.min_high_command_samples):
        reasons.append(
            "high_command_samples_insufficient:"
            f"{high_total}<{policy.min_high_command_samples}"
        )
    if require_calibration_high_command:
        cal_high = int(calibration.get("high_command_samples", 0))
        if cal_high < int(policy.min_high_command_samples):
            reasons.append(
                "calibration_high_command_samples_insufficient:"
                f"{cal_high}<{policy.min_high_command_samples}"
            )
    left = int(ordinary.get("left_turn_samples", 0)) + int(
        experiment.get("left_turn_samples", 0)
    )
    right = int(ordinary.get("right_turn_samples", 0)) + int(
        experiment.get("right_turn_samples", 0)
    )
    bidirectional = bool(left > 0 and right > 0)
    if not bidirectional:
        warnings.append(
            "directional_coverage_not_bidirectional:"
            f"left={left},right={right}; generic bidirectional calibration "
            "must not be claimed"
        )
    return {
        "ok": not reasons,
        "reasons": reasons,
        "warnings": warnings,
        "usable_samples": usable_total,
        "high_command_samples": high_total,
        "left_turn_samples": left,
        "right_turn_samples": right,
        "bidirectional_coverage": bidirectional,
        "bidirectional_claimed": bidirectional,
        "directional_coverage": (
            "BIDIRECTIONAL"
            if bidirectional
            else ("LEFT_ONLY" if left > 0 else ("RIGHT_ONLY" if right > 0 else "NONE"))
        ),
        "experiment_ids": sorted(str(key) for key in groups),
    }


def _normalize_calibration_ids(values: Optional[Sequence[str]]) -> list[str]:
    if values is None or isinstance(values, (str, bytes)):
        return []
    result: list[str] = []
    for value in values:
        if isinstance(value, str):
            text = value.strip()
            if text and text not in result:
                result.append(text)
    return result


_CALIBRATION_TRANSACTION_REQUIRED_STR_FIELDS = (
    "experiment_id",
    "schedule_digest",
    "binding_digest",
    "session_id",
    "authorization_key_id",
)


def _calibration_transaction_provenance_sets(
    transactions: Sequence[Mapping[str, Any]],
    *,
    calibration_experiment_ids: Sequence[str],
    session_id: Optional[str] = None,
) -> tuple[set[str], set[str], set[str], dict]:
    allowed = set(_normalize_calibration_ids(calibration_experiment_ids))
    verified: set[str] = set()
    invalid: set[str] = set()
    unrelated: set[str] = set()
    rejected: list[dict] = []
    input_transactions = 0
    for transaction in transactions:
        if not isinstance(transaction, Mapping):
            continue
        input_transactions += 1
        request_id = transaction.get("request_id")
        request_id_text = (
            request_id.strip() if isinstance(request_id, str) else ""
        )
        experiment_id = transaction.get("experiment_id")
        experiment_id_text = (
            experiment_id.strip() if isinstance(experiment_id, str) else ""
        )
        claims_experiment = bool(
            transaction.get("authorization_verified") is True
            or experiment_id is not None
            or transaction.get("schedule_digest") is not None
            or transaction.get("binding_digest") is not None
        )
        if not claims_experiment:
            continue
        if not request_id_text:
            rejected.append(
                {
                    "request_id": None,
                    "experiment_id": experiment_id,
                    "reasons": ["calibration_transaction_request_id_missing"],
                }
            )
            continue
        non_production = non_production_evidence_reason(transaction)
        if non_production is not None:
            invalid.add(request_id_text)
            rejected.append(
                {
                    "request_id": request_id_text,
                    "experiment_id": experiment_id_text or None,
                    "reasons": [non_production],
                }
            )
            continue
        if experiment_id_text and experiment_id_text not in allowed:
            unrelated.add(request_id_text)
            continue
        reasons: list[str] = []
        if not experiment_id_text:
            reasons.append("calibration_transaction_missing:experiment_id")
        for key in _CALIBRATION_TRANSACTION_REQUIRED_STR_FIELDS:
            value = transaction.get(key)
            if not isinstance(value, str) or not value.strip():
                reasons.append(f"calibration_transaction_missing:{key}")
        if transaction.get("authorization_verified") is not True:
            reasons.append(
                "calibration_transaction_not_authorization_verified"
            )
        revision = transaction.get("context_revision")
        if (
            type(revision) is not int
            or isinstance(revision, bool)
            or revision < 0
        ):
            reasons.append(
                "calibration_transaction_context_revision_invalid"
            )
        if session_id and str(transaction.get("session_id") or "") != str(
            session_id
        ):
            reasons.append("calibration_transaction_session_mismatch")
        if reasons:
            invalid.add(request_id_text)
            rejected.append(
                {
                    "request_id": request_id_text,
                    "experiment_id": experiment_id_text or None,
                    "reasons": list(dict.fromkeys(reasons)),
                }
            )
        else:
            verified.add(request_id_text)
    audit = {
        "schema": "vln.carla.steering_calibration_transaction_verification.v1",
        "calibration_experiment_ids": sorted(allowed),
        "session_id": session_id,
        "input_transactions": input_transactions,
        "verified_calibration_transactions": len(verified),
        "rejected_calibration_transactions": len(invalid),
        "unrelated_experiment_transactions": len(unrelated),
        "verified_request_ids": sorted(verified),
        "rejected_request_ids": sorted(invalid),
        "unrelated_request_ids": sorted(unrelated),
        "rejected": rejected[:50],
        "rejection_reason_counts": _count_reasons(rejected),
    }
    return verified, invalid, unrelated, audit


def select_calibration_population_report(
    report: Mapping[str, Any],
    *,
    calibration_experiment_ids: Sequence[str],
    session_id: Optional[str] = None,
    expected_configuration_hash: Optional[str] = None,
    verified_calibration_request_ids: Optional[Sequence[str]] = None,
    invalid_experiment_request_ids: Optional[Sequence[str]] = None,
    unrelated_experiment_request_ids: Optional[Sequence[str]] = None,
) -> tuple[dict, dict]:
    """Select only positively-tagged, verified calibration samples.

    Ordinary samples and unrelated experiment samples are excluded.  A sample
    tagged with an allowed calibration experiment that is malformed or
    inconsistent is rejected and causes strict qualification to fail closed.
    Analyzer sample classifications are never recalculated or modified.
    """

    if not isinstance(report, Mapping):
        raise TypeError("report must be a mapping")
    samples = report.get("sample_records")
    if not isinstance(samples, Sequence) or isinstance(samples, (str, bytes)):
        raise ValueError("report has no sample_records")
    allowed_ids = _normalize_calibration_ids(calibration_experiment_ids)
    allowed = set(allowed_ids)
    verified = (
        None
        if verified_calibration_request_ids is None
        else set(
            str(item).strip()
            for item in verified_calibration_request_ids
            if isinstance(item, str) and item.strip()
        )
    )
    invalid = set(
        str(item).strip()
        for item in (invalid_experiment_request_ids or ())
        if isinstance(item, str) and item.strip()
    )
    unrelated = set(
        str(item).strip()
        for item in (unrelated_experiment_request_ids or ())
        if isinstance(item, str) and item.strip()
    )
    kept: list[dict] = []
    rejected: list[dict] = []
    ordinary_count = 0
    unrelated_count = 0
    excluded_reason_counts: dict[str, int] = {}
    for sample in samples:
        if not isinstance(sample, Mapping):
            rejected.append(
                {
                    "sample_id": None,
                    "request_id": None,
                    "experiment_id": None,
                    "reasons": ["calibration_sample_not_mapping"],
                }
            )
            continue
        experience = _mapping(sample.get("experiment")) or {}
        present = experience.get("present") is True
        if not present:
            ordinary_count += 1
            excluded_reason_counts["ordinary_sample_excluded"] = (
                excluded_reason_counts.get("ordinary_sample_excluded", 0) + 1
            )
            continue
        experiment_id = experience.get("experiment_id")
        experiment_id_text = (
            experiment_id.strip()
            if isinstance(experiment_id, str)
            else ""
        )
        if not experiment_id_text:
            rejected.append(
                {
                    "sample_id": sample.get("sample_id"),
                    "request_id": (
                        (_mapping(sample.get("provenance")) or {}).get(
                            "request_id"
                        )
                    ),
                    "experiment_id": None,
                    "reasons": ["calibration_experiment_id_missing"],
                }
            )
            continue
        if experiment_id_text not in allowed:
            unrelated_count += 1
            excluded_reason_counts["unrelated_experiment_excluded"] = (
                excluded_reason_counts.get("unrelated_experiment_excluded", 0)
                + 1
            )
            continue
        transaction = _mapping(sample.get("transaction")) or {}
        provenance = _mapping(sample.get("provenance")) or {}
        request_id = provenance.get("request_id") or transaction.get(
            "request_id"
        )
        reasons = list(
            _experiment_provenance_reasons(
                sample,
                session_id=session_id,
                expected_configuration_hash=expected_configuration_hash,
                allowed_experiment_ids=allowed_ids,
                experimental_request_ids=(
                    None if verified is None else sorted(verified)
                ),
                invalid_experiment_request_ids=sorted(invalid),
            )
        )
        non_production = non_production_evidence_reason(sample)
        if non_production is not None:
            reasons.append(non_production)
        if verified is None:
            reasons.append("calibration_transaction_verification_unavailable")
        elif not isinstance(request_id, str) or request_id not in verified:
            reasons.append(
                "calibration_transaction_not_authorization_verified"
            )
        if isinstance(request_id, str) and request_id in invalid:
            reasons.append("calibration_transaction_invalid_provenance")
        if isinstance(request_id, str) and request_id in unrelated:
            reasons.append("calibration_transaction_unrelated_experiment")
        if transaction.get("present") is not True:
            reasons.append("calibration_transaction_observation_missing")
        for key in ("request_id", "intent_id", "session_id"):
            value = transaction.get(key)
            if not isinstance(value, str) or not value.strip():
                reasons.append(f"calibration_transaction_field_missing:{key}")
        expected_identity = {
            "request_id": request_id,
            "intent_id": provenance.get("intent_id"),
            "session_id": session_id
            or experience.get("session_id")
            or transaction.get("session_id"),
        }
        for key, expected_value in expected_identity.items():
            if expected_value is None:
                continue
            observed = transaction.get(key)
            if (
                isinstance(observed, str)
                and observed.strip()
                and str(observed) != str(expected_value)
            ):
                reasons.append(f"calibration_transaction_{key}_mismatch")
        for key in (
            "request_id",
            "intent_id",
            "received_utc",
            "configuration_hash",
        ):
            value = provenance.get(key)
            if not isinstance(value, str) or not value.strip():
                reasons.append(f"sample_provenance_missing:{key}")
        provenance_hash = provenance.get("configuration_hash")
        experiment_hash = experience.get("vehicle_configuration_hash")
        if (
            isinstance(provenance_hash, str)
            and provenance_hash.strip()
            and isinstance(experiment_hash, str)
            and experiment_hash.strip()
            and provenance_hash != experiment_hash
        ):
            reasons.append("experiment_configuration_hash_mismatch")
        reasons = list(dict.fromkeys(reasons))
        if reasons:
            rejected.append(
                {
                    "sample_id": sample.get("sample_id"),
                    "request_id": request_id,
                    "experiment_id": experiment_id_text,
                    "reasons": reasons,
                }
            )
            continue
        kept.append(dict(sample))
    selected = dict(report)
    selected["sample_records"] = kept
    audit = {
        "schema": "vln.carla.steering_calibration_population.v1",
        "population_scope": "calibration_only",
        "calibration_experiment_ids": sorted(allowed),
        "session_id": session_id,
        "input_samples": len(samples),
        "included_samples": len(kept),
        "excluded_ordinary_samples": ordinary_count,
        "excluded_unrelated_experiment_samples": unrelated_count,
        "rejected_calibration_samples": len(rejected),
        "included_request_ids": sorted(
            {
                str(
                    (_mapping(item.get("provenance")) or {}).get("request_id")
                    or (_mapping(item.get("transaction")) or {}).get(
                        "request_id"
                    )
                )
                for item in kept
                if (_mapping(item.get("provenance")) or {}).get(
                    "request_id"
                )
            }
        ),
        "rejected": rejected[:50],
        "rejection_reason_counts": _count_reasons(rejected),
        "excluded_reason_counts": dict(sorted(excluded_reason_counts.items())),
    }
    selected["calibration_population"] = audit
    return selected, audit


def _finite_metric(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def evaluate_calibration_evidence_qualification(
    evidence: Any,
    *,
    meta: Optional[Mapping[str, Any]] = None,
    policy: Optional[SteeringEvidenceValidityPolicy] = None,
    now_utc: Optional[datetime] = None,
    expectation: Any = None,
    required_steer_deg: Optional[float] = None,
    required_command: Optional[float] = None,
    validity: Any = None,
) -> dict:
    """Strict, independent qualification of calibration-only evidence.

    Every required fact is checked separately and fail-closed: population
    scope, positive selection/provenance, transaction authorization
    verification, VALID forward-qualified >= 200, closed-loop usable >= 200,
    high-command >= 50, freshness TTL, support envelope >= 20 deg and target
    steering-demand coverage without extrapolation beyond observed command.
    """

    policy = policy or DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY
    meta_map = _mapping(meta) or {}
    scope = meta_map.get("population_scope")
    population_audit = _mapping(meta_map.get("calibration_population_audit")) or {}
    transaction_audit = _mapping(
        meta_map.get("transaction_verification_audit")
    ) or {}
    provenance_audit = _mapping(meta_map.get("provenance_audit")) or {}
    sample_accounting = _mapping(meta_map.get("sample_accounting")) or {}

    provenance_reasons: list[str] = []
    if scope != "calibration_only":
        provenance_reasons.append("calibration_population_scope_missing")
    if not population_audit:
        provenance_reasons.append("calibration_population_audit_missing")
    else:
        if population_audit.get("population_scope") != "calibration_only":
            provenance_reasons.append(
                "calibration_population_audit_scope_mismatch"
            )
        rejected_count = population_audit.get(
            "rejected_calibration_samples"
        )
        if type(rejected_count) is not int or isinstance(rejected_count, bool):
            provenance_reasons.append(
                "calibration_rejected_sample_count_missing"
            )
        elif rejected_count > 0:
            provenance_reasons.append(
                f"calibration_tagged_samples_rejected:{rejected_count}"
            )
        included_count = population_audit.get("included_samples")
        if (
            type(included_count) is not int
            or isinstance(included_count, bool)
            or included_count <= 0
        ):
            provenance_reasons.append("calibration_included_samples_missing")
        if not _normalize_calibration_ids(
            population_audit.get("calibration_experiment_ids")
        ):
            provenance_reasons.append("calibration_experiment_ids_missing")
    if not transaction_audit:
        provenance_reasons.append("calibration_transaction_audit_missing")
    else:
        rejected_tx = transaction_audit.get(
            "rejected_calibration_transactions"
        )
        if type(rejected_tx) is not int or isinstance(rejected_tx, bool):
            provenance_reasons.append(
                "calibration_rejected_transaction_count_missing"
            )
        elif rejected_tx > 0:
            provenance_reasons.append(
                f"calibration_transactions_rejected:{rejected_tx}"
            )
        verified_tx = transaction_audit.get("verified_calibration_transactions")
        if (
            type(verified_tx) is not int
            or isinstance(verified_tx, bool)
            or verified_tx <= 0
        ):
            provenance_reasons.append(
                "calibration_transaction_not_authorization_verified"
            )
    if not provenance_audit:
        provenance_reasons.append("calibration_provenance_audit_missing")
    else:
        rejected_experiment = provenance_audit.get(
            "rejected_experiment_samples"
        )
        if rejected_experiment != 0:
            provenance_reasons.append(
                "calibration_provenance_rejected_samples:"
                f"{rejected_experiment}"
            )

    validity_reasons: list[str] = []
    if evidence is None:
        validity_reasons.append("calibration_evidence_missing")
    if validity is None:
        validity = evaluate_steering_evidence_validity(
            evidence,
            mode=EVIDENCE_MODE_LIVE,
            policy=policy,
            now_utc=now_utc,
            expectation=expectation,
        )
    validity_meta = (
        validity.to_metadata()
        if hasattr(validity, "to_metadata")
        else (dict(validity) if isinstance(validity, Mapping) else {})
    )
    if not bool(getattr(validity, "live_eligible", False)):
        validity_reasons.append("calibration_evidence_not_live_eligible")
        for reason in getattr(validity, "reasons", ()) or ():
            validity_reasons.append(f"evidence_validity:{reason}")
    freshness_ok = bool(
        getattr(validity, "freshness_ok", False) is True
        and getattr(validity, "live_eligible", False) is True
    )
    if not freshness_ok:
        validity_reasons.append("calibration_evidence_freshness_failed")
    if getattr(validity, "structural_ok", None) is not True:
        validity_reasons.append("calibration_evidence_structural_failed")

    count_reasons: list[str] = []
    valid_telemetry = meta_map.get("calibration_valid_samples")
    if type(valid_telemetry) is not int or isinstance(valid_telemetry, bool):
        count_reasons.append("calibration_valid_telemetry_count_missing")
        valid_telemetry = None
    elif valid_telemetry < int(policy.min_sample_count):
        count_reasons.append(
            "calibration_valid_telemetry_insufficient:"
            f"{valid_telemetry}<{int(policy.min_sample_count)}"
        )
    usable = (
        None
        if evidence is None
        else getattr(evidence, "sample_count", None)
    )
    if type(usable) is not int or isinstance(usable, bool):
        count_reasons.append("calibration_closed_loop_usable_count_missing")
        usable = None
    elif usable < int(policy.min_sample_count):
        count_reasons.append(
            "calibration_closed_loop_usable_insufficient:"
            f"{usable}<{int(policy.min_sample_count)}"
        )
    high = (
        None
        if evidence is None
        else getattr(evidence, "high_command_sample_count", None)
    )
    if type(high) is not int or isinstance(high, bool):
        count_reasons.append("calibration_high_command_count_missing")
        high = None
    elif high < int(policy.min_high_command_samples):
        count_reasons.append(
            "calibration_high_command_samples_insufficient:"
            f"{high}<{int(policy.min_high_command_samples)}"
        )
    calibration_group = _mapping(
        sample_accounting.get("calibration_samples")
    ) or {}
    accounting_high = calibration_group.get("high_command_samples")
    if type(accounting_high) is not int or isinstance(accounting_high, bool):
        count_reasons.append("calibration_accounting_high_command_missing")
    elif accounting_high < int(policy.min_high_command_samples):
        count_reasons.append(
            "calibration_accounting_high_command_insufficient:"
            f"{accounting_high}<{int(policy.min_high_command_samples)}"
        )
    accounting_usable = calibration_group.get(
        "usable_steering_response_samples"
    )
    if (
        type(accounting_usable) is not int
        or isinstance(accounting_usable, bool)
    ):
        count_reasons.append("calibration_accounting_usable_missing")
    elif accounting_usable < int(policy.min_sample_count):
        count_reasons.append(
            "calibration_accounting_usable_insufficient:"
            f"{accounting_usable}<{int(policy.min_sample_count)}"
        )

    support = (
        None
        if evidence is None
        else _finite_metric(getattr(evidence, "support_envelope_deg", None))
    )
    support_ok = bool(
        support is not None
        and support >= float(policy.min_support_envelope_deg) - 1e-9
    )
    support_reasons: list[str] = []
    if support is None:
        support_reasons.append("calibration_support_envelope_missing")
    elif support < float(policy.min_support_envelope_deg) - 1e-9:
        support_reasons.append(
            "calibration_support_envelope_insufficient:"
            f"{support:.4f}<{float(policy.min_support_envelope_deg):.4f}"
        )

    demand_reasons: list[str] = []
    required_steer = _finite_metric(required_steer_deg)
    required_cmd = _finite_metric(required_command)
    max_observed = (
        None
        if evidence is None
        else _finite_metric(getattr(evidence, "max_observed_command", None))
    )
    support_margin = (
        None
        if support is None or required_steer is None
        else support - required_steer
    )
    if required_steer is None:
        demand_reasons.append("calibration_target_steering_demand_unavailable")
    elif support is not None and required_steer > support + 1e-9:
        demand_reasons.append(
            "calibration_support_envelope_below_target_demand:"
            f"{required_steer:.4f}>{support:.4f}"
        )
    if required_cmd is None:
        demand_reasons.append("calibration_target_command_demand_unavailable")
    elif max_observed is None:
        demand_reasons.append("calibration_max_observed_command_unavailable")
    elif required_cmd > max_observed + 1e-9:
        demand_reasons.append(
            "calibration_target_command_exceeds_observed:"
            f"{required_cmd:.4f}>{max_observed:.4f}"
        )
    target_demand_covered = not demand_reasons

    reasons = list(
        dict.fromkeys(
            provenance_reasons
            + validity_reasons
            + count_reasons
            + support_reasons
            + demand_reasons
        )
    )
    provenance_ok = not provenance_reasons
    return {
        "schema": "vln.carla.steering_calibration_qualification.v1",
        "ok": not reasons,
        "reasons": reasons,
        "population_scope": scope,
        "calibration_experiment_ids": (
            population_audit.get("calibration_experiment_ids")
        ),
        "valid_telemetry_samples": valid_telemetry,
        "valid_telemetry_required": int(policy.min_sample_count),
        "closed_loop_usable_samples": usable,
        "closed_loop_usable_required": int(policy.min_sample_count),
        "high_command_samples": high,
        "high_command_required": int(policy.min_high_command_samples),
        "accounting_usable_samples": accounting_usable,
        "accounting_high_command_samples": accounting_high,
        "provenance_ok": provenance_ok,
        "provenance_reasons": provenance_reasons,
        "transaction_audit": _trans_audit_public(transaction_audit),
        "population_audit": _pop_audit_public(population_audit),
        "freshness_ok": freshness_ok,
        "support_envelope_ok": support_ok,
        "support_envelope_deg": support,
        "support_envelope_required_deg": float(policy.min_support_envelope_deg),
        "max_observed_command": max_observed,
        "required_steer_deg": required_steer,
        "required_command": required_cmd,
        "support_margin_deg": support_margin,
        "target_demand_covered": target_demand_covered,
        "target_demand_reasons": demand_reasons,
        "validity": validity_meta,
        "policy_id": policy.policy_id,
        "max_age_s": float(policy.max_age_s),
    }


def _trans_audit_public(audit: Mapping[str, Any]) -> dict:
    return {
        key: audit.get(key)
        for key in (
            "schema",
            "session_id",
            "input_transactions",
            "verified_calibration_transactions",
            "rejected_calibration_transactions",
            "unrelated_experiment_transactions",
            "rejection_reason_counts",
        )
        if key in audit
    }


def _pop_audit_public(audit: Mapping[str, Any]) -> dict:
    return {
        key: audit.get(key)
        for key in (
            "schema",
            "population_scope",
            "calibration_experiment_ids",
            "session_id",
            "input_samples",
            "included_samples",
            "excluded_ordinary_samples",
            "excluded_unrelated_experiment_samples",
            "rejected_calibration_samples",
            "rejection_reason_counts",
            "excluded_reason_counts",
        )
        if key in audit
    }


def _transaction_provenance_sets(
    transactions: Sequence[Mapping[str, Any]],
) -> tuple[set[str], set[str]]:
    experimental: set[str] = set()
    invalid: set[str] = set()
    for transaction in transactions:
        if not isinstance(transaction, Mapping):
            continue
        request_id = transaction.get("request_id")
        if not isinstance(request_id, str) or not request_id:
            continue
        claims_experiment = (
            transaction.get("authorization_verified") is True
            or transaction.get("experiment_id") is not None
            or transaction.get("schedule_digest") is not None
            or transaction.get("binding_digest") is not None
        )
        if not claims_experiment:
            continue
        experimental.add(request_id)
        required = (
            "experiment_id",
            "schedule_digest",
            "binding_digest",
            "session_id",
            "authorization_key_id",
        )
        if transaction.get("authorization_verified") is not True or any(
            not isinstance(transaction.get(key), str) or not transaction.get(key)
            for key in required
        ) or not isinstance(transaction.get("context_revision"), int):
            invalid.add(request_id)
    return experimental, invalid


def evidence_from_transactions(
    transactions: Sequence[Mapping[str, Any]],
    *,
    vehicle_id: str,
    map_name: str,
    source_episode_id: Optional[str] = None,
    source_telemetry_ref: Optional[str] = None,
    session_id: Optional[str] = None,
    calibration_experiment_ids: Optional[Sequence[str]] = None,
    expected_configuration_hash: Optional[str] = None,
    policy: Optional[SteeringEvidenceValidityPolicy] = None,
    now_utc: Optional[datetime] = None,
    source_files: Optional[Sequence[str]] = None,
    calibration_only: bool = False,
) -> tuple[Optional[Any], dict]:
    """Run the unchanged analyzer + evidence builder with provenance filtering.

    With ``calibration_only=True`` the evidence and accounting are built
    exclusively from positively-selected, verified calibration experiment
    samples; ordinary and unrelated experiment samples cannot contribute.
    The default path is unchanged.
    """

    policy = policy or DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY
    now = datetime.now(timezone.utc) if now_utc is None else now_utc
    transactions = [item for item in transactions if isinstance(item, Mapping)]
    simulation_transaction_count = sum(
        1
        for item in transactions
        if non_production_evidence_reason(item) is not None
    )
    if calibration_only:
        evidence, meta = _calibration_only_evidence_from_transactions(
            transactions,
            vehicle_id=vehicle_id,
            map_name=map_name,
            source_episode_id=source_episode_id,
            source_telemetry_ref=source_telemetry_ref,
            session_id=session_id,
            calibration_experiment_ids=calibration_experiment_ids,
            expected_configuration_hash=expected_configuration_hash,
            policy=policy,
            now=now,
            source_files=source_files,
        )
        if simulation_transaction_count:
            meta.update(
                {
                    "runtime_mode": "simulation_development",
                    "simulation_development": True,
                    "production_evidence_allowed": False,
                    "simulation_transaction_count": simulation_transaction_count,
                }
            )
        return evidence, meta
    experimental_ids, invalid_ids = _transaction_provenance_sets(transactions)
    report = analyze_transactions(
        transactions,
        source_files=list(source_files or ()),
    )
    filtered, provenance_audit = sanitize_report_for_evidence(
        report,
        session_id=session_id,
        expected_configuration_hash=expected_configuration_hash,
        allowed_experiment_ids=calibration_experiment_ids,
        experimental_request_ids=sorted(experimental_ids),
        invalid_experiment_request_ids=sorted(invalid_ids),
    )
    accounting = account_evidence_report(
        filtered,
        max_phase_age_s=float(policy.max_age_s),
        now_utc=now,
        calibration_experiment_ids=calibration_experiment_ids,
    )
    meta: dict[str, Any] = {
        "source": "fresh_live_transactions",
        "sample_accounting": accounting,
        "provenance_audit": provenance_audit,
        "grouped_experiments_present": bool(
            accounting["experiment_samples"]["samples"]
        ),
        "ordinary_samples_used": accounting["ordinary_samples"]["samples"],
        "experiment_samples_used": accounting["experiment_samples"]["samples"],
    }
    try:
        evidence = closed_loop_evidence_from_analysis(
            filtered,
            vehicle_id=vehicle_id,
            map_name=map_name,
            source_episode_id=source_episode_id,
            source_telemetry_ref=source_telemetry_ref,
            require_forward_phases=True,
            min_high_command=CALIBRATION_MIN_HIGH_COMMAND,
            min_usable_samples=policy.min_sample_count,
            min_high_command_samples=policy.min_high_command_samples,
            max_phase_age_s=float(policy.max_age_s),
            now_utc=now,
        )
    except Exception as error:  # noqa: BLE001 - fail closed to unavailable
        meta.update(
            {
                "source": "unavailable",
                "error": f"{type(error).__name__}: {error}",
            }
        )
        return None, meta
    meta.update(
        {
            "captured_at": evidence.captured_at,
            "sample_count": evidence.sample_count,
            "high_command_sample_count": evidence.high_command_sample_count,
            "max_observed_command": evidence.max_observed_command,
            "support_envelope_deg": evidence.support_envelope_deg,
            "response_ratio_low": evidence.response_ratio_low,
            "phase_qualification": evidence.phase_qualification,
            "evidence_support_envelope_groups": {
                "ordinary_samples_in_pool": accounting["ordinary_samples"][
                    "samples"
                ],
                "experiment_samples_in_pool": accounting["experiment_samples"][
                    "samples"
                ],
                "grouping_preserved": True,
                "note": (
                    "The existing support envelope pools all qualified forward "
                    "samples; experiment and ordinary group statistics are "
                    "reported separately."
                ),
            },
        }
    )
    if evidence is not None and getattr(
        evidence, "directional_evidence", None
    ) is not None:
        meta["directional_evidence"] = (
            evidence.directional_evidence.to_metadata()
        )
    if simulation_transaction_count:
        meta.update(
            {
                "runtime_mode": "simulation_development",
                "simulation_development": True,
                "production_evidence_allowed": False,
                "simulation_transaction_count": simulation_transaction_count,
                "production_calibration_eligible": False,
            }
        )
        if evidence is not None:
            evidence = replace(
                evidence,
                provenance=tuple(
                    dict.fromkeys(
                        (*evidence.provenance, "simulation_development")
                    )
                ),
                notes=(
                    evidence.notes
                    + " [simulation_development; "
                    "production_evidence_allowed=false]"
                ),
            )
    return evidence, meta


def _calibration_only_evidence_from_transactions(
    transactions: Sequence[Mapping[str, Any]],
    *,
    vehicle_id: str,
    map_name: str,
    source_episode_id: Optional[str],
    source_telemetry_ref: Optional[str],
    session_id: Optional[str],
    calibration_experiment_ids: Optional[Sequence[str]],
    expected_configuration_hash: Optional[str],
    policy: SteeringEvidenceValidityPolicy,
    now: datetime,
    source_files: Optional[Sequence[str]],
) -> tuple[Optional[Any], dict]:
    allowed_ids = _normalize_calibration_ids(calibration_experiment_ids)
    if not allowed_ids:
        return None, {
            "source": "unavailable",
            "error": "calibration_only requires calibration_experiment_ids",
        }
    if not isinstance(session_id, str) or not session_id.strip():
        return None, {
            "source": "unavailable",
            "error": "calibration_only requires a session_id",
        }
    report = analyze_transactions(
        transactions,
        source_files=list(source_files or ()),
    )
    verified_ids, invalid_ids, unrelated_ids, transaction_audit = (
        _calibration_transaction_provenance_sets(
            transactions,
            calibration_experiment_ids=allowed_ids,
            session_id=session_id,
        )
    )
    selected_report, population_audit = select_calibration_population_report(
        report,
        calibration_experiment_ids=allowed_ids,
        session_id=session_id,
        expected_configuration_hash=expected_configuration_hash,
        verified_calibration_request_ids=sorted(verified_ids),
        invalid_experiment_request_ids=sorted(invalid_ids),
        unrelated_experiment_request_ids=sorted(unrelated_ids),
    )
    provenance_audit = {
        "schema": "vln.carla.steering_evidence_provenance_audit.v1",
        "population_scope": "calibration_only",
        "input_samples": population_audit["input_samples"],
        "kept_samples": population_audit["included_samples"],
        "rejected_experiment_samples": population_audit[
            "rejected_calibration_samples"
        ],
        "rejected": list(population_audit["rejected"]),
        "rejection_reason_counts": dict(
            population_audit["rejection_reason_counts"]
        ),
        "allowed_experiment_ids": allowed_ids,
        "session_id": session_id,
        "excluded_ordinary_samples": population_audit[
            "excluded_ordinary_samples"
        ],
        "excluded_unrelated_experiment_samples": population_audit[
            "excluded_unrelated_experiment_samples"
        ],
    }
    accounting = account_evidence_report(
        selected_report,
        max_phase_age_s=float(policy.max_age_s),
        now_utc=now,
        calibration_experiment_ids=allowed_ids,
    )
    meta: dict[str, Any] = {
        "source": "fresh_live_transactions",
        "population_scope": "calibration_only",
        "calibration_experiment_ids": allowed_ids,
        "calibration_population_audit": population_audit,
        "transaction_verification_audit": transaction_audit,
        "sample_accounting": accounting,
        "provenance_audit": provenance_audit,
        "calibration_selected_samples": len(
            selected_report.get("sample_records") or ()
        ),
        "calibration_valid_samples": accounting.get(
            "forward_qualified_samples"
        ),
        "calibration_status_valid_samples": sum(
            1
            for sample in selected_report.get("sample_records") or ()
            if isinstance(sample, Mapping)
            and sample.get("status") == "VALID"
        ),
        "grouped_experiments_present": bool(
            accounting["experiment_samples"]["samples"]
        ),
        "ordinary_samples_used": accounting["ordinary_samples"]["samples"],
        "experiment_samples_used": accounting["experiment_samples"]["samples"],
    }
    try:
        evidence = closed_loop_evidence_from_analysis(
            selected_report,
            vehicle_id=vehicle_id,
            map_name=map_name,
            source_episode_id=source_episode_id,
            source_telemetry_ref=source_telemetry_ref,
            require_forward_phases=True,
            min_high_command=CALIBRATION_MIN_HIGH_COMMAND,
            min_usable_samples=policy.min_sample_count,
            min_high_command_samples=policy.min_high_command_samples,
            max_phase_age_s=float(policy.max_age_s),
            now_utc=now,
        )
    except Exception as error:  # noqa: BLE001 - fail closed to unavailable
        meta.update(
            {
                "source": "unavailable",
                "error": f"{type(error).__name__}: {error}",
            }
        )
        return None, meta
    meta.update(
        {
            "captured_at": evidence.captured_at,
            "sample_count": evidence.sample_count,
            "high_command_sample_count": evidence.high_command_sample_count,
            "max_observed_command": evidence.max_observed_command,
            "support_envelope_deg": evidence.support_envelope_deg,
            "response_ratio_low": evidence.response_ratio_low,
            "phase_qualification": evidence.phase_qualification,
            "evidence_support_envelope_groups": {
                "ordinary_samples_in_pool": accounting["ordinary_samples"][
                    "samples"
                ],
                "experiment_samples_in_pool": accounting["experiment_samples"][
                    "samples"
                ],
                "grouping_preserved": True,
                "population_scope": "calibration_only",
                "note": (
                    "Support envelope is derived exclusively from the selected "
                    "calibration-only population; ordinary and unrelated "
                    "experiment samples are excluded."
                ),
            },
        }
    )
    if evidence is not None and getattr(
        evidence, "directional_evidence", None
    ) is not None:
        meta["directional_evidence"] = (
            evidence.directional_evidence.to_metadata()
        )
    return evidence, meta


# ---------------------------------------------------------------------------
# Cross-run fresh forward-evidence loader (production planner consumption)
# ---------------------------------------------------------------------------

FORWARD_EVIDENCE_LOADER_SCHEMA = "vln.carla.forward_evidence_loader.v1"


def _loader_json_mapping(path: Path) -> tuple[Optional[dict], Optional[str]]:
    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except Exception as error:  # noqa: BLE001 - fail closed
        return None, f"{type(error).__name__}: {error}"
    if not isinstance(payload, Mapping):
        return None, "json_not_object"
    return dict(payload), None


def _loader_compact_evidence_meta(meta: Mapping[str, Any]) -> dict:
    return {
        key: meta.get(key)
        for key in (
            "source",
            "error",
            "population_scope",
            "calibration_experiment_ids",
            "calibration_valid_samples",
            "calibration_status_valid_samples",
            "calibration_selected_samples",
            "sample_accounting",
            "calibration_population_audit",
            "transaction_verification_audit",
            "provenance_audit",
        )
        if key in meta
    }


def load_forward_evidence_from_run(
    run_path: str | Path,
    *,
    vehicle_id: str,
    map_name: str,
    now_utc: Optional[datetime] = None,
    experiment_id: Optional[str] = None,
    expected_configuration_hash: Optional[str] = None,
    expectation: Any = None,
) -> tuple[Optional[Any], dict]:
    """Rebuild and validate fresh forward evidence from a completed run.

    The source is the raw ``kernel_bridge_transactions`` plus the calibration
    record/terminal artifact of one real run directory.  ``evidence_from_transactions``
    is reused unchanged (calibration_only=True), the rebuilt evidence is
    cross-checked against the persisted artifact metrics, and the existing
    live freshness/identity validity policy is applied.

    Fail closed: missing/invalid artifact, failed qualification, mismatched
    experiment/session/identity, inconsistent artifact metrics, parse errors,
    insufficient counts, non-production samples or expired telemetry all return
    ``None`` with explicit reasons.  No timestamp is fabricated or refreshed.
    """

    now = datetime.now(timezone.utc) if now_utc is None else now_utc
    if isinstance(now, datetime) and now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    if isinstance(now, datetime):
        now = now.astimezone(timezone.utc)
    meta: dict[str, Any] = {
        "schema": FORWARD_EVIDENCE_LOADER_SCHEMA,
        "source": "unavailable",
        "run_path": str(run_path),
        "vehicle_id": vehicle_id,
        "map_name": map_name,
        "checked_at_utc": (
            now.isoformat() if isinstance(now, datetime) else None
        ),
        "experiment_id": experiment_id,
        "session_id": None,
        "calibration_artifact": None,
        "calibration_artifact_kind": None,
        "transactions_path": None,
        "population_scope": None,
        "sample_count": None,
        "high_command_sample_count": None,
        "max_observed_command": None,
        "support_envelope_deg": None,
        "response_ratio_low": None,
        "response_ratio_median": None,
        "response_ratio_high": None,
        "captured_at": None,
        "validity": None,
        "live_eligible": False,
        "reasons": [],
        "non_claim": (
            "loader returns fresh calibration evidence only; it does not "
            "create a session, permit or motion and does not change thresholds"
        ),
    }

    def _fail(reason: str, **extra: Any) -> tuple[None, dict]:
        if reason not in meta["reasons"]:
            meta["reasons"].append(reason)
        meta["live_eligible"] = False
        meta["source"] = "unavailable"
        if extra:
            meta.update(extra)
        return None, meta

    if not isinstance(vehicle_id, str) or not vehicle_id.strip():
        return _fail("vehicle_id_missing")
    if not isinstance(map_name, str) or not map_name.strip():
        return _fail("map_name_missing")
    root = Path(str(run_path))
    if not root.exists():
        return _fail("run_path_missing")
    if root.is_dir() and root.name == "alignment":
        alignment_dir = root
        run_root = root.parent
    elif root.is_dir() and (root / "alignment").is_dir():
        alignment_dir = root / "alignment"
        run_root = root
    elif root.is_dir():
        alignment_dir = root
        run_root = root
    else:
        return _fail("run_path_not_directory")
    meta["run_root"] = str(run_root)
    meta["alignment_dir"] = str(alignment_dir)

    tx_path = None
    for name in (
        "kernel_bridge_transactions.live.jsonl",
        "kernel_bridge_transactions.jsonl",
    ):
        candidate = alignment_dir / name
        if candidate.is_file() and candidate.stat().st_size > 0:
            tx_path = candidate
            break
    if tx_path is None:
        return _fail("calibration_transactions_missing")
    meta["transactions_path"] = str(tx_path)

    terminal_path = alignment_dir / "steering_calibration_evidence.json"
    record_path = alignment_dir / "steering_calibration.json"
    result_path = alignment_dir / "result.json"
    artifact_metrics: Mapping[str, Any] = {}
    artifact_experiment_id: Optional[str] = None
    artifact_session_id: Optional[str] = None
    artifact_path: Optional[Path] = None
    artifact_kind = None

    if terminal_path.is_file():
        artifact, error = _loader_json_mapping(terminal_path)
        if error is not None or artifact is None:
            return _fail(f"calibration_evidence_artifact_invalid:{error}")
        if artifact.get("terminal_state") != "CALIBRATION_COMPLETE":
            return _fail(
                "calibration_evidence_artifact_not_complete:"
                + str(artifact.get("terminal_state"))
            )
        qualification = artifact.get("qualification")
        qualification = (
            qualification if isinstance(qualification, Mapping) else {}
        )
        if qualification.get("ok") is not True:
            return _fail(
                "calibration_artifact_qualification_not_ok",
                qualification_reasons=list(qualification.get("reasons") or ()),
            )
        metrics = artifact.get("evidence_metrics")
        if not isinstance(metrics, Mapping) or not metrics:
            return _fail("calibration_evidence_metrics_missing")
        artifact_metrics = metrics
        artifact_experiment_id = artifact.get("experiment_id")
        artifact_session_id = artifact.get("session_id")
        artifact_path = terminal_path
        artifact_kind = "steering_calibration_evidence"
    else:
        record: Optional[Mapping[str, Any]] = None
        if record_path.is_file():
            loaded_record, error = _loader_json_mapping(record_path)
            if error is not None or loaded_record is None:
                return _fail(f"calibration_record_invalid:{error}")
            record = loaded_record
            artifact_path = record_path
            artifact_kind = "steering_calibration_record"
        elif result_path.is_file():
            result_payload, error = _loader_json_mapping(result_path)
            if error is not None or result_payload is None:
                return _fail(f"calibration_result_invalid:{error}")
            maybe = result_payload.get("steering_calibration")
            if isinstance(maybe, Mapping) and maybe:
                record = maybe
                artifact_path = result_path
                artifact_kind = "alignment_result_steering_calibration"
        if not isinstance(record, Mapping) or not record:
            return _fail("calibration_record_missing")
        if record.get("calibration_executed") is not True:
            return _fail(
                "calibration_not_executed",
                calibration_status=record.get("status"),
            )
        status = str(record.get("status") or "")
        if not status.startswith("CALIBRATION_COMPLETE"):
            return _fail(f"calibration_record_not_complete:{status or 'MISSING'}")
        qualification = record.get("calibration_qualification")
        qualification = (
            qualification if isinstance(qualification, Mapping) else {}
        )
        if (
            record.get("evidence_qualification_ok") is not True
            or qualification.get("ok") is not True
        ):
            return _fail(
                "calibration_record_qualification_not_ok",
                qualification_reasons=list(qualification.get("reasons") or ()),
            )
        post_calibration = record.get("post_calibration")
        post_calibration = (
            post_calibration if isinstance(post_calibration, Mapping) else {}
        )
        metrics = post_calibration.get("evidence")
        if not isinstance(metrics, Mapping) or not metrics:
            return _fail("calibration_evidence_metrics_missing")
        artifact_metrics = metrics
        artifact_experiment_id = record.get("experiment_id")
        execution = record.get("execution")
        if isinstance(execution, Mapping):
            round_provenance = execution.get("round_provenance")
            if isinstance(round_provenance, Mapping):
                artifact_session_id = round_provenance.get("session_id")

    meta["calibration_artifact"] = (
        None if artifact_path is None else str(artifact_path)
    )
    meta["calibration_artifact_kind"] = artifact_kind
    artifact_experiment = (
        artifact_experiment_id.strip()
        if isinstance(artifact_experiment_id, str)
        and artifact_experiment_id.strip()
        else None
    )
    requested_experiment = (
        experiment_id.strip()
        if isinstance(experiment_id, str) and experiment_id.strip()
        else None
    )
    if (
        requested_experiment is not None
        and artifact_experiment is not None
        and requested_experiment != artifact_experiment
    ):
        return _fail(
            "calibration_experiment_id_mismatch",
            requested_experiment_id=requested_experiment,
            artifact_experiment_id=artifact_experiment,
        )
    resolved_experiment = requested_experiment or artifact_experiment
    if resolved_experiment is None:
        return _fail("calibration_experiment_id_missing")
    meta["experiment_id"] = resolved_experiment

    try:
        loaded = load_transactions([tx_path])
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(f"calibration_transactions_load_failed:{type(error).__name__}:{error}")
    if loaded.get("parse_errors"):
        return _fail(
            "calibration_transactions_parse_errors:"
            f"{len(loaded.get('parse_errors') or ())}"
        )
    transactions = list(loaded.get("transactions") or ())
    if not transactions:
        return _fail("calibration_transactions_empty")

    session_id = (
        artifact_session_id.strip()
        if isinstance(artifact_session_id, str)
        and artifact_session_id.strip()
        else None
    )
    if session_id is None:
        sessions = {
            str(tx.get("session_id"))
            for tx in transactions
            if isinstance(tx, Mapping)
            and tx.get("experiment_id") == resolved_experiment
            and isinstance(tx.get("session_id"), str)
            and tx.get("session_id").strip()
        }
        if len(sessions) == 1:
            session_id = next(iter(sessions))
        elif not sessions:
            return _fail("calibration_session_id_missing")
        else:
            return _fail("calibration_session_id_ambiguous")
    meta["session_id"] = session_id

    try:
        evidence, evidence_meta = evidence_from_transactions(
            transactions,
            vehicle_id=vehicle_id,
            map_name=map_name,
            source_episode_id=run_root.name,
            source_telemetry_ref=str(tx_path),
            session_id=session_id,
            calibration_experiment_ids=[resolved_experiment],
            calibration_only=True,
            expected_configuration_hash=expected_configuration_hash,
            now_utc=now,
            source_files=[str(tx_path)],
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return _fail(
            f"evidence_rebuild_exception:{type(error).__name__}:{error}"
        )
    if evidence is None:
        compact = _loader_compact_evidence_meta(evidence_meta or {})
        return _fail(
            "calibration_evidence_unavailable:"
            + str((evidence_meta or {}).get("error") or "unavailable"),
            evidence_meta=compact,
        )
    population_audit = evidence_meta.get("calibration_population_audit")
    population_audit = (
        population_audit if isinstance(population_audit, Mapping) else {}
    )
    transaction_audit = evidence_meta.get("transaction_verification_audit")
    transaction_audit = (
        transaction_audit if isinstance(transaction_audit, Mapping) else {}
    )
    untrusted_reasons: list[str] = []
    if population_audit.get("rejected_calibration_samples") != 0:
        untrusted_reasons.append(
            "calibration_tagged_samples_rejected:"
            f"{population_audit.get('rejected_calibration_samples')}"
        )
    if transaction_audit.get("rejected_calibration_transactions") != 0:
        untrusted_reasons.append(
            "calibration_transactions_rejected:"
            f"{transaction_audit.get('rejected_calibration_transactions')}"
        )
    if (
        type(transaction_audit.get("verified_calibration_transactions"))
        is not int
        or transaction_audit.get("verified_calibration_transactions") < 1
    ):
        untrusted_reasons.append(
            "calibration_transaction_not_authorization_verified"
        )
    if untrusted_reasons:
        return _fail(
            "; ".join(untrusted_reasons),
            evidence_meta=_loader_compact_evidence_meta(evidence_meta),
        )

    mismatches: list[str] = []
    if "captured_at" in artifact_metrics:
        if artifact_metrics.get("captured_at") != evidence.captured_at:
            mismatches.append("captured_at")
    for key in ("sample_count", "high_command_sample_count"):
        if key in artifact_metrics and artifact_metrics.get(key) != getattr(
            evidence, key
        ):
            mismatches.append(key)
    for key in (
        "max_observed_command",
        "support_envelope_deg",
        "response_ratio_low",
    ):
        if key not in artifact_metrics:
            continue
        artifact_value = artifact_metrics.get(key)
        evidence_value = getattr(evidence, key)
        if (
            type(artifact_value) not in (int, float)
            or isinstance(artifact_value, bool)
            or evidence_value is None
            or not math.isclose(
                float(artifact_value),
                float(evidence_value),
                rel_tol=0.0,
                abs_tol=1e-6,
            )
        ):
            mismatches.append(key)
    if mismatches:
        return _fail(
            "calibration_artifact_evidence_mismatch:" + ",".join(mismatches),
            error_meta={
                "artifact": {
                    key: artifact_metrics.get(key)
                    for key in (
                        "captured_at",
                        "sample_count",
                        "high_command_sample_count",
                        "max_observed_command",
                        "support_envelope_deg",
                        "response_ratio_low",
                    )
                },
                "rebuilt": {
                    "captured_at": evidence.captured_at,
                    "sample_count": evidence.sample_count,
                    "high_command_sample_count": evidence.high_command_sample_count,
                    "max_observed_command": evidence.max_observed_command,
                    "support_envelope_deg": evidence.support_envelope_deg,
                    "response_ratio_low": evidence.response_ratio_low,
                },
            },
        )

    provenance_audit = evidence_meta.get("provenance_audit")
    provenance_audit = (
        provenance_audit if isinstance(provenance_audit, Mapping) else {}
    )
    if provenance_audit.get("rejected_experiment_samples") not in (0, None):
        return _fail(
            "calibration_provenance_rejected_samples:"
            f"{provenance_audit.get('rejected_experiment_samples')}"
        )
    sample_accounting = evidence_meta.get("sample_accounting")
    sample_accounting = (
        sample_accounting if isinstance(sample_accounting, Mapping) else {}
    )
    calibration_group = sample_accounting.get("calibration_samples")
    calibration_group = (
        calibration_group
        if isinstance(calibration_group, Mapping)
        else {}
    )

    meta.update(
        {
            "population_scope": evidence_meta.get("population_scope"),
            "calibration_experiment_ids": evidence_meta.get(
                "calibration_experiment_ids"
            ),
            "sample_count": evidence.sample_count,
            "high_command_sample_count": evidence.high_command_sample_count,
            "max_observed_command": evidence.max_observed_command,
            "support_envelope_deg": evidence.support_envelope_deg,
            "response_ratio_low": evidence.response_ratio_low,
            "response_ratio_median": evidence.response_ratio_median,
            "response_ratio_high": evidence.response_ratio_high,
            "captured_at": evidence.captured_at,
            "source_episode_id": evidence.source_episode_id,
            "source_telemetry_ref": evidence.source_telemetry_ref,
            "quality": evidence.quality,
            "phase_qualification": evidence.phase_qualification,
            "evidence_support": {
                "usable_samples": evidence.sample_count,
                "high_command_samples": evidence.high_command_sample_count,
                "calibration_accounting_usable": calibration_group.get(
                    "usable_steering_response_samples"
                ),
                "calibration_accounting_high_command": calibration_group.get(
                    "high_command_samples"
                ),
                "left_turn_samples": calibration_group.get(
                    "left_turn_samples"
                ),
                "right_turn_samples": calibration_group.get(
                    "right_turn_samples"
                ),
                "direction_coverage": calibration_group.get(
                    "direction_coverage"
                ),
            },
            "evidence_meta": _loader_compact_evidence_meta(evidence_meta),
        }
    )
    steering_expectation = expectation
    if steering_expectation is None:
        steering_expectation = SteeringEvidenceExpectation(
            vehicle_id=vehicle_id,
            map_name=map_name,
        )
    validity = evaluate_steering_evidence_validity(
        evidence,
        mode=EVIDENCE_MODE_LIVE,
        now_utc=now,
        expectation=steering_expectation,
    )
    meta["validity"] = validity.to_metadata()
    if not getattr(validity, "live_eligible", False):
        reasons = ",".join(getattr(validity, "reasons", ()) or ())
        return _fail(
            "calibration_evidence_not_live_eligible:"
            + (reasons or "unknown"),
        )
    meta.update(
        {
            "source": "fresh_calibration_run_transactions",
            "live_eligible": True,
            "reasons": [],
        }
    )
    return evidence, meta
