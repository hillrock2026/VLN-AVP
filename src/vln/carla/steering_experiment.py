"""Declarative bounded steering-response experiment preparation.

This module prepares a controlled steering-response experiment *without*
executing it. It does not import ``carla``, does not open a socket, does not
create a session or permit and never moves a vehicle.

The design is deliberately the smallest possible extension to the production
chain. The production Entry/Alignment loops already own the speed law
(throttle/brake), the collision / boundary / obstacle / SAFE_STOP gates and the
Kernel-authorized ``parking.move`` path. The only thing an experiment needs to
change is the *steer term*. :class:`SteeringSchedule` therefore exposes a
bounded, pre-declared steer value per step and nothing else:

* it never reads vehicle state, so it is not a controller;
* it does not compute throttle or brake, so the existing speed law is reused;
* it fails closed on reverse, unknown configuration and out-of-bound values;
* it defines finite amplitude, duration, speed and distance plus explicit stop
  conditions.

Wiring the schedule into an authorized handler and running it is explicitly
*not* done here. :func:`assess_production_readiness` reports the exact missing
capability, grounded in the current handler source.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.alignment_control import (
    ALIGNMENT_FORWARD_SPEED_CAP_MPS,
    ALIGNMENT_HEADING_GAIN,
    ALIGNMENT_REVERSE_SPEED_CAP_MPS,
    ALIGNMENT_STEER_CLAMP,
)
from vln.carla.entry_control import ENTRY_SPEED_CAP_MPS
from vln.carla.route_control import STEER_COMMAND_LIMIT

__all__ = [
    "EXPERIMENT_SCHEMA",
    "READINESS_SCHEMA",
    "HARD_LIMITS",
    "ExperimentError",
    "ExperimentStep",
    "SteeringExperimentSpec",
    "SteeringSchedule",
    "build_default_spec",
    "build_spec_from_analysis",
    "validate_spec",
    "schedule_from_spec",
    "plan_dry_run",
    "load_spec",
    "write_spec",
    "assess_production_readiness",
]

EXPERIMENT_SCHEMA = "vln.carla.steering_experiment.v1"
READINESS_SCHEMA = "vln.carla.steering_experiment_readiness.v1"

MAX_STEPS = 24
MAX_STEP_SIM_SECONDS = 3.0
MAX_TOTAL_SIM_SECONDS = 20.0
MAX_STEP_DISTANCE_M = 2.0
MAX_TOTAL_DISTANCE_M = 10.0
MIN_STEP_SIM_SECONDS = 0.1
#: The maximum commanded speed is the production Entry speed cap. Going faster
#: would exceed the validated low-speed envelope this telemetry is calibrated
#: for.
MAX_SPEED_CAP_MPS = ENTRY_SPEED_CAP_MPS

#: Hard limits are copied into every generated file so a reader and a future
#: authorization gate share one source of truth.
HARD_LIMITS: dict[str, float] = {
    "max_abs_steer_normalized": STEER_COMMAND_LIMIT,
    "max_speed_cap_mps": MAX_SPEED_CAP_MPS,
    "min_step_sim_seconds": MIN_STEP_SIM_SECONDS,
    "max_step_sim_seconds": MAX_STEP_SIM_SECONDS,
    "max_total_sim_seconds": MAX_TOTAL_SIM_SECONDS,
    "max_step_distance_m": MAX_STEP_DISTANCE_M,
    "max_total_distance_m": MAX_TOTAL_DISTANCE_M,
    "max_steps": MAX_STEPS,
}

EXECUTION_PRECONDITIONS: tuple[str, ...] = (
    "human authorization recorded for this single run",
    "missing handler.steer_schedule_input entry point implemented and verified",
    "existing Agent-Kernel session reused; no second mission runtime",
    "parking.move single-use permit + HMAC bridge token",
    "approved open area whose measured clearance encloses the predicted path",
    "collision, boundary, obstacle and SAFE_STOP gates enabled and unchanged",
    "CAP-16-02-03-02A-02 telemetry recorder active for every step",
    "operator ready to abort; time and distance limits armed",
)


class ExperimentError(ValueError):
    """An experiment specification is incomplete, unsafe or out of bounds."""


_SPEC_FIELDS = frozenset(
    {
        "schema",
        "spec_id",
        "description",
        "steps",
        "dt_s",
        "totals",
        "stop_conditions",
        "hard_limits",
        "execution",
        "execution_preconditions",
        "reuse",
        "provenance",
        "notes",
    }
)
_STEP_FIELDS = frozenset(
    {
        "step_id",
        "steer",
        "speed_cap_mps",
        "max_sim_seconds",
        "max_distance_m",
        "reverse",
        "reverse_supported",
        "reverse_unsupported_reason",
    }
)
_REQUIRED_STOP_CONDITIONS = frozenset(
    {
        "collision",
        "boundary_clearance",
        "obstacle_clearance",
        "safety_stop",
        "operator_abort",
        "time_limit",
        "distance_limit",
    }
)


# ---------------------------------------------------------------------------
# Step / specification
# ---------------------------------------------------------------------------


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool):
        raise ExperimentError(f"{name} must be a finite number")
    try:
        number = float(value)
    except (TypeError, ValueError):
        raise ExperimentError(f"{name} must be a finite number") from None
    if not math.isfinite(number):
        raise ExperimentError(f"{name} must be a finite number")
    return number


@dataclass(frozen=True)
class ExperimentStep:
    """One bounded constant-steer segment of the schedule."""

    step_id: str
    steer: float
    speed_cap_mps: float
    max_sim_seconds: float
    max_distance_m: float

    def validate(self, index: int) -> None:
        name = self.step_id or f"step{index}"
        if not isinstance(self.step_id, str) or not self.step_id.strip():
            raise ExperimentError(f"step {index} must have a non-blank step_id")
        steer = _finite(self.steer, f"{name}.steer")
        if abs(steer) > STEER_COMMAND_LIMIT + 1e-9:
            raise ExperimentError(
                f"{name}.steer={steer} exceeds normalized limit "
                f"{STEER_COMMAND_LIMIT}"
            )
        speed = _finite(self.speed_cap_mps, f"{name}.speed_cap_mps")
        if speed <= 0.0 or speed > MAX_SPEED_CAP_MPS + 1e-9:
            raise ExperimentError(
                f"{name}.speed_cap_mps={speed} must be in "
                f"(0, {MAX_SPEED_CAP_MPS}]"
            )
        duration = _finite(self.max_sim_seconds, f"{name}.max_sim_seconds")
        if not MIN_STEP_SIM_SECONDS <= duration <= MAX_STEP_SIM_SECONDS:
            raise ExperimentError(
                f"{name}.max_sim_seconds={duration} must be in "
                f"[{MIN_STEP_SIM_SECONDS}, {MAX_STEP_SIM_SECONDS}]"
            )
        distance = _finite(self.max_distance_m, f"{name}.max_distance_m")
        if distance <= 0.0 or distance > MAX_STEP_DISTANCE_M + 1e-9:
            raise ExperimentError(
                f"{name}.max_distance_m={distance} must be in "
                f"(0, {MAX_STEP_DISTANCE_M}]"
            )

    def to_metadata(self) -> dict:
        return {
            "step_id": self.step_id,
            "steer": round(float(self.steer), 6),
            "speed_cap_mps": round(float(self.speed_cap_mps), 6),
            "max_sim_seconds": round(float(self.max_sim_seconds), 6),
            "max_distance_m": round(float(self.max_distance_m), 6),
            "reverse": False,
            "reverse_supported": False,
            "reverse_unsupported_reason": (
                "physical reverse steering sign is UNKNOWN; fail closed"
            ),
        }


@dataclass(frozen=True)
class SteeringExperimentSpec:
    """A bounded, non-executed steering schedule plus stop conditions."""

    spec_id: str
    description: str
    steps: tuple[ExperimentStep, ...]
    dt_s: float
    stop_conditions: Mapping[str, bool]
    provenance: Mapping[str, Any]
    notes: tuple[str, ...] = ()

    def validate(self) -> None:
        if not isinstance(self.spec_id, str) or not self.spec_id.strip():
            raise ExperimentError("spec_id must be a non-blank string")
        if not isinstance(self.description, str) or not self.description.strip():
            raise ExperimentError("description must be a non-blank string")
        if not self.steps:
            raise ExperimentError("schedule must contain at least one step")
        if len(self.steps) > MAX_STEPS:
            raise ExperimentError(f"schedule has more than {MAX_STEPS} steps")
        seen: set[str] = set()
        total_time = 0.0
        total_distance = 0.0
        for index, step in enumerate(self.steps):
            step.validate(index)
            if step.step_id in seen:
                raise ExperimentError(f"duplicate step_id {step.step_id!r}")
            seen.add(step.step_id)
            total_time += float(step.max_sim_seconds)
            total_distance += float(step.max_distance_m)
        dt = _finite(self.dt_s, "dt_s")
        if dt <= 0.0 or dt > 0.1:
            raise ExperimentError("dt_s must be in (0, 0.1]")
        if total_time > MAX_TOTAL_SIM_SECONDS + 1e-9:
            raise ExperimentError(
                f"total sim time {total_time} exceeds {MAX_TOTAL_SIM_SECONDS}"
            )
        if total_distance > MAX_TOTAL_DISTANCE_M + 1e-9:
            raise ExperimentError(
                f"total distance {total_distance} exceeds "
                f"{MAX_TOTAL_DISTANCE_M}"
            )
        required = set(_REQUIRED_STOP_CONDITIONS)
        if not isinstance(self.stop_conditions, Mapping):
            raise ExperimentError("stop_conditions must be a mapping")
        missing = required - set(self.stop_conditions)
        if missing:
            raise ExperimentError(
                f"stop_conditions missing required keys: {sorted(missing)}"
            )
        unknown = set(self.stop_conditions) - required
        if unknown:
            raise ExperimentError(
                f"stop_conditions has unknown keys: {sorted(unknown)}"
            )
        disabled = sorted(key for key in required if self.stop_conditions[key] is not True)
        if disabled:
            raise ExperimentError(
                f"stop_conditions must all be enabled; disabled: {disabled}"
            )
        if not isinstance(self.provenance, Mapping):
            raise ExperimentError("provenance must be a mapping")

    def to_metadata(self) -> dict:
        total_time = sum(float(step.max_sim_seconds) for step in self.steps)
        total_distance = sum(float(step.max_distance_m) for step in self.steps)
        return {
            "schema": EXPERIMENT_SCHEMA,
            "spec_id": self.spec_id,
            "description": self.description,
            "steps": [step.to_metadata() for step in self.steps],
            "dt_s": round(float(self.dt_s), 6),
            "totals": {
                "step_count": len(self.steps),
                "max_total_sim_seconds": round(total_time, 6),
                "max_total_distance_m": round(total_distance, 6),
                "max_abs_steer": round(
                    max(abs(float(step.steer)) for step in self.steps), 6
                ),
                "max_speed_cap_mps": round(
                    max(float(step.speed_cap_mps) for step in self.steps), 6
                ),
            },
            "stop_conditions": dict(self.stop_conditions),
            "hard_limits": dict(HARD_LIMITS),
            "execution": {
                "auto_execute": False,
                "executed": False,
                "creates_session": False,
                "creates_permit": False,
                "moves_vehicle": False,
                "reason": (
                    "preparation only; a separately authorized production run "
                    "is required"
                ),
            },
            "execution_preconditions": list(EXECUTION_PRECONDITIONS),
            "reuse": {
                "session": "existing Agent-Kernel session",
                "capability": "parking.move",
                "authorization": "single-use permit + HMAC bridge token",
                "control_executor": "existing production Entry/Alignment handler",
                "speed_law": "unchanged production throttle/brake law",
                "gates": [
                    "collision",
                    "boundary_clearance",
                    "obstacle_clearance",
                    "SAFE_STOP",
                ],
                "steer_override_only": True,
            },
            "provenance": dict(self.provenance),
            "notes": list(self.notes),
        }


# ---------------------------------------------------------------------------
# Schedule
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class ScheduleStepState:
    step_index: int
    step_id: str
    steer: float
    speed_cap_mps: float
    elapsed_s: float
    travelled_m: float
    done: bool
    done_reason: Optional[str]

    def to_metadata(self) -> dict:
        return {
            "step_index": self.step_index,
            "step_id": self.step_id,
            "steer": round(self.steer, 6),
            "speed_cap_mps": round(self.speed_cap_mps, 6),
            "elapsed_s": round(self.elapsed_s, 6),
            "travelled_m": round(self.travelled_m, 6),
            "done": self.done,
            "done_reason": self.done_reason,
        }


@dataclass(frozen=True)
class SteeringSchedule:
    """Open-loop steer schedule; it reads no vehicle state.

    ``evaluate`` is a pure function of the declared step, the elapsed time and
    the distance already travelled. It returns the steer override and whether
    this step must stop. The caller's existing gates remain the only authority
    for collision, boundary, obstacle and SAFE_STOP.
    """

    steps: tuple[ExperimentStep, ...]

    def step_count(self) -> int:
        return len(self.steps)

    def step_at(self, index: int) -> ExperimentStep:
        if index < 0 or index >= len(self.steps):
            raise ExperimentError(f"step index {index} out of range")
        return self.steps[index]

    def evaluate(
        self, step_index: int, *, elapsed_s: float, travelled_m: float
    ) -> ScheduleStepState:
        step = self.step_at(step_index)
        elapsed = _finite(elapsed_s, "elapsed_s")
        travelled = _finite(travelled_m, "travelled_m")
        if elapsed < 0.0 or travelled < 0.0:
            raise ExperimentError("elapsed_s and travelled_m must be non-negative")
        done = False
        reason: Optional[str] = None
        if travelled >= float(step.max_distance_m):
            done, reason = True, "step_distance_limit"
        elif elapsed >= float(step.max_sim_seconds):
            done, reason = True, "step_time_limit"
        return ScheduleStepState(
            step_index=step_index,
            step_id=step.step_id,
            steer=float(step.steer),
            speed_cap_mps=float(step.speed_cap_mps),
            elapsed_s=elapsed,
            travelled_m=travelled,
            done=done,
            done_reason=reason,
        )


def schedule_from_spec(spec: SteeringExperimentSpec) -> SteeringSchedule:
    spec.validate()
    return SteeringSchedule(steps=tuple(spec.steps))


# ---------------------------------------------------------------------------
# Dry run (prediction only)
# ---------------------------------------------------------------------------


def plan_dry_run(
    spec: SteeringExperimentSpec,
    *,
    nominal_speed_fraction: float = 0.9,
    max_ticks_per_step: int = 100000,
) -> dict:
    """Predict the command sequence without touching any runtime.

    The prediction assumes the vehicle tracks ``nominal_speed_fraction`` of each
    step's speed cap. It is labelled PREDICTED_ONLY and is never a measured
    result. No CARLA, session, permit or motion is created.
    """

    spec.validate()
    fraction = _finite(nominal_speed_fraction, "nominal_speed_fraction")
    if not 0.0 < fraction <= 1.0:
        raise ExperimentError("nominal_speed_fraction must be in (0, 1]")
    ticks: list[dict] = []
    accumulated_s = 0.0
    accumulated_m = 0.0
    for index, step in enumerate(spec.steps):
        predicted_speed = float(step.speed_cap_mps) * fraction
        time_to_distance = float(step.max_distance_m) / predicted_speed
        duration = min(float(step.max_sim_seconds), time_to_distance)
        ticks_in_step = max(1, int(math.ceil(duration / spec.dt_s)))
        for tick in range(ticks_in_step):
            elapsed = min((tick + 1) * spec.dt_s, duration)
            ticks.append(
                {
                    "step_index": index,
                    "step_id": step.step_id,
                    "tick": tick,
                    "predicted_elapsed_s": round(accumulated_s + elapsed, 6),
                    "predicted_travelled_m": round(
                        accumulated_m + predicted_speed * elapsed, 6
                    ),
                    "steer_override": round(float(step.steer), 6),
                    "speed_cap_mps": round(float(step.speed_cap_mps), 6),
                    "throttle_brake_source": "existing production speed law",
                }
            )
            if len(ticks) > max_ticks_per_step * len(spec.steps):
                raise ExperimentError("dry-run plan exceeded the tick budget")
        accumulated_s += duration
        accumulated_m += predicted_speed * duration
    return {
        "label": "PREDICTED_ONLY",
        "measured": False,
        "creates_motion": False,
        "assumed_speed_fraction_of_cap": fraction,
        "predicted_total_sim_seconds": round(accumulated_s, 6),
        "predicted_total_distance_m": round(accumulated_m, 6),
        "ticks": ticks,
    }


# ---------------------------------------------------------------------------
# Builders
# ---------------------------------------------------------------------------

_STEER_LEVELS_DEFAULT: tuple[float, ...] = (-0.45, -0.225, 0.0, 0.225, 0.45)
_SPEED_LEVELS_DEFAULT: tuple[float, ...] = (0.15, 0.30)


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


def build_default_spec(
    *,
    spec_id: str = "cap16-02-03-02a03a-default",
    dt_s: float = 0.05,
    provenance: Optional[Mapping[str, Any]] = None,
) -> SteeringExperimentSpec:
    """A modest two-speed, five-steer-level schedule.

    Ten 2 s steps at 0.15 and 0.30 m/s (total 20 s, 4.5 m at the cap). It is a
    declaration only: nothing is executed and no runtime is created.
    """

    steps: list[ExperimentStep] = []
    for speed_index, speed in enumerate(_SPEED_LEVELS_DEFAULT):
        for steer_index, steer in enumerate(_STEER_LEVELS_DEFAULT):
            steps.append(
                ExperimentStep(
                    step_id=f"v{speed_index}_s{steer_index}",
                    steer=steer,
                    speed_cap_mps=speed,
                    max_sim_seconds=2.0,
                    max_distance_m=0.6 if speed < 0.2 else 1.2,
                )
            )
    spec = SteeringExperimentSpec(
        spec_id=spec_id,
        description=(
            "Bounded constant-steer sweep at two low speeds for steering "
            "response identification. Preparation only."
        ),
        steps=tuple(steps),
        dt_s=dt_s,
        stop_conditions=_stop_conditions(),
        provenance=dict(provenance or {}),
        notes=(
            "Requires an authorized production run in an approved open area.",
            "Steer is the only override; throttle/brake and all safety gates are "
            "the existing production laws.",
            "Reverse is not scheduled because its steering sign is unverified.",
        ),
    )
    spec.validate()
    return spec


def build_spec_from_analysis(
    analysis_report: Mapping[str, Any],
    *,
    spec_id: str = "cap16-02-03-02a03a-from-analysis",
    dt_s: float = 0.05,
    max_steps: int = 12,
) -> SteeringExperimentSpec:
    """Target the analyzer's UNKNOWN coverage cells with a bounded schedule.

    The only information taken from the report is the set of uncovered
    ``(speed_bin, steer_bin)`` cells. If the report has no coverage data, the
    default schedule is returned. No analysis value is used as a measurement.
    """

    coverage = _deep(analysis_report, "analysis", "coverage")
    unknown_cells = []
    if isinstance(coverage, Mapping) and isinstance(
        coverage.get("unknown_cells"), list
    ):
        unknown_cells = coverage["unknown_cells"]
    if not unknown_cells:
        return build_default_spec(dt_s=dt_s, provenance={"source": "default"})
    steer_targets: list[float] = []
    speed_targets: list[float] = []
    for cell in unknown_cells:
        steer_target = _steer_label_representative(cell.get("steer_bin"))
        speed_target = _speed_label_representative(cell.get("speed_bin"))
        if steer_target is not None:
            for signed in (steer_target, -steer_target):
                if signed not in steer_targets:
                    steer_targets.append(signed)
        if speed_target is not None and speed_target not in speed_targets:
            speed_targets.append(speed_target)
    if not steer_targets:
        steer_targets = list(_STEER_LEVELS_DEFAULT)
    if not speed_targets:
        speed_targets = list(_SPEED_LEVELS_DEFAULT)
    steps: list[ExperimentStep] = []
    total_time = 0.0
    total_distance = 0.0
    limit = min(max_steps, MAX_STEPS)
    for speed_index, speed in enumerate(speed_targets):
        for steer_index, steer in enumerate(steer_targets):
            if len(steps) >= limit:
                break
            step_distance = min(MAX_STEP_DISTANCE_M, max(0.3, speed * 2.0))
            if (
                total_time + 2.0 > MAX_TOTAL_SIM_SECONDS + 1e-9
                or total_distance + step_distance > MAX_TOTAL_DISTANCE_M + 1e-9
            ):
                break
            steps.append(
                ExperimentStep(
                    step_id=f"v{speed_index}_s{steer_index}",
                    steer=steer,
                    speed_cap_mps=min(speed, MAX_SPEED_CAP_MPS),
                    max_sim_seconds=2.0,
                    max_distance_m=step_distance,
                )
            )
            total_time += 2.0
            total_distance += step_distance
    spec = SteeringExperimentSpec(
        spec_id=spec_id,
        description=(
            "Bounded schedule targeting analyzer UNKNOWN coverage cells. "
            "Preparation only."
        ),
        steps=tuple(steps),
        dt_s=dt_s,
        stop_conditions=_stop_conditions(),
        provenance={
            "source": "steering_response_analysis report",
            "analysis_schema": analysis_report.get("schema"),
            "analysis_status": _deep(analysis_report, "conclusions", "status"),
            "targeted_unknown_cells": unknown_cells[: max_steps * 2],
        },
        notes=(
            "Coverage gaps define which cells to probe; they are not measurements.",
            "Requires an authorized production run in an approved open area.",
        ),
    )
    spec.validate()
    return spec


def _deep(value: Any, *keys: str) -> Any:
    current = value
    for key in keys:
        if not isinstance(current, Mapping):
            return None
        current = current.get(key)
    return current


def _representative(label: Any, bins: Sequence[tuple[str, float, float]]) -> Optional[float]:
    if not isinstance(label, str):
        return None
    for name, low, high in bins:
        if name == label:
            if not math.isfinite(high):
                return min(low + 0.1, max(low, 0.0))
            return round((low + high) / 2.0, 6)
    return None


def _steer_label_representative(label: Any) -> Optional[float]:
    from vln.carla.steering_response_analysis import STEER_BINS

    value = _representative(label, STEER_BINS)
    if value is None:
        return None
    return max(-STEER_COMMAND_LIMIT, min(STEER_COMMAND_LIMIT, value))


def _speed_label_representative(label: Any) -> Optional[float]:
    from vln.carla.steering_response_analysis import SPEED_BINS

    value = _representative(label, SPEED_BINS)
    if value is None:
        return None
    return max(0.05, min(MAX_SPEED_CAP_MPS, value))


# ---------------------------------------------------------------------------
# Load / write
# ---------------------------------------------------------------------------


def _reject_unknown_fields(payload: Mapping, allowed: frozenset, name: str) -> None:
    unknown = sorted(set(payload) - set(allowed))
    if unknown:
        raise ExperimentError(f"{name} has unknown fields: {unknown}")


def _validate_hard_limits(payload: Mapping) -> None:
    limits = payload.get("hard_limits")
    if not isinstance(limits, Mapping):
        raise ExperimentError("hard_limits is required in a specification file")
    unknown = sorted(set(limits) - set(HARD_LIMITS))
    missing = sorted(set(HARD_LIMITS) - set(limits))
    if unknown or missing:
        raise ExperimentError(
            f"hard_limits mismatch (missing={missing}, unknown={unknown})"
        )
    for key, expected in HARD_LIMITS.items():
        value = limits[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ExperimentError(f"hard_limits.{key} must be a number")
        if abs(float(value) - float(expected)) > 1e-9:
            raise ExperimentError(
                f"hard_limits.{key}={value} does not match the production "
                f"limit {expected}"
            )


def _validate_execution_flags(payload: Mapping) -> None:
    execution = payload.get("execution")
    if execution is None:
        return
    if not isinstance(execution, Mapping):
        raise ExperimentError("execution must be an object")
    for key in (
        "auto_execute",
        "executed",
        "creates_session",
        "creates_permit",
        "moves_vehicle",
    ):
        if execution.get(key) is not False:
            raise ExperimentError(
                f"execution.{key} must be false in a preparation-only file"
            )


def _validate_totals(payload: Mapping, spec: SteeringExperimentSpec) -> None:
    totals = payload.get("totals")
    if totals is None:
        return
    if not isinstance(totals, Mapping):
        raise ExperimentError("totals must be an object")
    expected = spec.to_metadata()["totals"]
    for key, expected_value in expected.items():
        if key not in totals:
            raise ExperimentError(f"totals missing field {key!r}")
        value = totals[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ExperimentError(f"totals.{key} must be a number")
        if abs(float(value) - float(expected_value)) > 1e-6:
            raise ExperimentError(
                f"totals.{key}={value} does not match the schedule "
                f"({expected_value})"
            )


def load_spec(path: Any) -> SteeringExperimentSpec:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(payload, Mapping):
        raise ExperimentError("experiment spec must be a JSON object")
    _reject_unknown_fields(payload, _SPEC_FIELDS, "experiment spec")
    if payload.get("schema") != EXPERIMENT_SCHEMA:
        raise ExperimentError(
            f"unexpected experiment schema {payload.get('schema')!r}"
        )
    _validate_hard_limits(payload)
    _validate_execution_flags(payload)
    steps = payload.get("steps")
    if not isinstance(steps, list):
        raise ExperimentError("steps must be a list")
    parsed_steps = []
    for index, item in enumerate(steps):
        if not isinstance(item, Mapping):
            raise ExperimentError(f"step {index} must be an object")
        _reject_unknown_fields(item, _STEP_FIELDS, f"step {index}")
        if item.get("reverse") is True:
            raise ExperimentError(
                f"step {index} requests reverse, which is unverified; fail closed"
            )
        parsed_steps.append(
            ExperimentStep(
                step_id=str(item.get("step_id", "")),
                steer=_finite(item.get("steer"), f"step{index}.steer"),
                speed_cap_mps=_finite(
                    item.get("speed_cap_mps"), f"step{index}.speed_cap_mps"
                ),
                max_sim_seconds=_finite(
                    item.get("max_sim_seconds"), f"step{index}.max_sim_seconds"
                ),
                max_distance_m=_finite(
                    item.get("max_distance_m"), f"step{index}.max_distance_m"
                ),
            )
        )
    notes = payload.get("notes") or ()
    if not isinstance(notes, (list, tuple)) or not all(
        isinstance(item, str) for item in notes
    ):
        raise ExperimentError("notes must be a list of strings")
    spec = SteeringExperimentSpec(
        spec_id=str(payload.get("spec_id", "")),
        description=str(payload.get("description", "")),
        steps=tuple(parsed_steps),
        dt_s=_finite(payload.get("dt_s"), "dt_s"),
        stop_conditions=payload.get("stop_conditions") or {},
        provenance=payload.get("provenance") or {},
        notes=tuple(notes),
    )
    spec.validate()
    _validate_totals(payload, spec)
    return spec


def write_spec(spec: SteeringExperimentSpec, path: Any) -> dict:
    spec.validate()
    payload = spec.to_metadata()
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(payload, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return payload


def validate_spec(spec: SteeringExperimentSpec) -> None:
    spec.validate()


# ---------------------------------------------------------------------------
# Production readiness
# ---------------------------------------------------------------------------


def assess_production_readiness() -> dict:
    """Report whether the current production chain can run the schedule.

    The assessment is based on the checked-in handler source: both drive loops
    derive ``steer`` from a closed-loop law and neither consumes a pre-declared
    schedule. The Kernel permit context is opaque, but no handler reads a
    schedule from it. Therefore the production chain cannot execute a bounded
    open-loop steer schedule today without an explicit, authorization-gated
    change.
    """

    return {
        "schema": READINESS_SCHEMA,
        "can_execute_bounded_open_loop_schedule": False,
        "can_produce_observational_steer_variation": True,
        "controlled_experiment_capability": False,
        "status": "MISSING_PRODUCTION_CAPABILITY",
        "assessment": {
            "observational": (
                "Both production laws output a bounded, continuous steer value "
                "driven by heading/lateral/curvature error, so real runs already "
                "produce left/right and multi-speed samples. The analyzer can "
                "describe that variation."
            ),
            "controlled": (
                "Neither law accepts an independent, pre-declared steer schedule, "
                "so a systematic step/sweep at fixed speed cannot be commanded "
                "without the missing entry point below."
            ),
            "command_ranges_from_source": {
                "alignment_steer": (
                    f"clamp({ALIGNMENT_HEADING_GAIN} * heading_error, "
                    f"-{ALIGNMENT_STEER_CLAMP}, +{ALIGNMENT_STEER_CLAMP})"
                ),
                "alignment_forward_speed_cap_mps": ALIGNMENT_FORWARD_SPEED_CAP_MPS,
                "alignment_reverse_speed_cap_mps": ALIGNMENT_REVERSE_SPEED_CAP_MPS,
                "entry_steer": (
                    "clamp(curvature_steer - cross_gain*lateral + "
                    "heading_gain*heading_error, -STEER_COMMAND_LIMIT, "
                    "+STEER_COMMAND_LIMIT)"
                ),
                "entry_speed_cap_mps": MAX_SPEED_CAP_MPS,
                "steer_command_limit": STEER_COMMAND_LIMIT,
            },
        },
        "existing_production_chain": {
            "entry_handler": {
                "file": "scripts/carla_cap07b04_entry.py",
                "function": "_drive_entry_segment",
                "steer_source": "vln.carla.entry_control.entry_segment_command",
                "closed_loop": True,
                "accepts_steer_schedule": False,
                "reuses_speed_law": True,
                "gates": [
                    "collision",
                    "route_deviation",
                    "obstacle_clearance",
                    "entry_corridor",
                    "bay_boundary_prediction",
                    "safety_ray_or_floor",
                ],
                "telemetry": "steering_telemetry.safe_step_telemetry",
            },
            "alignment_handler": {
                "file": "scripts/carla_cap07b03_align.py",
                "function": "_drive_alignment_phase",
                "steer_source": "vln.carla.alignment_control.alignment_phase_command",
                "closed_loop": True,
                "accepts_steer_schedule": False,
                "reuses_speed_law": True,
                "gates": [
                    "allowed_region",
                    "reference_outside_bay",
                    "boundary_clearance",
                    "obstacle_clearance",
                ],
                "telemetry": "steering_telemetry.safe_step_telemetry",
            },
            "kernel_bridge": {
                "file": "src/vln/carla/kernel_bridge.py",
                "capability": "parking.move",
                "permit": "single-use, target-matched (x, y, heading)",
                "permit_context": "opaque to the bridge; handlers do not read a schedule",
                "hmac_token": True,
            },
        },
        "missing_capabilities": [
            {
                "id": "handler.steer_schedule_input",
                "description": (
                    "A production drive loop that accepts a validated "
                    "SteeringSchedule and overrides only the steer term."
                ),
                "why_blocking": (
                    "Both current loops compute steer from a closed-loop law; "
                    "there is no parameter or permit-context field they read."
                ),
            },
            {
                "id": "intent.execution_mode",
                "description": (
                    "An explicit, whitelisted execution mode for the "
                    "steering-response experiment."
                ),
                "why_blocking": (
                    "parking.move carries only a target; it has no schedule or "
                    "mode field, and adding one is a contract change."
                ),
            },
            {
                "id": "authorization.experiment_gate",
                "description": (
                    "A pre-permit gate that rejects any schedule outside "
                    "HARD_LIMITS and records the experiment_id."
                ),
                "why_blocking": (
                    "No authorization gate currently validates an experiment "
                    "spec before a permit is registered."
                ),
            },
            {
                "id": "telemetry.experiment_tag",
                "description": (
                    "A per-step experiment_id/step_id tag in the existing "
                    "telemetry envelope so trials can be grouped."
                ),
                "why_blocking": (
                    "The current envelope carries no experiment identity; trial "
                    "grouping would otherwise rely on run_id only."
                ),
            },
            {
                "id": "verification.authorized_run",
                "description": (
                    "One authorized real run validating the bounded schedule "
                    "path end-to-end."
                ),
                "why_blocking": (
                    "This task forbids creating a session/permit or moving the "
                    "vehicle, so the path cannot be certified here."
                ),
            },
        ],
        "minimal_next_capability": {
            "summary": (
                "Add one authorization-gated Entry/Alignment entry point that "
                "consumes a validated SteeringExperimentSpec from the existing "
                "permit context, substitutes only the steer value, keeps the "
                "existing speed law and every gate, and tags telemetry."
            ),
            "must_reuse": [
                "existing Agent-Kernel session",
                "parking.move capability",
                "single-use permit + HMAC bridge",
                "existing production handler for CARLA control",
                "existing collision/boundary/SAFE_STOP gates",
                "existing steering_telemetry recorder",
            ],
            "must_not_add": [
                "new mission runtime",
                "new VehicleController",
                "direct apply_control outside the handler",
                "set_wheel_steer_direction",
                "changes to production safety thresholds",
            ],
        },
        "prepared_artifacts": {
            "experiment_schema": EXPERIMENT_SCHEMA,
            "schedule_component": "SteeringSchedule",
            "dry_run_planner": "plan_dry_run",
            "auto_execute": False,
        },
        "non_claims": [
            "No session, permit, HMAC token, socket or CARLA instance was created.",
            "No vehicle motion was requested.",
            "The schedule is not certified for execution until the missing "
            "authorization-gated handler entry point is added and verified.",
        ],
    }
