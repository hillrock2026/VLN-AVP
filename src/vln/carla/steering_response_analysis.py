"""Offline steering-response analysis of CAP-16-02-03-02A-02 telemetry.

This module reads existing Agent-Kernel transaction JSONL and derives the
steering response of the production Entry/Alignment loops. It never imports
``carla`` and never writes raw telemetry: every value is either copied from a
record or computed with a method string stored next to it.

Pairing is strict and comes from the recorder's
``derived_analysis_contract.pairing_convention``::

    For record k, the command was computed from command_context[k] and applied
    to command_interval[k]; the response is response_state[k].
    delta_yaw = wrap(response_state[k].yaw - command_context[k].pre_yaw).
    Do NOT pair command[k] with the yaw change from record k to record k+1.

Legacy records (the pre-recorder ``t/x/y/yaw_deg/speed`` rows) are counted,
preserved and reported as UNPAIRED_LEGACY_RECORD. They are deliberately *not*
turned into response pairs, because that would require the forbidden
consecutive-record difference.

Deliberate non-claims:

* ``delta_eff_ratio`` is a dimensionless *request fraction* against
  ``MAX_STEER_EFF``. It is not a measured physical wheel angle.
* ``wheel_steer_raw`` values stay UNKNOWN; they are counted, never used in the
  response math.
* ``yaw_implied_steer_ratio`` is a bicycle-model calculation, not a
  measurement; it is labelled MODEL.
* Reverse-motion sign consistency is NOT evaluated, because the physical
  reverse steering sign has not been measured.
* Missing time, frame or speed data is left UNKNOWN. No value is interpolated
  or reconstructed from configuration defaults.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
)

__all__ = [
    "ANALYSIS_SCHEMA",
    "PAIRING_CONVENTION",
    "DERIVATION_METHODS",
    "AnalysisConfig",
    "SAMPLE_VALID",
    "SAMPLE_PARTIAL",
    "SAMPLE_INVALID",
    "SAMPLE_UNPAIRED",
    "PHASE_BLOCKING_FLAGS",
    "PHASE_QUALIFICATION_SCHEMA",
    "qualify_motion_phases",
    "analyze_paths",
    "analyze_transactions",
    "load_transactions",
    "summarize_values",
]

ANALYSIS_SCHEMA = "vln.carla.steering_response_analysis.v1"

#: Canonical wording of the recorder contract. Every derived sample is
#: validated against the wording actually stored in the data when present.
PAIRING_CONVENTION = (
    "For record k, the command was computed from command_context[k] and applied "
    "to the tick command_interval[k]; the response is response_state[k]. "
    "delta_yaw = wrap(response_state[k].yaw - command_context[k].pre_yaw). "
    "Do NOT pair command[k] with the yaw change from record k to record k+1."
)

SAMPLE_VALID = "VALID"
SAMPLE_PARTIAL = "PARTIAL"
SAMPLE_INVALID = "INVALID"

#: Sample flags that disqualify a phase from forward steering evidence. They
#: describe missing/incomplete identity or conflicting data, not a low-but-real
#: response (stationary/near-zero-speed samples are already unusable).
PHASE_BLOCKING_FLAGS = frozenset(
    {
        "INCOMPLETE_TRANSACTION",
        "RESPONSE_STATE_NOT_COMPLETE",
        "RESPONSE_STATE_ERRORS",
        "TRANSACTION_IDENTITY_MISMATCH",
        "DIRECTION_INCONSISTENT",
        "CONFIGURATION_HASH_MISSING",
    }
)

PHASE_QUALIFICATION_SCHEMA = "vln.carla.motion_phase_qualification.v1"
SAMPLE_UNPAIRED = "UNPAIRED"

SPEED_STATIONARY = "STATIONARY"
SPEED_NEAR_ZERO = "NEAR_ZERO"
SPEED_MOVING = "MOVING"
SPEED_UNKNOWN = "UNKNOWN"

MOTION_FORWARD = "FORWARD"
MOTION_REVERSE = "REVERSE"
MOTION_UNKNOWN = "UNKNOWN"

REGIME_STEADY = "STEADY"
REGIME_TRANSIENT = "TRANSIENT"
REGIME_UNKNOWN = "UNKNOWN"

TURN_LEFT = "LEFT"
TURN_RIGHT = "RIGHT"
TURN_STRAIGHT = "STRAIGHT"
TURN_UNKNOWN = "UNKNOWN"

#: (label, low, high) with ``low <= |steer| < high``. The upper edge is closed
#: on the last bin through ``math.inf``.
STEER_BINS: tuple[tuple[str, float, float], ...] = (
    ("0.00<=|s|<0.05", 0.0, 0.05),
    ("0.05<=|s|<0.15", 0.05, 0.15),
    ("0.15<=|s|<0.30", 0.15, 0.30),
    ("0.30<=|s|<0.50", 0.30, 0.50),
    ("0.50<=|s|<0.70", 0.50, 0.70),
    ("0.70<=|s|<=0.90", 0.70, math.inf),
)

#: (label, low, high) with ``low <= speed < high``.
SPEED_BINS: tuple[tuple[str, float, float], ...] = (
    ("0.00<=v<0.05", 0.0, 0.05),
    ("0.05<=v<0.12", 0.05, 0.12),
    ("0.12<=v<0.20", 0.12, 0.20),
    ("0.20<=v<0.35", 0.20, 0.35),
    ("0.35<=v", 0.35, math.inf),
)

#: Derived quantities, their units and the exact calculation. Copied into the
#: report so a reader never has to guess how a number was produced.
DERIVATION_METHODS: dict[str, dict[str, str]] = {
    "delta_yaw_deg": {
        "method": "wrap_deg(response_state.transform.yaw_deg - "
        "command_context.pre_yaw_deg)",
        "unit": "deg",
        "source": "steering_telemetry response_state / command_context",
    },
    "sample_interval_s": {
        "method": "command_interval.interval_sim_seconds (measured; no fallback)",
        "unit": "s",
        "source": "steering_telemetry command_interval",
    },
    "yaw_rate_rad_s": {
        "method": "delta_yaw_rad / sample_interval_s",
        "unit": "rad/s",
        "source": "derived from delta_yaw_deg and sample_interval_s",
    },
    "speed_horizontal_pre_mps": {
        "method": "command_context.pre_speed_mps (recorded horizontal_xy_mps)",
        "unit": "m/s",
        "source": "steering_telemetry command_context",
    },
    "speed_horizontal_post_mps": {
        "method": "response_state.speed_horizontal_mps = hypot(vx, vy)",
        "unit": "m/s",
        "source": "steering_telemetry response_state",
    },
    "curvature_1_per_m": {
        "method": "yaw_rate_rad_s / speed_horizontal_post_mps",
        "unit": "1/m",
        "source": "derived; post speed preferred, pre speed labelled fallback",
    },
    "lateral_acceleration_mps2": {
        "method": "speed_horizontal_post_mps * yaw_rate_rad_s",
        "unit": "m/s^2",
        "source": "derived",
    },
    "delta_eff_rad": {
        "method": "wrap_rad(post_yaw_rad - pre_yaw_rad); equals delta_yaw_rad",
        "unit": "rad",
        "source": "derived",
    },
    "delta_eff_ratio": {
        "method": "abs(delta_eff_rad) / (MAX_STEER_EFF * abs(steer_command)); "
        "request fraction, NOT a physical wheel angle",
        "unit": "dimensionless",
        "source": "derived; MAX_STEER_EFF="
        + f"{math.degrees(MAX_STEER_EFF):.3f} deg",
    },
    "yaw_implied_steer_ratio": {
        "method": "atan(WHEELBASE * curvature_1_per_m) / MAX_STEER_EFF (MODEL)",
        "unit": "dimensionless",
        "source": f"bicycle model; WHEELBASE={WHEELBASE:.3f} m",
    },
}

NON_CLAIMS: tuple[str, ...] = (
    "delta_eff_ratio is a command-request fraction, not a measured physical "
    "front-wheel angle.",
    "wheel_steer_raw probes are counted but never used in response math; their "
    "unit and physical wheel binding remain UNKNOWN.",
    "yaw_implied_steer_ratio is a bicycle-model value, not a measurement.",
    "Reverse-motion steering/heading sign consistency is not evaluated.",
    "Missing interval time, frames or speed stay UNKNOWN; nothing is "
    "interpolated or reconstructed from configuration defaults.",
    "Legacy records without the telemetry envelope are not paired, because the "
    "pairing convention forbids reconstructing the response from consecutive "
    "yaw samples.",
    "Raw angular velocity is CARLA deg/s; yaw_rate_rad_s is derived from "
    "wrapped delta yaw and the measured sample interval, never from the raw "
    "angular-velocity vector.",
)


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class AnalysisConfig:
    """Thresholds for validity classification. Values are explicit in output."""

    stationary_speed_mps: float = 0.02
    near_zero_speed_mps: float = 0.10
    steer_zero_tol: float = 0.01
    yaw_zero_tol_deg: float = 0.01
    steady_steer_tol: float = 0.02
    max_yaw_step_deg: float = 45.0
    expected_frame_step: int = 1
    max_plausible_yaw_rate_factor: float = 4.0
    max_plausible_yaw_rate_floor_rad_s: float = 0.6
    min_trial_samples: int = 2
    include_samples: bool = True

    def __post_init__(self) -> None:
        for name in (
            "stationary_speed_mps",
            "near_zero_speed_mps",
            "steer_zero_tol",
            "yaw_zero_tol_deg",
            "steady_steer_tol",
            "max_yaw_step_deg",
            "max_plausible_yaw_rate_factor",
            "max_plausible_yaw_rate_floor_rad_s",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be a finite non-negative number")
        if self.near_zero_speed_mps < self.stationary_speed_mps:
            raise ValueError("near_zero_speed_mps must be >= stationary_speed_mps")
        if self.expected_frame_step < 1:
            raise ValueError("expected_frame_step must be >= 1")
        if self.min_trial_samples < 1:
            raise ValueError("min_trial_samples must be >= 1")

    def to_metadata(self) -> dict:
        return {
            "stationary_speed_mps": self.stationary_speed_mps,
            "near_zero_speed_mps": self.near_zero_speed_mps,
            "steer_zero_tol": self.steer_zero_tol,
            "yaw_zero_tol_deg": self.yaw_zero_tol_deg,
            "steady_steer_tol": self.steady_steer_tol,
            "max_yaw_step_deg": self.max_yaw_step_deg,
            "expected_frame_step": self.expected_frame_step,
            "max_plausible_yaw_rate_factor": self.max_plausible_yaw_rate_factor,
            "max_plausible_yaw_rate_floor_rad_s": (
                self.max_plausible_yaw_rate_floor_rad_s
            ),
            "min_trial_samples": self.min_trial_samples,
            "quantile_method": "linear interpolation (type 7)",
            "stdev_method": "sample (n-1)",
            "speed_class_definition": (
                "STATIONARY if max(pre,post) < stationary; NEAR_ZERO if "
                "max(pre,post) < near_zero; else MOVING"
            ),
        }


# ---------------------------------------------------------------------------
# Small numeric helpers
# ---------------------------------------------------------------------------


def _num(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _int(value: Any) -> Optional[int]:
    number = _num(value)
    if number is None or not number.is_integer():
        return None
    return int(number)


def _deep(value: Any, *keys: str) -> Any:
    current = value
    for key in keys:
        if not isinstance(current, Mapping):
            return None
        current = current.get(key)
    return current


def _mapping(value: Any) -> Optional[Mapping[str, Any]]:
    return value if isinstance(value, Mapping) else None


def _r(value: Optional[float], digits: int = 9) -> Optional[float]:
    return None if value is None else round(value, digits)


def wrap_deg(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def wrap_rad(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def quantile(sorted_values: Sequence[float], q: float) -> Optional[float]:
    """Type-7 (linear interpolation) quantile of an already sorted sequence."""

    if not sorted_values:
        return None
    if q <= 0.0:
        return float(sorted_values[0])
    if q >= 1.0:
        return float(sorted_values[-1])
    position = (len(sorted_values) - 1) * q
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return float(sorted_values[lower])
    fraction = position - lower
    return float(
        sorted_values[lower]
        + (sorted_values[upper] - sorted_values[lower]) * fraction
    )


def summarize_values(values: Iterable[Optional[float]]) -> dict:
    """Summarize finite values with explicit method metadata."""

    finite = sorted(
        float(value)
        for value in values
        if value is not None and math.isfinite(float(value))
    )
    count = len(finite)
    if count == 0:
        return {
            "count": 0,
            "min": None,
            "max": None,
            "mean": None,
            "median": None,
            "p10": None,
            "p25": None,
            "p75": None,
            "p90": None,
            "iqr": None,
            "mad": None,
            "stdev_sample": None,
            "method": {
                "quantile": "linear interpolation (type 7)",
                "stdev": "sample (n-1)",
            },
        }
    mean = sum(finite) / count
    median = quantile(finite, 0.5)
    p25 = quantile(finite, 0.25)
    p75 = quantile(finite, 0.75)
    stdev = None
    if count > 1:
        variance = sum((value - mean) ** 2 for value in finite) / (count - 1)
        stdev = math.sqrt(variance)
    mad = None
    if median is not None:
        mad = quantile(sorted(abs(value - median) for value in finite), 0.5)
    return {
        "count": count,
        "min": _r(finite[0]),
        "max": _r(finite[-1]),
        "mean": _r(mean),
        "median": _r(median),
        "p10": _r(quantile(finite, 0.10)),
        "p25": _r(p25),
        "p75": _r(p75),
        "p90": _r(quantile(finite, 0.90)),
        "iqr": _r(None if p25 is None or p75 is None else p75 - p25),
        "mad": _r(mad),
        "stdev_sample": _r(stdev),
        "method": {
            "quantile": "linear interpolation (type 7)",
            "stdev": "sample (n-1)",
        },
    }


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------


def _iter_files(paths: Iterable[Path]) -> tuple[list[Path], list[Path]]:
    """Expand files/directories into transaction files and skipped files."""

    files: list[Path] = []
    skipped: list[Path] = []
    for path in paths:
        resolved = Path(path)
        if resolved.is_dir():
            found = sorted(resolved.rglob("kernel_bridge_transactions.jsonl"))
            files.extend(found)
        elif resolved.is_file():
            files.append(resolved)
        else:
            skipped.append(resolved)
    deduped = sorted(dict.fromkeys(files))
    return deduped, skipped


def load_transactions(paths: Iterable[Any]) -> dict:
    """Read JSONL transaction files without interpreting the schema.

    A malformed line is recorded in ``parse_errors`` and skipped; it is never
    repaired. ``transactions`` preserves file order and line order.
    """

    files, skipped = _iter_files(Path(path) for path in paths)
    transactions: list[dict] = []
    parse_errors: list[dict] = []
    line_counts: dict[str, int] = {}
    for path in files:
        try:
            text = path.read_text(encoding="utf-8")
        except OSError as error:
            parse_errors.append(
                {"file": str(path), "line": None, "error": str(error)}
            )
            continue
        count = 0
        for line_number, line in enumerate(text.splitlines(), start=1):
            if not line.strip():
                continue
            count += 1
            try:
                payload = json.loads(line)
            except json.JSONDecodeError as error:
                parse_errors.append(
                    {
                        "file": str(path),
                        "line": line_number,
                        "error": f"json: {error}",
                    }
                )
                continue
            if not isinstance(payload, dict):
                parse_errors.append(
                    {
                        "file": str(path),
                        "line": line_number,
                        "error": "line is not a JSON object",
                    }
                )
                continue
            transactions.append(payload)
        line_counts[str(path)] = count
    return {
        "files": [str(path) for path in files],
        "skipped_paths": [str(path) for path in skipped],
        "line_counts": line_counts,
        "transactions": transactions,
        "parse_errors": parse_errors,
    }


# ---------------------------------------------------------------------------
# Per-transaction provenance
# ---------------------------------------------------------------------------


def _transaction_provenance(transaction: Mapping[str, Any]) -> dict:
    vehicle = _mapping(transaction.get("vehicle"))
    telemetry = _mapping(_deep(vehicle, "steering_telemetry"))
    configuration = _mapping(_deep(telemetry, "configuration"))
    derived_contract = _mapping(_deep(telemetry, "derived_analysis_contract"))
    return {
        "transaction_index": _int(transaction.get("index")),
        "request_id": transaction.get("request_id"),
        "intent_id": transaction.get("intent_id"),
        "session_id": transaction.get("session_id"),
        "context_revision": _int(transaction.get("context_revision")),
        "received_utc": transaction.get("received_utc"),
        "status": transaction.get("status"),
        "reason": transaction.get("reason"),
        "run_id": _deep(telemetry, "run_id"),
        "configuration_hash": _deep(telemetry, "configuration_hash"),
        "configuration_present": configuration is not None,
        "configuration": configuration,
        "telemetry_schema_version": _deep(telemetry, "schema_version"),
        "telemetry_missing_fields": _deep(telemetry, "missing_fields"),
        "derived_analysis_contract": derived_contract,
        "pairing_convention": _deep(derived_contract, "pairing_convention"),
        "record_timing_contract": _mapping(
            _deep(telemetry, "record_timing_contract")
        ),
        "target_node_id": _deep(vehicle, "target_node_id")
        or _deep(vehicle, "target", "node_id"),
        "handler_finished": transaction.get("handler_finished"),
        "vehicle_present": vehicle is not None,
    }


def _provenance_key(provenance: Mapping[str, Any], fallback: int) -> str:
    index = provenance.get("transaction_index")
    request_id = provenance.get("request_id")
    if index is not None:
        label = f"tx{index:04d}"
    else:
        label = f"tx#{fallback}"
    if isinstance(request_id, str) and request_id:
        return f"{label}:{request_id}"
    return label


# ---------------------------------------------------------------------------
# Derived value envelope
# ---------------------------------------------------------------------------


def _derived(
    value: Optional[float], unit: str, method: str, source: str
) -> dict:
    return {
        "value": _r(value),
        "unit": unit,
        "method": method,
        "source": source,
        "status": "UNKNOWN" if value is None else "DERIVED",
    }


def _null_derived(key: str) -> dict:
    meta = DERIVATION_METHODS[key]
    return {
        "value": None,
        "unit": meta["unit"],
        "method": meta["method"],
        "source": meta["source"],
        "status": "UNKNOWN",
    }


# ---------------------------------------------------------------------------
# Pairing and derivation
# ---------------------------------------------------------------------------


def _speed_class(pre: Optional[float], post: Optional[float], config: AnalysisConfig) -> str:
    available = [value for value in (pre, post) if value is not None]
    if not available:
        return SPEED_UNKNOWN
    magnitude = max(available)
    if magnitude < config.stationary_speed_mps:
        return SPEED_STATIONARY
    if magnitude < config.near_zero_speed_mps:
        return SPEED_NEAR_ZERO
    return SPEED_MOVING


def _turn_direction(steer: Optional[float], config: AnalysisConfig) -> str:
    if steer is None:
        return TURN_UNKNOWN
    if steer > config.steer_zero_tol:
        return TURN_LEFT
    if steer < -config.steer_zero_tol:
        return TURN_RIGHT
    return TURN_STRAIGHT


def _yaw_direction(delta_yaw_deg: Optional[float], config: AnalysisConfig) -> str:
    if delta_yaw_deg is None:
        return TURN_UNKNOWN
    if delta_yaw_deg > config.yaw_zero_tol_deg:
        return "POSITIVE"
    if delta_yaw_deg < -config.yaw_zero_tol_deg:
        return "NEGATIVE"
    return "NEUTRAL"


def _motion_direction(command: Mapping[str, Any], readback: Mapping[str, Any]) -> str:
    reverse = _deep(command, "reverse")
    if reverse is None:
        reverse = _deep(readback, "reverse")
    if reverse is True:
        return MOTION_REVERSE
    if reverse is False:
        return MOTION_FORWARD
    return MOTION_UNKNOWN


def _steer_reference(
    command: Mapping[str, Any], readback: Mapping[str, Any]
) -> tuple[Optional[float], str, Optional[float], Optional[float]]:
    """Return (reference steer, source, command steer, applied steer)."""

    command_steer = _num(_deep(command, "steer"))
    applied_steer = _num(_deep(readback, "steer"))
    if command_steer is not None:
        return command_steer, "record.command.steer", command_steer, applied_steer
    if applied_steer is not None:
        return (
            applied_steer,
            "control_state_readback.steer",
            None,
            applied_steer,
        )
    return None, "missing", None, None


#: Fields an experiment-tagged step must carry. Missing values stay UNKNOWN and
#: are reported; nothing is injected.
EXPERIMENT_REQUIRED_TAGS = (
    "experiment_id",
    "step_id",
    "schedule_digest",
    "experiment_spec_digest",
    "vehicle_configuration_hash",
    "session_id",
)


def _experiment_block(
    experiment: Optional[Mapping[str, Any]],
    provenance: Mapping[str, Any],
    flags: list[str],
) -> dict:
    if experiment is None:
        return {
            "present": False,
            "tag_status": "ABSENT",
            "used_in_grouping": False,
            "step_completion": None,
            "experiment_id": None,
            "step_id": None,
            "schedule_digest": None,
            "experiment_spec_digest": None,
            "vehicle_configuration_hash": None,
            "session_id": None,
            "intent_id": None,
            "request_id": None,
            "binding_digest": None,
            "authority": None,
        }
    block = {
        "present": True,
        "tag_status": experiment.get("tag_status"),
        "used_in_grouping": True,
    }
    for key in (
        "experiment_id",
        "step_id",
        "schedule_digest",
        "experiment_spec_digest",
        "vehicle_configuration_hash",
        "session_id",
        "intent_id",
        "request_id",
        "binding_digest",
        "authority",
    ):
        value = experiment.get(key)
        block[key] = value if isinstance(value, str) else None
    missing = [
        key
        for key in EXPERIMENT_REQUIRED_TAGS
        if not isinstance(block[key], str) or not block[key].strip()
    ]
    if missing or block["tag_status"] != "COMPLETE":
        flags.append("EXPERIMENT_TAG_INCOMPLETE")
    block["missing_tags"] = missing
    incomplete_ids = provenance.get("incomplete_experiment_step_ids")
    observed_ids = provenance.get("observed_experiment_step_ids")
    step_completion: Optional[str] = None
    if isinstance(incomplete_ids, (list, tuple)):
        step_id = block.get("step_id")
        step_completion = (
            "PARTIAL"
            if isinstance(step_id, str) and step_id in incomplete_ids
            else "COMPLETE"
        )
    elif isinstance(observed_ids, (list, tuple)):
        step_id = block.get("step_id")
        if isinstance(step_id, str) and step_id in observed_ids:
            step_completion = "COMPLETE"
    block["step_completion"] = step_completion
    recorded_hash = block["vehicle_configuration_hash"]
    transaction_hash = provenance.get("configuration_hash")
    if (
        isinstance(recorded_hash, str)
        and isinstance(transaction_hash, str)
        and recorded_hash != transaction_hash
    ):
        flags.append("EXPERIMENT_CONFIG_HASH_MISMATCH")
        block["configuration_hash_mismatch"] = True
    else:
        block["configuration_hash_mismatch"] = False
    return block


def _observe_transaction(
    block: Optional[Mapping[str, Any]], provenance: Mapping[str, Any]
) -> dict:
    """Compare a record's production transaction block with its transaction.

    A record must never carry a different request/session identity than the
    transaction that encloses it. Missing expected or observed values stay
    ``PARTIAL`` (unverified), never ``CONSISTENT``.
    """

    if not isinstance(block, Mapping):
        return {
            "present": False,
            "status": "ABSENT",
            "schema": None,
            "request_id": None,
            "intent_id": None,
            "session_id": None,
            "stage": None,
            "run_id": None,
            "vehicle_actor_id": None,
            "context_revision": None,
            "direction": None,
            "round_index": None,
            "captured_utc": None,
            "mismatched_fields": [],
            "checked_fields": [],
        }
    mismatched: list[str] = []
    checked: list[str] = []
    for field in ("request_id", "intent_id", "session_id"):
        expected = provenance.get(field)
        observed = block.get(field)
        if (
            isinstance(expected, str)
            and expected.strip()
            and isinstance(observed, str)
            and observed.strip()
        ):
            checked.append(field)
            if expected != observed:
                mismatched.append(field)
    expected_revision = provenance.get("context_revision")
    observed_revision = block.get("context_revision")
    if (
        isinstance(expected_revision, int)
        and not isinstance(expected_revision, bool)
        and expected_revision >= 0
        and isinstance(observed_revision, int)
        and not isinstance(observed_revision, bool)
    ):
        checked.append("context_revision")
        if expected_revision != observed_revision:
            mismatched.append("context_revision")
    if mismatched:
        status = "MISMATCH"
    elif checked:
        status = "CONSISTENT"
    else:
        status = "PARTIAL"
    return {
        "present": True,
        "status": status,
        "schema": block.get("schema"),
        "request_id": block.get("request_id"),
        "intent_id": block.get("intent_id"),
        "session_id": block.get("session_id"),
        "stage": block.get("stage"),
        "run_id": block.get("run_id"),
        "vehicle_actor_id": block.get("vehicle_actor_id"),
        "context_revision": block.get("context_revision"),
        "direction": block.get("direction"),
        "round_index": block.get("round_index"),
        "captured_utc": block.get("captured_utc"),
        "mismatched_fields": mismatched,
        "checked_fields": checked,
    }


def _build_sample(
    record: Mapping[str, Any],
    *,
    provenance: Mapping[str, Any],
    transaction_label: str,
    record_index: int,
    config: AnalysisConfig,
) -> dict:
    context = _mapping(record.get("command_context"))
    interval = _mapping(record.get("command_interval"))
    response = _mapping(record.get("response_state"))
    command = _mapping(record.get("command")) or {}
    readback = _mapping(record.get("control_state_readback")) or {}

    reasons: list[str] = []
    flags: list[str] = []

    transaction_observation = _observe_transaction(
        _mapping(record.get("transaction")), provenance
    )
    if transaction_observation["status"] == "MISMATCH":
        flags.append("TRANSACTION_IDENTITY_MISMATCH")

    pre_yaw = _num(_deep(context, "pre_yaw_deg"))
    post_yaw = _num(_deep(response, "transform", "yaw_deg"))
    pre_speed = _num(_deep(context, "pre_speed_mps"))
    post_speed = _num(_deep(response, "speed_horizontal_mps"))
    pre_frame = _int(_deep(context, "pre_frame"))
    start_frame = _int(_deep(interval, "interval_start_frame"))
    end_frame = _int(_deep(interval, "interval_end_frame"))
    dt = _num(_deep(interval, "interval_sim_seconds"))
    start_sim = _num(_deep(interval, "interval_start_sim_time_s"))
    end_sim = _num(_deep(interval, "interval_end_sim_time_s"))

    steer, steer_source, command_steer, applied_steer = _steer_reference(
        command, readback
    )
    motion = _motion_direction(command, readback)

    # --- validity reasons (blockers) and flags (non-blocking anomalies) ---
    if pre_yaw is None:
        reasons.append("PRE_YAW_MISSING")
    if post_yaw is None:
        reasons.append("POST_YAW_MISSING")
    if pre_frame is None and start_frame is None:
        flags.append("PRE_FRAME_MISSING")
    if end_frame is None:
        flags.append("POST_FRAME_MISSING")
    if start_sim is None or end_sim is None:
        flags.append("INTERVAL_ENDPOINT_TIME_MISSING")
    if dt is None:
        reasons.append("INTERVAL_SIM_TIME_MISSING")
    elif dt <= 0.0:
        reasons.append("NON_POSITIVE_INTERVAL")
    if pre_speed is None and post_speed is None:
        flags.append("SPEED_MISSING")
    if steer is None:
        reasons.append("STEER_COMMAND_MISSING")
    if not provenance.get("configuration_hash"):
        flags.append("CONFIGURATION_HASH_MISSING")
    if provenance.get("handler_finished") is False or provenance.get("status") not in (
        None,
        "completed",
    ):
        flags.append("INCOMPLETE_TRANSACTION")
    response_status = _deep(response, "status")
    if isinstance(response_status, str) and response_status != "COMPLETE":
        flags.append("RESPONSE_STATE_NOT_COMPLETE")
    response_errors = _deep(response, "errors")
    if isinstance(response_errors, list) and response_errors:
        flags.append("RESPONSE_STATE_ERRORS")
    if _deep(context, "pre_speed_definition") not in (None, "horizontal_xy_mps"):
        flags.append("SPEED_DEFINITION_UNEXPECTED")

    # --- frame continuity -------------------------------------------------
    frame_gap = None
    if start_frame is not None and end_frame is not None:
        frame_gap = end_frame - start_frame
        if frame_gap <= 0:
            reasons.append("FRAME_NON_MONOTONIC")
        elif frame_gap > config.expected_frame_step:
            flags.append("FRAME_GAP")
    frame_ok = frame_gap is None or frame_gap >= 1

    # --- derived values ---------------------------------------------------
    delta_yaw_deg = None
    if pre_yaw is not None and post_yaw is not None:
        delta_yaw_deg = wrap_deg(post_yaw - pre_yaw)
    delta_yaw_rad = (
        None if delta_yaw_deg is None else math.radians(delta_yaw_deg)
    )

    yaw_rate = None
    if delta_yaw_rad is not None and dt is not None and dt > 0.0:
        yaw_rate = delta_yaw_rad / dt

    speed_for_curvature = post_speed if post_speed is not None else pre_speed
    curvature_speed_source = (
        "response_state.speed_horizontal_mps"
        if post_speed is not None
        else "command_context.pre_speed_mps (post unavailable)"
    )
    curvature = None
    if (
        yaw_rate is not None
        and speed_for_curvature is not None
        and speed_for_curvature >= config.near_zero_speed_mps
    ):
        curvature = yaw_rate / speed_for_curvature

    lateral_accel = None
    if yaw_rate is not None and speed_for_curvature is not None:
        lateral_accel = speed_for_curvature * yaw_rate

    delta_eff = delta_yaw_rad
    delta_eff_ratio = None
    if delta_eff is not None and steer is not None and abs(steer) > 0.0:
        delta_eff_ratio = abs(delta_eff) / (MAX_STEER_EFF * abs(steer))

    yaw_implied_ratio = None
    if curvature is not None:
        yaw_implied_ratio = math.atan(WHEELBASE * curvature) / MAX_STEER_EFF

    # --- physical plausibility -------------------------------------------
    if delta_yaw_deg is not None and abs(delta_yaw_deg) > config.max_yaw_step_deg:
        flags.append("ABNORMAL_YAW_STEP")
    plausible_limit = None
    if speed_for_curvature is not None:
        plausible_limit = max(
            config.max_plausible_yaw_rate_floor_rad_s,
            (speed_for_curvature / WHEELBASE)
            * math.tan(MAX_STEER_EFF)
            * config.max_plausible_yaw_rate_factor,
        )
        if yaw_rate is not None and abs(yaw_rate) > plausible_limit:
            flags.append("IMPLAUSIBLE_YAW_RATE")

    # --- sign / direction consistency ------------------------------------
    speed_class = _speed_class(pre_speed, post_speed, config)
    turn = _turn_direction(steer, config)
    yaw_direction = _yaw_direction(delta_yaw_deg, config)
    direction_consistency = "NOT_EVALUATED"
    if motion == MOTION_REVERSE:
        direction_consistency = "NOT_EVALUATED_REVERSE"
    elif (
        motion == MOTION_FORWARD
        and turn in (TURN_LEFT, TURN_RIGHT)
        and yaw_direction in ("POSITIVE", "NEGATIVE")
    ):
        expected = "POSITIVE" if turn == TURN_LEFT else "NEGATIVE"
        if expected == yaw_direction:
            direction_consistency = "CONSISTENT"
        else:
            direction_consistency = "INCONSISTENT"
            flags.append("DIRECTION_INCONSISTENT")
    elif turn == TURN_STRAIGHT or yaw_direction == "NEUTRAL":
        direction_consistency = "NOT_APPLICABLE"

    if (
        command_steer is not None
        and applied_steer is not None
        and abs(command_steer) > config.steer_zero_tol
        and abs(applied_steer) > config.steer_zero_tol
        and (command_steer > 0.0) != (applied_steer > 0.0)
    ):
        flags.append("STEER_READBACK_MISMATCH")

    if speed_class == SPEED_STATIONARY:
        flags.append("VEHICLE_STATIONARY")
    elif speed_class == SPEED_NEAR_ZERO:
        flags.append("NEAR_ZERO_SPEED")

    # --- usability --------------------------------------------------------
    usable = {
        "delta_yaw": delta_yaw_deg is not None,
        "sample_interval": dt is not None and dt > 0.0,
        "yaw_rate": yaw_rate is not None,
        "curvature": curvature is not None,
        "lateral_acceleration": lateral_accel is not None
        and speed_for_curvature is not None,
        "delta_eff": delta_eff is not None,
        "delta_eff_ratio": delta_eff_ratio is not None,
        "steer_response": (
            delta_yaw_deg is not None
            and dt is not None
            and dt > 0.0
            and steer is not None
            and speed_class == SPEED_MOVING
            and frame_ok
        ),
    }
    usable["primary"] = usable["steer_response"] and "DIRECTION_INCONSISTENT" not in flags

    if not usable["delta_yaw"]:
        status = SAMPLE_INVALID
    elif reasons or not usable["steer_response"]:
        status = SAMPLE_PARTIAL
    else:
        status = SAMPLE_VALID

    values = {
        "steer_command": _derived(
            command_steer,
            "normalized VehicleControl.steer",
            "record.command.steer (controller output)",
            "control record",
        ),
        "steer_applied_readback": _derived(
            applied_steer,
            "normalized VehicleControl.steer",
            "control_state_readback.steer (submitted control, NOT wheel angle)",
            "steering_telemetry control_state_readback",
        ),
        "steer_reference": _derived(
            steer,
            "normalized VehicleControl.steer",
            f"preferred command.steer; used source={steer_source}",
            steer_source,
        ),
        "delta_yaw_deg": (
            _derived(
                delta_yaw_deg,
                "deg",
                DERIVATION_METHODS["delta_yaw_deg"]["method"],
                DERIVATION_METHODS["delta_yaw_deg"]["source"],
            )
            if delta_yaw_deg is not None
            else _null_derived("delta_yaw_deg")
        ),
        "sample_interval_s": (
            _derived(
                dt,
                "s",
                DERIVATION_METHODS["sample_interval_s"]["method"],
                DERIVATION_METHODS["sample_interval_s"]["source"],
            )
            if dt is not None
            else _null_derived("sample_interval_s")
        ),
        "yaw_rate_rad_s": (
            _derived(
                yaw_rate,
                "rad/s",
                DERIVATION_METHODS["yaw_rate_rad_s"]["method"],
                DERIVATION_METHODS["yaw_rate_rad_s"]["source"],
            )
            if yaw_rate is not None
            else _null_derived("yaw_rate_rad_s")
        ),
        "speed_horizontal_pre_mps": _derived(
            pre_speed,
            "m/s",
            DERIVATION_METHODS["speed_horizontal_pre_mps"]["method"],
            DERIVATION_METHODS["speed_horizontal_pre_mps"]["source"],
        ),
        "speed_horizontal_post_mps": _derived(
            post_speed,
            "m/s",
            DERIVATION_METHODS["speed_horizontal_post_mps"]["method"],
            DERIVATION_METHODS["speed_horizontal_post_mps"]["source"],
        ),
        "curvature_1_per_m": (
            _derived(
                curvature,
                "1/m",
                DERIVATION_METHODS["curvature_1_per_m"]["method"],
                DERIVATION_METHODS["curvature_1_per_m"]["source"]
                + f"; speed source={curvature_speed_source}",
            )
            if curvature is not None
            else _null_derived("curvature_1_per_m")
        ),
        "lateral_acceleration_mps2": (
            _derived(
                lateral_accel,
                "m/s^2",
                DERIVATION_METHODS["lateral_acceleration_mps2"]["method"],
                DERIVATION_METHODS["lateral_acceleration_mps2"]["source"],
            )
            if lateral_accel is not None
            else _null_derived("lateral_acceleration_mps2")
        ),
        "delta_eff_rad": (
            _derived(
                delta_eff,
                "rad",
                DERIVATION_METHODS["delta_eff_rad"]["method"],
                DERIVATION_METHODS["delta_eff_rad"]["source"],
            )
            if delta_eff is not None
            else _null_derived("delta_eff_rad")
        ),
        "delta_eff_ratio": (
            _derived(
                delta_eff_ratio,
                "dimensionless",
                DERIVATION_METHODS["delta_eff_ratio"]["method"],
                DERIVATION_METHODS["delta_eff_ratio"]["source"],
            )
            if delta_eff_ratio is not None
            else _null_derived("delta_eff_ratio")
        ),
        "yaw_implied_steer_ratio": (
            _derived(
                yaw_implied_ratio,
                "dimensionless",
                DERIVATION_METHODS["yaw_implied_steer_ratio"]["method"],
                DERIVATION_METHODS["yaw_implied_steer_ratio"]["source"],
            )
            if yaw_implied_ratio is not None
            else _null_derived("yaw_implied_steer_ratio")
        ),
    }

    wheel_raw = _mapping(record.get("wheel_steer_raw")) or {}
    wheel_probes = wheel_raw.get("probes")
    wheel_read_count = 0
    if isinstance(wheel_probes, list):
        for probe in wheel_probes:
            if isinstance(probe, Mapping) and probe.get("status") == "READ":
                wheel_read_count += 1

    experiment_block = _experiment_block(
        _mapping(record.get("experiment")), provenance, flags
    )

    return {
        "sample_id": f"{transaction_label}:r{record_index}",
        "transaction_label": transaction_label,
        "record_index": record_index,
        "step": record.get("step"),
        "status": status,
        "flags": sorted(set(flags)),
        "exclusion_reasons": sorted(set(reasons)),
        "experiment": experiment_block,
        "transaction": transaction_observation,
        "physics": {
            "motion_direction": motion,
            "speed_class": speed_class,
            "turn_direction": turn,
            "yaw_direction": yaw_direction,
            "direction_consistency": direction_consistency,
            "regime": REGIME_UNKNOWN,
            "frame_gap_frames": frame_gap,
            "plausible_yaw_rate_limit_rad_s": _r(plausible_limit),
        },
        "usable": usable,
        "values": values,
        "provenance": {
            "run_id": provenance.get("run_id"),
            "configuration_hash": provenance.get("configuration_hash"),
            "request_id": provenance.get("request_id"),
            "intent_id": provenance.get("intent_id"),
            "transaction_index": provenance.get("transaction_index"),
            "transaction_status": provenance.get("status"),
            "received_utc": provenance.get("received_utc"),
            "target_node_id": provenance.get("target_node_id"),
            "transaction_stop_reason": provenance.get(
                "transaction_stop_reason"
            ),
            "transaction_safety_stop": provenance.get(
                "transaction_safety_stop"
            ),
            "step_completion_source": provenance.get("step_completion_source"),
        },
        "wheel_steer_raw": {
            "evidence_level": wheel_raw.get("evidence_level", "UNKNOWN"),
            "unit": wheel_raw.get("unit", "UNKNOWN"),
            "read_probes": wheel_read_count,
            "used_in_response_math": False,
        },
    }


def _incomplete_envelope_sample(
    record: Mapping[str, Any],
    *,
    provenance: Mapping[str, Any],
    transaction_label: str,
    record_index: int,
    missing: Sequence[str],
) -> dict:
    reasons = [f"MISSING_{name.upper()}" for name in missing]
    reasons.append("INCOMPLETE_TELEMETRY_ENVELOPE")
    flags: list[str] = []
    experiment_block = _experiment_block(
        _mapping(record.get("experiment")), provenance, flags
    )
    transaction_observation = _observe_transaction(
        _mapping(record.get("transaction")), provenance
    )
    if transaction_observation["status"] == "MISMATCH":
        flags.append("TRANSACTION_IDENTITY_MISMATCH")
    return {
        "sample_id": f"{transaction_label}:r{record_index}",
        "transaction_label": transaction_label,
        "record_index": record_index,
        "step": record.get("step"),
        "status": SAMPLE_INVALID,
        "flags": sorted(set(flags)),
        "exclusion_reasons": sorted(set(reasons)),
        "experiment": experiment_block,
        "transaction": transaction_observation,
        "physics": {
            "motion_direction": MOTION_UNKNOWN,
            "speed_class": SPEED_UNKNOWN,
            "turn_direction": TURN_UNKNOWN,
            "yaw_direction": TURN_UNKNOWN,
            "direction_consistency": "NOT_EVALUATED",
            "regime": REGIME_UNKNOWN,
            "frame_gap_frames": None,
            "plausible_yaw_rate_limit_rad_s": None,
        },
        "usable": {
            "delta_yaw": False,
            "sample_interval": False,
            "yaw_rate": False,
            "curvature": False,
            "lateral_acceleration": False,
            "delta_eff": False,
            "delta_eff_ratio": False,
            "steer_response": False,
            "primary": False,
        },
        "values": {
            key: _null_derived(key)
            for key in (
                "delta_yaw_deg",
                "sample_interval_s",
                "yaw_rate_rad_s",
                "curvature_1_per_m",
                "lateral_acceleration_mps2",
                "delta_eff_rad",
                "delta_eff_ratio",
                "yaw_implied_steer_ratio",
            )
        },
        "provenance": {
            "run_id": provenance.get("run_id"),
            "configuration_hash": provenance.get("configuration_hash"),
            "request_id": provenance.get("request_id"),
            "intent_id": provenance.get("intent_id"),
            "transaction_index": provenance.get("transaction_index"),
            "transaction_status": provenance.get("status"),
            "received_utc": provenance.get("received_utc"),
            "target_node_id": provenance.get("target_node_id"),
        },
        "wheel_steer_raw": {
            "evidence_level": "UNKNOWN",
            "unit": "UNKNOWN",
            "read_probes": 0,
            "used_in_response_math": False,
        },
    }


# ---------------------------------------------------------------------------
# Regime classification (needs neighboring samples in the same transaction)
# ---------------------------------------------------------------------------


def _apply_regimes(samples: list[dict], config: AnalysisConfig) -> None:
    previous: Optional[dict] = None
    for sample in samples:
        current_steer = _num(sample["values"]["steer_reference"]["value"])
        if previous is None or not sample["usable"]["steer_response"]:
            sample["physics"]["regime"] = REGIME_UNKNOWN
            previous = sample if sample["usable"]["steer_response"] else previous
            continue
        previous_steer = _num(previous["values"]["steer_reference"]["value"])
        if previous_steer is None or current_steer is None:
            sample["physics"]["regime"] = REGIME_UNKNOWN
        elif abs(current_steer - previous_steer) <= config.steady_steer_tol:
            sample["physics"]["regime"] = REGIME_STEADY
        else:
            sample["physics"]["regime"] = REGIME_TRANSIENT
        previous = sample


# ---------------------------------------------------------------------------
# Grouping / aggregation
# ---------------------------------------------------------------------------


def _sample_values(samples: Sequence[Mapping[str, Any]], key: str) -> list[Optional[float]]:
    return [
        _num(_deep(sample, "values", key, "value"))
        for sample in samples
    ]


def _usable_values(
    samples: Sequence[Mapping[str, Any]], key: str, usable_key: str
) -> list[Optional[float]]:
    return [
        _num(_deep(sample, "values", key, "value"))
        for sample in samples
        if sample.get("usable", {}).get(usable_key)
    ]


_METRICS = (
    ("delta_yaw_deg", "delta_yaw"),
    ("yaw_rate_rad_s", "yaw_rate"),
    ("curvature_1_per_m", "curvature"),
    ("lateral_acceleration_mps2", "lateral_acceleration"),
    ("delta_eff_rad", "delta_eff"),
    ("delta_eff_ratio", "delta_eff_ratio"),
)


def _summarize_group(samples: Sequence[Mapping[str, Any]]) -> dict:
    return {
        metric: summarize_values(_usable_values(samples, metric, usable))
        for metric, usable in _METRICS
    } | {
        "yaw_implied_steer_ratio": summarize_values(
            [
                _num(_deep(sample, "values", "yaw_implied_steer_ratio", "value"))
                for sample in samples
                if sample.get("usable", {}).get("curvature")
            ]
        ),
        "n_samples": len(samples),
        "n_primary": sum(
            1 for sample in samples if sample.get("usable", {}).get("primary")
        ),
        "n_direction_inconsistent": sum(
            1
            for sample in samples
            if "DIRECTION_INCONSISTENT" in sample.get("flags", [])
        ),
        "n_stationary": sum(
            1
            for sample in samples
            if sample.get("physics", {}).get("speed_class") == SPEED_STATIONARY
        ),
    }


def _group(
    samples: Sequence[Mapping[str, Any]], key_function
) -> dict[str, list[Mapping[str, Any]]]:
    groups: dict[str, list[Mapping[str, Any]]] = {}
    for sample in samples:
        label = key_function(sample)
        groups.setdefault(label, []).append(sample)
    return groups


def _steer_bin_label(steer: Optional[float]) -> str:
    if steer is None:
        return "UNKNOWN"
    magnitude = abs(steer)
    for label, low, high in STEER_BINS:
        if low <= magnitude < high:
            return label
    return "UNKNOWN"


def _speed_bin_label(speed: Optional[float]) -> str:
    if speed is None:
        return "UNKNOWN"
    value = abs(speed)
    for label, low, high in SPEED_BINS:
        if low <= value < high:
            return label
    return "UNKNOWN"


def _pick(sample: Mapping[str, Any], key: str) -> Optional[float]:
    return _num(_deep(sample, "values", key, "value"))


def _coverage(samples: Sequence[Mapping[str, Any]]) -> dict:
    cells: dict[str, dict[str, int]] = {
        speed_label: {steer_label: 0 for steer_label, _, _ in STEER_BINS}
        for speed_label, _, _ in SPEED_BINS
    }
    unknown = 0
    for sample in samples:
        if not sample.get("usable", {}).get("steer_response"):
            unknown += 1
            continue
        speed = _pick(sample, "speed_horizontal_pre_mps")
        steer = _pick(sample, "steer_reference")
        speed_label = _speed_bin_label(speed)
        steer_label = _steer_bin_label(steer)
        if speed_label == "UNKNOWN" or steer_label == "UNKNOWN":
            unknown += 1
            continue
        cells[speed_label][steer_label] += 1
    missing = [
        {"speed_bin": speed_label, "steer_bin": steer_label}
        for speed_label, row in cells.items()
        for steer_label, count in row.items()
        if count == 0
    ]
    return {
        "matrix": cells,
        "unknown_samples": unknown,
        "covered_cells": sum(
            1 for row in cells.values() for count in row.values() if count > 0
        ),
        "total_cells": sum(len(row) for row in cells.values()),
        "unknown_cells": missing,
    }


def _left_right_difference(samples: Sequence[Mapping[str, Any]]) -> dict:
    by_speed = _group(
        [s for s in samples if s.get("usable", {}).get("steer_response")],
        lambda s: _speed_bin_label(_pick(s, "speed_horizontal_pre_mps")),
    )
    result: dict[str, dict] = {}
    for label, group in sorted(by_speed.items()):
        left = [s for s in group if s["physics"]["turn_direction"] == TURN_LEFT]
        right = [s for s in group if s["physics"]["turn_direction"] == TURN_RIGHT]
        straight = [
            s for s in group if s["physics"]["turn_direction"] == TURN_STRAIGHT
        ]
        left_ratio = summarize_values(_usable_values(left, "delta_eff_ratio", "delta_eff_ratio"))
        right_ratio = summarize_values(_usable_values(right, "delta_eff_ratio", "delta_eff_ratio"))
        left_yaw = summarize_values(_usable_values(left, "yaw_rate_rad_s", "yaw_rate"))
        right_yaw = summarize_values(_usable_values(right, "yaw_rate_rad_s", "yaw_rate"))
        difference = None
        if left_ratio["median"] is not None and right_ratio["median"] is not None:
            difference = _r(left_ratio["median"] - right_ratio["median"])
        result[label] = {
            "n_left": len(left),
            "n_right": len(right),
            "n_straight": len(straight),
            "left_ratio": left_ratio,
            "right_ratio": right_ratio,
            "median_ratio_difference_left_minus_right": difference,
            "left_yaw_rate": left_yaw,
            "right_yaw_rate": right_yaw,
            "note": (
                "Left/right difference is descriptive; it does not prove an "
                "asymmetry without repeated trials per side."
            ),
        }
    return result


def _trial_summary(samples: Sequence[Mapping[str, Any]], config: AnalysisConfig) -> dict:
    trials = _group(samples, lambda s: s["transaction_label"])
    per_trial: dict[str, dict] = {}
    for label, group in sorted(trials.items()):
        usable = [s for s in group if s.get("usable", {}).get("steer_response")]
        per_trial[label] = {
            "run_id": group[0]["provenance"].get("run_id"),
            "configuration_hash": group[0]["provenance"].get("configuration_hash"),
            "n_samples": len(group),
            "n_usable": len(usable),
            "yaw_rate_rad_s": summarize_values(
                _usable_values(usable, "yaw_rate_rad_s", "yaw_rate")
            ),
            "delta_eff_ratio": summarize_values(
                _usable_values(usable, "delta_eff_ratio", "delta_eff_ratio")
            ),
        }
    eligible = {
        label: data
        for label, data in per_trial.items()
        if data["n_usable"] >= config.min_trial_samples
    }
    medians = [
        data["delta_eff_ratio"]["median"]
        for data in eligible.values()
        if data["delta_eff_ratio"]["median"] is not None
    ]
    return {
        "per_trial": per_trial,
        "eligible_trials": len(eligible),
        "trial_median_ratio_dispersion": summarize_values(medians),
        "note": (
            "Repeated-trial dispersion is only meaningful when multiple "
            "independent authorized executions exist for the same configuration."
        ),
    }


# ---------------------------------------------------------------------------
# Main aggregation
# ---------------------------------------------------------------------------


def _collect_contracts(provenances: Sequence[Mapping[str, Any]]) -> dict:
    observed = sorted(
        {
            provenance["pairing_convention"]
            for provenance in provenances
            if isinstance(provenance.get("pairing_convention"), str)
        }
    )
    mismatched = [text for text in observed if text != PAIRING_CONVENTION]
    return {
        "expected_convention": PAIRING_CONVENTION,
        "observed_conventions": observed,
        "observed_count": len(observed),
        "mismatched_conventions": mismatched,
        "applied_algorithm": (
            "paired response_state[k] against command_context[k] and "
            "command_interval[k]; legacy consecutive-yaw differences are never "
            "used"
        ),
    }


def _parse_utc(value: Any) -> Optional[datetime]:
    if not isinstance(value, str) or not value.strip():
        return None
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    if parsed.tzinfo is None:
        return None
    return parsed


def _capture_freshness(captured_values: Sequence[Any]) -> dict:
    """Report capture instant and age against the unchanged production TTL."""

    from vln.carla.entry_reachability import (
        DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    )

    ttl_s = float(DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s)
    parsed = sorted(
        value
        for value in (_parse_utc(item) for item in captured_values)
        if value is not None
    )
    now = datetime.now(timezone.utc)
    if not parsed:
        return {
            "status": "UNKNOWN",
            "records_with_capture_timestamp": 0,
            "first_captured_utc": None,
            "last_captured_utc": None,
            "analysis_utc": now.isoformat(),
            "age_s": None,
            "freshness_ttl_s": ttl_s,
            "freshness_decision": "UNKNOWN",
            "policy": "unchanged production evidence TTL",
            "note": "No record carried a valid capture timestamp.",
        }
    first, last = parsed[0], parsed[-1]
    age_s = (now - last).total_seconds()
    return {
        "status": "OBSERVED",
        "records_with_capture_timestamp": len(parsed),
        "first_captured_utc": first.isoformat(),
        "last_captured_utc": last.isoformat(),
        "analysis_utc": now.isoformat(),
        "age_s": _r(age_s),
        "freshness_ttl_s": ttl_s,
        "freshness_decision": (
            "FRESH" if 0.0 <= age_s <= ttl_s else "EXPIRED"
        ),
        "policy": "unchanged production evidence TTL",
        "note": (
            "The TTL gates re-use of evidence; this age is computed from the "
            "record's own capture timestamp and is not a new threshold."
        ),
    }


def analyze_transactions(
    transactions: Sequence[Mapping[str, Any]],
    *,
    config: Optional[AnalysisConfig] = None,
    source_files: Optional[Sequence[str]] = None,
    parse_errors: Optional[Sequence[Mapping[str, Any]]] = None,
    skipped_paths: Optional[Sequence[str]] = None,
) -> dict:
    """Analyze loaded transactions and return a self-describing report."""

    config = config or AnalysisConfig()
    samples: list[dict] = []
    provenance_list: list[dict] = []
    data_quality: dict[str, int] = {}
    legacy_records = 0
    safety_stop_records = 0
    malformed_records = 0
    malformed_transactions = 0
    records_seen = 0
    incomplete_transactions = 0
    telemetry_transactions = 0
    config_hashes: dict[str, int] = {}
    missing_hash_transactions = 0
    wheel_probe_reads = 0
    wheel_unknown_values = 0
    wheel_collision_records = 0
    convention_mismatch_records = 0
    records_with_transaction_block = 0
    transaction_identity_mismatches = 0
    captured_values: list[Any] = []
    transaction_stages: dict[str, int] = {}

    # Fail closed when the data declares a pairing convention this module does
    # not implement. Legacy data (no convention) is not a mismatch.
    preview = [
        _transaction_provenance(transaction)
        for transaction in transactions
        if isinstance(transaction, Mapping)
    ]
    pairing_mismatch = bool(_collect_contracts(preview)["mismatched_conventions"])

    def _bump(name: str, amount: int = 1) -> None:
        data_quality[name] = data_quality.get(name, 0) + amount

    for fallback_index, transaction in enumerate(transactions, start=1):
        if not isinstance(transaction, Mapping):
            malformed_transactions += 1
            continue
        provenance = _transaction_provenance(transaction)
        provenance_list.append(provenance)
        label = _provenance_key(provenance, fallback_index)
        if provenance.get("handler_finished") is False:
            incomplete_transactions += 1
        vehicle = _mapping(transaction.get("vehicle"))
        telemetry = _mapping(_deep(vehicle, "steering_telemetry"))
        if telemetry is not None:
            telemetry_transactions += 1
            hash_value = provenance.get("configuration_hash")
            if isinstance(hash_value, str) and hash_value:
                config_hashes[hash_value] = config_hashes.get(hash_value, 0) + 1
            else:
                missing_hash_transactions += 1
            missing_fields = provenance.get("telemetry_missing_fields")
            if isinstance(missing_fields, list):
                for item in missing_fields:
                    _bump(f"configuration_missing_field:{item}")
        records = _deep(vehicle, "records")
        if records is None:
            records = []
        if not isinstance(records, list):
            malformed_transactions += 1
            continue
        observed_steps: list[str] = []
        for candidate_record in records:
            if not isinstance(candidate_record, Mapping):
                continue
            candidate_experiment = _mapping(
                candidate_record.get("experiment")
            )
            if candidate_experiment is None:
                continue
            candidate_step = candidate_experiment.get("step_id")
            if (
                isinstance(candidate_step, str)
                and candidate_step.strip()
                and candidate_step not in observed_steps
            ):
                observed_steps.append(candidate_step)
        incomplete_steps: list[str] = []
        stop_reason = (
            vehicle.get("stop_reason") if isinstance(vehicle, Mapping) else None
        )
        safety_stop = bool(
            isinstance(vehicle, Mapping)
            and vehicle.get("safety_stop") is True
        )
        if observed_steps and (
            safety_stop or str(stop_reason or "") != "experiment_complete"
        ):
            # The last observed step of a transaction that did not finish the
            # full schedule may have been interrupted.  Its samples stay in
            # the analyzed population but must not count as a complete
            # independent maneuver.
            incomplete_steps.append(observed_steps[-1])
        provenance["observed_experiment_step_ids"] = list(observed_steps)
        provenance["incomplete_experiment_step_ids"] = list(incomplete_steps)
        provenance["transaction_stop_reason"] = stop_reason
        provenance["transaction_safety_stop"] = safety_stop
        provenance["step_completion_source"] = (
            "transaction_record_sequence_and_stop_reason"
        )
        transaction_samples: list[dict] = []
        for record_index, record in enumerate(records):
            records_seen += 1
            if not isinstance(record, Mapping):
                malformed_records += 1
                _bump("MALFORMED_RECORD")
                continue
            context = _mapping(record.get("command_context"))
            interval = _mapping(record.get("command_interval"))
            response = _mapping(record.get("response_state"))
            present = [
                name
                for name, value in (
                    ("command_context", context),
                    ("command_interval", interval),
                    ("response_state", response),
                )
                if value is not None
            ]
            wheel_raw = _mapping(record.get("wheel_steer_raw"))
            if wheel_raw is not None:
                unit = wheel_raw.get("unit")
                if unit == "UNKNOWN":
                    wheel_unknown_values += 1
                collisions = wheel_raw.get("int_collisions")
                if isinstance(collisions, Mapping) and collisions:
                    wheel_collision_records += 1
                probes = wheel_raw.get("probes")
                if isinstance(probes, list):
                    for probe in probes:
                        if isinstance(probe, Mapping) and probe.get("status") == "READ":
                            wheel_probe_reads += 1
            transaction_block = _mapping(record.get("transaction"))
            if transaction_block is not None:
                records_with_transaction_block += 1
                captured = transaction_block.get("captured_utc")
                if isinstance(captured, str):
                    captured_values.append(captured)
                stage = transaction_block.get("stage")
                if isinstance(stage, str) and stage:
                    transaction_stages[stage] = (
                        transaction_stages.get(stage, 0) + 1
                    )
                observation = _observe_transaction(transaction_block, provenance)
                if observation["status"] == "MISMATCH":
                    transaction_identity_mismatches += 1
                    _bump("TRANSACTION_IDENTITY_MISMATCH")
            if len(present) == 3:
                if pairing_mismatch:
                    convention_mismatch_records += 1
                    _bump("PAIRING_CONVENTION_MISMATCH")
                    continue
                sample = _build_sample(
                    record,
                    provenance=provenance,
                    transaction_label=label,
                    record_index=record_index,
                    config=config,
                )
                transaction_samples.append(sample)
                samples.append(sample)
                for reason in sample["exclusion_reasons"]:
                    _bump(f"sample_reason:{reason}")
                for flag in sample["flags"]:
                    _bump(f"sample_flag:{flag}")
                continue
            if present:
                missing = [
                    name
                    for name in ("command_context", "command_interval", "response_state")
                    if name not in present
                ]
                sample = _incomplete_envelope_sample(
                    record,
                    provenance=provenance,
                    transaction_label=label,
                    record_index=record_index,
                    missing=missing,
                )
                transaction_samples.append(sample)
                samples.append(sample)
                _bump("INCOMPLETE_TELEMETRY_ENVELOPE")
                continue
            if record.get("record_kind") == "safety_stop_no_command":
                safety_stop_records += 1
                _bump("safety_stop_no_command")
            else:
                legacy_records += 1
                _bump("UNPAIRED_LEGACY_RECORD")
        _apply_regimes(transaction_samples, config)

    # --- aggregate --------------------------------------------------------
    all_paired = [s for s in samples]
    usable_primary = [s for s in samples if s.get("usable", {}).get("primary")]
    by_speed_class = _group(samples, lambda s: s["physics"]["speed_class"])
    by_motion = _group(samples, lambda s: s["physics"]["motion_direction"])

    by_steer = _group(
        [s for s in samples if s.get("usable", {}).get("steer_response")],
        lambda s: _steer_bin_label(_pick(s, "steer_reference")),
    )
    by_speed = _group(
        [s for s in samples if s.get("usable", {}).get("steer_response")],
        lambda s: _speed_bin_label(_pick(s, "speed_horizontal_pre_mps")),
    )
    by_turn = _group(
        [s for s in samples if s.get("usable", {}).get("steer_response")],
        lambda s: s["physics"]["turn_direction"],
    )
    by_hash = _group(
        samples,
        lambda s: s["provenance"].get("configuration_hash") or "MISSING",
    )
    by_regime = _group(
        [s for s in samples if s.get("usable", {}).get("steer_response")],
        lambda s: s["physics"]["regime"],
    )
    by_status = _group(samples, lambda s: s["status"])
    experiment_samples = [
        sample for sample in samples if sample.get("experiment", {}).get("present")
    ]
    by_experiment_id = _group(
        experiment_samples,
        lambda s: s["experiment"].get("experiment_id") or "MISSING",
    )
    by_experiment_step = _group(
        experiment_samples,
        lambda s: (
            f"{s['experiment'].get('experiment_id') or 'MISSING'}:"
            f"{s['experiment'].get('step_id') or 'MISSING'}"
        ),
    )

    total_transactions = len(transactions)
    evidence = {
        "source_files": list(source_files or []),
        "skipped_paths": list(skipped_paths or []),
        "parse_errors": list(parse_errors or []),
        "association": {
            "run_id": "vehicle.steering_telemetry.run_id",
            "transaction": "transaction.index + transaction.request_id",
            "intent": "transaction.intent_id",
            "session": (
                "no explicit session id is stored in the transaction; run_id is "
                "the execution association available for grouping"
            ),
        },
        "transaction_count": total_transactions,
        "transactions_with_telemetry_configuration": telemetry_transactions,
        "transactions_missing_configuration_hash": missing_hash_transactions,
        "incomplete_transactions": incomplete_transactions,
        "malformed_transactions": malformed_transactions,
        "records_total": records_seen,
        "paired_records": len(all_paired),
        "records_skipped_for_pairing_mismatch": convention_mismatch_records,
        "legacy_unpaired_records": legacy_records,
        "safety_stop_no_command_records": safety_stop_records,
        "malformed_records": malformed_records,
        "configuration_hashes": dict(sorted(config_hashes.items())),
        "configuration_hash_observation": (
            "Each hash is a CONFIGURATION_ONLY provenance label; it is not "
            "runtime steering evidence."
        ),
        "transaction_provenance": {
            "records_with_transaction_block": records_with_transaction_block,
            "transaction_identity_mismatches": transaction_identity_mismatches,
            "stages": dict(sorted(transaction_stages.items())),
            "note": (
                "A record's transaction block is compared with the enclosing "
                "transaction's request/intent/session identity; a mismatch is "
                "reported and flagged, never repaired."
            ),
        },
        "capture_provenance": _capture_freshness(captured_values),
        "wheel_steer_raw": {
            "read_probes": wheel_probe_reads,
            "records_with_unknown_unit": wheel_unknown_values,
            "records_with_enum_int_collision": wheel_collision_records,
            "unit": "UNKNOWN",
            "used_in_response_math": False,
        },
        "experiment_tagging": {
            "status": "PRESENT" if experiment_samples else "ABSENT",
            "records_with_tag": len(experiment_samples),
            "experiment_ids": sorted(
                {
                    sample["experiment"]["experiment_id"]
                    for sample in experiment_samples
                    if sample["experiment"].get("experiment_id")
                }
            ),
            "experiment_steps": sorted(
                {
                    f"{sample['experiment'].get('experiment_id')}:"
                    f"{sample['experiment'].get('step_id')}"
                    for sample in experiment_samples
                    if sample["experiment"].get("experiment_id")
                    and sample["experiment"].get("step_id")
                }
            ),
            "incomplete_tag_records": sum(
                1
                for sample in experiment_samples
                if "EXPERIMENT_TAG_INCOMPLETE" in sample.get("flags", [])
            ),
            "config_hash_mismatch_records": sum(
                1
                for sample in experiment_samples
                if sample["experiment"].get("configuration_hash_mismatch")
            ),
        },
        "data_quality_counts": dict(sorted(data_quality.items())),
    }

    analysis = {
        "overall": _summarize_group(samples),
        "by_steer_command_magnitude": {
            label: _summarize_group(group)
            for label, group in sorted(by_steer.items())
        },
        "by_speed_bin": {
            label: _summarize_group(group)
            for label, group in sorted(by_speed.items())
        },
        "by_turn_direction": {
            label: _summarize_group(group)
            for label, group in sorted(by_turn.items())
        },
        "by_configuration_hash": {
            label: _summarize_group(group)
            for label, group in sorted(by_hash.items())
        },
        "by_regime": {
            label: _summarize_group(group)
            for label, group in sorted(by_regime.items())
        },
        "by_sample_status": {
            label: _summarize_group(group)
            for label, group in sorted(by_status.items())
        },
        "by_speed_class": {
            label: _summarize_group(group)
            for label, group in sorted(by_speed_class.items())
        },
        "by_motion_direction": {
            label: _summarize_group(group)
            for label, group in sorted(by_motion.items())
        },
        "by_experiment_id": {
            label: _summarize_group(group)
            for label, group in sorted(by_experiment_id.items())
        },
        "by_experiment_step": {
            label: _summarize_group(group)
            for label, group in sorted(by_experiment_step.items())
        },
        "steer_response_curve": {
            "description": (
                "Median response per commanded steer magnitude bin. Values are "
                "only present where usable samples exist; empty bins stay "
                "UNKNOWN."
            ),
            "curve": [
                {
                    "steer_bin": label,
                    "n_samples": len(by_steer.get(label, [])),
                    "yaw_rate_rad_s_median": _summarize_group(
                        by_steer.get(label, [])
                    )["yaw_rate_rad_s"]["median"],
                    "delta_eff_ratio_median": _summarize_group(
                        by_steer.get(label, [])
                    )["delta_eff_ratio"]["median"],
                    "curvature_1_per_m_median": _summarize_group(
                        by_steer.get(label, [])
                    )["curvature_1_per_m"]["median"],
                }
                for label, _, _ in STEER_BINS
            ],
        },
        "left_right_difference": _left_right_difference(samples),
        "repeated_trials": _trial_summary(samples, config),
        "coverage": _coverage(samples),
    }

    exclusion_reason_counts = {
        key.split(":", 1)[1]: value
        for key, value in data_quality.items()
        if key.startswith("sample_reason:")
    }
    flag_counts = {
        key.split(":", 1)[1]: value
        for key, value in data_quality.items()
        if key.startswith("sample_flag:")
    }
    sample_summary = {
        "paired_total": len(all_paired),
        "valid": sum(1 for s in samples if s["status"] == SAMPLE_VALID),
        "partial": sum(1 for s in samples if s["status"] == SAMPLE_PARTIAL),
        "invalid": sum(1 for s in samples if s["status"] == SAMPLE_INVALID),
        "usable_primary": len(usable_primary),
        "exclusion_reason_counts": dict(sorted(exclusion_reason_counts.items())),
        "flag_counts": dict(sorted(flag_counts.items())),
        "by_speed_class": {
            label: len(group) for label, group in sorted(by_speed_class.items())
        },
        "by_motion_direction": {
            label: len(group) for label, group in sorted(by_motion.items())
        },
        "by_experiment_id": {
            label: len(group) for label, group in sorted(by_experiment_id.items())
        },
        "by_experiment_step": {
            label: len(group) for label, group in sorted(by_experiment_step.items())
        },
    }

    contracts = _collect_contracts(provenance_list)
    unknown_regions = [
        {
            "region": "wheel_steer_raw physical angle",
            "reason": "unit and physical wheel binding are UNKNOWN by recorder contract",
        },
        {
            "region": "reverse-motion steering sign",
            "reason": "physical reverse steering sign was not measured",
        },
    ]
    if not all_paired:
        unknown_regions.append(
            {
                "region": "all steering response",
                "reason": (
                    "no record carries the command_context / command_interval / "
                    "response_state envelope; legacy records are not paired"
                ),
            }
        )
    for cell in analysis["coverage"]["unknown_cells"]:
        unknown_regions.append(
            {
                "region": f"speed_bin={cell['speed_bin']} steer_bin={cell['steer_bin']}",
                "reason": "no usable paired sample",
            }
        )
    if experiment_samples:
        incomplete_tags = sum(
            1
            for sample in experiment_samples
            if "EXPERIMENT_TAG_INCOMPLETE" in sample.get("flags", [])
        )
        if incomplete_tags:
            unknown_regions.append(
                {
                    "region": "experiment tag completeness",
                    "reason": (
                        f"{incomplete_tags} experiment-tagged records have "
                        "missing tags; values were preserved as UNKNOWN"
                    ),
                }
            )

    if not all_paired:
        if pairing_mismatch and convention_mismatch_records:
            conclusion_status = "PAIRING_CONVENTION_MISMATCH"
            statements = [
                f"Read {total_transactions} transactions and "
                f"{evidence['records_total']} records.",
                "The data declares a pairing_convention this analyzer does not "
                "implement; derivation was refused rather than guessed.",
                f"{convention_mismatch_records} telemetry-envelope records were "
                "counted and left unpaired.",
                "Update the analyzer's documented algorithm and the recorder "
                "contract together before analyzing this data.",
            ]
            unknown_regions.append(
                {
                    "region": "all steering response",
                    "reason": (
                        "declared pairing convention does not match the "
                        "implemented algorithm; fail closed"
                    ),
                }
            )
        else:
            conclusion_status = "NO_PAIRED_TELEMETRY"
            statements = [
                f"Read {total_transactions} transactions and "
                f"{evidence['records_total']} records.",
                "0 records carry the CAP-16-02-03-02A-02 telemetry envelope "
                "(command_context / command_interval / response_state).",
                "Legacy records were counted and preserved but not paired, "
                "because the pairing convention forbids reconstructing a "
                "response from consecutive yaw samples.",
                "Steering response, curvature, delta_eff and coverage are "
                "UNKNOWN until an authorized production run records paired "
                "telemetry.",
            ]
    elif len(usable_primary) == 0:
        conclusion_status = "PAIRED_BUT_NOT_USABLE"
        statements = [
            f"{len(all_paired)} paired records were read but none is usable for "
            "steer-response analysis.",
            "See exclusion_reason_counts and flag_counts for the causes.",
        ]
    else:
        conclusion_status = "AVAILABLE"
        statements = [
            f"{len(usable_primary)} usable paired records across "
            f"{len(by_hash)} configuration hash group(s).",
            "See analysis.by_steer_command_magnitude and analysis.coverage for "
            "the measured response and its evidence limits.",
        ]
        if experiment_samples:
            statements.append(
                f"{len(experiment_samples)} records carry experiment tags across "
                f"{len(by_experiment_id)} experiment id group(s)."
            )

    report = {
        "schema": ANALYSIS_SCHEMA,
        "pairing": contracts,
        "units_and_conventions": {
            "angles": "deg for yaw fields, rad for rates",
            "speed": "horizontal XY speed in m/s",
            "delta_eff_ratio": "dimensionless request fraction vs MAX_STEER_EFF",
            "max_steer_eff_deg": round(math.degrees(MAX_STEER_EFF), 6),
            "steer_command_limit": STEER_COMMAND_LIMIT,
            "wheelbase_m": WHEELBASE,
        },
        "non_claims": list(NON_CLAIMS),
        "config": config.to_metadata(),
        "derivation_methods": DERIVATION_METHODS,
        "evidence": evidence,
        "samples": sample_summary,
        "analysis": analysis,
        "conclusions": {
            "status": conclusion_status,
            "statements": statements,
            "unknown_regions": unknown_regions,
            "delta_eff_is_physical_wheel_angle": False,
            "wheel_steer_raw_is_verified_physical_angle": False,
        },
    }
    if config.include_samples:
        report["sample_records"] = samples
    return report


def qualify_motion_phases(
    report: Mapping[str, Any],
    *,
    require_forward: bool = True,
    max_phase_age_s: Optional[float] = None,
    now_utc: Optional[datetime] = None,
) -> tuple[list[dict], dict]:
    """Qualify every telemetry phase independently.

    A phase is one motion transaction (``request_id``). Only a sample that
    belongs to a complete, identity-consistent, paired, non-stale FORWARD
    phase may contribute forward steering evidence. Excluding a transaction
    wholesale because it also contains a reverse phase is forbidden: forward
    phases of the same transaction keep their own qualification, and a reverse
    phase never inherits a forward phase's qualification.
    """

    samples = report.get("sample_records")
    if not isinstance(samples, Sequence) or isinstance(samples, (str, bytes)):
        raise ValueError("report has no sample_records")
    if now_utc is None:
        now = datetime.now(timezone.utc)
    else:
        now = (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    max_age = None if max_phase_age_s is None else float(max_phase_age_s)
    motion_counts: dict[str, int] = {}
    qualified_motion_counts: dict[str, int] = {}
    exclusion_counts: dict[str, int] = {}
    per_transaction: dict[str, dict] = {}
    qualified: list[dict] = []
    qualified_times: list[datetime] = []
    for sample in samples:
        if not isinstance(sample, Mapping):
            continue
        physics = sample.get("physics")
        physics = physics if isinstance(physics, Mapping) else {}
        motion = physics.get("motion_direction")
        motion_key = str(motion or "MISSING")
        motion_counts[motion_key] = motion_counts.get(motion_key, 0) + 1
        usable = sample.get("usable")
        usable = usable if isinstance(usable, Mapping) else {}
        transaction = sample.get("transaction")
        transaction = transaction if isinstance(transaction, Mapping) else {}
        provenance = sample.get("provenance")
        provenance = provenance if isinstance(provenance, Mapping) else {}
        request_id = str(provenance.get("request_id") or "<unknown>")
        entry = per_transaction.setdefault(
            request_id,
            {
                "request_id": request_id,
                "motions": {},
                "samples": 0,
                "qualified": 0,
                "exclusion_reasons": {},
            },
        )
        entry["samples"] += 1
        entry["motions"][motion_key] = entry["motions"].get(motion_key, 0) + 1
        reasons: list[str] = []
        if require_forward and motion != MOTION_FORWARD:
            reasons.append(f"motion_{motion_key.lower()}")
        if usable.get("steer_response") is not True:
            reasons.append("steer_response_unusable")
        status = sample.get("status")
        if status != SAMPLE_VALID:
            reasons.append(f"sample_status_{status}")
        for reason in sample.get("exclusion_reasons") or ():
            reasons.append(f"sample_exclusion:{reason}")
        if transaction.get("status") == "MISMATCH":
            reasons.append("transaction_identity_mismatch")
        flags = set(sample.get("flags") or ())
        for flag in sorted(PHASE_BLOCKING_FLAGS & flags):
            reasons.append(f"flag_{flag}")
        received: Optional[datetime] = None
        if max_age is not None:
            received = _parse_utc(provenance.get("received_utc"))
            if received is None:
                reasons.append("phase_timestamp_missing")
            else:
                age_s = (now - received).total_seconds()
                if age_s > max_age:
                    reasons.append(f"stale_phase:{age_s:.0f}")
                elif age_s < -60.0:
                    reasons.append("future_phase")
        if reasons:
            for reason in reasons:
                exclusion_counts[reason] = exclusion_counts.get(reason, 0) + 1
                entry["exclusion_reasons"][reason] = (
                    entry["exclusion_reasons"].get(reason, 0) + 1
                )
            continue
        qualified.append(sample)
        entry["qualified"] += 1
        qualified_motion_counts[motion_key] = (
            qualified_motion_counts.get(motion_key, 0) + 1
        )
        if received is None:
            received = _parse_utc(provenance.get("received_utc"))
        if received is not None:
            qualified_times.append(received)
    audit = {
        "schema": PHASE_QUALIFICATION_SCHEMA,
        "require_forward_phases": bool(require_forward),
        "max_phase_age_s": max_age,
        "now_utc": now.isoformat(),
        "total_samples": sum(motion_counts.values()),
        "qualified_samples": len(qualified),
        "motion_counts": dict(sorted(motion_counts.items())),
        "qualified_motion_counts": dict(
            sorted(qualified_motion_counts.items())
        ),
        "exclusion_counts": dict(
            sorted(exclusion_counts.items(), key=lambda item: (-item[1], item[0]))
        ),
        "qualified_capture_window": (
            {
                "first_utc": min(qualified_times).isoformat(),
                "last_utc": max(qualified_times).isoformat(),
            }
            if qualified_times
            else None
        ),
        "per_transaction": [
            {
                **entry,
                "motions": dict(sorted(entry["motions"].items())),
                "exclusion_reasons": dict(
                    sorted(
                        entry["exclusion_reasons"].items(),
                        key=lambda item: (-item[1], item[0]),
                    )
                ),
            }
            for entry in sorted(per_transaction.values(), key=lambda e: e["request_id"])
        ],
    }
    return qualified, audit


def analyze_paths(
    paths: Iterable[Any], *, config: Optional[AnalysisConfig] = None
) -> dict:
    """Load and analyze one or more transaction files/directories."""

    loaded = load_transactions(paths)
    return analyze_transactions(
        loaded["transactions"],
        config=config,
        source_files=loaded["files"],
        parse_errors=loaded["parse_errors"],
        skipped_paths=loaded["skipped_paths"],
    )
