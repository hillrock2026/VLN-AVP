"""CAP-16-02-02-02: layered Entry actuator reachability.

The Entry candidate planner used to ask only "is the trajectory geometrically
valid?" -- a 3.56 m arc is a 40.12 deg wheel demand under the 45 deg kinematic
model, so bay03 passed while the real production controller could not follow it
(CAP-16-01-05 run: 26.7 deg heading lag, 0.22 m cross-track, 0.91 m wall).

This module adds four independent, testable layers on top of the existing
geometry audit:

1. geometric   -- curvature/radius/continuity/sampling of the actual polyline;
2. physical    -- the wheel angle the curvature needs vs the production model
                  limit (:data:`MAX_STEER_EFF`);
3. command     -- the normalized command that wheel angle needs vs the
                  production clamp (:data:`STEER_COMMAND_LIMIT`);
4. closed-loop -- whether real CARLA response evidence supports *tracking*
                  the demanded curvature, or UNKNOWN when it does not.

The production model is the same one every controller uses: a kinematic
bicycle with :data:`WHEELBASE` and ``command = atan(wheelbase * curvature) /
MAX_STEER_EFF`` clamped to +/- :data:`STEER_COMMAND_LIMIT`. Nothing here widens
a threshold; the module only *describes* what the frozen controller can do.

The module is pure (no CARLA import, no motion, no Kernel). ``FEASIBLE_*`` is a
statement about the evidence, never that a real execution already happened.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from functools import lru_cache
from typing import Any, Mapping, Optional, Sequence

from vln.carla.parking_geometry import path_curvature_at_s, turn_metrics
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    cumulative_lengths,
    wrap_angle,
)

__all__ = [
    "EntryReachability",
    "SteeringModel",
    "ClosedLoopEvidence",
    "PRODUCTION_CLOSED_LOOP_EVIDENCE",
    "SteeringEvidenceExpectation",
    "SteeringEvidenceValidity",
    "SteeringEvidenceValidityPolicy",
    "DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY",
    "STEERING_EVIDENCE_VALIDITY_POLICY_ID",
    "EVIDENCE_MODE_LIVE",
    "EVIDENCE_MODE_OFFLINE",
    "evaluate_steering_evidence_validity",
    "PostExecutionSupportBound",
    "evaluate_post_execution_support",
    "CLOSED_LOOP_ANALYSIS_SCHEMA",
    "closed_loop_evidence_from_analysis",
    "GEOMETRY_STATUSES",
    "REACHABILITY_STATUSES",
    "STATUS_FEASIBLE_GEOMETRY",
    "STATUS_FEASIBLE_ACTUATOR",
    "STATUS_FEASIBLE_CLOSED_LOOP",
    "STATUS_UNKNOWN",
    "STATUS_BLOCKED",
    "STATUS_INFEASIBLE",
    "evaluate_entry_reachability",
    "curvature_summary",
    "DIRECTIONAL_EVIDENCE_SCHEMA",
    "MOTION_FORWARD",
    "MOTION_REVERSE",
    "TURN_LEFT",
    "TURN_RIGHT",
    "TURN_STRAIGHT",
    "TURN_UNKNOWN",
    "DIRECTION_KEYS",
    "MIN_DIRECTIONAL_INDEPENDENT_MANEUVERS",
    "DirectionalEvidenceEntry",
    "DirectionalSteeringEvidence",
    "direction_key",
    "directional_evidence_from_samples",
    "resolve_directional_support",
    "directional_required_steer_support",
]

# Layer statuses (kept separate so geometry can never be read as execution).
LAYER_FEASIBLE = "FEASIBLE"
LAYER_INFEASIBLE = "INFEASIBLE"
LAYER_UNKNOWN = "UNKNOWN"

GEOMETRY_STATUSES = frozenset({LAYER_FEASIBLE, LAYER_INFEASIBLE, LAYER_UNKNOWN})

# Overall reachability tiers. A higher tier means "more of the execution path
# is proven"; FEASIBLE_ACTUATOR is explicitly *not* FEASIBLE_CLOSED_LOOP.
STATUS_FEASIBLE_GEOMETRY = "FEASIBLE_GEOMETRY"
STATUS_FEASIBLE_ACTUATOR = "FEASIBLE_ACTUATOR"
STATUS_FEASIBLE_CLOSED_LOOP = "FEASIBLE_CLOSED_LOOP"
STATUS_UNKNOWN = "UNKNOWN"
STATUS_BLOCKED = "BLOCKED"
STATUS_INFEASIBLE = "INFEASIBLE"

REACHABILITY_STATUSES = frozenset(
    {
        STATUS_FEASIBLE_GEOMETRY,
        STATUS_FEASIBLE_ACTUATOR,
        STATUS_FEASIBLE_CLOSED_LOOP,
        STATUS_UNKNOWN,
        STATUS_BLOCKED,
        STATUS_INFEASIBLE,
    }
)


@dataclass(frozen=True)
class SteeringModel:
    """The production kinematic bicycle + normalized command mapping."""

    wheelbase_m: float
    max_steer_deg: float
    command_limit: float
    mapping: str = (
        "command = atan(wheelbase * curvature) / max_steer_deg, "
        "clamped to +/- command_limit"
    )

    def __post_init__(self) -> None:
        if not math.isfinite(self.wheelbase_m) or self.wheelbase_m <= 0.0:
            raise ValueError("wheelbase_m must be a positive finite number")
        if not math.isfinite(self.max_steer_deg) or not (
            0.0 < self.max_steer_deg < 90.0
        ):
            raise ValueError("max_steer_deg must be in (0, 90)")
        if not math.isfinite(self.command_limit) or not (
            0.0 < self.command_limit <= 1.0
        ):
            raise ValueError("command_limit must be in (0, 1]")

    @classmethod
    def from_production(cls) -> "SteeringModel":
        return cls(
            wheelbase_m=float(WHEELBASE),
            max_steer_deg=float(math.degrees(MAX_STEER_EFF)),
            command_limit=float(STEER_COMMAND_LIMIT),
        )

    @property
    def max_commandable_steer_deg(self) -> float:
        return self.max_steer_deg * self.command_limit

    def required_steer_deg(self, curvature_m1: float) -> float:
        return math.degrees(math.atan(self.wheelbase_m * abs(curvature_m1)))

    def required_command(self, required_steer_deg: float) -> float:
        return float(required_steer_deg) / self.max_steer_deg


EVIDENCE_QUALITY_REAL = "REAL_CARLA_INFERRED_FROM_YAW"
EVIDENCE_QUALITY_SYNTHETIC = "SYNTHETIC"
EVIDENCE_QUALITY_MISSING = "MISSING"

EVIDENCE_MODE_LIVE = "live"
EVIDENCE_MODE_OFFLINE = "offline"

# Directional steering evidence (CAP-SIM-LOOP-13-C1-R3).
# Direction is derived from the *actual* motion response (vehicle yaw change
# while moving forward), never from the sign of the steering command alone.
DIRECTIONAL_EVIDENCE_SCHEMA = "vln.carla.directional_steering_evidence.v1"
MOTION_FORWARD = "FORWARD"
MOTION_REVERSE = "REVERSE"
TURN_LEFT = "LEFT"
TURN_RIGHT = "RIGHT"
TURN_STRAIGHT = "STRAIGHT"
TURN_UNKNOWN = "UNKNOWN"
DIRECTION_KEYS = {
    (MOTION_FORWARD, TURN_LEFT): "forward_left",
    (MOTION_FORWARD, TURN_RIGHT): "forward_right",
    (MOTION_REVERSE, TURN_LEFT): "reverse_left",
    (MOTION_REVERSE, TURN_RIGHT): "reverse_right",
}
#: Directional qualification reuses the unchanged global policy thresholds
#: (min sample count, min high-command samples, min support envelope and
#: freshness) and additionally requires at least two independent bounded
#: maneuvers per direction. Thresholds are never lowered here.
MIN_DIRECTIONAL_INDEPENDENT_MANEUVERS = 2

#: The policy id is written into the evidence record so a consumer cannot
#: silently reinterpret a historical measurement under a newer rule.
STEERING_EVIDENCE_VALIDITY_POLICY_ID = (
    "vln.cap18_03_08_05.steering_evidence_freshness.v2"
)


@dataclass(frozen=True)
class SteeringEvidenceValidityPolicy:
    """Explicit live-eligibility policy for vehicle steering response evidence.

    ``max_age_s`` is deliberately short. The only bounded reuse window already
    enforced by this project is the per-stage authorization lifetime (Entry
    authorization 10 min, Alignment authorization 30 min). Reusing a response
    measurement beyond the longest existing stage window has no measured basis,
    so 1800 s is used as a conservative operational bound, not a physical
    capability model. The historical 2026-12-02 CAP-16 evidence is far outside
    this window and is therefore offline-only until a new real measurement is
    captured.
    """

    policy_id: str = STEERING_EVIDENCE_VALIDITY_POLICY_ID
    max_age_s: float = 1800.0
    max_future_skew_s: float = 60.0
    min_sample_count: int = 200
    #: The high-command sample floor is a confidence heuristic, not a physical
    #: capability limit. CAP-18.03-08-05 run-06 produced 66 real paired
    #: high-command samples (support 31.99 deg) from three bounded Alignment
    #: rounds; the physical 45 deg limit, command clamp, support envelope and
    #: freshness TTL are unchanged.
    min_high_command_samples: int = 50
    min_support_envelope_deg: float = 20.0
    require_provenance: bool = True
    require_source_episode: bool = True
    require_telemetry_ref: bool = True
    require_measurement_method: bool = True

    def __post_init__(self) -> None:
        if type(self.policy_id) is not str or not self.policy_id.strip():
            raise ValueError("policy_id must be a non-blank string")
        for name in ("max_age_s", "max_future_skew_s", "min_support_envelope_deg"):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be a non-negative finite number")
        for name in ("min_sample_count", "min_high_command_samples"):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")


DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY = SteeringEvidenceValidityPolicy()


@dataclass(frozen=True)
class SteeringEvidenceExpectation:
    """The live vehicle/map/episode identity the evidence must match."""

    vehicle_id: str
    map_name: str
    episode_id: Optional[str] = None

    def __post_init__(self) -> None:
        for name in ("vehicle_id", "map_name"):
            value = getattr(self, name)
            if type(value) is not str or not value.strip():
                raise ValueError(f"{name} must be a non-blank string")
        if self.episode_id is not None and (
            type(self.episode_id) is not str or not self.episode_id.strip()
        ):
            raise ValueError("episode_id must be a non-blank string or None")


@dataclass(frozen=True)
class SteeringEvidenceValidity:
    """Result of the steering evidence validity check."""

    mode: str
    policy_id: str
    valid: bool
    live_eligible: bool
    structural_ok: bool
    freshness_ok: bool
    reasons: tuple[str, ...]
    captured_at: Optional[str]
    age_s: Optional[float]
    max_age_s: float
    source_id: str
    source_episode_id: Optional[str]

    def __post_init__(self) -> None:
        if self.mode not in (EVIDENCE_MODE_LIVE, EVIDENCE_MODE_OFFLINE):
            raise ValueError(f"unknown evidence mode {self.mode!r}")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.steering_evidence_validity.v1",
            "mode": self.mode,
            "policy_id": self.policy_id,
            "valid": bool(self.valid),
            "live_eligible": bool(self.live_eligible),
            "structural_ok": bool(self.structural_ok),
            "freshness_ok": bool(self.freshness_ok),
            "reasons": list(self.reasons),
            "captured_at": self.captured_at,
            "age_s": (
                None if self.age_s is None else round(float(self.age_s), 3)
            ),
            "max_age_s": round(float(self.max_age_s), 3),
            "source_id": self.source_id,
            "source_episode_id": self.source_episode_id,
        }


@dataclass(frozen=True)
class ClosedLoopEvidence:
    """Real response evidence used by the closed-loop layer.

    ``quality`` is one of ``REAL_CARLA_INFERRED_FROM_YAW``, ``SYNTHETIC`` or
    ``MISSING``. Only real evidence may produce ``FEASIBLE_CLOSED_LOOP``; a
    synthetic fixture can exercise the code path but is labelled and never
    claims real-vehicle support.

    A real record also carries its capture time, source run, telemetry file,
    measurement method and the support envelope it actually supports. These
    fields are what :func:`evaluate_steering_evidence_validity` checks before a
    live Entry recovery may use the record.
    """

    source_id: str
    provenance: tuple[str, ...]
    quality: str
    vehicle: str
    map_name: str
    speed_range_mps: tuple[float, float]
    sample_count: int
    high_command_sample_count: int
    response_ratio_low: float
    response_ratio_median: float
    response_ratio_high: float
    max_observed_command: float
    notes: str
    scope_notes: str
    captured_at: Optional[str] = None
    source_episode_id: Optional[str] = None
    source_telemetry_ref: Optional[str] = None
    measurement_method: Optional[str] = None
    support_envelope_deg: Optional[float] = None
    validity_policy: str = STEERING_EVIDENCE_VALIDITY_POLICY_ID
    #: Auditable per-phase qualification (forward-only, identity, freshness and
    #: completeness) that produced this record.
    phase_qualification: Optional[dict] = None
    #: Median command_interval.interval_sim_seconds of the contributing paired
    #: samples when available. Used only to bound telemetry exposure time; a
    #: missing value does not fabricate a measurement.
    sample_interval_s: Optional[float] = None
    #: Direction-resolved steering evidence derived from the same raw
    #: calibration population. When present it is authoritative: consumers must
    #: resolve LEFT/RIGHT (and forward/reverse) support per direction and never
    #: fall back to the pooled envelope for a directional demand.
    directional_evidence: Optional[Any] = None

    def __post_init__(self) -> None:
        if self.quality not in (
            EVIDENCE_QUALITY_REAL,
            EVIDENCE_QUALITY_SYNTHETIC,
            EVIDENCE_QUALITY_MISSING,
        ):
            raise ValueError(f"unknown evidence quality {self.quality!r}")
        for name in (
            "response_ratio_low",
            "response_ratio_median",
            "response_ratio_high",
        ):
            value = float(getattr(self, name))
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be positive finite")
        for name in (
            "captured_at",
            "source_episode_id",
            "source_telemetry_ref",
            "measurement_method",
        ):
            value = getattr(self, name)
            if value is not None and type(value) is not str:
                raise ValueError(f"{name} must be a string or None")
        if self.support_envelope_deg is not None:
            value = float(self.support_envelope_deg)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("support_envelope_deg must be positive finite")
        if type(self.validity_policy) is not str or not self.validity_policy.strip():
            raise ValueError("validity_policy must be a non-blank string")
        if self.phase_qualification is not None and not isinstance(
            self.phase_qualification, Mapping
        ):
            raise ValueError("phase_qualification must be a mapping or None")
        if self.sample_interval_s is not None:
            value = float(self.sample_interval_s)
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("sample_interval_s must be positive finite")

    @property
    def is_real(self) -> bool:
        return self.quality == EVIDENCE_QUALITY_REAL

    @property
    def vehicle_id(self) -> str:
        return self.vehicle

    @property
    def evidence_quality(self) -> str:
        return self.quality



CLOSED_LOOP_ANALYSIS_SCHEMA = "vln.carla.closed_loop_evidence_from_analysis.v1"


def _num(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _analysis_quantile(sorted_values: Sequence[float], q: float) -> float:
    if not sorted_values:
        raise ValueError("quantile requires at least one value")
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


@dataclass(frozen=True)
class DirectionalEvidenceEntry:
    """One direction-resolved steering evidence record (diagnostic-friendly)."""

    direction_key: str
    motion_mode: str
    turn_direction: str
    status: str
    qualified: bool
    reasons: tuple[str, ...] = ()
    total_records: int = 0
    usable_records: int = 0
    high_command_samples: int = 0
    independent_maneuvers: int = 0
    maneuver_ids: tuple[str, ...] = ()
    complete_maneuver_ids: tuple[str, ...] = ()
    partial_maneuver_ids: tuple[str, ...] = ()
    steering_command_distribution: Mapping[str, Any] = field(
        default_factory=dict
    )
    max_abs_command: Optional[float] = None
    response_ratio_low: Optional[float] = None
    response_ratio_median: Optional[float] = None
    response_ratio_high: Optional[float] = None
    support_envelope_deg: Optional[float] = None
    p10_support_deg: Optional[float] = None
    freshness_ok: bool = False
    age_s: Optional[float] = None
    oldest_age_s: Optional[float] = None
    timestamp_missing_count: int = 0
    max_age_s: Optional[float] = None
    captured_at: Optional[str] = None
    source_id: str = ""
    source_episode_id: Optional[str] = None
    source_telemetry_ref: Optional[str] = None
    qualification_policy: Optional[str] = None
    note: Optional[str] = None

    def to_metadata(self) -> dict:
        def _r(value: Optional[float], digits: int = 6) -> Optional[float]:
            return None if value is None else round(float(value), digits)

        return {
            "schema": "vln.carla.directional_evidence_entry.v1",
            "direction_key": self.direction_key,
            "motion_mode": self.motion_mode,
            "turn_direction": self.turn_direction,
            "status": self.status,
            "qualified": bool(self.qualified),
            "reasons": list(self.reasons),
            "total_records": int(self.total_records),
            "usable_records": int(self.usable_records),
            "independent_maneuvers": int(self.independent_maneuvers),
            "maneuver_ids": list(self.maneuver_ids),
            "complete_maneuver_ids": list(self.complete_maneuver_ids),
            "partial_maneuver_ids": list(self.partial_maneuver_ids),
            "steering_command_distribution": dict(
                self.steering_command_distribution
            ),
            "max_abs_command": _r(self.max_abs_command),
            "high_command_samples": int(self.high_command_samples),
            "response_ratio_low": _r(self.response_ratio_low),
            "response_ratio_median": _r(self.response_ratio_median),
            "response_ratio_high": _r(self.response_ratio_high),
            "support_envelope_deg": _r(self.support_envelope_deg, 4),
            "p10_support_deg": _r(self.p10_support_deg, 4),
            "freshness_ok": bool(self.freshness_ok),
            "age_s": _r(self.age_s, 3),
            "oldest_age_s": _r(self.oldest_age_s, 3),
            "timestamp_missing_count": int(self.timestamp_missing_count),
            "max_age_s": _r(self.max_age_s, 3),
            "captured_at": self.captured_at,
            "source_id": self.source_id,
            "source_episode_id": self.source_episode_id,
            "source_telemetry_ref": self.source_telemetry_ref,
            "qualification_policy": self.qualification_policy,
            "note": self.note,
        }


@dataclass(frozen=True)
class DirectionalSteeringEvidence:
    """LEFT / RIGHT / POOLED steering evidence from the same raw records."""

    entries: Mapping[str, DirectionalEvidenceEntry] = field(default_factory=dict)
    schema: str = DIRECTIONAL_EVIDENCE_SCHEMA
    source_id: str = ""
    source_episode_id: Optional[str] = None
    source_telemetry_ref: Optional[str] = None
    captured_at: Optional[str] = None
    policy_id: str = STEERING_EVIDENCE_VALIDITY_POLICY_ID
    notes: tuple[str, ...] = ()

    def entry(
        self, motion_mode: str, turn_direction: str
    ) -> Optional[DirectionalEvidenceEntry]:
        motion = str(motion_mode or "").strip().upper()
        turn = str(turn_direction or "").strip().upper()
        key = DIRECTION_KEYS.get((motion, turn))
        if key is None:
            return None
        value = self.entries.get(key)
        if isinstance(value, DirectionalEvidenceEntry):
            return value
        return None

    def to_metadata(self) -> dict:
        entries = {}
        for key in (
            "forward_left",
            "forward_right",
            "reverse_left",
            "reverse_right",
            "pooled",
        ):
            entry = self.entries.get(key)
            entries[key] = (
                entry.to_metadata()
                if isinstance(entry, DirectionalEvidenceEntry)
                else None
            )
        return {
            "schema": self.schema,
            "source_id": self.source_id,
            "source_episode_id": self.source_episode_id,
            "source_telemetry_ref": self.source_telemetry_ref,
            "captured_at": self.captured_at,
            "policy_id": self.policy_id,
            "entries": entries,
            "notes": list(self.notes),
        }


def direction_key(
    motion_mode: Optional[str], turn_direction: Optional[str]
) -> Optional[str]:
    motion = str(motion_mode or "").strip().upper()
    turn = str(turn_direction or "").strip().upper()
    return DIRECTION_KEYS.get((motion, turn))


def _directional_sample_numbers(
    sample: Mapping[str, Any],
) -> tuple[Optional[float], Optional[float]]:
    values = sample.get("values")
    if not isinstance(values, Mapping):
        return None, None
    steer = _num((values.get("steer_reference") or {}).get("value"))
    yaw_implied = _num(
        (values.get("yaw_implied_steer_ratio") or {}).get("value")
    )
    return steer, yaw_implied


def _directional_entry(
    samples: Sequence[Mapping[str, Any]],
    *,
    motion_mode: str,
    turn_direction: str,
    direction_name: str,
    policy: SteeringEvidenceValidityPolicy,
    now_utc: datetime,
    min_high_command: float,
    source_id: str,
    source_episode_id: Optional[str],
    source_telemetry_ref: Optional[str],
    include_all: bool = False,
) -> DirectionalEvidenceEntry:
    selected: list[Mapping[str, Any]] = []
    for sample in samples:
        if not isinstance(sample, Mapping):
            continue
        physics = sample.get("physics")
        physics = physics if isinstance(physics, Mapping) else {}
        usable = sample.get("usable")
        usable = usable if isinstance(usable, Mapping) else {}
        flags = set(sample.get("flags") or ())
        if usable.get("steer_response") is not True:
            continue
        if "DIRECTION_INCONSISTENT" in flags:
            continue
        if sample.get("status") not in (None, "VALID"):
            continue
        if physics.get("direction_consistency") == "INCONSISTENT":
            continue
        if not include_all:
            if physics.get("motion_direction") != motion_mode:
                continue
            if turn_direction != TURN_UNKNOWN:
                yaw_direction = physics.get("yaw_direction")
                expected = (
                    "POSITIVE" if turn_direction == TURN_LEFT else "NEGATIVE"
                )
                if yaw_direction != expected:
                    continue
            elif motion_mode == MOTION_FORWARD and physics.get(
                "yaw_direction"
            ) not in ("POSITIVE", "NEGATIVE", "NEUTRAL", None):
                continue
        selected.append(sample)

    ratios: list[float] = []
    high_ratios: list[float] = []
    commands: list[float] = []
    maneuvers: set[str] = set()
    partial_maneuvers: set[str] = set()
    received_times: list[datetime] = []
    timestamp_missing_count = 0
    for sample in selected:
        steer, yaw_implied = _directional_sample_numbers(sample)
        if steer is not None:
            commands.append(abs(float(steer)))
        if (
            steer is None
            or yaw_implied is None
            or abs(steer) <= 1e-9
        ):
            continue
        ratio = abs(yaw_implied) / abs(steer)
        if not math.isfinite(ratio) or ratio <= 0.0:
            continue
        ratios.append(ratio)
        if abs(steer) >= float(min_high_command) - 1e-12:
            high_ratios.append(ratio)
        experiment = sample.get("experiment")
        provenance = sample.get("provenance")
        step_id = None
        request_id = None
        if isinstance(experiment, Mapping) and experiment.get("step_id"):
            step_id = str(experiment.get("step_id"))
        if isinstance(provenance, Mapping) and provenance.get("request_id"):
            request_id = str(provenance.get("request_id"))
        if step_id and request_id:
            maneuver_id = f"{request_id}:{step_id}"
        elif step_id:
            maneuver_id = step_id
        else:
            maneuver_id = request_id
        maneuver_key = maneuver_id or "unknown_maneuver"
        maneuvers.add(maneuver_key)
        step_completion = None
        if isinstance(experiment, Mapping):
            step_completion = experiment.get("step_completion")
        if step_completion is None and isinstance(provenance, Mapping):
            step_completion = provenance.get("step_completion")
        if str(step_completion or "").strip().upper() == "PARTIAL":
            partial_maneuvers.add(maneuver_key)
        if isinstance(provenance, Mapping):
            text = provenance.get("received_utc")
            parsed_time = None
            if isinstance(text, str) and text.strip():
                try:
                    parsed_time = _parse_captured_at(text)
                except (TypeError, ValueError):
                    parsed_time = None
            if parsed_time is None:
                timestamp_missing_count += 1
            else:
                received_times.append(parsed_time)
        else:
            timestamp_missing_count += 1

    complete_maneuvers = maneuvers - partial_maneuvers
    captured_at = (
        max(received_times).isoformat() if received_times else None
    )
    freshness_ok = False
    age_s: Optional[float] = None
    oldest_age_s: Optional[float] = None
    if received_times:
        newest_age = (now_utc - max(received_times).astimezone(timezone.utc)).total_seconds()
        oldest_age = (now_utc - min(received_times).astimezone(timezone.utc)).total_seconds()
        age_s = newest_age
        oldest_age_s = oldest_age
        freshness_ok = bool(
            timestamp_missing_count == 0
            and newest_age >= -float(policy.max_future_skew_s)
            and oldest_age >= -float(policy.max_future_skew_s)
            and newest_age <= float(policy.max_age_s)
            and oldest_age <= float(policy.max_age_s)
        )

    reasons: list[str] = []
    low = median = high = support = None
    if not selected or not ratios:
        status = "UNKNOWN"
        reasons.append("directional_samples_missing")
    else:
        high_sorted = sorted(high_ratios)
        low = (
            _analysis_quantile(high_sorted, 0.10)
            if high_sorted
            else None
        )
        median = (
            _analysis_quantile(high_sorted, 0.50)
            if high_sorted
            else None
        )
        high = (
            _analysis_quantile(high_sorted, 0.90)
            if high_sorted
            else None
        )
        if low is not None:
            model = SteeringModel.from_production()
            support = (
                low
                * model.max_steer_deg
                * model.command_limit
            )
        if captured_at is None:
            reasons.append("directional_captured_at_missing")
        elif not freshness_ok:
            reasons.append(
                f"directional_evidence_not_fresh:age_s={age_s}"
                f";oldest_age_s={oldest_age_s}"
                f";missing_timestamp_samples={timestamp_missing_count}"
            )
        if len(ratios) < int(policy.min_sample_count):
            reasons.append(
                "directional_usable_samples_insufficient:"
                f"{len(ratios)}<{int(policy.min_sample_count)}"
            )
        if len(high_ratios) < int(policy.min_high_command_samples):
            reasons.append(
                "directional_high_command_samples_insufficient:"
                f"{len(high_ratios)}<{int(policy.min_high_command_samples)}"
            )
        if support is None or support < float(
            policy.min_support_envelope_deg
        ) - 1e-9:
            reasons.append(
                "directional_support_envelope_insufficient:"
                f"{support}<{float(policy.min_support_envelope_deg)}"
            )
        if len(complete_maneuvers) < MIN_DIRECTIONAL_INDEPENDENT_MANEUVERS:
            reasons.append(
                "directional_independent_maneuvers_insufficient:"
                f"{len(complete_maneuvers)}<{MIN_DIRECTIONAL_INDEPENDENT_MANEUVERS}"
            )
        if not reasons:
            status = "QUALIFIED"
        elif any("not_fresh" in item or "captured_at_missing" in item for item in reasons) and all(
            not item.startswith(("directional_usable", "directional_high", "directional_support", "directional_independent"))
            for item in reasons
        ):
            status = "EXPIRED"
        else:
            status = "INSUFFICIENT"

    # Steering command sign distribution is diagnostic only; direction is
    # always classified from the actual motion/yaw records above.
    signs = []
    for sample in selected:
        steer, _ = _directional_sample_numbers(sample)
        if steer is not None:
            signs.append(1 if steer > 1e-9 else (-1 if steer < -1e-9 else 0))
    distribution = {
        "count": len(commands),
        "min_abs": min(commands) if commands else None,
        "max_abs": max(commands) if commands else None,
        "median_abs": (
            _analysis_quantile(sorted(commands), 0.50)
            if commands
            else None
        ),
        "high_command_count": len(high_ratios),
        "high_command_threshold": float(min_high_command),
        "command_sign_counts": {
            "positive": sum(1 for s in signs if s > 0),
            "negative": sum(1 for s in signs if s < 0),
            "zero": sum(1 for s in signs if s == 0),
        },
    }

    return DirectionalEvidenceEntry(
        direction_key=direction_name,
        motion_mode=motion_mode,
        turn_direction=turn_direction,
        status=status,
        qualified=status == "QUALIFIED",
        reasons=tuple(dict.fromkeys(reasons)),
        total_records=len(selected),
        usable_records=len(ratios),
        high_command_samples=len(high_ratios),
        independent_maneuvers=len(complete_maneuvers),
        maneuver_ids=tuple(sorted(maneuvers)),
        complete_maneuver_ids=tuple(sorted(complete_maneuvers)),
        partial_maneuver_ids=tuple(sorted(partial_maneuvers)),
        steering_command_distribution=distribution,
        max_abs_command=max(commands) if commands else None,
        response_ratio_low=low,
        response_ratio_median=median,
        response_ratio_high=high,
        support_envelope_deg=support,
        p10_support_deg=support,
        freshness_ok=freshness_ok,
        age_s=age_s,
        oldest_age_s=oldest_age_s,
        timestamp_missing_count=timestamp_missing_count,
        max_age_s=float(policy.max_age_s),
        captured_at=captured_at,
        source_id=source_id,
        source_episode_id=source_episode_id,
        source_telemetry_ref=source_telemetry_ref,
        qualification_policy=policy.policy_id,
        note=(
            "direction classified from actual motion/yaw records; "
            "steering command signs reported for diagnostics only"
        ),
    )


def directional_evidence_from_samples(
    samples: Sequence[Mapping[str, Any]],
    *,
    all_samples: Optional[Sequence[Mapping[str, Any]]] = None,
    policy: Optional[SteeringEvidenceValidityPolicy] = None,
    now_utc: Optional[datetime] = None,
    min_high_command: float = 0.6,
    source_id: str = "paired_telemetry_analysis",
    source_episode_id: Optional[str] = None,
    source_telemetry_ref: Optional[str] = None,
) -> DirectionalSteeringEvidence:
    """Build LEFT / RIGHT / POOLED evidence from real telemetry samples.

    ``samples`` must be the already-qualified forward population (the same
    population the pooled closed-loop envelope consumes).  Direction is
    classified by the measured yaw direction (POSITIVE=LEFT, NEGATIVE=RIGHT
    for forward motion), never by steering command sign.  Reverse directions
    remain UNKNOWN because the recorder contract leaves the physical reverse
    steering sign unmeasured.
    """

    policy = policy or DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY
    now = datetime.now(timezone.utc) if now_utc is None else now_utc
    if now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    else:
        now = now.astimezone(timezone.utc)
    source_samples = tuple(
        item for item in samples if isinstance(item, Mapping)
    )
    entries: dict[str, DirectionalEvidenceEntry] = {}
    for motion, turn, key in (
        (MOTION_FORWARD, TURN_LEFT, "forward_left"),
        (MOTION_FORWARD, TURN_RIGHT, "forward_right"),
    ):
        entries[key] = _directional_entry(
            source_samples,
            motion_mode=motion,
            turn_direction=turn,
            direction_name=key,
            policy=policy,
            now_utc=now,
            min_high_command=min_high_command,
            source_id=source_id,
            source_episode_id=source_episode_id,
            source_telemetry_ref=source_telemetry_ref,
        )
    entries["pooled"] = _directional_entry(
        source_samples,
        motion_mode=MOTION_FORWARD,
        turn_direction=TURN_UNKNOWN,
        direction_name="pooled",
        policy=policy,
        now_utc=now,
        min_high_command=min_high_command,
        source_id=source_id,
        source_episode_id=source_episode_id,
        source_telemetry_ref=source_telemetry_ref,
        include_all=True,
    )
    # Reverse steering sign is unmeasured by the recorder contract: report the
    # raw reverse counts for traceability but never claim reverse support.
    reverse_pool = tuple(
        item
        for item in (all_samples if all_samples is not None else source_samples)
        if isinstance(item, Mapping)
        and isinstance(item.get("physics"), Mapping)
        and item["physics"].get("motion_direction") == MOTION_REVERSE
    )
    reverse_usable = 0
    reverse_commands: list[float] = []
    reverse_maneuvers: set[str] = set()
    for sample in reverse_pool:
        usable = sample.get("usable")
        if isinstance(usable, Mapping) and usable.get("steer_response") is True:
            steer, yaw_implied = _directional_sample_numbers(sample)
            if steer is not None:
                reverse_commands.append(abs(float(steer)))
            if steer is not None and yaw_implied is not None and abs(steer) > 1e-9:
                reverse_usable += 1
            experiment = sample.get("experiment")
            provenance = sample.get("provenance")
            step_id = (
                str(experiment.get("step_id"))
                if isinstance(experiment, Mapping) and experiment.get("step_id")
                else None
            )
            request_id = (
                str(provenance.get("request_id"))
                if isinstance(provenance, Mapping) and provenance.get("request_id")
                else None
            )
            if step_id and request_id:
                reverse_maneuvers.add(f"{request_id}:{step_id}")
            elif step_id:
                reverse_maneuvers.add(step_id)
            elif request_id:
                reverse_maneuvers.add(request_id)
    for turn, key in (
        (TURN_LEFT, "reverse_left"),
        (TURN_RIGHT, "reverse_right"),
    ):
        entries[key] = DirectionalEvidenceEntry(
            direction_key=key,
            motion_mode=MOTION_REVERSE,
            turn_direction=turn,
            status="UNKNOWN",
            qualified=False,
            reasons=(
                "reverse_steering_sign_unmeasured",
                "reverse_direction_not_classified_from_unverified_sign",
            ),
            total_records=len(reverse_pool),
            usable_records=reverse_usable,
            high_command_samples=sum(
                1 for value in reverse_commands if value >= float(min_high_command)
            ),
            independent_maneuvers=len(reverse_maneuvers),
            maneuver_ids=tuple(sorted(reverse_maneuvers)),
            steering_command_distribution={
                "count": len(reverse_commands),
                "max_abs": max(reverse_commands) if reverse_commands else None,
            },
            max_abs_command=max(reverse_commands) if reverse_commands else None,
            freshness_ok=False,
            max_age_s=float(policy.max_age_s),
            source_id=source_id,
            source_episode_id=source_episode_id,
            source_telemetry_ref=source_telemetry_ref,
            qualification_policy=policy.policy_id,
            note=(
                "recorder contract leaves physical reverse steering sign "
                "unmeasured; reverse left/right support is UNKNOWN"
            ),
        )
    pooled_captured = entries["pooled"].captured_at
    return DirectionalSteeringEvidence(
        entries=entries,
        source_id=source_id,
        source_episode_id=source_episode_id,
        source_telemetry_ref=source_telemetry_ref,
        captured_at=pooled_captured,
        policy_id=policy.policy_id,
        notes=(
            "forward direction derived from actual yaw change while moving "
            "forward; pooled entry is diagnostic and must not be used for a "
            "directional demand",
        ),
    )


def resolve_directional_support(
    evidence: Any,
    motion_mode: Optional[str],
    turn_direction: Optional[str],
) -> dict:
    """Resolve the authoritative support for one motion/turn direction."""

    motion = str(motion_mode or "").strip().upper()
    turn = str(turn_direction or "").strip().upper()
    key = DIRECTION_KEYS.get((motion, turn))
    base = {
        "direction_key": key,
        "motion_mode": motion,
        "turn_direction": turn,
        "status": LAYER_UNKNOWN,
        "qualified": False,
        "support_envelope_deg": None,
        "support_upper_envelope_deg": None,
        "reasons": (),
        "record": None,
    }
    if key is None:
        base["reasons"] = ("direction_not_specified",)
        return base
    directional = getattr(evidence, "directional_evidence", None)
    if directional is None and isinstance(evidence, Mapping):
        directional = evidence.get("directional_evidence")
    if directional is None:
        base["reasons"] = ("directional_evidence_absent",)
        return base
    entry: Any
    if isinstance(directional, DirectionalSteeringEvidence):
        entry = directional.entry(motion, turn)
    elif isinstance(directional, Mapping):
        entries = directional.get("entries")
        entry = entries.get(key) if isinstance(entries, Mapping) else directional.get(key)
    else:
        entry = None
    if entry is None:
        base["reasons"] = ("directional_entry_missing",)
        return base
    if isinstance(entry, DirectionalEvidenceEntry):
        status = entry.status
        support = entry.support_envelope_deg
        qualified = entry.qualified
        reasons = entry.reasons
        ratio_high = entry.response_ratio_high
        record_meta = entry.to_metadata()
    elif isinstance(entry, Mapping):
        status = str(entry.get("status") or "UNKNOWN")
        support = _num(entry.get("support_envelope_deg"))
        qualified = bool(entry.get("qualified") is True and status == "QUALIFIED")
        reasons = tuple(str(item) for item in entry.get("reasons") or ())
        ratio_high = _num(entry.get("response_ratio_high"))
        record_meta = dict(entry)
    else:
        base["reasons"] = ("directional_entry_invalid",)
        return base
    model = SteeringModel.from_production()
    upper = (
        None
        if ratio_high is None
        else ratio_high * model.max_steer_deg * model.command_limit
    )
    base.update(
        {
            "status": status,
            "qualified": bool(qualified),
            "support_envelope_deg": (
                None if support is None else round(float(support), 4)
            ),
            "support_upper_envelope_deg": (
                None if upper is None else round(float(upper), 4)
            ),
            "reasons": tuple(reasons),
            "record": record_meta,
        }
    )
    return base


def directional_required_steer_support(
    evidence: Any,
    *,
    motion_mode: Optional[str],
    turn_direction: Optional[str],
    required_steer_deg: Optional[float],
    model: Optional[SteeringModel] = None,
) -> dict:
    """Compare one direction's steering demand with that direction's evidence.

    Returns ``status`` in {FEASIBLE, UNKNOWN, INFEASIBLE}.  A zero/near-zero
    demand needs no directional steering support.  Missing or unqualified
    directional evidence never falls back to the pooled envelope.
    """

    if required_steer_deg is None:
        return {
            "status": LAYER_UNKNOWN,
            "direction_key": None,
            "required_steer_deg": None,
            "support_envelope_deg": None,
            "reasons": ("directional_required_steer_unavailable",),
            "resolution": None,
        }
    try:
        demand = float(required_steer_deg)
    except (TypeError, ValueError):
        return {
            "status": LAYER_UNKNOWN,
            "direction_key": None,
            "required_steer_deg": None,
            "support_envelope_deg": None,
            "reasons": ("directional_required_steer_invalid",),
            "resolution": None,
        }
    motion = str(motion_mode or "").strip().upper()
    turn = str(turn_direction or "").strip().upper()
    key = DIRECTION_KEYS.get((motion, turn))
    if demand <= 1e-9:
        return {
            "status": LAYER_FEASIBLE,
            "direction_key": key,
            "required_steer_deg": round(demand, 4),
            "support_envelope_deg": 0.0,
            "reasons": (),
            "resolution": None,
        }
    resolution = resolve_directional_support(evidence, motion, turn)
    if not resolution.get("qualified") or resolution.get(
        "support_envelope_deg"
    ) is None:
        reasons = list(resolution.get("reasons") or ())
        if not reasons:
            reasons = ["directional_evidence_not_qualified"]
        if resolution.get("status") == "ABSENT":
            reason = f"directional_evidence_absent:{key}"
        else:
            reason = (
                f"directional_evidence_{str(resolution.get('status')).lower()}:"
                f"{key}:" + ",".join(str(item) for item in reasons[:3])
            )
        return {
            "status": LAYER_UNKNOWN,
            "direction_key": key,
            "required_steer_deg": round(demand, 4),
            "support_envelope_deg": resolution.get("support_envelope_deg"),
            "reasons": (reason,),
            "resolution": resolution,
        }
    support = float(resolution["support_envelope_deg"])
    upper = resolution.get("support_upper_envelope_deg")
    upper_value = support if upper is None else max(float(upper), support)
    if demand <= support + 1e-9:
        return {
            "status": LAYER_FEASIBLE,
            "direction_key": key,
            "required_steer_deg": round(demand, 4),
            "support_envelope_deg": round(support, 4),
            "reasons": (),
            "resolution": resolution,
        }
    if demand > upper_value + 1e-9:
        return {
            "status": LAYER_INFEASIBLE,
            "direction_key": key,
            "required_steer_deg": round(demand, 4),
            "support_envelope_deg": round(support, 4),
            "reasons": (
                "directional_required_steer_exceeds_observed_response:"
                f"{key}:{demand:.3f}>{upper_value:.3f}",
            ),
            "resolution": resolution,
        }
    return {
        "status": LAYER_UNKNOWN,
        "direction_key": key,
        "required_steer_deg": round(demand, 4),
        "support_envelope_deg": round(support, 4),
        "reasons": (
            "directional_required_steer_inside_evidence_gap:"
            f"{key}:{support:.3f}<{demand:.3f}<={upper_value:.3f}",
        ),
        "resolution": resolution,
    }


def closed_loop_evidence_from_analysis(
    report: Mapping[str, Any],
    *,
    vehicle_id: str,
    map_name: str,
    source_episode_id: Optional[str] = None,
    source_telemetry_ref: Optional[str] = None,
    captured_at: Optional[str] = None,
    measurement_method: str = (
        "delta_eff = atan(wheelbase * yaw_rate / speed); "
        "ratio = |delta_eff| / (MAX_STEER_EFF * |steer|)"
    ),
    min_high_command: float = 0.6,
    min_usable_samples: int = 200,
    min_high_command_samples: int = 50,
    require_forward_phases: bool = True,
    max_phase_age_s: Optional[float] = None,
    now_utc: Optional[datetime] = None,
) -> ClosedLoopEvidence:
    """Build conservative closed-loop evidence from a paired-telemetry report.

    The high-command (|steer| >= ``min_high_command``) response ratios are
    computed with the same formula used by the historical production record.
    The low quantile is the support boundary; values above it are never
    extrapolated. The report must already be the fresh, paired analyzer output.

    With ``require_forward_phases`` (the production default) each telemetry
    phase is qualified independently: only complete, identity-consistent,
    paired FORWARD samples may contribute. A reverse phase in the same
    transaction is excluded on its own without discarding the forward phase.
    ``max_phase_age_s`` additionally drops phases older than the unchanged
    freshness window instead of pooling them behind a newer timestamp.
    """

    if not isinstance(report, Mapping):
        raise TypeError("report must be a mapping")
    samples = report.get("sample_records")
    if not isinstance(samples, Sequence) or not samples:
        raise ValueError("report has no sample_records")
    all_report_samples = tuple(report.get("sample_records") or ())
    phase_qualification: Optional[dict] = None
    if require_forward_phases:
        from vln.carla.steering_response_analysis import (
            qualify_motion_phases,
        )

        samples, phase_qualification = qualify_motion_phases(
            report,
            require_forward=True,
            max_phase_age_s=max_phase_age_s,
            now_utc=now_utc,
        )
        if not samples:
            raise ValueError(
                "no qualified FORWARD telemetry phase: "
                f"total={phase_qualification.get('total_samples')}"
            )
    evidence_block = report.get("evidence")
    evidence_block = evidence_block if isinstance(evidence_block, Mapping) else {}
    capture = evidence_block.get("capture_provenance")
    capture = capture if isinstance(capture, Mapping) else {}
    if captured_at is None:
        qualified_times = []
        for sample in samples:
            provenance = (
                sample.get("provenance")
                if isinstance(sample, Mapping)
                else None
            )
            if not isinstance(provenance, Mapping):
                continue
            try:
                qualified_times.append(
                    _parse_captured_at(str(provenance.get("received_utc") or ""))
                )
            except (TypeError, ValueError):
                continue
        if qualified_times:
            captured_at = max(qualified_times).isoformat()
    if captured_at is None:
        captured_at = capture.get("last_captured_utc")
    if not isinstance(captured_at, str) or not captured_at.strip():
        raise ValueError("report has no capture timestamp")
    source_files = tuple(
        str(item)
        for item in (evidence_block.get("source_files") or ())
        if isinstance(item, str)
    )
    if source_telemetry_ref is None:
        source_telemetry_ref = (
            "; ".join(source_files) if source_files else None
        )
    if not isinstance(source_telemetry_ref, str) or not source_telemetry_ref.strip():
        raise ValueError("report has no telemetry reference")

    ratios: list[float] = []
    high_ratios: list[float] = []
    speeds: list[float] = []
    sample_intervals: list[float] = []
    max_command = 0.0
    usable_count = 0
    for sample in samples:
        if not isinstance(sample, Mapping):
            continue
        usable = sample.get("usable")
        if not isinstance(usable, Mapping) or not usable.get("steer_response"):
            continue
        values = sample.get("values")
        values = values if isinstance(values, Mapping) else {}
        steer = _num((values.get("steer_reference") or {}).get("value"))
        yaw_implied = _num(
            (values.get("yaw_implied_steer_ratio") or {}).get("value")
        )
        if steer is None or yaw_implied is None or abs(steer) <= 1e-9:
            continue
        usable_count += 1
        ratio = abs(yaw_implied) / abs(steer)
        if not math.isfinite(ratio) or ratio <= 0.0:
            continue
        ratios.append(ratio)
        max_command = max(max_command, abs(steer))
        if abs(steer) >= float(min_high_command):
            high_ratios.append(ratio)
        speed = _num(
            (values.get("speed_horizontal_pre_mps") or {}).get("value")
        )
        if speed is not None and speed > 0.0:
            speeds.append(speed)
        interval = _num(
            (values.get("sample_interval_s") or {}).get("value")
        )
        if interval is not None and interval > 0.0:
            sample_intervals.append(interval)
    if usable_count < int(min_usable_samples):
        raise ValueError(
            f"paired usable samples insufficient: {usable_count}"
            f"<{int(min_usable_samples)}"
        )
    if len(high_ratios) < int(min_high_command_samples):
        raise ValueError(
            f"high-command samples insufficient: {len(high_ratios)}"
            f"<{int(min_high_command_samples)}"
        )
    high_ratios.sort()
    low = _analysis_quantile(high_ratios, 0.10)
    median = _analysis_quantile(high_ratios, 0.50)
    high = _analysis_quantile(high_ratios, 0.90)
    support = (
        low
        * math.degrees(MAX_STEER_EFF)
        * float(STEER_COMMAND_LIMIT)
    )
    if not math.isfinite(support) or support <= 0.0:
        raise ValueError("derived support envelope is not positive")
    speed_range = (
        (min(speeds), max(speeds)) if speeds else (0.0, 0.0)
    )
    evidence = ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=tuple(
            dict.fromkeys((*source_files, source_telemetry_ref))
        ),
        quality=EVIDENCE_QUALITY_REAL,
        vehicle=vehicle_id,
        map_name=map_name,
        speed_range_mps=(float(speed_range[0]), float(speed_range[1])),
        sample_count=usable_count,
        high_command_sample_count=len(high_ratios),
        response_ratio_low=low,
        response_ratio_median=median,
        response_ratio_high=high,
        max_observed_command=max_command,
        notes=(
            "derived from the paired analyzer report: high-command "
            f"(|steer|>={min_high_command}) n={len(high_ratios)}, "
            f"p10={low:.6f}, median={median:.6f}, p90={high:.6f}, "
            f"max |steer|={max_command:.6f}; "
            + (
                "forward-qualified samples "
                f"{phase_qualification.get('qualified_samples')}/"
                f"{phase_qualification.get('total_samples')}"
                if phase_qualification is not None
                else "unqualified sample scope"
            )
        ),
        scope_notes=(
            "single vehicle/scene/run; values above the observed high-command "
            "range are not extrapolated"
        ),
        captured_at=captured_at,
        source_episode_id=source_episode_id,
        source_telemetry_ref=source_telemetry_ref,
        measurement_method=measurement_method,
        support_envelope_deg=support,
        phase_qualification=phase_qualification,
        sample_interval_s=(
            round(_analysis_quantile(sorted(sample_intervals), 0.50), 6)
            if sample_intervals
            else None
        ),
    )
    directional_now = (
        datetime.now(timezone.utc)
        if now_utc is None
        else (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    )
    directional = directional_evidence_from_samples(
        samples,
        all_samples=all_report_samples,
        policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
        now_utc=directional_now,
        min_high_command=min_high_command,
        source_id=evidence.source_id,
        source_episode_id=source_episode_id,
        source_telemetry_ref=source_telemetry_ref,
    )
    return replace(evidence, directional_evidence=directional)


#: Derived from the real CAP-16-01-04 run-01 Entry records. The archive holds
#: two Kernel transactions; the vehicle payload of the executed segment carries
#: 326 per-tick records, of which 268 are usable speed/steer samples (nonzero
#: motion, nonzero steer). For those samples
#: ``delta_eff = atan(wheelbase * yaw_rate / speed)`` and
#: ``ratio = |delta_eff| / (MAX_STEER_EFF * |steer|)``. The wheel-angle sensor
#: is unreliable in CARLA, so this is inferred from yaw, not measured at the
#: wheel.
#:
#: Quantiles are recomputed with **linear interpolation between order
#: statistics (Hyndman-Fan type 7)**: for ``n`` sorted values and probability
#: ``p``, ``h = p*(n-1)``, ``q = v[floor(h)] + (h-floor(h))*(v[ceil(h)]-v[floor(h)])``.
#: On the 200 high-command (``|steer| >= 0.6``) samples this gives
#: p10 = 0.772884, median = 0.849753, p90 = 0.976580. It is one run on one
#: scene, so only a conservative band is used: the low ratio claims
#: feasibility, the high ratio proves infeasibility, and the gap stays UNKNOWN.
PRODUCTION_CLOSED_LOOP_EVIDENCE = ClosedLoopEvidence(
    source_id="cap-16-01-04/run-01-entry-only",
    provenance=(
        "docs/evidence/cap-16-01-04/carla/run-01-entry-only/"
        "kernel_bridge_transactions.jsonl",
        "docs/evidence/cap-16-01-05/REPORT.md",
    ),
    quality="REAL_CARLA_INFERRED_FROM_YAW",
    vehicle="vehicle.dodge.charger",
    map_name="Carla/Maps/UndergroundCarPark",
    speed_range_mps=(0.10, 0.50),
    sample_count=268,
    high_command_sample_count=200,
    response_ratio_low=0.772884,
    response_ratio_median=0.849753,
    response_ratio_high=0.976580,
    max_observed_command=0.816,
    notes=(
        "delta_eff inferred from yaw-rate/wheelbase/speed; high-command "
        "(>=0.6) n=200, p10=0.772884, median=0.849753, p90=0.976580 "
        "(linear-interpolation / type-7 quantiles); max |steer|=0.816"
    ),
    scope_notes=(
        "single vehicle, single map, one real run on the kinked ARC_INSERTION "
        "route; the demand exceeded this band and under-tracked, so the band "
        "is a lower-bound capability estimate, not a certified maximum"
    ),
    # Real values read from the archived run (result.json / run.log and the
    # first Kernel transaction). The capture instant is the transaction that
    # produced the 326 per-tick records, not a filesystem timestamp.
    captured_at="2026-12-02T05:03:59.577522+00:00",
    source_episode_id="cap-16-01-04",
    source_telemetry_ref=(
        "docs/evidence/cap-16-01-04/carla/run-01-entry-only/"
        "kernel_bridge_transactions.jsonl"
    ),
    measurement_method=(
        "yaw_rate_inferred: delta_eff = atan(wheelbase * yaw_rate / speed); "
        "ratio = |delta_eff| / (MAX_STEER_EFF * |steer|)"
    ),
    support_envelope_deg=31.301802,
    validity_policy=STEERING_EVIDENCE_VALIDITY_POLICY_ID,
)


def _parse_captured_at(value: str) -> datetime:
    text = value.strip()
    if not text:
        raise ValueError("empty capture timestamp")
    # A bare date has no defensible measurement instant.
    if "T" not in text and " " not in text:
        raise ValueError("capture timestamp has no time component")
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    parsed = datetime.fromisoformat(text)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def evaluate_steering_evidence_validity(
    evidence: Optional["ClosedLoopEvidence"],
    *,
    mode: str = EVIDENCE_MODE_LIVE,
    policy: Optional[SteeringEvidenceValidityPolicy] = None,
    now_utc: Optional[datetime] = None,
    expectation: Optional[SteeringEvidenceExpectation] = None,
) -> SteeringEvidenceValidity:
    """Decide whether a steering evidence record may drive a live Entry.

    ``mode="live"`` requires a real, identity-matched and fresh record.
    ``mode="offline"`` accepts a structurally complete historical record for
    replay/research but always reports ``live_eligible=False``. Synthetic or
    mismatched records are invalid in both modes.
    """

    if mode not in (EVIDENCE_MODE_LIVE, EVIDENCE_MODE_OFFLINE):
        raise ValueError(f"unknown evidence mode {mode!r}")
    policy = policy or DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY
    if now_utc is None:
        now = datetime.now(timezone.utc)
    elif isinstance(now_utc, datetime):
        now = (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    else:
        raise ValueError("now_utc must be a datetime or None")

    reasons: list[str] = []
    structural = True
    freshness = True
    identity_ok = True
    captured_at: Optional[str] = None
    age_s: Optional[float] = None
    source_id = ""
    source_episode_id: Optional[str] = None

    if evidence is None:
        reasons.append("evidence_missing")
        return SteeringEvidenceValidity(
            mode=mode,
            policy_id=policy.policy_id,
            valid=False,
            live_eligible=False,
            structural_ok=False,
            freshness_ok=False,
            reasons=tuple(reasons),
            captured_at=None,
            age_s=None,
            max_age_s=float(policy.max_age_s),
            source_id="",
            source_episode_id=None,
        )

    source_id = str(getattr(evidence, "source_id", "") or "")
    source_episode_id = getattr(evidence, "source_episode_id", None)
    captured_at = getattr(evidence, "captured_at", None)

    if getattr(evidence, "quality", None) != EVIDENCE_QUALITY_REAL:
        structural = False
        reasons.append("evidence_not_real")
    if not source_id.strip():
        structural = False
        reasons.append("evidence_source_id_missing")
    if str(getattr(evidence, "validity_policy", "")) != policy.policy_id:
        structural = False
        reasons.append("evidence_validity_policy_mismatch")

    if policy.require_provenance:
        refs = tuple(getattr(evidence, "provenance", ()) or ())
        if not refs or any(not str(ref).strip() for ref in refs):
            structural = False
            reasons.append("evidence_provenance_missing")

    if policy.require_source_episode:
        if not (source_episode_id or "").strip():
            structural = False
            reasons.append("evidence_source_episode_missing")
        elif (
            expectation is not None
            and expectation.episode_id is not None
            and str(source_episode_id) != str(expectation.episode_id)
        ):
            structural = False
            reasons.append("evidence_source_episode_mismatch")

    if policy.require_telemetry_ref and not str(
        getattr(evidence, "source_telemetry_ref", "") or ""
    ).strip():
        structural = False
        reasons.append("evidence_telemetry_ref_missing")

    if policy.require_measurement_method and not str(
        getattr(evidence, "measurement_method", "") or ""
    ).strip():
        structural = False
        reasons.append("evidence_measurement_method_missing")

    sample_count = int(getattr(evidence, "sample_count", 0) or 0)
    high_sample_count = int(
        getattr(evidence, "high_command_sample_count", 0) or 0
    )
    if (
        sample_count < policy.min_sample_count
        or high_sample_count < policy.min_high_command_samples
    ):
        structural = False
        reasons.append("evidence_sample_count_insufficient")

    model = SteeringModel.from_production()
    derived_support = (
        float(getattr(evidence, "response_ratio_low", 0.0))
        * model.max_commandable_steer_deg
    )
    stored_support = getattr(evidence, "support_envelope_deg", None)
    if stored_support is None:
        structural = False
        reasons.append("evidence_support_envelope_missing")
    else:
        support = float(stored_support)
        if abs(support - derived_support) > 0.05:
            structural = False
            reasons.append("evidence_support_envelope_inconsistent")
        if support < policy.min_support_envelope_deg:
            structural = False
            reasons.append("evidence_support_envelope_insufficient")
        if support > model.max_commandable_steer_deg + 1e-6:
            structural = False
            reasons.append("evidence_support_envelope_implausible")

    if expectation is None:
        if mode == EVIDENCE_MODE_LIVE:
            # Without the live identity there is nothing to match; fail closed
            # for live eligibility but keep the record structurally usable for
            # the independent command-clamp branch.
            identity_ok = False
            reasons.append("evidence_live_identity_unavailable")
    else:
        if str(getattr(evidence, "vehicle", "")) != expectation.vehicle_id:
            structural = False
            identity_ok = False
            reasons.append("evidence_vehicle_mismatch")
        if str(getattr(evidence, "map_name", "")) != expectation.map_name:
            structural = False
            identity_ok = False
            reasons.append("evidence_map_mismatch")

    if mode == EVIDENCE_MODE_LIVE:
        if captured_at is None or not str(captured_at).strip():
            freshness = False
            reasons.append("evidence_captured_at_missing")
        else:
            try:
                parsed = _parse_captured_at(str(captured_at))
            except (TypeError, ValueError):
                freshness = False
                reasons.append("evidence_captured_at_invalid")
            else:
                age_s = (now - parsed).total_seconds()
                if age_s < -float(policy.max_future_skew_s):
                    freshness = False
                    reasons.append("evidence_captured_at_future")
                elif age_s > float(policy.max_age_s):
                    freshness = False
                    reasons.append("evidence_expired")
    # Offline replay does not evaluate wall-clock freshness; it only reports
    # the structural provenance and always sets live_eligible=False.

    live_eligible = bool(
        mode == EVIDENCE_MODE_LIVE
        and structural
        and freshness
        and identity_ok
    )
    valid = bool(
        structural
        and (
            live_eligible
            or (mode == EVIDENCE_MODE_OFFLINE)
        )
    )
    return SteeringEvidenceValidity(
        mode=mode,
        policy_id=policy.policy_id,
        valid=valid,
        live_eligible=live_eligible,
        structural_ok=structural,
        freshness_ok=freshness,
        reasons=tuple(dict.fromkeys(reasons)),
        captured_at=captured_at,
        age_s=age_s,
        max_age_s=float(policy.max_age_s),
        source_id=source_id,
        source_episode_id=source_episode_id,
    )


#: One-sided 90% normal quantile used for the finite-sample lower confidence
#: bound on the observed high-command response ratio. This is an explicit
#: confidence choice, not a measured steering reserve.
_POST_EXECUTION_QUANTILE = 0.10
_POST_EXECUTION_QUANTILE_Z = 1.2815515655446004
#: Production synchronous telemetry cadence used only when the evidence did
#: not record its own median sample interval.
_DEFAULT_TELEMETRY_SAMPLE_INTERVAL_S = 0.05


@dataclass(frozen=True)
class PostExecutionSupportBound:
    """Conservative lower bound of closed-loop support after planned motion.

    The bound is derived from the supplied response evidence, its freshness
    validity, and the planned maneuver's steering-command profile/duration. It
    does not subtract a fixed per-episode angle: the reserve is the larger of
    the observed lower-tail dispersion and the finite-sample quantile
    uncertainty, scaled by the planned command load and bounded by the planned
    high-command exposure relative to the observed telemetry exposure.
    """

    available: bool
    baseline_support_deg: Optional[float] = None
    support_lower_deg: Optional[float] = None
    support_upper_deg: Optional[float] = None
    required_steer_deg: Optional[float] = None
    support_margin_deg: Optional[float] = None
    degradation_reserve_deg: Optional[float] = None
    lower_tail_dispersion_deg: Optional[float] = None
    quantile_uncertainty_deg: Optional[float] = None
    command_load: Optional[float] = None
    duration_factor: Optional[float] = None
    maneuver_profile: Mapping[str, Any] = field(default_factory=dict)
    evidence_timestamp: Optional[str] = None
    evidence_source_id: Optional[str] = None
    evidence_source_episode_id: Optional[str] = None
    evidence_provenance: tuple[str, ...] = ()
    evidence_validity: Optional[dict] = None
    reasons: tuple[str, ...] = ()
    basis: str = ""

    def to_metadata(self) -> dict:
        def _r(value: Optional[float], digits: int = 4) -> Optional[float]:
            return None if value is None else round(float(value), digits)

        return {
            "schema": "vln.carla.post_execution_support_bound.v1",
            "available": bool(self.available),
            "baseline_support_deg": _r(self.baseline_support_deg),
            "support_lower_deg": _r(self.support_lower_deg),
            "support_upper_deg": _r(self.support_upper_deg),
            "supported_steering_bounds_deg": {
                "lower": _r(self.support_lower_deg),
                "upper": _r(self.support_upper_deg),
            },
            "required_steer_deg": _r(self.required_steer_deg),
            "support_margin_deg": _r(self.support_margin_deg),
            "degradation_reserve_deg": _r(self.degradation_reserve_deg),
            "lower_tail_dispersion_deg": _r(self.lower_tail_dispersion_deg),
            "quantile_uncertainty_deg": _r(self.quantile_uncertainty_deg),
            "command_load": _r(self.command_load, 6),
            "duration_factor": _r(self.duration_factor, 6),
            "maneuver_profile": dict(self.maneuver_profile),
            "evidence_timestamp": self.evidence_timestamp,
            "evidence_source_id": self.evidence_source_id,
            "evidence_source_episode_id": self.evidence_source_episode_id,
            "evidence_provenance": list(self.evidence_provenance),
            "evidence_validity": self.evidence_validity,
            "reasons": list(self.reasons),
            "basis": self.basis,
        }


def evaluate_post_execution_support(
    evidence: Any,
    *,
    required_steer_deg: Optional[float],
    maneuver_profile: Optional[Mapping[str, Any]] = None,
    evidence_validity: Any = None,
) -> PostExecutionSupportBound:
    """Lower-bound closed-loop support after a planned Restaging maneuver.

    Missing/unknown evidence or an unquantifiable maneuver profile yields an
    unavailable bound; callers must not claim ``FEASIBLE_CLOSED_LOOP`` then.
    """

    def _unavailable(reason: str, **kwargs: Any) -> PostExecutionSupportBound:
        return PostExecutionSupportBound(
            available=False,
            required_steer_deg=(
                float(required_steer_deg)
                if type(required_steer_deg) in (int, float)
                and math.isfinite(float(required_steer_deg))
                else None
            ),
            maneuver_profile=dict(maneuver_profile or {}),
            evidence_timestamp=kwargs.get("evidence_timestamp"),
            evidence_source_id=kwargs.get("evidence_source_id"),
            evidence_source_episode_id=kwargs.get("evidence_source_episode_id"),
            evidence_provenance=tuple(kwargs.get("evidence_provenance") or ()),
            evidence_validity=kwargs.get("evidence_validity"),
            reasons=(reason,),
            basis="fail_closed: post-execution support lower bound unavailable",
        )

    if evidence is None:
        return _unavailable("post_execution_support_evidence_missing")
    quality = getattr(evidence, "quality", None)
    provenance = tuple(
        str(item) for item in (getattr(evidence, "provenance", ()) or ())
    )
    meta = {
        "evidence_timestamp": getattr(evidence, "captured_at", None),
        "evidence_source_id": getattr(evidence, "source_id", None),
        "evidence_source_episode_id": getattr(evidence, "source_episode_id", None),
        "evidence_provenance": provenance,
        "evidence_validity": (
            None
            if evidence_validity is None
            else getattr(evidence_validity, "to_metadata", lambda: None)()
        ),
    }
    if quality is not None and quality != EVIDENCE_QUALITY_REAL:
        return _unavailable("post_execution_support_evidence_not_real", **meta)
    if evidence_validity is not None:
        if getattr(evidence_validity, "live_eligible", False) is not True:
            validity_reasons = tuple(
                str(item)
                for item in (getattr(evidence_validity, "reasons", ()) or ())
            )
            return _unavailable(
                "post_execution_support_evidence_not_live_eligible:"
                + ",".join(validity_reasons or ("live_eligible_false",)),
                **meta,
            )
    support_raw = _num(getattr(evidence, "support_envelope_deg", None))
    low_raw = _num(getattr(evidence, "response_ratio_low", None))
    if support_raw is None or support_raw <= 0.0 or low_raw is None or low_raw <= 0.0:
        return _unavailable("post_execution_support_envelope_unavailable", **meta)
    if type(required_steer_deg) not in (int, float) or not math.isfinite(
        float(required_steer_deg)
    ):
        return _unavailable("post_execution_candidate_steer_unavailable", **meta)
    required_steer = float(required_steer_deg)
    if not isinstance(maneuver_profile, Mapping) or not maneuver_profile:
        return _unavailable("post_execution_maneuver_profile_missing", **meta)
    duration_s = _num(maneuver_profile.get("predicted_duration_s"))
    if duration_s is None or duration_s <= 0.0:
        return _unavailable("post_execution_maneuver_duration_unavailable", **meta)
    n_high = getattr(evidence, "high_command_sample_count", None)
    if type(n_high) is not int or n_high <= 0:
        return _unavailable("post_execution_high_command_sample_count_unavailable", **meta)

    model = SteeringModel.from_production()
    commandable = float(model.max_commandable_steer_deg)
    baseline = float(support_raw)
    q_low = float(low_raw)
    q_med = _num(getattr(evidence, "response_ratio_median", None))
    q_high = _num(getattr(evidence, "response_ratio_high", None))
    if q_med is not None and q_med >= q_low:
        lower_dispersion_ratio = max(0.0, q_med - q_low)
    elif q_high is not None and q_high > q_low:
        lower_dispersion_ratio = 0.5 * (q_high - q_low)
    else:
        lower_dispersion_ratio = 0.0
    lower_tail_dispersion_deg = lower_dispersion_ratio * commandable
    quantile_uncertainty_deg = (
        _POST_EXECUTION_QUANTILE_Z
        * baseline
        * math.sqrt(
            _POST_EXECUTION_QUANTILE
            * (1.0 - _POST_EXECUTION_QUANTILE)
            / float(n_high)
        )
    )
    uncertainty_reserve_deg = max(
        lower_tail_dispersion_deg, quantile_uncertainty_deg
    )

    profile_steer = _num(maneuver_profile.get("max_required_steer_deg"))
    profile_demand = max(required_steer, profile_steer or 0.0)
    command_load = max(0.0, min(1.0, profile_demand / baseline))
    sample_interval = _num(getattr(evidence, "sample_interval_s", None))
    if sample_interval is None or sample_interval <= 0.0:
        sample_interval = _DEFAULT_TELEMETRY_SAMPLE_INTERVAL_S
    observed_exposure_s = max(1.0, float(n_high) * float(sample_interval))
    high_command_time = _num(maneuver_profile.get("high_command_time_s"))
    if high_command_time is None:
        # Unknown high-command content: count the full planned duration.
        high_command_time = duration_s
    if high_command_time > 0.0:
        duration_factor = 0.5 + 0.5 * (
            high_command_time / (high_command_time + observed_exposure_s)
        )
    else:
        duration_factor = 0.5
    degradation_reserve_deg = (
        uncertainty_reserve_deg * command_load * duration_factor
    )
    support_lower = baseline - degradation_reserve_deg
    if support_lower <= 0.0:
        return _unavailable("post_execution_support_lower_nonpositive", **meta)
    support_upper = (
        q_high * commandable
        if q_high is not None and q_high > 0.0
        else baseline
    )
    return PostExecutionSupportBound(
        available=True,
        baseline_support_deg=baseline,
        support_lower_deg=support_lower,
        support_upper_deg=support_upper,
        required_steer_deg=required_steer,
        support_margin_deg=support_lower - required_steer,
        degradation_reserve_deg=degradation_reserve_deg,
        lower_tail_dispersion_deg=lower_tail_dispersion_deg,
        quantile_uncertainty_deg=quantile_uncertainty_deg,
        command_load=command_load,
        duration_factor=duration_factor,
        maneuver_profile=dict(maneuver_profile),
        evidence_timestamp=meta["evidence_timestamp"],
        evidence_source_id=meta["evidence_source_id"],
        evidence_source_episode_id=meta["evidence_source_episode_id"],
        evidence_provenance=provenance,
        evidence_validity=meta["evidence_validity"],
        reasons=(),
        basis=(
            "baseline support_envelope_deg minus bounded degradation reserve; "
            "reserve = max(observed lower-tail dispersion, one-sided 90% "
            "finite-sample p10 quantile uncertainty) * command_load * "
            "duration_factor(planned high-command exposure vs observed "
            "high-command sample exposure); no per-episode angle constant"
        ),
    )


@dataclass(frozen=True)
class EntryReachability:
    geometric_status: str
    physical_steering_status: str
    command_mapping_status: str
    closed_loop_status: str
    overall_reachability: str
    confidence: str
    evidence_quality: str
    required_steer_deg: Optional[float]
    required_command: Optional[float]
    max_physical_steer_deg: float
    max_commandable_steer_deg: float
    max_curvature_m1: Optional[float]
    min_curvature_radius_m: Optional[float]
    max_tangent_discontinuity_deg: Optional[float]
    curvature_variation_m1: Optional[float]
    route_length_m: Optional[float]
    sampling_consistent: bool
    support_envelope_deg: Optional[float]
    reasons: tuple[str, ...]
    evidence_refs: tuple[str, ...]
    support_upper_envelope_deg: Optional[float] = None
    sampling_resolution_ok: bool = True
    coarse_turn_segments: int = 0
    windowed_max_curvature_m1: Optional[float] = None
    vertex_max_curvature_m1: Optional[float] = None
    evidence_validity: Optional[dict] = None
    required_steer_by_direction_deg: Optional[dict] = None
    directional_support: Optional[dict] = None
    directional_demands: Optional[dict] = None
    directional_evidence_scope: Optional[str] = None

    @property
    def execution_ready(self) -> bool:
        return self.overall_reachability == STATUS_FEASIBLE_CLOSED_LOOP

    def to_metadata(self) -> dict:
        def _round(value: Optional[float], digits: int) -> Optional[float]:
            return None if value is None else round(float(value), digits)

        return {
            "schema": "vln.carla.entry_reachability.v1",
            "geometric_status": self.geometric_status,
            "physical_steering_status": self.physical_steering_status,
            "command_mapping_status": self.command_mapping_status,
            "closed_loop_status": self.closed_loop_status,
            "overall_reachability": self.overall_reachability,
            "execution_ready": self.execution_ready,
            "confidence": self.confidence,
            "evidence_quality": self.evidence_quality,
            "required_steer_deg": _round(self.required_steer_deg, 4),
            "required_command": _round(self.required_command, 5),
            "max_physical_steer_deg": _round(self.max_physical_steer_deg, 4),
            "max_commandable_steer_deg": _round(
                self.max_commandable_steer_deg, 4
            ),
            "max_curvature_m1": _round(self.max_curvature_m1, 6),
            "min_curvature_radius_m": _round(
                self.min_curvature_radius_m, 4
            ),
            "max_tangent_discontinuity_deg": _round(
                self.max_tangent_discontinuity_deg, 4
            ),
            "curvature_variation_m1": _round(self.curvature_variation_m1, 6),
            "route_length_m": _round(self.route_length_m, 4),
            "sampling_consistent": self.sampling_consistent,
            "sampling_resolution_ok": self.sampling_resolution_ok,
            "coarse_turn_segments": int(self.coarse_turn_segments),
            "windowed_max_curvature_m1": _round(
                self.windowed_max_curvature_m1, 6
            ),
            "vertex_max_curvature_m1": _round(
                self.vertex_max_curvature_m1, 6
            ),
            "support_envelope_deg": _round(self.support_envelope_deg, 4),
            "support_upper_envelope_deg": _round(
                self.support_upper_envelope_deg, 4
            ),
            "supported_steering_bounds_deg": {
                "lower": _round(self.support_envelope_deg, 4),
                "upper": _round(self.support_upper_envelope_deg, 4),
            },
            "reasons": list(self.reasons),
            "evidence_refs": list(self.evidence_refs),
            "evidence_validity": self.evidence_validity,
            "required_steer_by_direction_deg": (
                None
                if self.required_steer_by_direction_deg is None
                else dict(self.required_steer_by_direction_deg)
            ),
            "directional_support": (
                None
                if self.directional_support is None
                else dict(self.directional_support)
            ),
            "directional_demands": (
                None
                if self.directional_demands is None
                else dict(self.directional_demands)
            ),
            "directional_evidence_scope": self.directional_evidence_scope,
        }


def _finite_points(points: Sequence[Sequence[float]]) -> bool:
    for point in points:
        if len(point) < 2:
            return False
        for value in point[:2]:
            if type(value) is not int and type(value) is not float:
                return False
            if not math.isfinite(float(value)):
                return False
    return True


def curvature_summary(
    points: Sequence[Sequence[float]],
    cumulative: Sequence[float],
    *,
    step_m: float = 0.10,
    max_sample_gap_m: float = 0.50,
    coarse_turn_deg: float = 5.0,
) -> dict:
    """Cached wrapper over the pure curvature summary.

    The production selector re-audits the same route twice (candidate audit then
    live-evidence re-audit); the geometry is identical. The cache key is the
    exact point/cumulative tuples plus every numeric parameter, so no stale or
    cross-route result can be reused. It returns a shallow copy so a caller
    cannot mutate the cached dict.
    """

    key_points = tuple((float(point[0]), float(point[1])) for point in points)
    key_cumulative = tuple(float(value) for value in cumulative)
    return dict(
        _curvature_summary_cached(
            key_points,
            key_cumulative,
            float(step_m),
            float(max_sample_gap_m),
            float(coarse_turn_deg),
        )
    )


@lru_cache(maxsize=128)
def _curvature_summary_cached(
    points: tuple[tuple[float, float], ...],
    cumulative: tuple[float, ...],
    step_m: float,
    max_sample_gap_m: float,
    coarse_turn_deg: float,
) -> dict:
    return _curvature_summary_impl(
        points,
        cumulative,
        step_m=step_m,
        max_sample_gap_m=max_sample_gap_m,
        coarse_turn_deg=coarse_turn_deg,
    )


def _curvature_summary_impl(
    points: Sequence[Sequence[float]],
    cumulative: Sequence[float],
    *,
    step_m: float = 0.10,
    max_sample_gap_m: float = 0.50,
    coarse_turn_deg: float = 5.0,
) -> dict:
    """Actual-trajectory curvature/continuity summary (no declared radius).

    The reported peak is the **larger** of the windowed curvature
    (:func:`vln.carla.parking_geometry.path_curvature_at_s`, which smooths over
    +/-``delta_m``) and the vertex-level circumradius demand.  The window can
    understate a sharp joint, so the conservative upper bound is what the
    layered reachability consumes.  A long chord spanning a real turn
    (``segment > max_sample_gap_m`` with an adjacent vertex turn above
    ``coarse_turn_deg``) is reported as insufficient sampling resolution so a
    coarse polyline cannot hide a curvature feature.
    """

    if len(cumulative) != len(points):
        raise ValueError("cumulative lengths do not match the path")
    if step_m <= 0.0 or not math.isfinite(step_m):
        raise ValueError("step_m must be a positive finite number")
    if max_sample_gap_m <= 0.0 or not math.isfinite(max_sample_gap_m):
        raise ValueError("max_sample_gap_m must be a positive finite number")
    if coarse_turn_deg <= 0.0 or not math.isfinite(coarse_turn_deg):
        raise ValueError("coarse_turn_deg must be a positive finite number")
    if not _finite_points(points):
        return {
            "ok": False,
            "reason": "non_finite_or_malformed_points",
            "sampling_consistent": False,
            "sampling_resolution_ok": False,
        }
    total = float(cumulative[-1])
    if total <= 1e-9:
        return {
            "ok": False,
            "reason": "zero_length",
            "sampling_consistent": False,
            "sampling_resolution_ok": False,
        }
    segment_lengths = [
        float(cumulative[index + 1] - cumulative[index])
        for index in range(len(points) - 1)
    ]
    min_segment = min(segment_lengths) if segment_lengths else 0.0
    max_segment = max(segment_lengths) if segment_lengths else 0.0
    sampling_consistent = min_segment > 1e-6
    step = float(step_m)
    sample_positions = [
        min(total, index * step)
        for index in range(int(math.floor(total / step)) + 1)
    ]
    if sample_positions[-1] < total - 1e-9:
        sample_positions.append(total)
    values = [
        float(path_curvature_at_s(points, cumulative, s))
        for s in sample_positions
    ]
    windowed_max = max((abs(value) for value in values), default=0.0)
    windowed_left = max((value for value in values if value > 0.0), default=0.0)
    windowed_right = max(
        (-value for value in values if value < 0.0), default=0.0
    )
    worst_index = max(range(len(values)), key=lambda i: abs(values[i]))
    variation = max(
        (
            abs(values[index] - values[index - 1])
            for index in range(1, len(values))
        ),
        default=0.0,
    )
    turn = turn_metrics(points)
    turn_radius = turn.get("min_radius_m")
    vertex_max = 0.0 if not turn_radius else 1.0 / float(turn_radius)
    # Signed vertex curvature for per-direction steering demand.
    vertex_left = 0.0
    vertex_right = 0.0
    for index in range(1, len(points) - 1):
        previous = points[index - 1]
        current = points[index]
        following = points[index + 1]
        incoming = math.atan2(
            current[1] - previous[1], current[0] - previous[0]
        )
        outgoing = math.atan2(
            following[1] - current[1], following[0] - current[0]
        )
        delta = wrap_angle(outgoing - incoming)
        if abs(delta) <= 1e-9:
            continue
        ax = math.hypot(
            current[0] - previous[0], current[1] - previous[1]
        )
        bx = math.hypot(
            following[0] - current[0], following[1] - current[1]
        )
        cx = math.hypot(
            following[0] - previous[0], following[1] - previous[1]
        )
        if ax <= 1e-9 or bx <= 1e-9 or cx <= 1e-9:
            continue
        area2 = abs(
            (current[0] - previous[0]) * (following[1] - previous[1])
            - (current[1] - previous[1]) * (following[0] - previous[0])
        )
        if area2 <= 1e-12:
            continue
        radius = (ax * bx * cx) / (2.0 * area2)
        if not math.isfinite(radius) or radius <= 1e-9:
            continue
        curvature = 1.0 / radius
        if delta > 0.0:
            vertex_left = max(vertex_left, curvature)
        else:
            vertex_right = max(vertex_right, curvature)
    left_max = max(windowed_left, vertex_left)
    right_max = max(windowed_right, vertex_right)
    # Conservative local demand upper bound (CAP-16-02-03-01 P3-2).
    max_abs = max(windowed_max, vertex_max)
    # Sampling resolution: a long chord across a real turn can hide curvature.
    turn_by_index = {
        int(vertex["index"]): float(vertex["turn_deg"])
        for vertex in turn.get("vertices") or ()
    }
    coarse_turn_segments = 0
    for index, length in enumerate(segment_lengths):
        if length <= max_sample_gap_m + 1e-9:
            continue
        adjacent_turn = max(
            turn_by_index.get(index, 0.0),
            turn_by_index.get(index + 1, 0.0),
        )
        if adjacent_turn > coarse_turn_deg + 1e-9:
            coarse_turn_segments += 1
    sampling_resolution_ok = coarse_turn_segments == 0
    return {
        "ok": True,
        "route_length_m": round(total, 4),
        "samples": len(values),
        "sample_step_m": step,
        "segment_length_min_m": round(min_segment, 6),
        "segment_length_max_m": round(max_segment, 6),
        "sampling_consistent": sampling_consistent,
        "sampling_resolution_ok": sampling_resolution_ok,
        "max_sample_gap_m": float(max_sample_gap_m),
        "coarse_turn_segments": coarse_turn_segments,
        "windowed_max_abs_curvature_m1": round(windowed_max, 6),
        "vertex_max_abs_curvature_m1": round(vertex_max, 6),
        "max_abs_curvature_m1": round(max_abs, 6),
        "windowed_left_max_abs_curvature_m1": round(windowed_left, 6),
        "windowed_right_max_abs_curvature_m1": round(windowed_right, 6),
        "vertex_left_max_abs_curvature_m1": round(vertex_left, 6),
        "vertex_right_max_abs_curvature_m1": round(vertex_right, 6),
        "left_max_abs_curvature_m1": round(left_max, 6),
        "right_max_abs_curvature_m1": round(right_max, 6),
        "signed_curvature_at_max": round(values[worst_index], 6),
        "min_curvature_radius_m": (
            None if max_abs <= 1e-9 else round(1.0 / max_abs, 4)
        ),
        "curvature_variation_m1": round(variation, 6),
        "max_tangent_discontinuity_deg": round(
            float(turn.get("max_turn_deg") or 0.0), 4
        ),
        "turn_min_radius_m": turn.get("min_radius_m"),
        "turn_max_required_steer_deg": turn.get("max_required_steer_deg"),
    }


def _closed_loop_status(
    required_steer_deg: float,
    model: SteeringModel,
    evidence: Optional[ClosedLoopEvidence],
) -> tuple[str, Optional[float], tuple[str, ...]]:
    if evidence is None or evidence.quality == "MISSING":
        return LAYER_UNKNOWN, None, ("closed_loop_evidence_missing",)
    if not evidence.is_real:
        return LAYER_UNKNOWN, None, ("closed_loop_evidence_not_real",)
    supported = (
        evidence.response_ratio_low
        * model.max_steer_deg
        * model.command_limit
    )
    upper = (
        evidence.response_ratio_high
        * model.max_steer_deg
        * model.command_limit
    )
    if required_steer_deg <= supported + 1e-9:
        return LAYER_FEASIBLE, supported, ()
    if required_steer_deg > upper + 1e-9:
        return (
            LAYER_INFEASIBLE,
            supported,
            (
                "required_steer_exceeds_observed_response:"
                f"{required_steer_deg:.3f}>{upper:.3f}",
            ),
        )
    return (
        LAYER_UNKNOWN,
        supported,
        (
            "required_steer_inside_evidence_gap:"
            f"{supported:.3f}<{required_steer_deg:.3f}<={upper:.3f}",
        ),
    )


def evaluate_entry_reachability(
    route,
    *,
    steering_model: Optional[SteeringModel] = None,
    closed_loop_evidence: Optional[ClosedLoopEvidence] = None,
    curvature_step_m: float = 0.10,
    evidence_validity: Optional[SteeringEvidenceValidity] = None,
    motion_directions: Optional[Sequence[str]] = None,
) -> EntryReachability:
    """Evaluate all five layers for one Entry route.

    ``route`` exposes ``points``, ``cumulative`` and ``length_m`` (the
    production :class:`~vln.carla.entry_route.EntryRoute`).

    When ``evidence_validity`` is a live check that is not live-eligible, the
    closed-loop layer is downgraded to UNKNOWN with the validity reasons. This
    keeps a stale/mismatched record from producing ``FEASIBLE_CLOSED_LOOP``
    while leaving the independent geometry/physical/command layers untouched.
    """

    if route is None:
        model = steering_model or SteeringModel.from_production()
        return EntryReachability(
            geometric_status=LAYER_UNKNOWN,
            physical_steering_status=LAYER_UNKNOWN,
            command_mapping_status=LAYER_UNKNOWN,
            closed_loop_status=LAYER_UNKNOWN,
            overall_reachability=STATUS_BLOCKED,
            confidence="NONE",
            evidence_quality="MISSING",
            required_steer_deg=None,
            required_command=None,
            max_physical_steer_deg=model.max_steer_deg,
            max_commandable_steer_deg=model.max_commandable_steer_deg,
            max_curvature_m1=None,
            min_curvature_radius_m=None,
            max_tangent_discontinuity_deg=None,
            curvature_variation_m1=None,
            route_length_m=None,
            sampling_consistent=False,
            support_envelope_deg=None,
            reasons=("route_missing",),
            evidence_refs=(),
            sampling_resolution_ok=False,
        )

    model = steering_model or SteeringModel.from_production()
    evidence = closed_loop_evidence
    if evidence is None:
        evidence = PRODUCTION_CLOSED_LOOP_EVIDENCE
    points = tuple((float(p[0]), float(p[1])) for p in route.points)
    cumulative = tuple(route.cumulative)
    summary = curvature_summary(
        points, cumulative, step_m=float(curvature_step_m)
    )
    reasons: list[str] = []

    if not summary.get("ok"):
        return EntryReachability(
            geometric_status=LAYER_INFEASIBLE,
            physical_steering_status=LAYER_UNKNOWN,
            command_mapping_status=LAYER_UNKNOWN,
            closed_loop_status=LAYER_UNKNOWN,
            overall_reachability=STATUS_INFEASIBLE,
            confidence="NONE",
            evidence_quality=evidence.quality,
            required_steer_deg=None,
            required_command=None,
            max_physical_steer_deg=model.max_steer_deg,
            max_commandable_steer_deg=model.max_commandable_steer_deg,
            max_curvature_m1=None,
            min_curvature_radius_m=None,
            max_tangent_discontinuity_deg=None,
            curvature_variation_m1=None,
            route_length_m=None,
            sampling_consistent=False,
            support_envelope_deg=None,
            reasons=(str(summary.get("reason") or "geometry_invalid"),),
            evidence_refs=(),
            sampling_resolution_ok=False,
        )

    max_curvature = float(summary["max_abs_curvature_m1"])
    required_steer = model.required_steer_deg(max_curvature)
    required_command = model.required_command(required_steer)
    left_curvature = float(summary.get("left_max_abs_curvature_m1") or 0.0)
    right_curvature = float(summary.get("right_max_abs_curvature_m1") or 0.0)
    required_left = (
        0.0 if left_curvature <= 1e-9 else model.required_steer_deg(left_curvature)
    )
    required_right = (
        0.0 if right_curvature <= 1e-9 else model.required_steer_deg(right_curvature)
    )
    directions = tuple(
        str(item or "").strip().upper()
        for item in (motion_directions or ("FORWARD",))
        if str(item or "").strip()
    ) or ("FORWARD",)
    has_reverse = any(item == MOTION_REVERSE for item in directions)
    directional = getattr(evidence, "directional_evidence", None)
    if directional is None and isinstance(evidence, Mapping):
        directional = evidence.get("directional_evidence")
    directional_support: Optional[dict] = None
    directional_demands: dict = {
        "motion_directions": list(directions),
        "forward_left_required_steer_deg": round(required_left, 4),
        "forward_right_required_steer_deg": round(required_right, 4),
    }
    directional_scope: Optional[str] = None
    sampling_consistent = bool(summary["sampling_consistent"])
    sampling_resolution_ok = bool(summary.get("sampling_resolution_ok", True))
    coarse_turn_segments = int(summary.get("coarse_turn_segments") or 0)

    geometric_status = (
        LAYER_FEASIBLE
        if sampling_consistent and sampling_resolution_ok
        else LAYER_INFEASIBLE
    )
    if not sampling_consistent:
        reasons.append("trajectory_sampling_inconsistent")
    if not sampling_resolution_ok:
        reasons.append(
            "trajectory_sampling_coarse:"
            f"long_chords_across_turn={coarse_turn_segments}"
        )

    physical_feasible = required_steer <= model.max_steer_deg + 1e-9
    physical_status = LAYER_FEASIBLE if physical_feasible else LAYER_INFEASIBLE
    if not physical_feasible:
        reasons.append(
            "required_steer_exceeds_physical_limit:"
            f"{required_steer:.3f}>{model.max_steer_deg:.3f}"
        )

    command_feasible = (
        required_command <= model.command_limit + 1e-9
    )
    command_status = LAYER_FEASIBLE if command_feasible else LAYER_INFEASIBLE
    if not command_feasible:
        reasons.append(
            "required_command_exceeds_clamp:"
            f"{required_command:.5f}>{model.command_limit:.3f}"
        )

    if (
        evidence_validity is not None
        and evidence_validity.mode == EVIDENCE_MODE_LIVE
        and not evidence_validity.live_eligible
    ):
        # Fail closed: the record cannot prove tracking support. Keep the
        # support figure out of the audit so it cannot be reused as a target.
        closed_status = LAYER_UNKNOWN
        support = None
        closed_reasons = tuple(
            f"closed_loop_{reason}" for reason in evidence_validity.reasons
        ) or ("closed_loop_evidence_invalid",)
        directional_scope = "EVIDENCE_INVALID"
    elif has_reverse:
        # The recorder contract leaves the physical reverse steering sign
        # unmeasured; a reverse route cannot inherit forward directional
        # evidence or the pooled envelope.
        closed_status = LAYER_UNKNOWN
        support = None
        closed_reasons = (
            "reverse_directional_steering_evidence_unknown:"
            "reverse_steering_sign_unmeasured",
        )
        directional_scope = "REVERSE_UNVERIFIED"
        directional_support = {
            "status": LAYER_UNKNOWN,
            "reasons": list(closed_reasons),
            "direction_key": "reverse",
        }
    elif directional is not None:
        directional_scope = "DIRECTIONAL"
        statuses: list[str] = []
        support_resolutions: dict = {}
        directional_reasons: list[str] = []
        feasible_supports: list[float] = []
        for turn, key, required in (
            (TURN_LEFT, "forward_left", required_left),
            (TURN_RIGHT, "forward_right", required_right),
        ):
            resolution = directional_required_steer_support(
                evidence,
                motion_mode=MOTION_FORWARD,
                turn_direction=turn,
                required_steer_deg=required,
                model=model,
            )
            directional_demands[key] = {
                "required_steer_deg": round(required, 4),
                "status": resolution["status"],
                "support_envelope_deg": resolution.get(
                    "support_envelope_deg"
                ),
                "reasons": list(resolution.get("reasons") or ()),
            }
            support_resolutions[key] = {
                "status": resolution["status"],
                "qualified": bool(
                    (resolution.get("resolution") or {}).get("qualified")
                ),
                "support_envelope_deg": (resolution.get("resolution") or {}).get(
                    "support_envelope_deg"
                ),
                "support_upper_envelope_deg": (
                    resolution.get("resolution") or {}
                ).get("support_upper_envelope_deg"),
                "reasons": list(
                    (resolution.get("resolution") or {}).get("reasons") or ()
                ),
            }
            if required > 1e-9:
                statuses.append(resolution["status"])
                directional_reasons.extend(
                    str(item) for item in (resolution.get("reasons") or ())
                )
                if (
                    resolution["status"] == LAYER_FEASIBLE
                    and resolution.get("support_envelope_deg") is not None
                ):
                    feasible_supports.append(
                        float(resolution["support_envelope_deg"])
                    )
        directional_support = {
            "schema": "vln.carla.directional_support_audit.v1",
            "resolutions": support_resolutions,
            "demands": {
                key: value
                for key, value in directional_demands.items()
                if key.startswith("forward_")
            },
        }
        if not statuses:
            # Straight route: zero steering demand, no directional support is
            # being substituted. The pooled envelope is used only for the
            # zero-demand sanity check.
            closed_status, support, closed_reasons = _closed_loop_status(
                required_steer, model, evidence
            )
            directional_scope = "NO_STEERING_DEMAND"
        elif any(status == LAYER_INFEASIBLE for status in statuses):
            closed_status = LAYER_INFEASIBLE
            support = min(feasible_supports) if feasible_supports else None
            closed_reasons = tuple(dict.fromkeys(directional_reasons))
        elif any(status == LAYER_UNKNOWN for status in statuses):
            closed_status = LAYER_UNKNOWN
            support = min(feasible_supports) if feasible_supports else None
            closed_reasons = tuple(dict.fromkeys(directional_reasons))
        else:
            closed_status = LAYER_FEASIBLE
            support = min(feasible_supports) if feasible_supports else 0.0
            closed_reasons = ()
    else:
        directional_scope = "ABSENT_LEGACY"
        closed_status, support, closed_reasons = _closed_loop_status(
            required_steer, model, evidence
        )
    reasons.extend(closed_reasons)

    if geometric_status != LAYER_FEASIBLE:
        overall = STATUS_INFEASIBLE
        confidence = "NONE"
    elif physical_status != LAYER_FEASIBLE:
        overall = STATUS_INFEASIBLE
        confidence = "HIGH_DETERMINISTIC"
    elif command_status != LAYER_FEASIBLE:
        overall = STATUS_INFEASIBLE
        confidence = "HIGH_DETERMINISTIC"
    elif closed_status == LAYER_FEASIBLE:
        overall = STATUS_FEASIBLE_CLOSED_LOOP
        confidence = "EVIDENCE_BACKED"
    elif closed_status == LAYER_UNKNOWN:
        overall = STATUS_FEASIBLE_ACTUATOR
        confidence = "ACTUATOR_ONLY"
    else:
        overall = STATUS_INFEASIBLE
        confidence = "EVIDENCE_BACKED"

    evidence_refs = tuple(evidence.provenance) if evidence is not None else ()
    support_upper = None
    if (
        support is not None
        and evidence is not None
        and getattr(evidence, "quality", None) == EVIDENCE_QUALITY_REAL
    ):
        high_ratio = getattr(evidence, "response_ratio_high", None)
        if type(high_ratio) in (int, float) and math.isfinite(float(high_ratio)):
            upper_value = (
                float(high_ratio)
                * model.max_steer_deg
                * model.command_limit
            )
            if upper_value >= float(support) - 1e-9:
                support_upper = upper_value
    return EntryReachability(
        geometric_status=geometric_status,
        physical_steering_status=physical_status,
        command_mapping_status=command_status,
        closed_loop_status=closed_status,
        overall_reachability=overall,
        confidence=confidence,
        evidence_quality=evidence.quality if evidence is not None else "MISSING",
        required_steer_deg=round(required_steer, 4),
        required_command=round(required_command, 5),
        max_physical_steer_deg=float(model.max_steer_deg),
        max_commandable_steer_deg=float(model.max_commandable_steer_deg),
        max_curvature_m1=round(max_curvature, 6),
        min_curvature_radius_m=summary.get("min_curvature_radius_m"),
        max_tangent_discontinuity_deg=summary.get(
            "max_tangent_discontinuity_deg"
        ),
        curvature_variation_m1=summary.get("curvature_variation_m1"),
        route_length_m=summary.get("route_length_m"),
        sampling_consistent=sampling_consistent,
        support_envelope_deg=None if support is None else round(support, 4),
        support_upper_envelope_deg=(
            None if support_upper is None else round(support_upper, 4)
        ),
        reasons=tuple(dict.fromkeys(reasons)),
        evidence_refs=evidence_refs,
        sampling_resolution_ok=sampling_resolution_ok,
        coarse_turn_segments=coarse_turn_segments,
        windowed_max_curvature_m1=summary.get(
            "windowed_max_abs_curvature_m1"
        ),
        vertex_max_curvature_m1=summary.get("vertex_max_abs_curvature_m1"),
        evidence_validity=(
            None if evidence_validity is None else evidence_validity.to_metadata()
        ),
        required_steer_by_direction_deg={
            "forward_left": round(required_left, 4),
            "forward_right": round(required_right, 4),
        },
        directional_support=directional_support,
        directional_demands=directional_demands,
        directional_evidence_scope=directional_scope,
    )
