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
from dataclasses import dataclass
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
    return ClosedLoopEvidence(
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
    )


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
    sampling_resolution_ok: bool = True
    coarse_turn_segments: int = 0
    windowed_max_curvature_m1: Optional[float] = None
    vertex_max_curvature_m1: Optional[float] = None
    evidence_validity: Optional[dict] = None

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
            "reasons": list(self.reasons),
            "evidence_refs": list(self.evidence_refs),
            "evidence_validity": self.evidence_validity,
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
    else:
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
    )
