"""CAP-SIM-LOOP-10-WP1: independent reverse qualification.

Qualification is deliberately separate from forward steering evidence and from
motion execution.  It consumes only reverse calibration evidence, re-evaluates
freshness at qualification time, and fails closed on invalid, stale, mismatched
or incomplete evidence.

Statuses:

* ``REVERSE_UNMEASURED`` -- no reverse movement verified (including a reverse
  command issued while the vehicle stayed stationary, or forward-only samples
  mistakenly supplied).
* ``REVERSE_INSUFFICIENT_EVIDENCE`` -- reverse movement verified but too few
  valid samples, no curvature support, or the response is not discernible from
  noise.
* ``REVERSE_REJECTED`` -- invalid/conflicting/mismatched evidence, invalid
  provenance, duplicate/out-of-order samples, mixed directions, tracking
  violation, operator abort or feedback loss.
* ``REVERSE_EVIDENCE_STALE`` -- reverse evidence exists but is outside the
  unchanged production evidence TTL.
* ``REVERSE_DEGRADED`` -- valid fresh reverse measurement with incomplete
  steering coverage (one side/bins missing) or marginal stability; never a
  full-envelope claim.
* ``REVERSE_QUALIFIED`` -- valid fresh reverse evidence covers the measured
  left/right steering subset with consistent measured response and stability.
  Only the measured bins/sides are qualified; unmeasured steering remains
  UNKNOWN and execution readiness is always False.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.carla.reverse_calibration import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    FRESHNESS_FRESH,
    FRESHNESS_STALE,
    PRODUCTION_EVIDENCE_TTL_S,
    VALIDITY_INSUFFICIENT_EVIDENCE,
    VALIDITY_INVALID,
    VALIDITY_VALID,
    evaluate_evidence_freshness,
)
from vln.carla.reverse_response_analysis import (
    TURN_LEFT,
    TURN_RIGHT,
    TURN_STRAIGHT,
    analyze_reverse_evidence,
)
from vln.carla.steering_response_analysis import STEER_BINS, summarize_values

__all__ = [
    "REVERSE_QUALIFICATION_SCHEMA",
    "REVERSE_UNMEASURED",
    "REVERSE_INSUFFICIENT_EVIDENCE",
    "REVERSE_QUALIFIED",
    "REVERSE_DEGRADED",
    "REVERSE_REJECTED",
    "REVERSE_EVIDENCE_STALE",
    "ReverseQualificationPolicy",
    "ReverseQualification",
    "evaluate_reverse_qualification",
]

REVERSE_QUALIFICATION_SCHEMA = "vln.carla.reverse_qualification.v1"

REVERSE_UNMEASURED = "REVERSE_UNMEASURED"
REVERSE_INSUFFICIENT_EVIDENCE = "REVERSE_INSUFFICIENT_EVIDENCE"
REVERSE_QUALIFIED = "REVERSE_QUALIFIED"
REVERSE_DEGRADED = "REVERSE_DEGRADED"
REVERSE_REJECTED = "REVERSE_REJECTED"
REVERSE_EVIDENCE_STALE = "REVERSE_EVIDENCE_STALE"

STATUSES = frozenset(
    {
        REVERSE_UNMEASURED,
        REVERSE_INSUFFICIENT_EVIDENCE,
        REVERSE_QUALIFIED,
        REVERSE_DEGRADED,
        REVERSE_REJECTED,
        REVERSE_EVIDENCE_STALE,
    }
)


@dataclass(frozen=True)
class ReverseQualificationPolicy:
    """Explicit thresholds for independent reverse qualification."""

    policy_id: str = "vln.cap_sim_loop_10_wp1.reverse_qualification.v1"
    evidence_ttl_s: float = PRODUCTION_EVIDENCE_TTL_S
    max_future_skew_s: float = 60.0
    min_valid_samples: int = 10
    min_samples_per_side: int = 5
    min_samples_per_bin: int = 3
    min_independent_motions_per_side: int = 2
    min_independent_motions_per_bin: int = 1
    min_covered_steer_bins: int = 2
    min_sign_consistency: float = 0.90
    min_response_discernible_sign_consistency: float = 0.60
    min_signal_yaw_change_deg: float = 0.01
    max_curvature_cv: float = 1.50
    max_relative_uncertainty: float = 1.00
    max_tracking_error: float = 0.10
    require_bidirectional_steering: bool = True
    require_simulation_development: bool = True

    def __post_init__(self) -> None:
        if type(self.policy_id) is not str or not self.policy_id.strip():
            raise ValueError("policy_id must be a non-blank string")
        for name in (
            "evidence_ttl_s",
            "max_future_skew_s",
            "min_sign_consistency",
            "min_response_discernible_sign_consistency",
            "min_signal_yaw_change_deg",
            "max_curvature_cv",
            "max_relative_uncertainty",
            "max_tracking_error",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite number")
            if not math.isfinite(float(value)) or float(value) < 0.0:
                raise ValueError(f"{name} must be a non-negative finite number")
        for name in (
            "min_valid_samples",
            "min_samples_per_side",
            "min_samples_per_bin",
            "min_independent_motions_per_side",
            "min_independent_motions_per_bin",
            "min_covered_steer_bins",
        ):
            value = getattr(self, name)
            if type(value) is not int or value < 1:
                raise ValueError(f"{name} must be an int >= 1")

    def to_metadata(self) -> dict:
        return {
            "policy_id": self.policy_id,
            "evidence_ttl_s": self.evidence_ttl_s,
            "max_future_skew_s": self.max_future_skew_s,
            "min_valid_samples": self.min_valid_samples,
            "min_samples_per_side": self.min_samples_per_side,
            "min_samples_per_bin": self.min_samples_per_bin,
            "min_independent_motions_per_side": (
                self.min_independent_motions_per_side
            ),
            "min_independent_motions_per_bin": self.min_independent_motions_per_bin,
            "min_covered_steer_bins": self.min_covered_steer_bins,
            "min_sign_consistency": self.min_sign_consistency,
            "min_response_discernible_sign_consistency": (
                self.min_response_discernible_sign_consistency
            ),
            "min_signal_yaw_change_deg": self.min_signal_yaw_change_deg,
            "max_curvature_cv": self.max_curvature_cv,
            "max_relative_uncertainty": self.max_relative_uncertainty,
            "max_tracking_error": self.max_tracking_error,
            "require_bidirectional_steering": self.require_bidirectional_steering,
            "require_simulation_development": self.require_simulation_development,
        }


@dataclass(frozen=True)
class ReverseQualification:
    status: str
    reasons: tuple[str, ...]
    analysis: Mapping[str, Any]
    envelope: Mapping[str, Any]
    metadata: Mapping[str, Any] = field(default_factory=dict)

    @property
    def qualified(self) -> bool:
        return self.status == REVERSE_QUALIFIED

    @property
    def execution_ready(self) -> bool:
        return False

    @property
    def staging_execution_ready(self) -> bool:
        return False

    def to_metadata(self) -> dict:
        return {
            "schema": REVERSE_QUALIFICATION_SCHEMA,
            "status": self.status,
            "qualified": self.qualified,
            "execution_ready": False,
            "reverse_execution_ready": False,
            "staging_execution_ready": False,
            "reasons": list(self.reasons),
            "analysis": dict(self.analysis),
            "envelope": dict(self.envelope),
            "metadata": dict(self.metadata),
            "forward_qualification_isolated": True,
            "forward_evidence_used": False,
            "forward_status_modified": False,
            "non_claims": [
                "Reverse qualification does not authorize staging execution.",
                "Unmeasured steering ranges remain UNKNOWN.",
                "Forward steering qualification was not modified or reused.",
            ],
        }


def _meta(sample: Any) -> Optional[dict]:
    if isinstance(sample, Mapping):
        return dict(sample)
    to_metadata = getattr(sample, "to_metadata", None)
    if callable(to_metadata):
        result = to_metadata()
        if isinstance(result, Mapping):
            return dict(result)
    return None


def _mapping(value: Any) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _is_reverse_scope(meta: Mapping[str, Any]) -> bool:
    direction = meta.get("direction")
    gear = _mapping(meta.get("gear_state"))
    provenance = _mapping(meta.get("evidence_provenance"))
    if direction == DIRECTION_REVERSE:
        return True
    if gear.get("command_direction") == DIRECTION_REVERSE:
        return True
    if provenance.get("declared_direction") == DIRECTION_REVERSE:
        return True
    return False


def _text(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and value.strip() else None


def _finite_num(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _steer_value(meta: Mapping[str, Any]) -> Optional[float]:
    value = _finite_num(meta.get("normalized_steering"))
    if value is None:
        value = _finite_num(meta.get("steering_command"))
    return value


def _steer_side(steer: Optional[float], tol: float = 0.01) -> str:
    if steer is None:
        return "UNKNOWN"
    if steer > tol:
        return TURN_LEFT
    if steer < -tol:
        return TURN_RIGHT
    return TURN_STRAIGHT


def _steer_bin_label(steer: Optional[float]) -> str:
    if steer is None:
        return "UNKNOWN"
    magnitude = abs(float(steer))
    for label, low, high in STEER_BINS:
        if low <= magnitude < high:
            return label
    return "UNKNOWN"


def _summary_stats(values: Sequence[Optional[float]]) -> dict:
    finite = [
        float(value)
        for value in values
        if value is not None and math.isfinite(float(value))
    ]
    base = summarize_values(finite)
    stderr = None
    ci95 = None
    relative = None
    if base["count"] > 1 and base["stdev_sample"] is not None:
        stderr = float(base["stdev_sample"]) / math.sqrt(base["count"])
        ci95 = 1.96 * stderr
        mean = base["mean"]
        if mean is not None and abs(float(mean)) > 1e-12:
            relative = ci95 / abs(float(mean))
    base["stderr"] = None if stderr is None else round(stderr, 9)
    base["ci95_halfwidth"] = None if ci95 is None else round(ci95, 9)
    base["relative_ci95"] = None if relative is None else round(relative, 9)
    return base


def _sample_identity(meta: Mapping[str, Any]) -> dict:
    provenance = _mapping(meta.get("evidence_provenance"))
    pairing = _mapping(meta.get("command_feedback_pairing"))
    top_maneuver_id = _text(meta.get("maneuver_id"))
    provenance_maneuver_id = _text(provenance.get("maneuver_id"))
    maneuver_id = top_maneuver_id or provenance_maneuver_id
    request_id = _text(provenance.get("request_id")) or _text(
        pairing.get("request_id")
    )
    session_id = _text(provenance.get("session_id"))
    intent_id = _text(provenance.get("intent_id"))
    actor_raw = meta.get("vehicle_actor_id")
    actor_id = (
        actor_raw
        if isinstance(actor_raw, int) and not isinstance(actor_raw, bool) and actor_raw >= 0
        else None
    )
    missing: list[str] = []
    if maneuver_id is None:
        missing.append("maneuver_id")
    if request_id is None:
        missing.append("request_id")
    marker_values: list[bool] = []
    top_marker = meta.get("maneuver_id_synthesized")
    prov_marker = provenance.get("maneuver_id_synthesized")
    if isinstance(top_marker, bool):
        marker_values.append(top_marker)
    if isinstance(prov_marker, bool):
        marker_values.append(prov_marker)
    provenance_conflict = len(set(marker_values)) > 1
    synthesized = (
        marker_values[0]
        if len(set(marker_values)) == 1
        else None
    )
    source = _text(meta.get("maneuver_id_source")) or _text(
        provenance.get("maneuver_id_source")
    )
    if (
        top_maneuver_id is not None
        and provenance_maneuver_id is not None
        and top_maneuver_id != provenance_maneuver_id
    ):
        provenance_conflict = True
    key = (
        session_id or "",
        actor_id if actor_id is not None else -1,
        maneuver_id,
        request_id,
    )
    return {
        "maneuver_id": maneuver_id,
        "request_id": request_id,
        "session_id": session_id,
        "intent_id": intent_id,
        "vehicle_actor_id": actor_id,
        "maneuver_id_synthesized": synthesized,
        "maneuver_id_source": source,
        "provenance_conflict": provenance_conflict,
        "key": key,
        "key_label": "|".join(str(part) for part in key),
        "missing": missing,
    }


def _audit_motion_identities(metas: Sequence[Mapping[str, Any]]) -> tuple[list[dict], list[str], dict]:
    identities = [_sample_identity(meta) for meta in metas]
    reasons: list[str] = []
    by_maneuver: dict[str, tuple] = {}
    by_request: dict[str, tuple] = {}
    fingerprint_owner: dict[tuple, tuple] = {}
    sources: dict[tuple, int] = {}
    source_details: dict[tuple, dict] = {}
    for meta, identity in zip(metas, identities):
        if identity["missing"]:
            for field in identity["missing"]:
                reason = f"motion_source_identity_missing:{field}"
                if reason not in reasons:
                    reasons.append(reason)
            continue
        if identity["provenance_conflict"]:
            reason = "maneuver_identity_provenance_conflict"
            if reason not in reasons:
                reasons.append(reason)
            continue
        if identity["maneuver_id_synthesized"] is None:
            reason = "maneuver_identity_provenance_unknown:maneuver_id_synthesized_missing"
            if reason not in reasons:
                reasons.append(reason)
            continue
        if identity["maneuver_id_source"] is None:
            reason = "maneuver_identity_provenance_unknown:maneuver_id_source_missing"
            if reason not in reasons:
                reasons.append(reason)
            continue
        key = identity["key"]
        sources[key] = sources.get(key, 0) + 1
        details = source_details.setdefault(
            key,
            {
                "maneuver_id": identity["maneuver_id"],
                "request_id": identity["request_id"],
                "session_id": identity["session_id"],
                "vehicle_actor_id": identity["vehicle_actor_id"],
                "maneuver_id_synthesized": identity["maneuver_id_synthesized"],
                "maneuver_id_source": identity["maneuver_id_source"],
                "ticks": 0,
            },
        )
        details["ticks"] += 1
        maneuver_id = identity["maneuver_id"]
        request_id = identity["request_id"]
        maneuver_meta = (
            request_id,
            identity["session_id"],
            identity["intent_id"],
            identity["vehicle_actor_id"],
            identity["maneuver_id_synthesized"],
            identity["maneuver_id_source"],
        )
        request_meta = (
            maneuver_id,
            identity["session_id"],
            identity["intent_id"],
            identity["vehicle_actor_id"],
            identity["maneuver_id_synthesized"],
            identity["maneuver_id_source"],
        )
        if maneuver_id in by_maneuver and by_maneuver[maneuver_id] != maneuver_meta:
            reason = "motion_source_identity_conflict:maneuver_request_metadata"
            if reason not in reasons:
                reasons.append(reason)
        else:
            by_maneuver[maneuver_id] = maneuver_meta
        if request_id in by_request and by_request[request_id] != request_meta:
            reason = "motion_source_identity_conflict:request_maneuver_metadata"
            if reason not in reasons:
                reasons.append(reason)
        else:
            by_request[request_id] = request_meta

        pairing = _mapping(meta.get("command_feedback_pairing"))
        steer = _steer_value(meta)
        fingerprint = (
            identity["vehicle_actor_id"],
            pairing.get("command_context_frame"),
            pairing.get("feedback_frame"),
            _finite_num(meta.get("command_timestamp")),
            _finite_num(meta.get("feedback_timestamp")),
            None if steer is None else round(steer, 9),
        )
        if fingerprint in fingerprint_owner and fingerprint_owner[fingerprint] != key:
            reason = "motion_source_identity_conflict:same_tick_multiple_sources"
            if reason not in reasons:
                reasons.append(reason)
        else:
            fingerprint_owner[fingerprint] = key
    verified_keys = {
        key
        for key in sources
        if source_details[key]["maneuver_id_synthesized"] is False
    }
    synthesized_keys = {
        key
        for key in sources
        if source_details[key]["maneuver_id_synthesized"] is True
    }
    audit = {
        "schema": "vln.carla.reverse_qualification.motion_identity.v1",
        "samples": len(metas),
        "independent_sources": len(sources),
        "verified_independent_sources": len(verified_keys),
        "synthesized_sources": len(synthesized_keys),
        "source_tick_counts": {
            "|".join(str(part) for part in key): count
            for key, count in sorted(sources.items(), key=lambda item: str(item[0]))
        },
        "source_details": [
            {
                **details,
                "source_key": "|".join(str(part) for part in key),
                "verified_independent_motion": (
                    details["maneuver_id_synthesized"] is False
                ),
            }
            for key, details in sorted(
                source_details.items(), key=lambda item: str(item[0])
            )
        ],
        "identity_uniqueness_does_not_prove_physical_independence": True,
        "physical_independence_proven_by_identity": False,
        "reasons": list(reasons),
    }
    return identities, reasons, audit


def _motion_statistics(
    samples: Sequence[Mapping[str, Any]],
) -> dict:
    by_side: dict[str, dict[tuple, list[Mapping[str, Any]]]] = {
        TURN_LEFT: {},
        TURN_RIGHT: {},
        TURN_STRAIGHT: {},
    }
    bin_sources: dict[str, dict[str, dict[tuple, int]]] = {}
    source_ticks: dict[tuple, int] = {}
    source_synthesized: dict[tuple, bool] = {}
    for meta in samples:
        identity = _sample_identity(meta)
        key = identity["key"]
        source_ticks[key] = source_ticks.get(key, 0) + 1
        source_synthesized[key] = identity["maneuver_id_synthesized"] is True
        steer = _steer_value(meta)
        side = _steer_side(steer)
        by_side.setdefault(side, {}).setdefault(key, []).append(meta)
        label = _steer_bin_label(steer)
        side_bins = bin_sources.setdefault(label, {}).setdefault(side, {})
        side_bins[key] = side_bins.get(key, 0) + 1

    cross_by_side: dict[str, dict] = {}
    for side in (TURN_LEFT, TURN_RIGHT, TURN_STRAIGHT):
        groups = by_side.get(side, {})
        rows: list[dict] = []
        for key, group in sorted(groups.items(), key=lambda item: str(item[0])):
            yaw_values = [
                _finite_num(meta.get("actual_yaw_change")) for meta in group
            ]
            curvature_values = [
                _finite_num(meta.get("actual_curvature")) for meta in group
            ]
            steer_values = [_steer_value(meta) for meta in group]
            yaw_median = summarize_values(yaw_values)["median"]
            curvature_median = summarize_values(curvature_values)["median"]
            steer_median = summarize_values(steer_values)["median"]
            if yaw_median is None:
                yaw_sign = "NEUTRAL"
            elif float(yaw_median) > 0.01:
                yaw_sign = "POSITIVE"
            elif float(yaw_median) < -0.01:
                yaw_sign = "NEGATIVE"
            else:
                yaw_sign = "NEUTRAL"
            rows.append(
                {
                    "motion_source": "|".join(str(part) for part in key),
                    "ticks": len(group),
                    "steering_command_median": steer_median,
                    "yaw_change_median_deg": yaw_median,
                    "curvature_median_1_per_m": curvature_median,
                    "yaw_sign": yaw_sign,
                }
            )
        yaw_summary = _summary_stats(
            [row["yaw_change_median_deg"] for row in rows]
        )
        curvature_summary = _summary_stats(
            [row["curvature_median_1_per_m"] for row in rows]
        )
        pos = sum(1 for row in rows if row["yaw_sign"] == "POSITIVE")
        neg = sum(1 for row in rows if row["yaw_sign"] == "NEGATIVE")
        neutral = sum(1 for row in rows if row["yaw_sign"] == "NEUTRAL")
        signed = pos + neg
        consistency = None
        if signed > 0:
            consistency = max(pos, neg) / signed
        mean_curvature = curvature_summary.get("mean")
        stdev_curvature = curvature_summary.get("stdev_sample")
        cv = None
        if (
            mean_curvature is not None
            and stdev_curvature is not None
            and abs(float(mean_curvature)) > 1e-12
        ):
            cv = float(stdev_curvature) / abs(float(mean_curvature))
        median_yaw = yaw_summary.get("median")
        cross_by_side[side] = {
            "n_motions": len(rows),
            "n_verified_motions": sum(
                1
                for key in groups
                if source_synthesized.get(key) is False
            ),
            "n_synthesized_motions": sum(
                1
                for key in groups
                if source_synthesized.get(key) is True
            ),
            "n_ticks": sum(row["ticks"] for row in rows),
            "motion_rows": rows,
            "yaw_change_median_by_motion": yaw_summary,
            "curvature_median_by_motion": curvature_summary,
            "yaw_sign_counts": {
                "POSITIVE": pos,
                "NEGATIVE": neg,
                "NEUTRAL": neutral,
            },
            "response_consistency_fraction": (
                None if consistency is None else round(consistency, 9)
            ),
            "signal_median_abs_yaw_change_deg": (
                None if median_yaw is None else round(abs(float(median_yaw)), 9)
            ),
            "curvature_dispersion": {
                "cv": None if cv is None else round(cv, 9),
                "stdev_sample": curvature_summary.get("stdev_sample"),
                "relative_ci95": curvature_summary.get("relative_ci95"),
            },
            "measurement_uncertainty": {
                "curvature_ci95_halfwidth_1_per_m": curvature_summary.get(
                    "ci95_halfwidth"
                ),
                "curvature_relative_ci95": curvature_summary.get("relative_ci95"),
                "yaw_change_ci95_halfwidth_deg": yaw_summary.get(
                    "ci95_halfwidth"
                ),
                "method": (
                    "cross-motion medians; sample stdev (n-1) across independent "
                    "motions; 1.96 * stderr for 95% normal approximation"
                ),
            },
            "motions_without_valid_curvature": sum(
                1 for row in rows if row["curvature_median_1_per_m"] is None
            ),
            "statistics_source": "CROSS_MOTION_MEDIANS",
        }
    bins_audit = {}
    for label, side_map in sorted(bin_sources.items()):
        bins_audit[label] = {
            side: {
                "n_motions": len(keys),
                "n_verified_motions": sum(
                    1
                    for key in keys
                    if source_synthesized.get(key) is False
                ),
                "n_synthesized_motions": sum(
                    1
                    for key in keys
                    if source_synthesized.get(key) is True
                ),
                "n_ticks": sum(keys.values()),
            }
            for side, keys in sorted(side_map.items())
        }
    return {
        "schema": "vln.carla.reverse_qualification.cross_motion.v1",
        "repeatability_statistics_source": "CROSS_MOTION_MEDIANS",
        "tick_statistics_do_not_count_as_independent_motions": True,
        "independent_motion_sources_verified": sum(
            1 for value in source_synthesized.values() if value is False
        ),
        "synthesized_motion_sources": sum(
            1 for value in source_synthesized.values() if value is True
        ),
        "physical_independence_proven_by_identity": False,
        "identity_uniqueness_does_not_prove_physical_independence": True,
        "total_independent_motions": len(source_ticks),
        "total_ticks": len(samples),
        "source_tick_counts": {
            "|".join(str(part) for part in key): count
            for key, count in sorted(source_ticks.items(), key=lambda item: str(item[0]))
        },
        "by_side": cross_by_side,
        "bins": bins_audit,
    }


def _freshness_at(
    meta: Mapping[str, Any],
    *,
    policy: ReverseQualificationPolicy,
    now: datetime,
) -> dict:
    provenance = _mapping(meta.get("evidence_provenance"))
    freshness = _mapping(meta.get("evidence_freshness"))
    captured = provenance.get("captured_utc")
    if not isinstance(captured, str) or not captured.strip():
        captured = freshness.get("captured_utc")
    if isinstance(captured, str) and captured.strip():
        return evaluate_evidence_freshness(
            captured,
            now_utc=now,
            ttl_s=policy.evidence_ttl_s,
            max_future_skew_s=policy.max_future_skew_s,
        )
    return {
        "schema": "vln.carla.reverse_calibration.freshness.v1",
        "captured_utc": None,
        "checked_at_utc": now.isoformat(),
        "age_s": None,
        "ttl_s": float(policy.evidence_ttl_s),
        "status": str(freshness.get("status") or "UNKNOWN"),
        "reasons": list(freshness.get("reasons") or ["captured_timestamp_missing"]),
    }


def _empty_envelope(
    analysis: Mapping[str, Any], *, status: str
) -> dict:
    coverage = _mapping(analysis.get("coverage"))
    cross = _mapping(analysis.get("cross_motion_statistics"))
    cross_side = _mapping(cross.get("by_side"))
    return {
        "status": (
            "MEASURED_SUBSET_ONLY"
            if status == REVERSE_QUALIFIED
            else "NOT_QUALIFIED"
        ),
        "observed_steer_bins": list(coverage.get("covered_nonzero_steer_bins") or []),
        "observed_steer_bins_all": list(coverage.get("covered_bins") or []),
        "unmeasured_steer_bins": list(coverage.get("unknown_bins") or []),
        "direction_coverage": coverage.get("direction_coverage"),
        "side_counts": dict(coverage.get("side_counts") or {}),
        "independent_motions_by_side": {
            side: _mapping(cross_side.get(side)).get("n_motions", 0)
            for side in (TURN_LEFT, TURN_RIGHT)
        },
        "independent_motions_total": cross.get("total_independent_motions"),
        "repeatability_statistics_source": cross.get(
            "repeatability_statistics_source"
        ),
        "unknown_steering_regions": list(
            coverage.get("unknown_steering_regions") or []
        ),
        "full_steering_envelope_claimed": False,
        "extrapolation_allowed": False,
        "note": (
            "Only the observed measured steering bins/sides are described; all "
            "other steering intervals remain UNKNOWN."
        ),
    }


def _side_ranges(analysis: Mapping[str, Any]) -> dict:
    by_side = _mapping(_mapping(analysis.get("steering_response")).get("by_side"))
    ranges = {}
    for side in (TURN_LEFT, TURN_RIGHT):
        command = _mapping(_mapping(by_side.get(side)).get("steering_command"))
        ranges[side] = {
            "n": _mapping(by_side.get(side)).get("n", 0),
            "min": command.get("min"),
            "max": command.get("max"),
            "observed_response_sign": _mapping(by_side.get(side)).get(
                "observed_response_sign"
            ),
        }
    return ranges


def evaluate_reverse_qualification(
    samples: Sequence[Any],
    *,
    policy: Optional[ReverseQualificationPolicy] = None,
    now_utc: Optional[datetime] = None,
) -> ReverseQualification:
    """Independently qualify reverse steering response from evidence samples."""

    pol = policy or ReverseQualificationPolicy()
    now = (
        datetime.now(timezone.utc)
        if now_utc is None
        else (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    )
    metas: list[dict] = []
    malformed = 0
    for sample in samples:
        meta = _meta(sample)
        if meta is None:
            malformed += 1
            continue
        metas.append(meta)

    analysis_all = analyze_reverse_evidence(metas)
    metadata: dict[str, Any] = {
        "policy": pol.to_metadata(),
        "evaluated_at_utc": now.isoformat(),
        "input_samples": len(metas),
        "malformed_samples": malformed,
        "forward_samples_excluded": 0,
        "reverse_scope_samples": 0,
        "fresh_valid_reverse_samples": 0,
        "full_steering_envelope_claimed": False,
        "maneuver_identity_boundary": {
            "physical_independence_proven_by_identity": False,
            "identity_uniqueness_does_not_prove_physical_independence": True,
            "motion_ledger_available": False,
            "note": (
                "Unique maneuver/request identity fields do not prove distinct "
                "physical motions; qualification keeps the existing independent "
                "motion source threshold and never claims physical independence."
            ),
        },
    }

    def _result(
        status: str,
        reasons: Sequence[str],
        analysis: Mapping[str, Any] = analysis_all,
        metadata_extra: Optional[Mapping[str, Any]] = None,
    ) -> ReverseQualification:
        meta_out = dict(metadata)
        if metadata_extra:
            meta_out.update(metadata_extra)
        envelope = _empty_envelope(analysis, status=status)
        envelope["observed_steer_ranges_by_side"] = _side_ranges(analysis)
        envelope["maneuver_identity_boundary"] = dict(
            meta_out.get("maneuver_identity_boundary") or {}
        )
        envelope["maneuver_identity_provenance"] = dict(
            meta_out.get("maneuver_identity_provenance") or {}
        )
        return ReverseQualification(
            status=status,
            reasons=tuple(dict.fromkeys(str(reason) for reason in reasons)),
            analysis=analysis,
            envelope=envelope,
            metadata=meta_out,
        )

    reverse_scope = [meta for meta in metas if _is_reverse_scope(meta)]
    forward_only = [
        meta
        for meta in metas
        if meta.get("direction") == DIRECTION_FORWARD
        and not _is_reverse_scope(meta)
    ]
    metadata["reverse_scope_samples"] = len(reverse_scope)
    metadata["forward_samples_excluded"] = len(forward_only)

    # 1. Any invalid reverse-scope sample fails closed.
    invalid_samples = [
        meta
        for meta in reverse_scope
        if meta.get("sample_validity") == VALIDITY_INVALID
    ]
    if invalid_samples:
        reasons: list[str] = []
        for sample in invalid_samples:
            for reason in sample.get("invalidation_reason") or ():
                reasons.append(f"invalid_evidence:{reason}")
        if not reasons:
            reasons.append("invalid_evidence")
        return _result(REVERSE_REJECTED, reasons)

    # 2. No reverse-scope evidence at all.
    if not reverse_scope:
        reasons = []
        if forward_only:
            reasons.append("forward_telemetry_excluded_not_reverse_evidence")
        reasons.append("no_reverse_evidence")
        return _result(REVERSE_UNMEASURED, reasons)

    # 3. Freshness re-evaluated at qualification time.
    _identities, identity_reasons, identity_audit = _audit_motion_identities(
        reverse_scope
    )
    metadata["motion_source_identity"] = identity_audit
    if identity_reasons:
        return _result(REVERSE_REJECTED, identity_reasons)

    freshness_by_index = [
        _freshness_at(meta, policy=pol, now=now) for meta in reverse_scope
    ]
    unusable_freshness = [
        (meta, fresh)
        for meta, fresh in zip(reverse_scope, freshness_by_index)
        if fresh.get("status") not in (FRESHNESS_FRESH, FRESHNESS_STALE)
    ]
    if unusable_freshness:
        reasons = [
            f"evidence_freshness_not_usable:{fresh.get('status')}"
            for _, fresh in unusable_freshness
        ]
        return _result(REVERSE_REJECTED, reasons)

    # 4. Reverse movement must be verified from vehicle feedback.
    verified_reverse = [
        meta
        for meta in reverse_scope
        if meta.get("direction") == DIRECTION_REVERSE
        and meta.get("sample_validity")
        in (VALIDITY_VALID, VALIDITY_INSUFFICIENT_EVIDENCE)
    ]
    if not verified_reverse:
        reasons = ["reverse_command_without_verified_movement"]
        for sample in reverse_scope:
            for reason in sample.get("invalidation_reason") or ():
                if reason in (
                    "vehicle_stationary",
                    "reverse_command_without_verified_movement",
                ):
                    if reason not in reasons:
                        reasons.append(reason)
        return _result(REVERSE_UNMEASURED, reasons)

    # 5. Fresh valid reverse samples only contribute.
    fresh_valid: list[dict] = []
    stale_movement = False
    insufficient_reasons: list[str] = []
    for meta, fresh in zip(reverse_scope, freshness_by_index):
        if meta.get("direction") != DIRECTION_REVERSE:
            continue
        if meta.get("sample_validity") == VALIDITY_VALID:
            if fresh.get("status") == FRESHNESS_FRESH:
                fresh_valid.append(meta)
            elif fresh.get("status") == FRESHNESS_STALE:
                stale_movement = True
        elif meta.get("sample_validity") == VALIDITY_INSUFFICIENT_EVIDENCE:
            for reason in meta.get("invalidation_reason") or ():
                if reason not in (
                    "vehicle_stationary",
                    "reverse_command_without_verified_movement",
                ):
                    insufficient_reasons.append(str(reason))
            if fresh.get("status") == FRESHNESS_FRESH and not any(
                reason in (
                    "vehicle_stationary",
                    "reverse_command_without_verified_movement",
                )
                for reason in (meta.get("invalidation_reason") or ())
            ):
                if not meta.get("invalidation_reason"):
                    insufficient_reasons.append("insufficient_evidence")

    if not fresh_valid:
        if stale_movement:
            return _result(
                REVERSE_EVIDENCE_STALE,
                ["reverse_evidence_stale", "evidence_expired"],
            )
        return _result(
            REVERSE_INSUFFICIENT_EVIDENCE,
            insufficient_reasons or ["valid_reverse_evidence_insufficient"],
        )

    metadata["fresh_valid_reverse_samples"] = len(fresh_valid)
    fresh_identities = [_sample_identity(meta) for meta in fresh_valid]
    synthesized_valid = [
        meta
        for meta, identity in zip(fresh_valid, fresh_identities)
        if identity["maneuver_id_synthesized"] is True
    ]
    verified_valid = [
        meta
        for meta, identity in zip(fresh_valid, fresh_identities)
        if identity["maneuver_id_synthesized"] is False
    ]
    identity_audit_map = _mapping(metadata.get("motion_source_identity"))
    source_details = list(identity_audit_map.get("source_details") or ())
    maneuver_identity_summary = {
        "schema": "vln.carla.reverse_qualification.maneuver_identity_provenance.v1",
        "synthesized_maneuver_identity_samples": len(synthesized_valid),
        "verified_maneuver_identity_samples": len(verified_valid),
        "synthesized_sources": [
            item
            for item in source_details
            if isinstance(item, Mapping)
            and item.get("maneuver_id_synthesized") is True
        ],
        "verified_sources": [
            item
            for item in source_details
            if isinstance(item, Mapping)
            and item.get("maneuver_id_synthesized") is False
        ],
        "synthesized_identity_counts_as_independent_motion": False,
        "physical_independence_proven_by_identity": False,
        "identity_uniqueness_does_not_prove_physical_independence": True,
        "note": (
            "Synthesized maneuver_id fallback from request_id is recorded "
            "explicitly and is excluded from independent-motion proof."
        ),
    }
    metadata["maneuver_identity_provenance"] = maneuver_identity_summary
    if not verified_valid:
        analysis_synth = analyze_reverse_evidence(fresh_valid)
        analysis_synth["cross_motion_statistics"] = _motion_statistics(fresh_valid)
        analysis_synth["maneuver_identity_provenance"] = maneuver_identity_summary
        return _result(
            REVERSE_INSUFFICIENT_EVIDENCE,
            ["maneuver_identity_synthesized_not_independent_proof"],
            analysis_synth,
        )
    metadata["verified_fresh_valid_reverse_samples"] = len(verified_valid)
    metadata["synthesized_maneuver_identity_samples_excluded"] = len(
        synthesized_valid
    )
    fresh_valid = verified_valid
    analysis_fresh = analyze_reverse_evidence(fresh_valid)
    motion_stats = _motion_statistics(fresh_valid)
    analysis_fresh["cross_motion_statistics"] = motion_stats
    analysis_fresh["maneuver_identity_provenance"] = maneuver_identity_summary
    cross_by_side = _mapping(motion_stats.get("by_side"))
    metadata["independent_motions"] = {
        "total": motion_stats.get("total_independent_motions"),
        "total_ticks": motion_stats.get("total_ticks"),
        "by_side": {
            side: _mapping(cross_by_side.get(side)).get(
                "n_verified_motions",
                _mapping(cross_by_side.get(side)).get("n_motions", 0),
            )
            for side in (TURN_LEFT, TURN_RIGHT)
        },
        "bins": motion_stats.get("bins"),
        "repeatability_statistics_source": motion_stats.get(
            "repeatability_statistics_source"
        ),
        "tick_statistics_do_not_count_as_independent_motions": True,
        "physical_independence_proven_by_identity": False,
    }
    by_side = _mapping(
        _mapping(analysis_fresh.get("steering_response")).get("by_side")
    )
    left = _mapping(by_side.get(TURN_LEFT))
    right = _mapping(by_side.get(TURN_RIGHT))
    coverage = _mapping(analysis_fresh.get("coverage"))
    tracking = _mapping(analysis_fresh.get("tracking_deviation"))
    tracking_max = _mapping(tracking.get("abs_error")).get("max")

    # 6. Tracking deviation outside policy rejects the evidence.
    if tracking_max is not None and float(tracking_max) > pol.max_tracking_error:
        return _result(
            REVERSE_REJECTED,
            [
                "tracking_deviation_violation:"
                f"{float(tracking_max):.6f}>{pol.max_tracking_error:.6f}"
            ],
            analysis_fresh,
        )

    # 7. Discernibility / stability / coverage checks.
    insufficient: list[str] = []
    degraded: list[str] = []
    if len(fresh_valid) < pol.min_valid_samples:
        insufficient.append(
            f"valid_reverse_samples_insufficient:"
            f"{len(fresh_valid)}<{pol.min_valid_samples}"
        )

    for side_name, side in ((TURN_LEFT, left), (TURN_RIGHT, right)):
        n_side = int(side.get("n") or 0)
        if n_side == 0:
            continue
        consistency = side.get("response_consistency_fraction")
        if consistency is None or float(consistency) < (
            pol.min_response_discernible_sign_consistency
        ):
            insufficient.append(
                f"response_not_discernible_from_noise:{side_name}:"
                f"consistency={consistency}"
            )
        elif float(consistency) < pol.min_sign_consistency:
            degraded.append(
                f"response_sign_inconsistent:{side_name}:"
                f"{float(consistency):.3f}<{pol.min_sign_consistency:.3f}"
            )
        signal = side.get("signal_median_abs_yaw_change_deg")
        if signal is None or float(signal) < pol.min_signal_yaw_change_deg:
            insufficient.append(
                f"response_signal_below_noise_floor:{side_name}:"
                f"{signal}<{pol.min_signal_yaw_change_deg}"
            )
        curvature_dispersion = _mapping(side.get("curvature_dispersion"))
        cv = curvature_dispersion.get("cv")
        if cv is not None and float(cv) > pol.max_curvature_cv:
            degraded.append(
                f"curvature_dispersion_excessive:{side_name}:"
                f"{float(cv):.3f}>{pol.max_curvature_cv:.3f}"
            )
        rel_ci = curvature_dispersion.get("relative_ci95")
        if rel_ci is not None and float(rel_ci) > pol.max_relative_uncertainty:
            degraded.append(
                f"measurement_uncertainty_excessive:{side_name}:"
                f"{float(rel_ci):.3f}>{pol.max_relative_uncertainty:.3f}"
            )

    # 7b. Independent motion-source checks (tick count is never a substitute
    # for independent motions).  Cross-motion statistics take priority for
    # repeatability and uncertainty.
    for side_name, side in ((TURN_LEFT, left), (TURN_RIGHT, right)):
        n_side = int(side.get("n") or 0)
        if n_side == 0:
            continue
        cross = _mapping(cross_by_side.get(side_name))
        motion_count = int(
            cross.get(
                "n_verified_motions",
                cross.get("n_motions", 0),
            )
            or 0
        )
        if motion_count < pol.min_independent_motions_per_side:
            insufficient.append(
                f"independent_motions_insufficient:{side_name}:"
                f"{motion_count}<{pol.min_independent_motions_per_side}"
            )
        missing_curvature = int(cross.get("motions_without_valid_curvature") or 0)
        if missing_curvature > 0:
            insufficient.append(
                f"motions_without_valid_curvature:{side_name}:{missing_curvature}"
            )
        if motion_count == 0:
            continue
        cross_consistency = cross.get("response_consistency_fraction")
        if cross_consistency is None or float(cross_consistency) < (
            pol.min_response_discernible_sign_consistency
        ):
            insufficient.append(
                f"cross_motion_response_not_discernible:{side_name}:"
                f"consistency={cross_consistency}"
            )
        elif float(cross_consistency) < pol.min_sign_consistency:
            degraded.append(
                f"cross_motion_response_sign_inconsistent:{side_name}:"
                f"{float(cross_consistency):.3f}<{pol.min_sign_consistency:.3f}"
            )
        cross_signal = cross.get("signal_median_abs_yaw_change_deg")
        if cross_signal is None or float(cross_signal) < pol.min_signal_yaw_change_deg:
            insufficient.append(
                f"cross_motion_signal_below_noise_floor:{side_name}:"
                f"{cross_signal}<{pol.min_signal_yaw_change_deg}"
            )
        cross_dispersion = _mapping(cross.get("curvature_dispersion"))
        cross_cv = cross_dispersion.get("cv")
        if cross_cv is not None and float(cross_cv) > pol.max_curvature_cv:
            degraded.append(
                f"cross_motion_curvature_dispersion_excessive:{side_name}:"
                f"{float(cross_cv):.3f}>{pol.max_curvature_cv:.3f}"
            )
        cross_rel_ci = cross_dispersion.get("relative_ci95")
        if (
            cross_rel_ci is not None
            and float(cross_rel_ci) > pol.max_relative_uncertainty
        ):
            degraded.append(
                f"cross_motion_measurement_uncertainty_excessive:{side_name}:"
                f"{float(cross_rel_ci):.3f}>{pol.max_relative_uncertainty:.3f}"
            )

    if pol.require_bidirectional_steering:
        for side_name, side in ((TURN_LEFT, left), (TURN_RIGHT, right)):
            if int(side.get("n") or 0) == 0:
                degraded.append(f"steering_side_unmeasured:{side_name}")
            elif int(side.get("n") or 0) < pol.min_samples_per_side:
                degraded.append(
                    f"steering_side_samples_insufficient:{side_name}:"
                    f"{int(side.get('n') or 0)}<{pol.min_samples_per_side}"
                )

    bins = _mapping(coverage.get("bins"))
    for side_name in (TURN_LEFT, TURN_RIGHT):
        if int((_mapping(by_side.get(side_name))).get("n") or 0) == 0:
            continue
        bins_with_enough = sum(
            1
            for bin_data in bins.values()
            if isinstance(bin_data, Mapping)
            and int(bin_data.get(side_name) or 0) >= pol.min_samples_per_bin
        )
        if bins_with_enough == 0:
            degraded.append(
                f"steering_bin_samples_insufficient:{side_name}"
            )
    covered_bins = list(coverage.get("covered_nonzero_steer_bins") or ())
    if len(covered_bins) < pol.min_covered_steer_bins:
        degraded.append(
            f"steering_bins_insufficient:{len(covered_bins)}"
            f"<{pol.min_covered_steer_bins}"
        )
    bins_audit = _mapping(motion_stats.get("bins"))
    for label in covered_bins:
        label_audit = _mapping(bins_audit.get(label))
        label_bins = _mapping(bins.get(label))
        for side_name in (TURN_LEFT, TURN_RIGHT):
            sample_count = int(label_bins.get(side_name) or 0) if label_bins else 0
            if sample_count == 0:
                continue
            side_audit = _mapping(label_audit.get(side_name))
            motion_count = int(
                side_audit.get(
                    "n_verified_motions",
                    side_audit.get("n_motions", 0),
                )
                or 0
            )
            if motion_count < pol.min_independent_motions_per_bin:
                insufficient.append(
                    f"steering_bin_independent_motions_insufficient:{label}:"
                    f"{side_name}:{motion_count}"
                    f"<{pol.min_independent_motions_per_bin}"
                )

    if insufficient:
        return _result(REVERSE_INSUFFICIENT_EVIDENCE, insufficient, analysis_fresh)
    if degraded:
        return _result(REVERSE_DEGRADED, degraded, analysis_fresh)
    return _result(REVERSE_QUALIFIED, [], analysis_fresh)
