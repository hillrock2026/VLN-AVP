"""CAP-SIM-LOOP-10-WP1: reverse steering-response analysis.

Pure offline analysis of :class:`vln.carla.reverse_calibration.ReverseCalibrationEvidence`.
No CARLA import, no motion, no Kernel authorization.

The analysis deliberately does not reuse the forward steering-response sign
model.  In reverse, the relationship between the normalized steering command
sign and the vehicle yaw response sign is *measured* from the paired feedback;
no expected sign is assumed and no forward response samples are used.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from vln.carla.reverse_calibration import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    FRESHNESS_FRESH,
    FRESHNESS_STALE,
    PAIRING_COMPLETE,
    VALIDITY_INSUFFICIENT_EVIDENCE,
    VALIDITY_INVALID,
    VALIDITY_VALID,
)
from vln.carla.steering_response_analysis import (
    STEER_BINS,
    summarize_values,
)

__all__ = [
    "REVERSE_RESPONSE_ANALYSIS_SCHEMA",
    "TURN_LEFT",
    "TURN_RIGHT",
    "TURN_STRAIGHT",
    "TURN_UNKNOWN",
    "ReverseAnalysisConfig",
    "analyze_reverse_evidence",
]

REVERSE_RESPONSE_ANALYSIS_SCHEMA = "vln.carla.reverse_response_analysis.v1"

TURN_LEFT = "LEFT"
TURN_RIGHT = "RIGHT"
TURN_STRAIGHT = "STRAIGHT"
TURN_UNKNOWN = "UNKNOWN"

SIGN_POSITIVE = "POSITIVE"
SIGN_NEGATIVE = "NEGATIVE"
SIGN_NEUTRAL = "NEUTRAL"


@dataclass(frozen=True)
class ReverseAnalysisConfig:
    steer_zero_tol: float = 0.01
    yaw_zero_tol_deg: float = 0.01
    latency_yaw_rate_threshold_rad_s: float = 0.005
    min_samples_for_dispersion: int = 2

    def __post_init__(self) -> None:
        for name in (
            "steer_zero_tol",
            "yaw_zero_tol_deg",
            "latency_yaw_rate_threshold_rad_s",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite number")
            if not math.isfinite(float(value)) or float(value) < 0.0:
                raise ValueError(f"{name} must be a non-negative finite number")
        if (
            type(self.min_samples_for_dispersion) is not int
            or self.min_samples_for_dispersion < 2
        ):
            raise ValueError("min_samples_for_dispersion must be an int >= 2")

    def to_metadata(self) -> dict:
        return {
            "steer_zero_tol": self.steer_zero_tol,
            "yaw_zero_tol_deg": self.yaw_zero_tol_deg,
            "latency_yaw_rate_threshold_rad_s": (
                self.latency_yaw_rate_threshold_rad_s
            ),
            "min_samples_for_dispersion": self.min_samples_for_dispersion,
            "method": "quantile linear interpolation (type 7); sample stdev (n-1)",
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


def _num(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _mapping(value: Any) -> Mapping[str, Any]:
    return value if isinstance(value, Mapping) else {}


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(float(value), digits)


def _steer_bin_label(steer: Optional[float]) -> str:
    if steer is None:
        return "UNKNOWN"
    magnitude = abs(float(steer))
    for label, low, high in STEER_BINS:
        if low <= magnitude < high:
            return label
    return "UNKNOWN"


def _side_label(steer: Optional[float], tol: float) -> str:
    if steer is None:
        return TURN_UNKNOWN
    if steer > tol:
        return TURN_LEFT
    if steer < -tol:
        return TURN_RIGHT
    return TURN_STRAIGHT


def _yaw_sign(delta_yaw_deg: Optional[float], tol: float) -> str:
    if delta_yaw_deg is None:
        return SIGN_NEUTRAL
    if delta_yaw_deg > tol:
        return SIGN_POSITIVE
    if delta_yaw_deg < -tol:
        return SIGN_NEGATIVE
    return SIGN_NEUTRAL


def _summary(values: Sequence[Optional[float]]) -> dict:
    finite = [
        float(value)
        for value in values
        if value is not None and math.isfinite(float(value))
    ]
    base = summarize_values(finite)
    stderr = None
    ci95 = None
    relative_ci95 = None
    if base["count"] > 1 and base["stdev_sample"] is not None:
        stderr = float(base["stdev_sample"]) / math.sqrt(base["count"])
        ci95 = 1.96 * stderr
        mean = base["mean"]
        if mean is not None and abs(float(mean)) > 1e-12:
            relative_ci95 = ci95 / abs(float(mean))
    base["stderr"] = _round(stderr)
    base["ci95_halfwidth"] = _round(ci95)
    base["relative_ci95"] = _round(relative_ci95)
    base["uncertainty_method"] = (
        "sample stdev (n-1) / sqrt(n) for stderr; 1.96 * stderr for 95% "
        "normal-approximation halfwidth"
    )
    return base


def _row_from_meta(sample: dict, config: ReverseAnalysisConfig) -> dict:
    steering = _num(sample.get("normalized_steering"))
    if steering is None:
        steering = _num(sample.get("steering_command"))
    yaw_change = _num(sample.get("actual_yaw_change"))
    displacement = _mapping(sample.get("actual_displacement"))
    curvature = _num(sample.get("actual_curvature"))
    if sample.get("sample_validity") != VALIDITY_VALID:
        curvature = None
    if displacement.get("curvature_usable") is False:
        curvature = None
    sim_time = _mapping(sample.get("simulation_timestamp"))
    interval_s = _num(sim_time.get("interval_s"))
    if interval_s is None:
        command_ts = _num(sample.get("command_timestamp"))
        feedback_ts = _num(sample.get("feedback_timestamp"))
        if command_ts is not None and feedback_ts is not None:
            interval_s = feedback_ts - command_ts
    yaw_rate = None
    if yaw_change is not None and interval_s is not None and interval_s > 0.0:
        yaw_rate = math.radians(yaw_change) / interval_s
    displacement = _mapping(sample.get("actual_displacement"))
    tracking = _mapping(sample.get("tracking_error"))
    return {
        "calibration_id": sample.get("calibration_id"),
        "maneuver_id": sample.get("maneuver_id"),
        "maneuver_id_synthesized": sample.get("maneuver_id_synthesized"),
        "maneuver_id_source": sample.get("maneuver_id_source"),
        "request_id": _mapping(sample.get("evidence_provenance")).get("request_id"),
        "steering_command": _round(steering),
        "side": _side_label(steering, config.steer_zero_tol),
        "steer_bin": _steer_bin_label(steering),
        "yaw_change_deg": _round(yaw_change),
        "yaw_rate_rad_s": _round(yaw_rate),
        "curvature_1_per_m": _round(curvature),
        "signed_longitudinal_m": _num(displacement.get("signed_longitudinal_m")),
        "interval_s": _round(interval_s),
        "yaw_sign": _yaw_sign(yaw_change, config.yaw_zero_tol_deg),
        "tracking_abs_error": _num(tracking.get("abs_difference")),
        "freshness_status": _mapping(sample.get("evidence_freshness")).get("status"),
        "sample_validity": sample.get("sample_validity"),
        "direction": sample.get("direction"),
    }


def _side_summary(rows: Sequence[dict]) -> dict:
    pos = sum(1 for row in rows if row["yaw_sign"] == SIGN_POSITIVE)
    neg = sum(1 for row in rows if row["yaw_sign"] == SIGN_NEGATIVE)
    neutral = sum(1 for row in rows if row["yaw_sign"] == SIGN_NEUTRAL)
    signed = pos + neg
    dominant = None
    consistency = None
    if signed > 0:
        dominant = SIGN_POSITIVE if pos >= neg else SIGN_NEGATIVE
        consistency = max(pos, neg) / signed
    yaw_summary = _summary([row["yaw_change_deg"] for row in rows])
    curvature_summary = _summary([row["curvature_1_per_m"] for row in rows])
    mean_curvature = curvature_summary.get("mean")
    curvature_cv = None
    if (
        mean_curvature is not None
        and abs(float(mean_curvature)) > 1e-12
        and curvature_summary.get("stdev_sample") is not None
    ):
        curvature_cv = float(curvature_summary["stdev_sample"]) / abs(
            float(mean_curvature)
        )
    median_yaw = yaw_summary.get("median")
    return {
        "n": len(rows),
        "steering_command": _summary([row["steering_command"] for row in rows]),
        "yaw_change_deg": yaw_summary,
        "yaw_rate_rad_s": _summary([row["yaw_rate_rad_s"] for row in rows]),
        "curvature_1_per_m": curvature_summary,
        "sign_counts": {
            SIGN_POSITIVE: pos,
            SIGN_NEGATIVE: neg,
            SIGN_NEUTRAL: neutral,
        },
        "observed_response_sign": dominant,
        "response_sign_source": (
            "MEASURED_FROM_VEHICLE_FEEDBACK" if dominant is not None else "UNKNOWN"
        ),
        "assumed_from_forward_model": False,
        "response_consistency_fraction": _round(consistency),
        "response_neutral_fraction": _round(
            neutral / len(rows) if rows else None
        ),
        "signal_median_abs_yaw_change_deg": (
            None if median_yaw is None else _round(abs(float(median_yaw)))
        ),
        "curvature_dispersion": {
            "cv": _round(curvature_cv),
            "stdev_sample": curvature_summary.get("stdev_sample"),
            "relative_ci95": curvature_summary.get("relative_ci95"),
        },
        "repeatability": {
            "yaw_change_stdev_deg": yaw_summary.get("stdev_sample"),
            "yaw_change_mad_deg": yaw_summary.get("mad"),
            "curvature_stdev_1_per_m": curvature_summary.get("stdev_sample"),
            "curvature_cv": _round(curvature_cv),
            "method": "dispersion across valid reverse samples on this side",
        },
        "measurement_uncertainty": {
            "yaw_change_ci95_halfwidth_deg": yaw_summary.get("ci95_halfwidth"),
            "yaw_rate_ci95_halfwidth_rad_s": _summary(
                [row["yaw_rate_rad_s"] for row in rows]
            ).get("ci95_halfwidth"),
            "curvature_ci95_halfwidth_1_per_m": curvature_summary.get(
                "ci95_halfwidth"
            ),
            "curvature_relative_ci95": curvature_summary.get("relative_ci95"),
            "method": yaw_summary.get("uncertainty_method"),
        },
        "tracking_error_abs": _summary(
            [row["tracking_abs_error"] for row in rows]
        ),
    }


def _latency_from_samples(
    samples: Sequence[dict], rows: Sequence[dict], config: ReverseAnalysisConfig
) -> dict:
    by_key: dict[str, list[tuple[dict, dict]]] = {}
    for sample, row in zip(samples, rows):
        key = str(
            sample.get("maneuver_id")
            or _mapping(sample.get("evidence_provenance")).get("request_id")
            or "UNKNOWN"
        )
        by_key.setdefault(key, []).append((sample, row))
    observations: list[dict] = []
    latencies: list[float] = []
    tol = config.steer_zero_tol
    threshold = config.latency_yaw_rate_threshold_rad_s
    for key, entries in sorted(by_key.items()):
        entries.sort(
            key=lambda item: (
                _num(item[0].get("command_timestamp"))
                if _num(item[0].get("command_timestamp")) is not None
                else float("inf"),
                _num(item[0].get("feedback_timestamp"))
                if _num(item[0].get("feedback_timestamp")) is not None
                else float("inf"),
            )
        )
        previous_steer: Optional[float] = None
        for index, (sample, row) in enumerate(entries):
            steer = _num(row.get("steering_command"))
            onset = False
            if steer is not None and abs(steer) > tol:
                if previous_steer is None or abs(previous_steer) <= tol:
                    onset = True
                elif (previous_steer > 0.0) != (steer > 0.0):
                    onset = True
            if onset:
                command_ts = _num(sample.get("command_timestamp"))
                observed = None
                for later_sample, later_row in entries[index:]:
                    yaw_rate = _num(later_row.get("yaw_rate_rad_s"))
                    feedback_ts = _num(later_sample.get("feedback_timestamp"))
                    if (
                        yaw_rate is not None
                        and abs(yaw_rate) >= threshold
                        and command_ts is not None
                        and feedback_ts is not None
                    ):
                        observed = max(0.0, feedback_ts - command_ts)
                        break
                entry = {
                    "maneuver_id": key,
                    "onset_command_timestamp_s": _round(command_ts),
                    "onset_steering_command": _round(steer),
                    "status": "OBSERVED" if observed is not None else "UNOBSERVED",
                    "latency_s": _round(observed),
                    "threshold_rad_s": threshold,
                }
                observations.append(entry)
                if observed is not None:
                    latencies.append(observed)
            previous_steer = steer
    return {
        "status": "OBSERVED" if latencies else "UNKNOWN",
        "threshold_rad_s": threshold,
        "observations": observations,
        "latency_s": _summary(latencies),
        "note": (
            "Command-to-yaw latency is measured from the first command onset in "
            "a maneuver to the first paired feedback with |yaw_rate| >= "
            "threshold; it is a simulation-time lower bound at telemetry cadence."
        ),
    }


def _coverage(rows: Sequence[dict]) -> dict:
    bins: dict[str, dict[str, int]] = {
        label: {"n": 0, TURN_LEFT: 0, TURN_RIGHT: 0, TURN_STRAIGHT: 0}
        for label, _, _ in STEER_BINS
    }
    unknown_rows = 0
    side_counts = {TURN_LEFT: 0, TURN_RIGHT: 0, TURN_STRAIGHT: 0, TURN_UNKNOWN: 0}
    for row in rows:
        side = row["side"]
        side_counts[side] = side_counts.get(side, 0) + 1
        label = row["steer_bin"]
        if label not in bins:
            unknown_rows += 1
            continue
        bins[label]["n"] += 1
        if side in bins[label]:
            bins[label][side] += 1
    covered = [label for label, _, _ in STEER_BINS if bins[label]["n"] > 0]
    unknown = [label for label, _, _ in STEER_BINS if bins[label]["n"] == 0]
    covered_nonzero = [
        label for label in covered if label != "0.00<=|s|<0.05"
    ]
    if side_counts[TURN_LEFT] > 0 and side_counts[TURN_RIGHT] > 0:
        direction = "BIDIRECTIONAL"
    elif side_counts[TURN_LEFT] > 0:
        direction = "LEFT_ONLY"
    elif side_counts[TURN_RIGHT] > 0:
        direction = "RIGHT_ONLY"
    else:
        direction = "NONE"
    unknown_regions: list[dict] = [
        {
            "region": f"steer_bin={label}",
            "reason": "no valid reverse sample",
        }
        for label in unknown
    ]
    for side in (TURN_LEFT, TURN_RIGHT):
        if side_counts[side] == 0:
            unknown_regions.append(
                {
                    "region": f"steering_side={side}",
                    "reason": "no valid reverse sample on this steering side",
                }
            )
    return {
        "bins": bins,
        "covered_bins": covered,
        "covered_nonzero_steer_bins": covered_nonzero,
        "unknown_bins": unknown,
        "unknown_samples_without_bin": unknown_rows,
        "side_counts": side_counts,
        "direction_coverage": direction,
        "bidirectional": side_counts[TURN_LEFT] > 0
        and side_counts[TURN_RIGHT] > 0,
        "unknown_steering_regions": unknown_regions,
        "steer_side_convention": (
            "normalized CARLA VehicleControl.steer sign: positive=LEFT "
            "command, negative=RIGHT command; physical reverse response sign "
            "is measured, not assumed"
        ),
    }


def analyze_reverse_evidence(
    samples: Sequence[Any],
    *,
    config: Optional[ReverseAnalysisConfig] = None,
) -> dict:
    """Analyze reverse evidence samples and preserve every UNKNOWN region."""

    cfg = config or ReverseAnalysisConfig()
    metas: list[dict] = []
    malformed = 0
    for sample in samples:
        meta = _meta(sample)
        if meta is None:
            malformed += 1
            continue
        metas.append(meta)

    validity_counts: dict[str, int] = {}
    direction_counts: dict[str, int] = {}
    freshness_counts: dict[str, int] = {}
    pairing_counts: dict[str, int] = {}
    reason_counts: dict[str, int] = {}
    tracking_violations = 0
    for meta in metas:
        validity = str(meta.get("sample_validity") or "UNKNOWN")
        validity_counts[validity] = validity_counts.get(validity, 0) + 1
        direction = str(meta.get("direction") or "UNKNOWN")
        direction_counts[direction] = direction_counts.get(direction, 0) + 1
        freshness = _mapping(meta.get("evidence_freshness")).get("status") or "UNKNOWN"
        freshness_counts[str(freshness)] = freshness_counts.get(str(freshness), 0) + 1
        pairing = _mapping(meta.get("command_feedback_pairing")).get("status") or "UNKNOWN"
        pairing_counts[str(pairing)] = pairing_counts.get(str(pairing), 0) + 1
        for reason in meta.get("invalidation_reason") or ():
            reason_counts[str(reason)] = reason_counts.get(str(reason), 0) + 1
        if _mapping(meta.get("tracking_error")).get("violation") is True:
            tracking_violations += 1

    valid_reverse: list[dict] = [
        meta
        for meta in metas
        if meta.get("sample_validity") == VALIDITY_VALID
        and meta.get("direction") == DIRECTION_REVERSE
    ]
    rows = [_row_from_meta(meta, cfg) for meta in valid_reverse]

    by_side = {
        side: _side_summary([row for row in rows if row["side"] == side])
        for side in (TURN_LEFT, TURN_RIGHT, TURN_STRAIGHT)
    }
    curvature_summary = _summary([row["curvature_1_per_m"] for row in rows])
    yaw_change_summary = _summary([row["yaw_change_deg"] for row in rows])
    tracking_values = [row["tracking_abs_error"] for row in rows]
    latency = _latency_from_samples(valid_reverse, rows, cfg)
    coverage = _coverage(rows)
    pairing_integrity = {
        "status_counts": dict(sorted(pairing_counts.items())),
        "all_complete": bool(
            metas and pairing_counts.get(PAIRING_COMPLETE, 0) == len(metas)
        ),
        "samples": len(metas),
        "complete": pairing_counts.get(PAIRING_COMPLETE, 0),
        "not_complete": len(metas) - pairing_counts.get(PAIRING_COMPLETE, 0),
        "invalidation_reason_counts": dict(sorted(reason_counts.items())),
        "duplicate_samples": reason_counts.get("duplicate_sample", 0),
        "out_of_order_samples": reason_counts.get("out_of_order_timestamps", 0),
        "mixed_direction_samples": reason_counts.get(
            "mixed_direction_in_maneuver", 0
        ),
    }
    tracking_summary = {
        "valid_reverse_samples": len(rows),
        "samples_with_available_tracking": sum(
            1 for row in rows if row["tracking_abs_error"] is not None
        ),
        "abs_error": _summary(tracking_values),
        "violations_all_samples": tracking_violations,
    }

    if not metas:
        conclusion = "NO_REVERSE_EVIDENCE"
    elif valid_reverse:
        conclusion = "REVERSE_RESPONSE_MEASURED"
    elif direction_counts.get(DIRECTION_REVERSE, 0) == 0 and direction_counts.get(
        DIRECTION_FORWARD, 0
    ) > 0:
        conclusion = "FORWARD_ONLY_EVIDENCE_EXCLUDED"
    elif validity_counts.get(VALIDITY_INVALID, 0):
        conclusion = "REVERSE_EVIDENCE_INVALID"
    else:
        conclusion = "REVERSE_EVIDENCE_INSUFFICIENT"

    unknown_regions = list(coverage["unknown_steering_regions"])
    if latency["status"] == "UNKNOWN":
        unknown_regions.append(
            {
                "region": "command_to_yaw_latency",
                "reason": "no measurable yaw response onset after a command onset",
            }
        )
    unknown_regions.append(
        {
            "region": "reverse_steering_sign",
            "reason": (
                "measured only for sides with observed response samples; "
                "never inferred from the forward sign model"
            ),
        }
    )

    return {
        "schema": REVERSE_RESPONSE_ANALYSIS_SCHEMA,
        "config": cfg.to_metadata(),
        "counts": {
            "total_samples": len(metas),
            "malformed_samples": malformed,
            "by_validity": dict(sorted(validity_counts.items())),
            "by_direction": dict(sorted(direction_counts.items())),
            "by_freshness": dict(sorted(freshness_counts.items())),
            "by_pairing_status": dict(sorted(pairing_counts.items())),
            "valid_reverse_samples": len(valid_reverse),
            "forward_samples_excluded": direction_counts.get(DIRECTION_FORWARD, 0),
        },
        "steering_response": {
            "by_side": by_side,
            "yaw_change_deg": yaw_change_summary,
            "curvature_1_per_m": curvature_summary,
            "reverse_response_sign_source": "MEASURED_FROM_VEHICLE_FEEDBACK",
            "assumed_from_forward_model": False,
            "left_right_sign": {
                TURN_LEFT: by_side[TURN_LEFT]["observed_response_sign"],
                TURN_RIGHT: by_side[TURN_RIGHT]["observed_response_sign"],
            },
        },
        "coverage": coverage,
        "latency": latency,
        "repeatability": {
            side: by_side[side]["repeatability"]
            for side in (TURN_LEFT, TURN_RIGHT, TURN_STRAIGHT)
        },
        "measurement_uncertainty": {
            side: by_side[side]["measurement_uncertainty"]
            for side in (TURN_LEFT, TURN_RIGHT, TURN_STRAIGHT)
        },
        "tracking_deviation": tracking_summary,
        "pairing_integrity": pairing_integrity,
        "sample_records": rows,
        "conclusions": {
            "status": conclusion,
            "valid_reverse_samples": len(valid_reverse),
            "forward_samples_excluded": direction_counts.get(DIRECTION_FORWARD, 0),
            "unknown_regions": unknown_regions,
            "reverse_sign_assumed": False,
            "forward_qualification_used": False,
            "physical_independence_proven_by_identity": False,
            "identity_uniqueness_does_not_prove_physical_independence": True,
        },
        "non_claims": [
            "This analysis is offline and does not move a vehicle.",
            "No reverse steering sign is assumed from the forward model.",
            "Unmeasured steering bins and sides remain UNKNOWN.",
            "Curvature is derived only from samples with measured displacement "
            "and speed above explicit thresholds.",
            "Unique maneuver/request identity fields do not prove distinct "
            "physical motions without an external motion ledger.",
        ],
    }
