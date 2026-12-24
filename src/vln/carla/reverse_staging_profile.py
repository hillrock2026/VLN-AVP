"""CAP-SIM-LOOP-12-WP2-R1 Phase A: typed reverse staging profile.

This module is the explicit contract between the measured Reverse qualification
artifact and the production staging evaluator.  It carries:

* the discrete measured reverse command/curvature points (no interpolation and
  no conversion from normalized command to physical wheel angle);
* provenance (run id, qualification record, calibration ids, motion sources);
* vehicle configuration identity (configuration hash, type, actor id);
* qualification status and the preserved ``MEASURED_SUBSET_ONLY`` envelope;
* freshness evaluation for live use and an explicitly labelled historical
  offline-replay mode.

The profile never claims execution readiness.  Stale, missing, conflicting or
unsupported evidence fails closed through :meth:`ReverseStagingProfile.use`.
"""

from __future__ import annotations

import hashlib
import json
import math
import statistics
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.reverse_calibration import PRODUCTION_EVIDENCE_TTL_S
from vln.carla.reverse_qualification import (
    REVERSE_QUALIFICATION_SCHEMA,
    REVERSE_QUALIFIED,
)
from vln.carla.route_control import STEER_COMMAND_LIMIT
from vln.carla.steering_response_analysis import STEER_BINS

__all__ = [
    "REVERSE_STAGING_PROFILE_SCHEMA",
    "MEASURED_SUBSET_ONLY",
    "PROFILE_MODE_LIVE",
    "PROFILE_MODE_OFFLINE_REPLAY",
    "ReverseStagingProfileError",
    "ReverseSteeringPoint",
    "ReverseCommandSupport",
    "ReverseStagingProfile",
    "ReverseStagingProfileUse",
    "build_reverse_staging_profile",
    "load_reverse_staging_profile",
    "validate_reverse_staging_profile",
]

REVERSE_STAGING_PROFILE_SCHEMA = "vln.carla.reverse_staging_profile.v1"
MEASURED_SUBSET_ONLY = "MEASURED_SUBSET_ONLY"
PROFILE_MODE_LIVE = "live"
PROFILE_MODE_OFFLINE_REPLAY = "offline_replay"
_MAX_FUTURE_SKEW_S = 60.0
_ZERO_TOL = 1e-9
_CURVATURE_MATCH_TOL = 1e-6


class ReverseStagingProfileError(ValueError):
    """Raised when a profile artifact is missing or structurally unreadable."""


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _parse_utc(value: Any) -> Optional[datetime]:
    if not isinstance(value, str) or not value.strip():
        return None
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
    except ValueError:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def _steer_bin_label(steer: float) -> str:
    magnitude = abs(float(steer))
    for label, low, high in STEER_BINS:
        if low <= magnitude < high:
            return label
    return "UNKNOWN"


def _side_for_command(steer: float, tol: float = 0.01) -> str:
    if steer > tol:
        return "LEFT"
    if steer < -tol:
        return "RIGHT"
    return "STRAIGHT"


@dataclass(frozen=True)
class ReverseSteeringPoint:
    """One discrete measured reverse command/curvature point."""

    steering_command: float
    curvature_1_per_m: float
    side: str
    sample_count: int
    motion_count: int
    motion_ids: tuple[str, ...]
    calibration_ids: tuple[str, ...]
    steering_bin: str
    curvature_median_1_per_m: Optional[float] = None
    curvature_stdev_1_per_m: Optional[float] = None
    curvature_min_1_per_m: Optional[float] = None
    curvature_max_1_per_m: Optional[float] = None

    def __post_init__(self) -> None:
        if _finite(self.steering_command) is None:
            raise ValueError("steering_command must be finite")
        if _finite(self.curvature_1_per_m) is None:
            raise ValueError("curvature_1_per_m must be finite")
        if self.side not in ("LEFT", "RIGHT", "STRAIGHT"):
            raise ValueError(f"unknown side {self.side!r}")
        if type(self.sample_count) is not int or self.sample_count < 1:
            raise ValueError("sample_count must be an int >= 1")
        if type(self.motion_count) is not int or self.motion_count < 1:
            raise ValueError("motion_count must be an int >= 1")

    def to_metadata(self) -> dict:
        return {
            "steering_command": round(float(self.steering_command), 9),
            "curvature_1_per_m": round(float(self.curvature_1_per_m), 9),
            "coordinate_frame": "vehicle_x_forward_y_left_yaw_ccw",
            "curvature_definition": (
                "delta_yaw_rad / signed_longitudinal_displacement; signed "
                "longitudinal displacement is negative in reverse"
            ),
            "curvature_sign": (
                "positive curvature equals positive/LEFT steering command"
            ),
            "reverse_motion_space_curvature_1_per_m": round(
                -float(self.curvature_1_per_m), 9
            ),
            "side": self.side,
            "steering_bin": self.steering_bin,
            "sample_count": int(self.sample_count),
            "motion_count": int(self.motion_count),
            "motion_ids": list(self.motion_ids),
            "calibration_ids": list(self.calibration_ids),
            "curvature_median_1_per_m": (
                None
                if self.curvature_median_1_per_m is None
                else round(float(self.curvature_median_1_per_m), 9)
            ),
            "curvature_stdev_1_per_m": (
                None
                if self.curvature_stdev_1_per_m is None
                else round(float(self.curvature_stdev_1_per_m), 9)
            ),
            "curvature_min_1_per_m": (
                None
                if self.curvature_min_1_per_m is None
                else round(float(self.curvature_min_1_per_m), 9)
            ),
            "curvature_max_1_per_m": (
                None
                if self.curvature_max_1_per_m is None
                else round(float(self.curvature_max_1_per_m), 9)
            ),
        }


@dataclass(frozen=True)
class ReverseCommandSupport:
    """Exact discrete command support result (never interpolated)."""

    supported: bool
    steering_command: float
    curvature_1_per_m: Optional[float]
    point: Optional[ReverseSteeringPoint]
    reason: str
    basis: str

    def to_metadata(self) -> dict:
        return {
            "supported": bool(self.supported),
            "steering_command": round(float(self.steering_command), 9),
            "curvature_1_per_m": (
                None
                if self.curvature_1_per_m is None
                else round(float(self.curvature_1_per_m), 9)
            ),
            "reason": self.reason,
            "basis": self.basis,
            "point": None if self.point is None else self.point.to_metadata(),
        }


@dataclass(frozen=True)
class ReverseStagingProfileUse:
    """Freshness/validity decision for one profile use mode."""

    mode: str
    usable: bool
    live_eligible: bool
    replay_eligible: bool
    production_fresh: bool
    offline_replay: bool
    freshness_status: str
    age_s: Optional[float]
    ttl_s: float
    reasons: tuple[str, ...]
    label: str

    def to_metadata(self) -> dict:
        return {
            "schema": REVERSE_STAGING_PROFILE_SCHEMA + ".use",
            "mode": self.mode,
            "usable": bool(self.usable),
            "live_eligible": bool(self.live_eligible),
            "replay_eligible": bool(self.replay_eligible),
            "production_fresh": bool(self.production_fresh),
            "offline_replay": bool(self.offline_replay),
            "freshness_status": self.freshness_status,
            "age_s": None if self.age_s is None else round(float(self.age_s), 3),
            "ttl_s": round(float(self.ttl_s), 3),
            "reasons": list(self.reasons),
            "label": self.label,
            "execution_ready": False,
            "reverse_execution_ready": False,
            "staging_execution_ready": False,
        }


@dataclass(frozen=True)
class ReverseStagingProfile:
    """Typed measured reverse profile consumed by the staging evaluator."""

    schema: str
    profile_id: str
    source_run_id: str
    source_evidence_path: Optional[str]
    qualification_schema: str
    qualification_status: str
    qualified: bool
    qualification_reasons: tuple[str, ...]
    envelope_status: str
    observed_steer_bins: tuple[str, ...]
    unmeasured_steer_bins: tuple[str, ...]
    direction_coverage: str
    full_steering_envelope_claimed: bool
    extrapolation_allowed: bool
    evaluated_at_utc: Optional[str]
    ttl_s: float
    vehicle_configuration_hash: Optional[str]
    vehicle_type_id: Optional[str]
    vehicle_actor_id: Optional[int]
    configuration_evidence_level: Optional[str]
    sample_count: int
    independent_motion_count: int
    motion_sources: tuple[str, ...]
    calibration_ids: tuple[str, ...]
    points: tuple[ReverseSteeringPoint, ...]
    speed_min_mps: Optional[float]
    speed_max_mps: Optional[float]
    max_single_motion_distance_m: Optional[float]
    total_measured_motion_distance_m: Optional[float]
    structural_reasons: tuple[str, ...] = ()
    source_digest: Optional[str] = None

    def commands(self) -> tuple[float, ...]:
        return tuple(point.steering_command for point in self.points)

    def point_for_command(
        self,
        steering_command: float,
        *,
        tol: float = _ZERO_TOL,
    ) -> Optional[ReverseSteeringPoint]:
        command = _finite(steering_command)
        if command is None:
            return None
        matches = [
            point
            for point in self.points
            if abs(point.steering_command - command) <= tol
        ]
        if len(matches) != 1:
            return None
        return matches[0]

    def point_for_curvature(
        self,
        curvature_1_per_m: float,
        *,
        tol: float = _CURVATURE_MATCH_TOL,
    ) -> Optional[ReverseSteeringPoint]:
        curvature = _finite(curvature_1_per_m)
        if curvature is None:
            return None
        matches = [
            point
            for point in self.points
            if abs(point.curvature_1_per_m - curvature)
            <= tol * max(1.0, abs(curvature))
        ]
        if len(matches) != 1:
            return None
        return matches[0]

    def support_for_command(self, steering_command: float) -> ReverseCommandSupport:
        command = _finite(steering_command)
        if command is None:
            return ReverseCommandSupport(
                supported=False,
                steering_command=0.0,
                curvature_1_per_m=None,
                point=None,
                reason="reverse_command_not_finite",
                basis="exact_measured_command_support",
            )
        if abs(command) > STEER_COMMAND_LIMIT + 1e-9:
            return ReverseCommandSupport(
                supported=False,
                steering_command=command,
                curvature_1_per_m=None,
                point=None,
                reason=f"reverse_command_exceeds_clamp:{command:.6g}>{STEER_COMMAND_LIMIT}",
                basis="production_command_clamp",
            )
        if abs(command) <= _ZERO_TOL:
            point = self.point_for_command(0.0)
            return ReverseCommandSupport(
                supported=True,
                steering_command=0.0,
                curvature_1_per_m=0.0,
                point=point,
                reason=(
                    "measured_zero_command_point"
                    if point is not None
                    else "zero_command_requires_no_steering_response"
                ),
                basis="zero_steering_command_no_curvature",
            )
        bin_label = _steer_bin_label(command)
        if bin_label in self.unmeasured_steer_bins:
            return ReverseCommandSupport(
                supported=False,
                steering_command=command,
                curvature_1_per_m=None,
                point=None,
                reason=f"reverse_command_in_unmeasured_bin:{bin_label}",
                basis="measured_subset_only_no_interpolation",
            )
        point = self.point_for_command(command)
        if point is None:
            return ReverseCommandSupport(
                supported=False,
                steering_command=command,
                curvature_1_per_m=None,
                point=None,
                reason=(
                    "reverse_command_unmeasured:"
                    f"{command:.6g}"
                ),
                basis="exact_measured_command_support_no_interpolation",
            )
        return ReverseCommandSupport(
            supported=True,
            steering_command=point.steering_command,
            curvature_1_per_m=point.curvature_1_per_m,
            point=point,
            reason="measured_exact_command_point",
            basis="exact_measured_command_support",
        )

    def support_for_curvature(
        self, curvature_1_per_m: float
    ) -> tuple[bool, Optional[ReverseSteeringPoint], str]:
        curvature = _finite(curvature_1_per_m)
        if curvature is None:
            return False, None, "reverse_curvature_not_finite"
        point = self.point_for_curvature(curvature)
        if point is None:
            return (
                False,
                None,
                f"reverse_curvature_unmeasured:{curvature:.6g}",
            )
        return True, point, "measured_exact_curvature_point"

    def use(
        self,
        *,
        mode: str = PROFILE_MODE_LIVE,
        now_utc: Optional[datetime] = None,
        expected_vehicle_configuration_hash: Optional[str] = None,
        expected_vehicle_type_id: Optional[str] = None,
    ) -> ReverseStagingProfileUse:
        return validate_reverse_staging_profile(
            self,
            mode=mode,
            now_utc=now_utc,
            expected_vehicle_configuration_hash=expected_vehicle_configuration_hash,
            expected_vehicle_type_id=expected_vehicle_type_id,
        )

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema,
            "profile_id": self.profile_id,
            "source_run_id": self.source_run_id,
            "source_evidence_path": self.source_evidence_path,
            "qualification_schema": self.qualification_schema,
            "qualification_status": self.qualification_status,
            "qualified": bool(self.qualified),
            "qualification_reasons": list(self.qualification_reasons),
            "envelope_status": self.envelope_status,
            "observed_steer_bins": list(self.observed_steer_bins),
            "unmeasured_steer_bins": list(self.unmeasured_steer_bins),
            "direction_coverage": self.direction_coverage,
            "full_steering_envelope_claimed": bool(
                self.full_steering_envelope_claimed
            ),
            "extrapolation_allowed": bool(self.extrapolation_allowed),
            "evaluated_at_utc": self.evaluated_at_utc,
            "ttl_s": round(float(self.ttl_s), 3),
            "vehicle_configuration_hash": self.vehicle_configuration_hash,
            "vehicle_type_id": self.vehicle_type_id,
            "vehicle_actor_id": self.vehicle_actor_id,
            "configuration_evidence_level": self.configuration_evidence_level,
            "sample_count": int(self.sample_count),
            "independent_motion_count": int(self.independent_motion_count),
            "motion_sources": list(self.motion_sources),
            "calibration_ids": list(self.calibration_ids),
            "points": [point.to_metadata() for point in self.points],
            "speed_min_mps": (
                None
                if self.speed_min_mps is None
                else round(float(self.speed_min_mps), 6)
            ),
            "speed_max_mps": (
                None
                if self.speed_max_mps is None
                else round(float(self.speed_max_mps), 6)
            ),
            "max_single_motion_distance_m": (
                None
                if self.max_single_motion_distance_m is None
                else round(float(self.max_single_motion_distance_m), 6)
            ),
            "total_measured_motion_distance_m": (
                None
                if self.total_measured_motion_distance_m is None
                else round(float(self.total_measured_motion_distance_m), 6)
            ),
            "structural_reasons": list(self.structural_reasons),
            "source_digest": self.source_digest,
            "measurement_scope": MEASURED_SUBSET_ONLY,
            "measured_support_semantics": {
                "coordinate_frame": "vehicle_x_forward_y_left_yaw_ccw",
                "curvature_definition": (
                    "delta_yaw_rad / signed_longitudinal_displacement; signed "
                    "longitudinal displacement is negative in reverse"
                ),
                "steering_command_unit": (
                    "normalized command in [-STEER_COMMAND_LIMIT, "
                    "STEER_COMMAND_LIMIT]"
                ),
                "curvature_unit": "1/m",
                "forward_reverse_sign_convention": (
                    "vehicle-frame curvature is gear-independent; positive "
                    "means positive/LEFT steering command. In reverse the raw "
                    "world yaw change is negative for LEFT steering, while "
                    "curvature = delta_yaw / negative_displacement stays "
                    "positive."
                ),
                "reverse_motion_space_mapping": (
                    "reverse motion-space turn curvature is -vehicle_curvature; "
                    "motion-space LEFT turn maps to RIGHT steering command"
                ),
                "vehicle_configuration": {
                    "configuration_hash": self.vehicle_configuration_hash,
                    "vehicle_type_id": self.vehicle_type_id,
                    "vehicle_actor_id": self.vehicle_actor_id,
                },
                "calibration_provenance": {
                    "source_run_id": self.source_run_id,
                    "calibration_ids": list(self.calibration_ids),
                    "motion_sources": list(self.motion_sources),
                    "source_digest": self.source_digest,
                },
            },
            "execution_ready": False,
            "reverse_execution_ready": False,
            "staging_execution_ready": False,
            "non_claims": [
                "Discrete measured command points only; no interpolation or continuous response model.",
                "Normalized steering command is not converted to physical wheel angle.",
                "Reverse preview is a planning model, not execution validation.",
                "Reverse qualification never sets execution_ready.",
            ],
        }


def _qualification_mapping(qualification: Any) -> Mapping[str, Any]:
    if isinstance(qualification, Mapping):
        if "qualification" in qualification and isinstance(
            qualification.get("qualification"), Mapping
        ):
            return qualification["qualification"]
        return qualification
    to_metadata = getattr(qualification, "to_metadata", None)
    if callable(to_metadata):
        payload = to_metadata()
        if isinstance(payload, Mapping):
            return payload
    raise ReverseStagingProfileError(
        "qualification must be a mapping or expose to_metadata()"
    )


def _vehicle_identity(vehicle_configuration: Any) -> dict:
    if not isinstance(vehicle_configuration, Mapping):
        return {}
    config = vehicle_configuration.get("configuration")
    config = config if isinstance(config, Mapping) else {}
    actor = vehicle_configuration.get("vehicle_actor_id")
    return {
        "hash": vehicle_configuration.get("configuration_hash"),
        "type_id": (
            vehicle_configuration.get("vehicle_blueprint_id")
            or vehicle_configuration.get("vehicle_type_id")
            or config.get("vehicle_type_id")
        ),
        "actor_id": actor if type(actor) is int else None,
        "evidence_level": vehicle_configuration.get("evidence_level"),
    }


def _speed_scope(samples: Optional[Sequence[Any]]) -> tuple[Optional[float], Optional[float]]:
    speeds: list[float] = []
    for sample in samples or ():
        if not isinstance(sample, Mapping):
            continue
        velocity = sample.get("vehicle_velocity")
        velocity = velocity if isinstance(velocity, Mapping) else {}
        for value in (
            velocity.get("speed_horizontal_mps"),
            velocity.get("pre_speed_mps"),
        ):
            number = _finite(value)
            if number is not None and number > 0.0:
                speeds.append(number)
    if not speeds:
        return None, None
    return min(speeds), max(speeds)


def _distance_scope(ledger: Optional[Mapping[str, Any]]) -> tuple[Optional[float], Optional[float]]:
    if not isinstance(ledger, Mapping):
        return None, None
    distances = [
        value
        for value in (
            _finite(row.get("moved_m"))
            for row in (ledger.get("rows") or ())
            if isinstance(row, Mapping)
        )
        if value is not None
    ]
    if not distances:
        return None, None
    return max(distances), sum(distances)


def build_reverse_staging_profile(
    qualification: Any,
    *,
    vehicle_configuration: Optional[Mapping[str, Any]] = None,
    source_run_id: Optional[str] = None,
    source_evidence_path: Optional[str] = None,
    reverse_evidence_samples: Optional[Sequence[Any]] = None,
    motion_ledger: Optional[Mapping[str, Any]] = None,
) -> ReverseStagingProfile:
    """Build a typed discrete profile from a real ReverseQualification payload."""

    payload = _qualification_mapping(qualification)
    analysis = payload.get("analysis")
    analysis = analysis if isinstance(analysis, Mapping) else {}
    envelope = payload.get("envelope")
    envelope = envelope if isinstance(envelope, Mapping) else {}
    metadata = payload.get("metadata")
    metadata = metadata if isinstance(metadata, Mapping) else {}
    policy = metadata.get("policy")
    policy = policy if isinstance(policy, Mapping) else {}

    reasons: list[str] = []
    schema = str(payload.get("schema") or "")
    if schema and schema != REVERSE_QUALIFICATION_SCHEMA:
        reasons.append(f"reverse_qualification_schema_mismatch:{schema}")
    status = str(payload.get("status") or "UNKNOWN")
    qualified = bool(payload.get("qualified") is True and status == REVERSE_QUALIFIED)
    if not qualified:
        reasons.append(f"reverse_qualification_not_qualified:{status}")
    qualification_reasons = tuple(
        str(item) for item in (payload.get("reasons") or ())
    )

    envelope_status = str(envelope.get("status") or "UNKNOWN")
    if envelope_status != MEASURED_SUBSET_ONLY:
        reasons.append(
            f"reverse_envelope_not_measured_subset_only:{envelope_status}"
        )
    full_claim = envelope.get("full_steering_envelope_claimed")
    if full_claim is not False:
        reasons.append("reverse_full_envelope_claim_present")
    extrapolation = envelope.get("extrapolation_allowed")
    if extrapolation is not False:
        reasons.append("reverse_extrapolation_flag_not_false")
    unmeasured_bins = tuple(
        str(item) for item in (envelope.get("unmeasured_steer_bins") or ())
    )
    observed_bins = tuple(
        str(item) for item in (envelope.get("observed_steer_bins_all") or ())
    )
    if not observed_bins:
        observed_bins = tuple(
            str(item)
            for item in (envelope.get("observed_steer_bins") or ())
        )
    direction_coverage = str(envelope.get("direction_coverage") or "UNKNOWN")

    evaluated_at = metadata.get("evaluated_at_utc") or payload.get(
        "evaluated_at_utc"
    )
    evaluated_at_text = str(evaluated_at) if isinstance(evaluated_at, str) else None
    if _parse_utc(evaluated_at_text) is None:
        reasons.append("reverse_freshness_timestamp_missing_or_invalid")
    ttl = _finite(policy.get("evidence_ttl_s"))
    ttl_s = float(ttl) if ttl is not None and ttl > 0.0 else PRODUCTION_EVIDENCE_TTL_S

    sample_rows = [
        dict(row)
        for row in (analysis.get("sample_records") or ())
        if isinstance(row, Mapping)
    ]
    cross = analysis.get("cross_motion_statistics")
    cross = cross if isinstance(cross, Mapping) else {}
    cross_by_side = cross.get("by_side")
    cross_by_side = cross_by_side if isinstance(cross_by_side, Mapping) else {}

    grouped: dict[str, dict[str, Any]] = {}
    if sample_rows:
        for row in sample_rows:
            if row.get("direction") != "REVERSE":
                reasons.append("reverse_sample_direction_conflict")
                continue
            if row.get("sample_validity") != "VALID":
                reasons.append(
                    "reverse_sample_not_valid:"
                    f"{row.get('sample_validity')}"
                )
                continue
            freshness = row.get("freshness_status")
            if freshness is not None and freshness != "FRESH":
                reasons.append(f"reverse_sample_not_fresh:{freshness}")
                continue
            command = _finite(row.get("steering_command"))
            curvature = _finite(row.get("curvature_1_per_m"))
            if command is None or curvature is None:
                reasons.append("reverse_sample_fields_missing")
                continue
            key = f"{command:.9f}"
            entry = grouped.setdefault(
                key,
                {
                    "command": command,
                    "side": str(row.get("side") or _side_for_command(command)),
                    "bin": str(
                        row.get("steer_bin") or _steer_bin_label(command)
                    ),
                    "curvatures": [],
                    "motion_ids": set(),
                    "calibration_ids": set(),
                },
            )
            entry["curvatures"].append(curvature)
            if row.get("maneuver_id"):
                entry["motion_ids"].add(str(row.get("maneuver_id")))
            if row.get("calibration_id"):
                entry["calibration_ids"].add(str(row.get("calibration_id")))
    else:
        # Fallback for qualification payloads that keep only cross-motion rows.
        for side_name, side_payload in cross_by_side.items():
            if not isinstance(side_payload, Mapping):
                continue
            for row in side_payload.get("motion_rows") or ():
                if not isinstance(row, Mapping):
                    continue
                command = _finite(row.get("steering_command_median"))
                curvature = _finite(row.get("curvature_median_1_per_m"))
                if command is None or curvature is None:
                    continue
                key = f"{command:.9f}"
                entry = grouped.setdefault(
                    key,
                    {
                        "command": command,
                        "side": str(
                            side_name
                            if side_name in ("LEFT", "RIGHT", "STRAIGHT")
                            else _side_for_command(command)
                        ),
                        "bin": _steer_bin_label(command),
                        "curvatures": [],
                        "motion_ids": set(),
                        "calibration_ids": set(),
                    },
                )
                entry["curvatures"].append(curvature)
                if row.get("motion_source"):
                    entry["motion_ids"].add(str(row.get("motion_source")))
        reasons.append("reverse_sample_records_missing_used_cross_motion_rows")

    min_samples_per_bin = int(policy.get("min_samples_per_bin") or 3)
    points: list[ReverseSteeringPoint] = []
    for key in sorted(grouped, key=lambda item: float(item)):
        entry = grouped[key]
        command = float(entry["command"])
        values = [float(value) for value in entry["curvatures"]]
        if not values:
            continue
        side = str(entry["side"])
        bin_label = str(entry["bin"])
        if abs(command) > STEER_COMMAND_LIMIT + 1e-9:
            reasons.append(f"reverse_command_exceeds_clamp:{command:.6g}")
        if bin_label not in observed_bins:
            reasons.append(
                f"reverse_command_bin_not_observed:{bin_label}:{command:.6g}"
            )
        if bin_label in unmeasured_bins:
            reasons.append(
                f"reverse_command_in_unmeasured_bin:{bin_label}:{command:.6g}"
            )
        expected_side = _side_for_command(command)
        if side != expected_side:
            reasons.append(
                f"reverse_command_side_conflict:{command:.6g}:{side}!={expected_side}"
            )
        mean_curvature = statistics.mean(values)
        if expected_side == "LEFT" and mean_curvature <= 0.0:
            reasons.append(f"reverse_response_sign_conflict:LEFT:{command:.6g}")
        elif expected_side == "RIGHT" and mean_curvature >= 0.0:
            reasons.append(f"reverse_response_sign_conflict:RIGHT:{command:.6g}")
        elif (
            expected_side == "STRAIGHT"
            and abs(mean_curvature) > 1e-3
        ):
            reasons.append(
                f"reverse_response_sign_conflict:STRAIGHT:{command:.6g}"
            )
        if len(values) < min_samples_per_bin:
            reasons.append(
                f"reverse_point_samples_insufficient:{command:.6g}:"
                f"{len(values)}<{min_samples_per_bin}"
            )
        motion_ids = tuple(sorted(entry["motion_ids"]))
        calibration_ids = tuple(sorted(entry["calibration_ids"]))
        if not motion_ids:
            reasons.append(f"reverse_point_motion_identity_missing:{command:.6g}")
        if not calibration_ids:
            reasons.append(f"reverse_point_calibration_id_missing:{command:.6g}")
        points.append(
            ReverseSteeringPoint(
                steering_command=command,
                curvature_1_per_m=mean_curvature,
                side=side,
                sample_count=len(values),
                motion_count=max(1, len(motion_ids)),
                motion_ids=motion_ids,
                calibration_ids=calibration_ids,
                steering_bin=bin_label,
                curvature_median_1_per_m=statistics.median(values),
                curvature_stdev_1_per_m=(
                    statistics.stdev(values) if len(values) > 1 else 0.0
                ),
                curvature_min_1_per_m=min(values),
                curvature_max_1_per_m=max(values),
            )
        )

    if not points:
        reasons.append("reverse_measured_command_points_missing")
    if not any(abs(point.steering_command) <= _ZERO_TOL for point in points):
        reasons.append("reverse_straight_command_point_missing")

    # Detect conflicting duplicate commands when built from non-grouped input
    # (kept explicit so a caller cannot merge two profiles silently).
    seen_commands: dict[float, ReverseSteeringPoint] = {}
    for point in points:
        key = round(point.steering_command, 9)
        existing = seen_commands.get(key)
        if existing is not None and abs(
            existing.curvature_1_per_m - point.curvature_1_per_m
        ) > _CURVATURE_MATCH_TOL:
            reasons.append(f"reverse_command_response_conflict:{key:.6g}")
        seen_commands[key] = point

    identity = _vehicle_identity(vehicle_configuration)
    config_hash = (
        str(identity["hash"])
        if isinstance(identity.get("hash"), str) and identity["hash"].strip()
        else None
    )
    type_id = (
        str(identity["type_id"])
        if isinstance(identity.get("type_id"), str) and identity["type_id"].strip()
        else None
    )
    actor_id = identity.get("actor_id")
    evidence_level = (
        str(identity.get("evidence_level"))
        if identity.get("evidence_level") is not None
        else None
    )
    if vehicle_configuration is None:
        reasons.append("reverse_vehicle_configuration_missing")
    else:
        if config_hash is None:
            reasons.append("reverse_vehicle_configuration_hash_missing")
        if type_id is None:
            reasons.append("reverse_vehicle_type_id_missing")

    motion_identity = metadata.get("motion_source_identity")
    motion_identity = motion_identity if isinstance(motion_identity, Mapping) else {}
    independent_motions = motion_identity.get("verified_independent_sources")
    if type(independent_motions) is not int:
        unique_motions = {
            motion_id
            for point in points
            for motion_id in point.motion_ids
        }
        independent_motions = len(unique_motions)
    calibration_ids = tuple(
        sorted(
            {
                calibration_id
                for point in points
                for calibration_id in point.calibration_ids
            }
        )
    )
    motion_sources = tuple(
        sorted(
            str(item.get("source_key"))
            for item in (motion_identity.get("source_details") or ())
            if isinstance(item, Mapping) and item.get("source_key")
        )
    )
    if not motion_sources:
        motion_sources = tuple(
            sorted(
                {
                    motion_id
                    for point in points
                    for motion_id in point.motion_ids
                }
            )
        )

    speed_min, speed_max = _speed_scope(reverse_evidence_samples)
    max_single_distance, total_distance = _distance_scope(motion_ledger)
    total_samples = (
        len(sample_rows)
        if sample_rows
        else sum(point.sample_count for point in points)
    )
    if source_run_id is None:
        source_run_id = (
            str(source_run_id)
            if source_run_id is not None
            else str(
                metadata.get("run_id")
                or payload.get("simulation_run_id")
                or (reverse_evidence_samples[0].get("simulation_run_id")
                    if reverse_evidence_samples
                    and isinstance(reverse_evidence_samples[0], Mapping)
                    else None)
                or "unknown"
            )
        )

    source_digest = hashlib.sha256(
        json.dumps(
            payload,
            sort_keys=True,
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()
    profile_id = f"{source_run_id}:reverse_staging_profile:v1"
    return ReverseStagingProfile(
        schema=REVERSE_STAGING_PROFILE_SCHEMA,
        profile_id=profile_id,
        source_run_id=str(source_run_id),
        source_evidence_path=source_evidence_path,
        qualification_schema=schema,
        qualification_status=status,
        qualified=qualified,
        qualification_reasons=qualification_reasons,
        envelope_status=envelope_status,
        observed_steer_bins=observed_bins,
        unmeasured_steer_bins=unmeasured_bins,
        direction_coverage=direction_coverage,
        full_steering_envelope_claimed=bool(full_claim is True),
        extrapolation_allowed=bool(extrapolation is True),
        evaluated_at_utc=evaluated_at_text,
        ttl_s=ttl_s,
        vehicle_configuration_hash=config_hash,
        vehicle_type_id=type_id,
        vehicle_actor_id=actor_id,
        configuration_evidence_level=evidence_level,
        sample_count=int(total_samples),
        independent_motion_count=int(independent_motions or 0),
        motion_sources=motion_sources,
        calibration_ids=calibration_ids,
        points=tuple(points),
        speed_min_mps=speed_min,
        speed_max_mps=speed_max,
        max_single_motion_distance_m=max_single_distance,
        total_measured_motion_distance_m=total_distance,
        structural_reasons=tuple(dict.fromkeys(reasons)),
        source_digest=source_digest,
    )


def load_reverse_staging_profile(
    evidence_dir: str | Path,
    *,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_vehicle_type_id: Optional[str] = None,
) -> ReverseStagingProfile:
    """Load the typed profile from one LOOP-11 evidence directory."""

    root = Path(evidence_dir)
    qualification_path = root / "reverse_qualification.json"
    if not qualification_path.is_file():
        raise ReverseStagingProfileError(
            f"reverse_qualification.json not found under {root}"
        )
    try:
        qualification = json.loads(qualification_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise ReverseStagingProfileError(
            f"reverse_qualification.json unreadable: {error}"
        ) from error

    vehicle_configuration: Optional[Mapping[str, Any]] = None
    config_path = root / "vehicle_configuration.json"
    run_meta_path = root / "run_meta.json"
    run_meta: Mapping[str, Any] = {}
    if run_meta_path.is_file():
        try:
            loaded_meta = json.loads(run_meta_path.read_text(encoding="utf-8"))
            if isinstance(loaded_meta, Mapping):
                run_meta = loaded_meta
        except (OSError, ValueError):
            run_meta = {}
    if config_path.is_file():
        try:
            loaded = json.loads(config_path.read_text(encoding="utf-8"))
            if isinstance(loaded, Mapping):
                vehicle_configuration = loaded
        except (OSError, ValueError):
            vehicle_configuration = None
    if vehicle_configuration is None:
        candidate = run_meta.get("vehicle_configuration")
        if isinstance(candidate, Mapping):
            vehicle_configuration = candidate

    reverse_evidence_samples: Optional[Sequence[Any]] = None
    evidence_path = root / "reverse_evidence.json"
    source_run_id = str(run_meta.get("run_id") or "") or None
    if evidence_path.is_file():
        try:
            loaded = json.loads(evidence_path.read_text(encoding="utf-8"))
            if isinstance(loaded, Mapping):
                samples = loaded.get("samples")
                if isinstance(samples, list):
                    reverse_evidence_samples = samples
                if not source_run_id and loaded.get("simulation_run_id"):
                    source_run_id = str(loaded.get("simulation_run_id"))
        except (OSError, ValueError):
            reverse_evidence_samples = None

    run_summary_path = root / "run_summary.json"
    if run_summary_path.is_file():
        try:
            loaded_summary = json.loads(
                run_summary_path.read_text(encoding="utf-8")
            )
            if isinstance(loaded_summary, Mapping) and not source_run_id:
                source_run_id = str(loaded_summary.get("run_id") or "") or None
        except (OSError, ValueError):
            pass

    ledger: Optional[Mapping[str, Any]] = None
    ledger_path = root / "motion_ledger.json"
    if ledger_path.is_file():
        try:
            loaded_ledger = json.loads(ledger_path.read_text(encoding="utf-8"))
            if isinstance(loaded_ledger, Mapping):
                ledger = loaded_ledger
        except (OSError, ValueError):
            ledger = None

    profile = build_reverse_staging_profile(
        qualification,
        vehicle_configuration=vehicle_configuration,
        source_run_id=source_run_id,
        source_evidence_path=str(root),
        reverse_evidence_samples=reverse_evidence_samples,
        motion_ledger=ledger,
    )
    if expected_vehicle_configuration_hash is not None and (
        profile.vehicle_configuration_hash
        != expected_vehicle_configuration_hash
    ):
        profile = _replace_structural_reasons(
            profile,
            (*profile.structural_reasons, "reverse_vehicle_configuration_mismatch"),
        )
    if expected_vehicle_type_id is not None and (
        profile.vehicle_type_id != expected_vehicle_type_id
    ):
        profile = _replace_structural_reasons(
            profile,
            (*profile.structural_reasons, "reverse_vehicle_type_mismatch"),
        )
    return profile


def _replace_structural_reasons(
    profile: ReverseStagingProfile, reasons: Sequence[str]
) -> ReverseStagingProfile:
    from dataclasses import replace

    return replace(
        profile,
        structural_reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
    )


def validate_reverse_staging_profile(
    profile: ReverseStagingProfile,
    *,
    mode: str = PROFILE_MODE_LIVE,
    now_utc: Optional[datetime] = None,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_vehicle_type_id: Optional[str] = None,
) -> ReverseStagingProfileUse:
    if mode not in (PROFILE_MODE_LIVE, PROFILE_MODE_OFFLINE_REPLAY):
        raise ValueError(f"unknown reverse profile mode {mode!r}")
    structural = list(profile.structural_reasons)
    if expected_vehicle_configuration_hash is not None and (
        profile.vehicle_configuration_hash
        != expected_vehicle_configuration_hash
    ):
        structural.append("reverse_vehicle_configuration_mismatch")
    if expected_vehicle_type_id is not None and (
        profile.vehicle_type_id != expected_vehicle_type_id
    ):
        structural.append("reverse_vehicle_type_mismatch")
    reasons: list[str] = list(structural)

    if isinstance(now_utc, str):
        now = _parse_utc(now_utc)
    elif isinstance(now_utc, datetime):
        now = (
            now_utc.replace(tzinfo=timezone.utc)
            if now_utc.tzinfo is None
            else now_utc.astimezone(timezone.utc)
        )
    elif now_utc is None:
        now = datetime.now(timezone.utc)
    else:
        raise ValueError("now_utc must be a datetime, string or None")
    if now is None:
        now = datetime.now(timezone.utc)

    evaluated_at = _parse_utc(profile.evaluated_at_utc)
    age_s: Optional[float] = None
    freshness_status = "UNKNOWN"
    if evaluated_at is None:
        reasons.append("reverse_freshness_timestamp_missing")
    else:
        age_s = (now - evaluated_at).total_seconds()
        if age_s < -_MAX_FUTURE_SKEW_S:
            freshness_status = "FUTURE"
            reasons.append("reverse_evidence_future_timestamp")
        elif age_s > float(profile.ttl_s):
            freshness_status = "STALE"
            reasons.append(
                f"reverse_evidence_stale:{age_s:.1f}s>{profile.ttl_s:.1f}s"
            )
        else:
            freshness_status = "FRESH"
    production_fresh = freshness_status == "FRESH"
    structural_ok = not structural
    if mode == PROFILE_MODE_LIVE:
        usable = bool(structural_ok and production_fresh)
        live_eligible = usable
        replay_eligible = False
        label = (
            "LIVE_PRODUCTION_REVERSE_STAGING_PROFILE"
            if usable
            else "LIVE_REVERSE_PROFILE_REJECTED"
        )
    else:
        # Historical evidence may be replayed only with explicit offline labels;
        # it is never treated as currently fresh production evidence.
        usable = bool(structural_ok)
        live_eligible = False
        replay_eligible = usable
        label = (
            "COUNTERFACTUAL_OFFLINE_REPLAY_HISTORICAL_REVERSE_QUALIFICATION"
        )
    return ReverseStagingProfileUse(
        mode=mode,
        usable=usable,
        live_eligible=live_eligible,
        replay_eligible=replay_eligible,
        production_fresh=production_fresh,
        offline_replay=mode == PROFILE_MODE_OFFLINE_REPLAY,
        freshness_status=freshness_status,
        age_s=age_s,
        ttl_s=float(profile.ttl_s),
        reasons=tuple(dict.fromkeys(reasons)),
        label=label,
    )
