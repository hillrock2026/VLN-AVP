"""VLN-AVP ParkingExperience: verified parking knowledge.

The Agent-Kernel Memory stores generic MemoryObjects. This module
defines the parking-domain experience that VLN-AVP writes into that
generic storage. It never promotes a model answer to a verified
experience: every ``verified`` field is derived from the run's real
FinalParkingVerifier, ParkingCompletionGate, CARLA state and Session
evidence.

Evidence rules enforced by :func:`build_parking_experience`:

* a real source Session must exist and have been destroyed;
* the FinalParkingVerifier result must be ``FINAL_PARKING_VERIFIED``,
  hash-valid, with all required checks true;
* the ParkingCompletionGate must be ``PARKING_COMPLETED`` with no
  failed checks or reasons and must reference the exact verifier hash;
* the final vehicle state must be a real CARLA state for the same
  actor, alive and stopped;
* collision evidence must be present and complete with zero events;
* recovery is only recorded as used when the run says it was used.

Anything less is written as a ``candidate``; it is never promoted
automatically. Model text is not evidence and is never inspected here.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

from vln.parking.completion import (
    COMPLETION_GATE_VERSION,
    FINAL_VERIFICATION_SKILL,
    FINAL_VERIFICATION_VERSION,
    REQUIRED_FINAL_CHECKS,
    CompletionSource,
    CompletionStage,
    FinalParkingStage,
    FinalParkingTolerances,
    VerificationIntegrityError,
    verify_result_metadata,
)

__all__ = [
    "EXPERIENCE_SCHEMA",
    "EXPERIENCE_SCHEMA_VERSION",
    "EXPERIENCE_SKILL",
    "EXPERIENCE_DOMAIN_NAME",
    "ExperienceStatus",
    "ValidityStatus",
    "VerificationStatus",
    "ExperienceEvidenceError",
    "ExperienceSchemaError",
    "SceneContext",
    "ExecutionRecord",
    "VerificationRecord",
    "ParkingExperience",
    "compute_experience_id",
    "build_parking_experience",
    "invalidate_experience",
    "scene_context_from_result",
]

EXPERIENCE_SCHEMA = "vln.parking.experience"
EXPERIENCE_SCHEMA_VERSION = 1
EXPERIENCE_SKILL = "vln.parking.session"
EXPERIENCE_DOMAIN_NAME = "vln.parking.experience"
_RETENTION_POLICY = "parking-experience-v1"


class ExperienceEvidenceError(ValueError):
    """The input does not contain enough real execution evidence."""


class ExperienceSchemaError(ValueError):
    """A serialized experience does not match the declared schema."""


class ExperienceStatus:
    CANDIDATE = "candidate"
    VERIFIED = "verified"
    INVALIDATED = "invalidated"
    ALL = frozenset({CANDIDATE, VERIFIED, INVALIDATED})


class ValidityStatus:
    VALID = "valid"
    INVALIDATED = "invalidated"
    ALL = frozenset({VALID, INVALIDATED})


class VerificationStatus:
    VERIFIED = "verified"
    NOT_VERIFIED = "not_verified"
    FAILED = "failed"
    MISSING = "missing"
    ALL = frozenset({VERIFIED, NOT_VERIFIED, FAILED, MISSING})


_TOP_LEVEL_FIELDS = (
    "schema_version",
    "experience_id",
    "source_session_id",
    "source_workflow_id",
    "source_skill_id",
    "created_at",
    "source_evidence_refs",
    "scene",
    "execution",
    "verification",
    "confidence",
    "experience_status",
    "validity_status",
    "invalidation_reason",
)

_SCENE_FIELDS = (
    "map_name",
    "parking_type",
    "target_type",
    "obstacle_condition",
    "environment_features",
)

_EXECUTION_FIELDS = (
    "skill_name",
    "skill_outcome",
    "workflow_outcome",
    "task_outcome",
    "observation_summary",
    "strategy_summary",
    "execution_result",
)

_VERIFICATION_FIELDS = (
    "verification_status",
    "verifier_result",
    "completion_gate_result",
    "collision_count",
    "verification_evidence_refs",
)


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat().replace("+00:00", "Z")


def _nonblank(value: object) -> bool:
    return isinstance(value, str) and value.strip() != ""


def _finite(value: object) -> bool:
    return (
        type(value) is int
        or (type(value) is float and math.isfinite(value))
    )


def _number(value: object) -> Optional[float]:
    if not _finite(value):
        return None
    return float(value)


def _optional_nonblank(value: object) -> Optional[str]:
    return value if _nonblank(value) else None


def _mapping(value: object, name: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ExperienceSchemaError(f"{name} must be an object")
    return value


def _json_mapping(value: object, name: str) -> dict[str, Any]:
    if not isinstance(value, Mapping):
        raise ExperienceSchemaError(f"{name} must be an object")
    result = dict(value)
    try:
        json.dumps(result, sort_keys=True)
    except (TypeError, ValueError) as exc:
        raise ExperienceSchemaError(f"{name} is not JSON serializable: {exc}") from exc
    return result


def _json_refs(value: object, name: str) -> tuple[dict[str, Any], ...]:
    if value is None:
        return ()
    if not isinstance(value, (list, tuple)):
        raise ExperienceSchemaError(f"{name} must be a list")
    return tuple(_json_mapping(item, f"{name}[{index}]") for index, item in enumerate(value))


def _require_exact_fields(
    value: Mapping[str, Any], expected: tuple[str, ...], name: str
) -> None:
    keys = set(value)
    required = set(expected)
    missing = required - keys
    extra = keys - required
    if missing:
        raise ExperienceSchemaError(f"{name} is missing fields: {sorted(missing)}")
    if extra:
        raise ExperienceSchemaError(
            f"{name} has unsupported fields: {sorted(extra)}"
        )


def _validate_timestamp(value: object, name: str) -> str:
    if not _nonblank(value):
        raise ExperienceSchemaError(f"{name} must be a non-blank ISO-8601 string")
    text = str(value).strip().replace("Z", "+00:00")
    try:
        parsed = datetime.fromisoformat(text)
    except ValueError as exc:
        raise ExperienceSchemaError(f"{name} is not ISO-8601: {value!r}") from exc
    if parsed.tzinfo is None:
        raise ExperienceSchemaError(f"{name} must include a timezone")
    return str(value)


def _microseconds(value: str) -> int:
    parsed = datetime.fromisoformat(value.strip().replace("Z", "+00:00"))
    utc = parsed.astimezone(timezone.utc)
    epoch = datetime(1970, 1, 1, tzinfo=timezone.utc)
    delta = utc - epoch
    return (
        delta.days * 86_400 * 1_000_000
        + delta.seconds * 1_000_000
        + delta.microseconds
    )


@dataclass(frozen=True)
class SceneContext:
    map_name: Optional[str]
    parking_type: Optional[str]
    target_type: Optional[str]
    obstacle_condition: Mapping[str, Any]
    environment_features: Mapping[str, Any]

    def __post_init__(self) -> None:
        for name in ("map_name", "parking_type", "target_type"):
            value = getattr(self, name)
            if value is not None and not _nonblank(value):
                raise ExperienceSchemaError(f"{name} must be None or non-blank")
        object.__setattr__(
            self,
            "obstacle_condition",
            _json_mapping(self.obstacle_condition, "scene.obstacle_condition"),
        )
        object.__setattr__(
            self,
            "environment_features",
            _json_mapping(
                self.environment_features, "scene.environment_features"
            ),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "map_name": self.map_name,
            "parking_type": self.parking_type,
            "target_type": self.target_type,
            "obstacle_condition": dict(self.obstacle_condition),
            "environment_features": dict(self.environment_features),
        }

    @classmethod
    def from_dict(cls, value: object) -> "SceneContext":
        data = _mapping(value, "scene")
        _require_exact_fields(data, _SCENE_FIELDS, "scene")
        return cls(
            map_name=data["map_name"],
            parking_type=data["parking_type"],
            target_type=data["target_type"],
            obstacle_condition=data["obstacle_condition"],
            environment_features=data["environment_features"],
        )


@dataclass(frozen=True)
class ExecutionRecord:
    skill_name: str
    skill_outcome: Optional[str]
    workflow_outcome: Optional[str]
    task_outcome: Optional[str]
    observation_summary: str
    strategy_summary: str
    execution_result: Mapping[str, Any]

    def __post_init__(self) -> None:
        for name in ("skill_name", "observation_summary", "strategy_summary"):
            if not _nonblank(getattr(self, name)):
                raise ExperienceSchemaError(f"execution.{name} must be non-blank")
        for name in ("skill_outcome", "workflow_outcome", "task_outcome"):
            value = getattr(self, name)
            if value is not None and not _nonblank(value):
                raise ExperienceSchemaError(
                    f"execution.{name} must be None or non-blank"
                )
        object.__setattr__(
            self,
            "execution_result",
            _json_mapping(self.execution_result, "execution.execution_result"),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "skill_name": self.skill_name,
            "skill_outcome": self.skill_outcome,
            "workflow_outcome": self.workflow_outcome,
            "task_outcome": self.task_outcome,
            "observation_summary": self.observation_summary,
            "strategy_summary": self.strategy_summary,
            "execution_result": dict(self.execution_result),
        }

    @classmethod
    def from_dict(cls, value: object) -> "ExecutionRecord":
        data = _mapping(value, "execution")
        _require_exact_fields(data, _EXECUTION_FIELDS, "execution")
        return cls(
            skill_name=data["skill_name"],
            skill_outcome=data["skill_outcome"],
            workflow_outcome=data["workflow_outcome"],
            task_outcome=data["task_outcome"],
            observation_summary=data["observation_summary"],
            strategy_summary=data["strategy_summary"],
            execution_result=data["execution_result"],
        )


@dataclass(frozen=True)
class VerificationRecord:
    verification_status: str
    verifier_result: Optional[Mapping[str, Any]]
    completion_gate_result: Optional[Mapping[str, Any]]
    collision_count: Optional[int]
    verification_evidence_refs: tuple[Mapping[str, Any], ...]

    def __post_init__(self) -> None:
        if self.verification_status not in VerificationStatus.ALL:
            raise ExperienceSchemaError(
                f"unknown verification_status {self.verification_status!r}"
            )
        for name in ("verifier_result", "completion_gate_result"):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(
                    self,
                    name,
                    _json_mapping(value, f"verification.{name}"),
                )
        if self.collision_count is not None and (
            type(self.collision_count) is not int
            or self.collision_count < 0
        ):
            raise ExperienceSchemaError(
                "verification.collision_count must be None or a non-negative int"
            )
        object.__setattr__(
            self,
            "verification_evidence_refs",
            _json_refs(
                self.verification_evidence_refs,
                "verification.verification_evidence_refs",
            ),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "verification_status": self.verification_status,
            "verifier_result": None
            if self.verifier_result is None
            else dict(self.verifier_result),
            "completion_gate_result": None
            if self.completion_gate_result is None
            else dict(self.completion_gate_result),
            "collision_count": self.collision_count,
            "verification_evidence_refs": [
                dict(ref) for ref in self.verification_evidence_refs
            ],
        }

    @classmethod
    def from_dict(cls, value: object) -> "VerificationRecord":
        data = _mapping(value, "verification")
        _require_exact_fields(data, _VERIFICATION_FIELDS, "verification")
        return cls(
            verification_status=data["verification_status"],
            verifier_result=data["verifier_result"],
            completion_gate_result=data["completion_gate_result"],
            collision_count=data["collision_count"],
            verification_evidence_refs=data["verification_evidence_refs"],
        )


@dataclass(frozen=True)
class ParkingExperience:
    schema_version: int
    experience_id: str
    source_session_id: str
    source_workflow_id: Optional[str]
    source_skill_id: str
    created_at: str
    source_evidence_refs: tuple[Mapping[str, Any], ...]
    scene: SceneContext
    execution: ExecutionRecord
    verification: VerificationRecord
    confidence: float
    experience_status: str
    validity_status: str
    invalidation_reason: Optional[str]

    def __post_init__(self) -> None:
        if self.schema_version != EXPERIENCE_SCHEMA_VERSION:
            raise ExperienceSchemaError(
                f"unsupported schema_version {self.schema_version!r}; "
                f"expected {EXPERIENCE_SCHEMA_VERSION}"
            )
        if not _nonblank(self.experience_id) or not self.experience_id.startswith(
            "pexp-"
        ):
            raise ExperienceSchemaError("experience_id must be a pexp-* id")
        if not _nonblank(self.source_session_id):
            raise ExperienceSchemaError("source_session_id must be non-blank")
        if self.source_workflow_id is not None and not _nonblank(
            self.source_workflow_id
        ):
            raise ExperienceSchemaError(
                "source_workflow_id must be None or non-blank"
            )
        if not _nonblank(self.source_skill_id):
            raise ExperienceSchemaError("source_skill_id must be non-blank")
        _validate_timestamp(self.created_at, "created_at")
        object.__setattr__(
            self,
            "source_evidence_refs",
            _json_refs(self.source_evidence_refs, "source_evidence_refs"),
        )
        if not isinstance(self.scene, SceneContext):
            raise ExperienceSchemaError("scene must be a SceneContext")
        if not isinstance(self.execution, ExecutionRecord):
            raise ExperienceSchemaError("execution must be an ExecutionRecord")
        if not isinstance(self.verification, VerificationRecord):
            raise ExperienceSchemaError(
                "verification must be a VerificationRecord"
            )
        if type(self.confidence) not in (int, float) or not math.isfinite(
            float(self.confidence)
        ):
            raise ExperienceSchemaError("confidence must be a finite number")
        confidence = float(self.confidence)
        if not 0.0 <= confidence <= 1.0:
            raise ExperienceSchemaError("confidence must be in [0, 1]")
        object.__setattr__(self, "confidence", confidence)

        if self.experience_status not in ExperienceStatus.ALL:
            raise ExperienceSchemaError(
                f"unknown experience_status {self.experience_status!r}"
            )
        if self.validity_status not in ValidityStatus.ALL:
            raise ExperienceSchemaError(
                f"unknown validity_status {self.validity_status!r}"
            )
        if self.experience_status == ExperienceStatus.VERIFIED:
            if self.verification.verification_status != VerificationStatus.VERIFIED:
                raise ExperienceSchemaError(
                    "a verified experience requires verified evidence"
                )
            if self.validity_status != ValidityStatus.VALID:
                raise ExperienceSchemaError(
                    "a verified experience must be valid"
                )
        if self.experience_status == ExperienceStatus.CANDIDATE:
            if self.verification.verification_status == VerificationStatus.VERIFIED:
                raise ExperienceSchemaError(
                    "a candidate experience cannot claim verified evidence"
                )
        if self.experience_status == ExperienceStatus.INVALIDATED:
            if self.validity_status != ValidityStatus.INVALIDATED:
                raise ExperienceSchemaError(
                    "invalidated experience requires validity_status=invalidated"
                )
            if not _nonblank(self.invalidation_reason):
                raise ExperienceSchemaError(
                    "invalidated experience requires invalidation_reason"
                )
        else:
            if self.validity_status != ValidityStatus.VALID:
                raise ExperienceSchemaError(
                    "a non-invalidated experience must be valid"
                )
            if self.invalidation_reason is not None:
                raise ExperienceSchemaError(
                    "a non-invalidated experience cannot carry invalidation_reason"
                )

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version,
            "experience_id": self.experience_id,
            "source_session_id": self.source_session_id,
            "source_workflow_id": self.source_workflow_id,
            "source_skill_id": self.source_skill_id,
            "created_at": self.created_at,
            "source_evidence_refs": [
                dict(ref) for ref in self.source_evidence_refs
            ],
            "scene": self.scene.to_dict(),
            "execution": self.execution.to_dict(),
            "verification": self.verification.to_dict(),
            "confidence": self.confidence,
            "experience_status": self.experience_status,
            "validity_status": self.validity_status,
            "invalidation_reason": self.invalidation_reason,
        }

    @classmethod
    def from_dict(cls, value: object) -> "ParkingExperience":
        data = _mapping(value, "ParkingExperience")
        _require_exact_fields(data, _TOP_LEVEL_FIELDS, "ParkingExperience")
        return cls(
            schema_version=data["schema_version"],
            experience_id=data["experience_id"],
            source_session_id=data["source_session_id"],
            source_workflow_id=data["source_workflow_id"],
            source_skill_id=data["source_skill_id"],
            created_at=data["created_at"],
            source_evidence_refs=data["source_evidence_refs"],
            scene=SceneContext.from_dict(data["scene"]),
            execution=ExecutionRecord.from_dict(data["execution"]),
            verification=VerificationRecord.from_dict(data["verification"]),
            confidence=data["confidence"],
            experience_status=data["experience_status"],
            validity_status=data["validity_status"],
            invalidation_reason=data["invalidation_reason"],
        )

    def canonical_json(self) -> str:
        return json.dumps(
            self.to_dict(),
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
        )

    def to_memory_metadata(self) -> dict[str, Any]:
        tags = ["vln", "parking", self.experience_status]
        bay_id = self.scene.environment_features.get("bay_id")
        if _nonblank(bay_id):
            tags.append(f"bay:{bay_id}")
        annotations = [
            f"session:{self.source_session_id}",
            f"status:{self.experience_status}",
            f"verification:{self.verification.verification_status}",
        ]
        if _nonblank(bay_id):
            annotations.append(f"bay:{bay_id}")
        return {
            "core": {
                "name": EXPERIENCE_SCHEMA,
                "label": self.experience_id,
                "description": (
                    f"{self.experience_status} parking experience from "
                    f"session {self.source_session_id}"
                ),
                "tags": tags,
                "creation_time_us": _microseconds(self.created_at),
            },
            "version": self.schema_version,
            "classification": EXPERIENCE_SCHEMA,
            "retention_policy": _RETENTION_POLICY,
            "annotations": annotations,
        }


def compute_experience_id(
    *,
    source_session_id: str,
    verifier_sha256: Optional[str] = None,
    gate_decision_id: Optional[str] = None,
    finished_utc: Optional[str] = None,
    result_status: Optional[str] = None,
) -> str:
    """Deterministic experience identity for one real run.

    A verified run uses its verifier hash and gate decision id, so
    re-ingesting the same run is idempotent and two different runs
    never share an identity. A candidate falls back to the Session,
    finish time and status, which are still run-specific.
    """

    seed = "|".join(
        [
            source_session_id,
            verifier_sha256 or "",
            gate_decision_id or "",
            finished_utc or "",
            result_status or "",
        ]
    )
    return "pexp-" + hashlib.sha256(seed.encode("utf-8")).hexdigest()[:24]


def invalidate_experience(
    experience: ParkingExperience, reason: str
) -> ParkingExperience:
    """Mark an existing experience invalid without changing its evidence."""

    if not _nonblank(reason):
        raise ExperienceSchemaError("invalidation reason must be non-blank")
    if experience.experience_status == ExperienceStatus.INVALIDATED:
        return experience
    return replace(
        experience,
        experience_status=ExperienceStatus.INVALIDATED,
        validity_status=ValidityStatus.INVALIDATED,
        invalidation_reason=reason.strip(),
        confidence=0.0,
    )


def _collision_count(verifier: Mapping[str, Any]) -> Optional[int]:
    collision = verifier.get("collision")
    if not isinstance(collision, Mapping):
        return None
    task_count = collision.get("task_event_count")
    verification_count = collision.get("verification_event_count")
    if (
        type(task_count) is not int
        or type(verification_count) is not int
        or task_count < 0
        or verification_count < 0
    ):
        return None
    return task_count + verification_count


def _add(reasons: list[str], condition: bool, reason: str) -> None:
    if not condition:
        reasons.append(reason)


def _verify_verifier(
    verifier: object,
    reasons: list[str],
    tolerances: FinalParkingTolerances,
) -> Optional[str]:
    if not isinstance(verifier, Mapping):
        reasons.append("final_parking_verifier_missing")
        return None

    verifier_sha: Optional[str] = None
    try:
        checked = verify_result_metadata(dict(verifier))
        verifier_sha = checked.get("result_sha256")
    except (VerificationIntegrityError, ValueError, TypeError):
        reasons.append("final_parking_verifier_integrity_failed")
    _add(reasons, _nonblank(verifier_sha), "final_parking_verifier_hash_missing")
    _add(
        reasons,
        verifier.get("decision") == FinalParkingStage.VERIFIED,
        "final_parking_verifier_not_verified",
    )
    _add(
        reasons,
        verifier.get("verification_passed") is True,
        "final_parking_verifier_not_passed",
    )
    _add(
        reasons,
        verifier.get("parking_completed") is False,
        "final_parking_verifier_claimed_completion",
    )
    _add(
        reasons,
        verifier.get("producer") == CompletionSource.FINAL_PARKING_VERIFIER,
        "final_parking_verifier_producer_invalid",
    )
    _add(
        reasons,
        verifier.get("verifier_version") == FINAL_VERIFICATION_VERSION,
        "final_parking_verifier_version_unsupported",
    )
    _add(
        reasons,
        tuple(verifier.get("failed_checks") or ()) == (),
        "final_parking_verifier_failed_checks_present",
    )
    _add(
        reasons,
        tuple(verifier.get("reasons") or ()) == (),
        "final_parking_verifier_reasons_present",
    )

    checks = verifier.get("checks")
    if not isinstance(checks, Mapping):
        reasons.append("final_parking_verifier_checks_missing")
    else:
        _add(
            reasons,
            set(checks) == set(REQUIRED_FINAL_CHECKS),
            "final_parking_verifier_checks_field_set",
        )
        _add(
            reasons,
            all(checks.get(key) is True for key in REQUIRED_FINAL_CHECKS),
            "final_parking_verifier_checks_not_all_true",
        )

    measurement = verifier.get("measurement")
    if not isinstance(measurement, Mapping):
        reasons.append("final_parking_measurement_missing")
    else:
        distance = _number(measurement.get("distance_to_center_m"))
        heading = _number(measurement.get("heading_error_deg"))
        lateral = _number(measurement.get("lateral_error_m"))
        longitudinal = _number(measurement.get("longitudinal_error_m"))
        boundary = _number(measurement.get("boundary_clearance_m"))
        obstacle = _number(measurement.get("obstacle_clearance_m"))
        speed = _number(measurement.get("speed_mps"))
        _add(reasons, distance is not None, "final_position_missing")
        _add(reasons, heading is not None, "final_heading_missing")
        _add(reasons, lateral is not None, "final_lateral_missing")
        _add(reasons, longitudinal is not None, "final_longitudinal_missing")
        _add(reasons, boundary is not None, "final_boundary_clearance_missing")
        _add(reasons, obstacle is not None, "final_obstacle_clearance_missing")
        _add(reasons, speed is not None, "final_speed_missing")
        if distance is not None:
            _add(
                reasons,
                distance <= tolerances.position_m,
                "final_position_out_of_tolerance",
            )
        if heading is not None:
            _add(
                reasons,
                abs(heading) <= tolerances.heading_deg,
                "final_heading_out_of_tolerance",
            )
        if lateral is not None:
            _add(
                reasons,
                abs(lateral) <= tolerances.lateral_error_m,
                "final_lateral_out_of_tolerance",
            )
        if longitudinal is not None:
            _add(
                reasons,
                abs(longitudinal) <= tolerances.longitudinal_error_m,
                "final_longitudinal_out_of_tolerance",
            )
        if boundary is not None:
            _add(
                reasons,
                boundary >= tolerances.boundary_clearance_m,
                "final_boundary_clearance_too_small",
            )
        if obstacle is not None:
            _add(
                reasons,
                obstacle >= tolerances.obstacle_clearance_m,
                "final_obstacle_clearance_too_small",
            )
        if speed is not None:
            _add(
                reasons,
                speed <= tolerances.stop_speed_mps,
                "final_vehicle_not_stopped",
            )
        _add(
            reasons,
            measurement.get("footprint_inside_bay") is True,
            "final_footprint_not_inside_bay",
        )

    stability = verifier.get("stability")
    if not isinstance(stability, Mapping):
        reasons.append("final_stability_missing")
    else:
        samples = stability.get("samples")
        _add(
            reasons,
            type(samples) is int and samples >= tolerances.stable_samples,
            "final_stability_samples_insufficient",
        )
        _add(
            reasons,
            stability.get("stable") is True,
            "final_stability_not_stable",
        )
        _add(
            reasons,
            stability.get("frame_monotonic") is True,
            "final_stability_frames_not_monotonic",
        )
        _add(
            reasons,
            stability.get("interval_ok") is True,
            "final_stability_interval_invalid",
        )
        position_drift = _number(stability.get("position_drift_m"))
        heading_drift = _number(stability.get("heading_drift_deg"))
        _add(
            reasons,
            position_drift is not None
            and position_drift <= tolerances.stable_position_drift_m,
            "final_stability_position_drift",
        )
        _add(
            reasons,
            heading_drift is not None
            and heading_drift <= tolerances.stable_heading_drift_deg,
            "final_stability_heading_drift",
        )

    collision = verifier.get("collision")
    if not isinstance(collision, Mapping):
        reasons.append("final_collision_evidence_missing")
    else:
        _add(
            reasons,
            collision.get("sensor_available") is True,
            "final_collision_sensor_unavailable",
        )
        _add(
            reasons,
            collision.get("evidence_gap") is False,
            "final_collision_evidence_gap",
        )
        count = _collision_count(verifier)
        _add(reasons, count is not None, "final_collision_count_missing")
        if count is not None and count != 0:
            reasons.append("final_collision_events_present")

    for field in (
        "entry_artifact_sha256",
        "pose_ready_artifact_sha256",
        "entry_completion_id",
        "refinement_plan_hash",
    ):
        _add(
            reasons,
            _nonblank(verifier.get(field)),
            f"final_parking_verifier_{field}_missing",
        )
    _add(
        reasons,
        type(verifier.get("verification_frame")) is int,
        "final_verification_frame_missing",
    )
    _add(
        reasons,
        verifier.get("final_transform") is not None,
        "final_transform_missing",
    )
    return verifier_sha


def _verify_gate(
    gate: object,
    verifier: object,
    verifier_sha: Optional[str],
    reasons: list[str],
) -> Optional[str]:
    if not isinstance(gate, Mapping):
        reasons.append("parking_completion_gate_missing")
        return None
    decision_id = gate.get("decision_id")
    _add(reasons, _nonblank(decision_id), "completion_gate_decision_id_missing")
    _add(
        reasons,
        gate.get("decision") == CompletionStage.COMPLETED,
        "completion_gate_not_parking_completed",
    )
    _add(
        reasons,
        gate.get("parking_completed") is True,
        "completion_gate_parking_completed_false",
    )
    _add(
        reasons,
        tuple(gate.get("failed_checks") or ()) == (),
        "completion_gate_failed_checks_present",
    )
    _add(
        reasons,
        tuple(gate.get("reasons") or ()) == (),
        "completion_gate_reasons_present",
    )
    _add(
        reasons,
        gate.get("gate_version") == COMPLETION_GATE_VERSION,
        "completion_gate_version_unsupported",
    )
    task_state = gate.get("task_state")
    gate_source = gate.get("source")
    if gate_source is None and isinstance(task_state, Mapping):
        gate_source = task_state.get("source")
    _add(
        reasons,
        gate_source == "parking_completion_gate",
        "completion_gate_source_invalid",
    )
    _add(
        reasons,
        _nonblank(verifier_sha)
        and gate.get("verifier_result_sha256") == verifier_sha,
        "completion_gate_verifier_hash_mismatch",
    )
    if not isinstance(task_state, Mapping):
        reasons.append("completion_gate_task_state_missing")
    else:
        _add(
            reasons,
            task_state.get("gate_decision_id") == decision_id,
            "completion_gate_task_state_id_mismatch",
        )
        _add(
            reasons,
            task_state.get("verifier_result_sha256") == verifier_sha,
            "completion_gate_task_state_verifier_mismatch",
        )
        _add(
            reasons,
            task_state.get("source") == "parking_completion_gate",
            "completion_gate_task_state_source_invalid",
        )

    if isinstance(verifier, Mapping):
        for field in ("task_id", "bay_id", "slot_node_id", "vehicle_actor_id"):
            _add(
                reasons,
                gate.get(field) == verifier.get(field),
                f"completion_gate_{field}_mismatch",
            )
        gate_checks = gate.get("checks")
        verifier_checks = verifier.get("checks")
        _add(
            reasons,
            isinstance(gate_checks, Mapping)
            and isinstance(verifier_checks, Mapping)
            and dict(gate_checks) == dict(verifier_checks),
            "completion_gate_checks_do_not_match_verifier",
        )
        _add(
            reasons,
            gate.get("verification_frame")
            == verifier.get("verification_frame"),
            "completion_gate_frame_mismatch",
        )
    return decision_id if _nonblank(decision_id) else None


def _verify_carla_state(
    carla: object,
    gate: object,
    verifier: object,
    tolerances: FinalParkingTolerances,
    reasons: list[str],
) -> None:
    if not isinstance(carla, Mapping):
        reasons.append("final_carla_state_missing")
        return
    _add(reasons, carla.get("actor_alive") is True, "carla_actor_not_alive")
    actor_id = carla.get("vehicle_actor_id")
    _add(reasons, type(actor_id) is int, "carla_actor_id_missing")
    if isinstance(gate, Mapping):
        _add(
            reasons,
            actor_id == gate.get("vehicle_actor_id"),
            "carla_actor_id_does_not_match_gate",
        )
    if isinstance(verifier, Mapping):
        _add(
            reasons,
            actor_id == verifier.get("vehicle_actor_id"),
            "carla_actor_id_does_not_match_verifier",
        )
    speed = _number(carla.get("speed_mps"))
    _add(reasons, speed is not None, "carla_speed_missing")
    if speed is not None:
        _add(
            reasons,
            speed <= tolerances.stop_speed_mps,
            "carla_vehicle_not_stopped",
        )
    transform = carla.get("transform")
    _add(reasons, isinstance(transform, Mapping), "carla_transform_missing")
    if isinstance(transform, Mapping):
        for field in ("x", "y", "yaw_rad"):
            _add(
                reasons,
                _number(transform.get(field)) is not None,
                f"carla_transform_{field}_missing",
            )
    _add(reasons, type(carla.get("frame")) is int, "carla_frame_missing")


def _verify_evidence(
    result: Mapping[str, Any],
    final: Mapping[str, Any],
    verifier: object,
    gate: object,
    carla: object,
    tolerances: FinalParkingTolerances,
) -> tuple[VerificationStatus, tuple[str, ...], Optional[str], Optional[str], Optional[int]]:
    reasons: list[str] = []
    session = result.get("session")
    session = session if isinstance(session, Mapping) else {}
    get_record = session.get("get") if isinstance(session.get("get"), Mapping) else {}
    close_record = (
        session.get("close") if isinstance(session.get("close"), Mapping) else {}
    )
    after_close = (
        session.get("get_after_close")
        if isinstance(session.get("get_after_close"), Mapping)
        else {}
    )
    session_id = result.get("session_id")

    _add(reasons, _nonblank(session_id), "source_session_id_missing")
    _add(
        reasons,
        get_record.get("session_id") == session_id,
        "source_session_get_id_mismatch",
    )
    _add(
        reasons,
        get_record.get("accepted") is True,
        "source_session_get_not_accepted",
    )
    _add(
        reasons,
        close_record.get("session_state") == "DESTROYED",
        "source_session_not_destroyed",
    )
    after_error = after_close.get("error")
    _add(
        reasons,
        isinstance(after_error, Mapping)
        and after_error.get("code") == "session-closed",
        "source_session_close_not_observable",
    )
    _add(reasons, result.get("status") == "PASS", "parking_result_status_not_pass")
    _add(
        reasons,
        result.get("parking_completed") is True,
        "parking_result_completed_false",
    )
    _add(
        reasons,
        final.get("final_parking_verified") is True,
        "final_parking_verified_false",
    )
    _add(
        reasons,
        final.get("parking_completed") is True,
        "final_parking_completed_false",
    )

    verifier_sha = _verify_verifier(verifier, reasons, tolerances)
    decision_id = _verify_gate(gate, verifier, verifier_sha, reasons)
    _verify_carla_state(carla, gate, verifier, tolerances, reasons)

    evidence_files = final.get("evidence_files")
    _add(
        reasons,
        isinstance(evidence_files, list)
        and len(evidence_files) > 0
        and all(isinstance(name, str) and name for name in evidence_files),
        "final_evidence_files_missing",
    )
    inputs_summary = final.get("inputs_summary")
    if isinstance(inputs_summary, Mapping) and isinstance(gate, Mapping):
        _add(
            reasons,
            inputs_summary.get("vehicle_actor_id")
            == gate.get("vehicle_actor_id"),
            "final_inputs_actor_mismatch",
        )

    if not reasons:
        status = VerificationStatus.VERIFIED
    elif isinstance(verifier, Mapping) and verifier.get("decision") == FinalParkingStage.NOT_COMPLETED:
        status = VerificationStatus.FAILED
    elif isinstance(gate, Mapping) and gate.get("decision") == CompletionStage.NOT_COMPLETED:
        status = VerificationStatus.FAILED
    elif verifier is None and gate is None:
        status = VerificationStatus.MISSING
    else:
        status = VerificationStatus.NOT_VERIFIED

    collision_count = (
        _collision_count(verifier) if isinstance(verifier, Mapping) else None
    )
    return (
        status,
        tuple(dict.fromkeys(reasons)),
        verifier_sha,
        decision_id,
        collision_count,
    )


def _completed_stages(result: Mapping[str, Any]) -> list[str]:
    parking_state = result.get("parking_state")
    if not isinstance(parking_state, Mapping):
        return []
    stages = parking_state.get("completed_stages")
    if not isinstance(stages, list):
        return []
    return [stage for stage in stages if isinstance(stage, str) and stage]


def _workflow_ids(result: Mapping[str, Any]) -> list[str]:
    session = result.get("session")
    if not isinstance(session, Mapping):
        return []
    get_record = session.get("get")
    if not isinstance(get_record, Mapping):
        return []
    output = get_record.get("output")
    if not isinstance(output, Mapping):
        return []
    workflows = output.get("workflows")
    if not isinstance(workflows, list):
        return []
    return [
        workflow["workflow_id"]
        for workflow in workflows
        if isinstance(workflow, Mapping)
        and isinstance(workflow.get("workflow_id"), str)
    ]


def _source_workflow_id(result: Mapping[str, Any]) -> Optional[str]:
    session = result.get("session")
    if not isinstance(session, Mapping):
        return None
    get_record = session.get("get")
    if not isinstance(get_record, Mapping):
        return None
    output = get_record.get("output")
    if not isinstance(output, Mapping):
        return None
    workflows = output.get("workflows")
    if not isinstance(workflows, list):
        return None
    completed = [
        workflow.get("workflow_id")
        for workflow in workflows
        if isinstance(workflow, Mapping)
        and workflow.get("state") == "COMPLETED"
        and _nonblank(workflow.get("workflow_id"))
    ]
    return completed[-1] if completed else None


def scene_context_from_result(
    result: Mapping[str, Any],
    final: Optional[Mapping[str, Any]] = None,
) -> SceneContext:
    if not isinstance(result, Mapping):
        raise ExperienceSchemaError("parking result must be an object")
    if final is None:
        candidate = result.get("final")
        final = candidate if isinstance(candidate, Mapping) else {}
    if not isinstance(final, Mapping):
        raise ExperienceSchemaError("final must be an object")
    carla = final.get("carla_state")
    carla = carla if isinstance(carla, Mapping) else {}
    entry_result = result.get("entry_result")
    entry_result = entry_result if isinstance(entry_result, Mapping) else {}
    parking_state = result.get("parking_state")
    parking_state = parking_state if isinstance(parking_state, Mapping) else {}
    target = parking_state.get("target")
    target = target if isinstance(target, Mapping) else {}
    binding = result.get("target_binding")
    binding = binding if isinstance(binding, Mapping) else {}
    binding_metadata = binding.get("binding_metadata")
    binding_metadata = (
        binding_metadata if isinstance(binding_metadata, Mapping) else {}
    )
    recovery = parking_state.get("recovery_state")
    recovery = recovery if isinstance(recovery, Mapping) else {}
    verifier = final.get("verifier")
    verifier = verifier if isinstance(verifier, Mapping) else {}
    collision = verifier.get("collision")
    collision = collision if isinstance(collision, Mapping) else {}
    parked = result.get("parked_obstacle")
    parked = parked if isinstance(parked, Mapping) else {}
    ready = result.get("planner_bridge")
    ready = ready if isinstance(ready, Mapping) else {}
    ready = ready.get("ready") if isinstance(ready.get("ready"), Mapping) else {}

    map_name = _optional_nonblank(carla.get("map"))
    if map_name is None:
        entry_carla = entry_result.get("carla")
        if isinstance(entry_carla, Mapping):
            map_name = _optional_nonblank(entry_carla.get("map"))

    bay_id = _optional_nonblank(binding_metadata.get("bay_id")) or _optional_nonblank(
        target.get("bay_id")
    )
    slot_node_id = _optional_nonblank(
        binding_metadata.get("slot_node_id")
    ) or _optional_nonblank(target.get("slot_node_id"))
    target_type = (
        "parking_bay"
        if binding_metadata.get("status") == "bound"
        and bay_id is not None
        and slot_node_id is not None
        else None
    )

    obstacle_condition: dict[str, Any] = {
        "parked_obstacle_actor_id": parked.get("actor_id")
        if type(parked.get("actor_id")) is int
        else None,
        "parked_obstacle_role": _optional_nonblank(parked.get("role_name")),
        "static_obstacle_point_count": entry_result.get("obstacle_point_count")
        if type(entry_result.get("obstacle_point_count")) is int
        else None,
        "recovery_used": recovery.get("used")
        if type(recovery.get("used")) is bool
        else None,
        "recovery_attempts": recovery.get("attempts")
        if type(recovery.get("attempts")) is int
        else None,
        "collision_event_count": _collision_count(verifier),
        "collision_evidence_gap": collision.get("evidence_gap")
        if type(collision.get("evidence_gap")) is bool
        else None,
    }

    environment_features: dict[str, Any] = {
        "bay_id": bay_id,
        "slot_node_id": slot_node_id,
        "approach_node_id": _optional_nonblank(target.get("approach_node_id")),
        "selected_label": _optional_nonblank(
            binding_metadata.get("selected_label")
        ),
        "initial_pose": dict(entry_result.get("initial_state"))
        if isinstance(entry_result.get("initial_state"), Mapping)
        else None,
        "final_pose": dict(carla.get("transform"))
        if isinstance(carla.get("transform"), Mapping)
        else None,
        "model": {
            "backend": _optional_nonblank(ready.get("backend")),
            "model_endpoint": _optional_nonblank(ready.get("model_endpoint")),
            "max_new_tokens": ready.get("max_new_tokens")
            if type(ready.get("max_new_tokens")) is int
            else None,
            "temperature": ready.get("temperature")
            if _finite(ready.get("temperature"))
            else None,
            "enable_thinking": ready.get("enable_thinking")
            if type(ready.get("enable_thinking")) is bool
            else None,
        },
    }

    return SceneContext(
        map_name=map_name,
        # The current run does not classify parallel/perpendicular bays
        # from a proven geometry source. Null is honest; it is not guessed.
        parking_type=None,
        target_type=target_type,
        obstacle_condition=obstacle_condition,
        environment_features=environment_features,
    )


def _evidence_refs(
    result: Mapping[str, Any],
    final: Mapping[str, Any],
    verifier_sha: Optional[str],
    decision_id: Optional[str],
    result_path: Optional[str],
) -> tuple[dict[str, Any], ...]:
    refs: list[dict[str, Any]] = []

    def add(kind: str, ref: object) -> None:
        if isinstance(ref, str) and ref.strip():
            refs.append({"kind": kind, "ref": ref})
        elif type(ref) is int:
            refs.append({"kind": kind, "ref": str(ref)})

    add("session", result.get("session_id"))
    session = result.get("session")
    if isinstance(session, Mapping):
        close_record = session.get("close")
        if isinstance(close_record, Mapping):
            add("session_close_state", close_record.get("session_state"))
        get_record = session.get("get")
        if isinstance(get_record, Mapping):
            add("session_context_revision", get_record.get("context_revision"))
    add("parking_result", result_path)
    add("final_parking_verifier", verifier_sha)
    add("completion_gate", decision_id)
    host = result.get("host")
    if isinstance(host, Mapping):
        add("kernel_host", host.get("sha256"))
    git = result.get("git")
    if isinstance(git, Mapping):
        add("git_head", git.get("head"))
    evidence_files = final.get("evidence_files")
    if isinstance(evidence_files, list):
        for name in evidence_files:
            add("evidence_file", name)
    return tuple(refs)


def _verification_refs(
    final: Mapping[str, Any],
    verifier_sha: Optional[str],
    decision_id: Optional[str],
    collision_count: Optional[int],
) -> tuple[dict[str, Any], ...]:
    refs: list[dict[str, Any]] = []

    def add(kind: str, ref: object) -> None:
        if isinstance(ref, str) and ref.strip():
            refs.append({"kind": kind, "ref": ref})
        elif type(ref) is int:
            refs.append({"kind": kind, "ref": str(ref)})

    add("final_parking_verifier", verifier_sha)
    add("completion_gate", decision_id)
    if collision_count is not None:
        add("collision_event_count", collision_count)
    evidence_files = final.get("evidence_files")
    if isinstance(evidence_files, list):
        for name in (
            "carla_final_state.json",
            "final_stability_samples.json",
            "collision_evidence.json",
            "obstacle_evidence.json",
            "artifact_chain.json",
            "final_verification_result.json",
            "completion_gate_decision.json",
        ):
            if name in evidence_files:
                add("verification_evidence_file", name)
    return tuple(refs)


def _observation_summary(verifier: object) -> str:
    if not isinstance(verifier, Mapping):
        return "no FinalParkingVerifier result is present"
    measurement = verifier.get("measurement")
    if not isinstance(measurement, Mapping):
        return "FinalParkingVerifier result has no final measurement"
    distance = _number(measurement.get("distance_to_center_m"))
    heading = _number(measurement.get("heading_error_deg"))
    speed = _number(measurement.get("speed_mps"))
    if distance is None or heading is None or speed is None:
        return "FinalParkingVerifier measurement is incomplete"
    return (
        f"final pose distance={distance:.4f} m, "
        f"heading_error={heading:.4f} deg, speed={speed:.4f} m/s"
    )


def _execution_result(
    result: Mapping[str, Any],
    final: Mapping[str, Any],
    collision_count: Optional[int],
    verification_reasons: tuple[str, ...],
) -> dict[str, Any]:
    parking_state = result.get("parking_state")
    parking_state = parking_state if isinstance(parking_state, Mapping) else {}
    recovery = parking_state.get("recovery_state")
    recovery = recovery if isinstance(recovery, Mapping) else {}
    verifier = final.get("verifier")
    verifier = verifier if isinstance(verifier, Mapping) else {}
    gate = final.get("gate")
    gate = gate if isinstance(gate, Mapping) else {}
    carla = final.get("carla_state")
    carla = carla if isinstance(carla, Mapping) else {}
    entry_result = result.get("entry_result")
    entry_result = entry_result if isinstance(entry_result, Mapping) else {}
    refinement = result.get("refinement")
    refinement = refinement if isinstance(refinement, Mapping) else {}
    session = result.get("session")
    session = session if isinstance(session, Mapping) else {}
    get_record = session.get("get") if isinstance(session.get("get"), Mapping) else {}
    measurement = verifier.get("measurement")
    measurement = measurement if isinstance(measurement, Mapping) else {}

    recovery_used = recovery.get("used") if type(recovery.get("used")) is bool else None
    if recovery_used is False:
        recovery_outcome = "not_used"
    elif recovery_used is True:
        recovery_outcome = (
            "used_verified"
            if tuple(verification_reasons) == ()
            else "used_unverified"
        )
    else:
        recovery_outcome = "unknown"

    return {
        "status": _optional_nonblank(result.get("status")),
        "completed_stages": _completed_stages(result),
        "stage_count": len(_completed_stages(result)),
        "workflow_ids": _workflow_ids(result),
        "session_context_revision": get_record.get("context_revision")
        if type(get_record.get("context_revision")) is int
        else None,
        "entry_decision": _optional_nonblank(entry_result.get("decision")),
        "refinement_decision": _optional_nonblank(refinement.get("decision")),
        "final_verification_decision": _optional_nonblank(verifier.get("decision")),
        "completion_gate_decision": _optional_nonblank(gate.get("decision")),
        "kinematics": {
            "distance_to_center_m": _number(
                measurement.get("distance_to_center_m")
            ),
            "heading_error_deg": _number(measurement.get("heading_error_deg")),
            "lateral_error_m": _number(measurement.get("lateral_error_m")),
            "longitudinal_error_m": _number(
                measurement.get("longitudinal_error_m")
            ),
            "boundary_clearance_m": _number(
                measurement.get("boundary_clearance_m")
            ),
            "obstacle_clearance_m": _number(
                measurement.get("obstacle_clearance_m")
            ),
            "speed_mps": _number(carla.get("speed_mps")),
        },
        "recovery": {
            "used": recovery_used,
            "attempts": recovery.get("attempts")
            if type(recovery.get("attempts")) is int
            else None,
            "max_attempts": recovery.get("max_attempts")
            if type(recovery.get("max_attempts")) is int
            else None,
            "outcome": recovery_outcome,
        },
        "collision_count": collision_count,
        "verification_failures": list(verification_reasons),
        "limitations": list(verifier.get("limitations") or ())
        if isinstance(verifier.get("limitations"), (list, tuple))
        else [],
    }


def build_parking_experience(
    result: Mapping[str, Any],
    *,
    result_path: Optional[str] = None,
    created_at: Optional[str] = None,
) -> ParkingExperience:
    """Build a candidate or verified experience from a real run result.

    ``result`` is the live session driver's ``result.json`` mapping.
    No field is inferred from model text. Missing evidence yields a
    candidate with explicit ``verification_failures``.
    """

    if not isinstance(result, Mapping):
        raise ExperienceEvidenceError("parking result must be a mapping")
    session_id = result.get("session_id")
    if not _nonblank(session_id):
        raise ExperienceEvidenceError(
            "parking result has no source session id"
        )
    parking_state = result.get("parking_state")
    final = result.get("final")
    if not isinstance(parking_state, Mapping) and not isinstance(final, Mapping):
        raise ExperienceEvidenceError(
            "parking result has no stage or final execution evidence"
        )

    final = final if isinstance(final, Mapping) else {}
    verifier = final.get("verifier")
    gate = final.get("gate")
    carla = final.get("carla_state")
    tolerances = FinalParkingTolerances()
    (
        verification_status,
        verification_reasons,
        verifier_sha,
        decision_id,
        collision_count,
    ) = _verify_evidence(
        result, final, verifier, gate, carla, tolerances
    )

    if verification_status == VerificationStatus.VERIFIED:
        experience_status = ExperienceStatus.VERIFIED
        confidence = 0.9
    else:
        experience_status = ExperienceStatus.CANDIDATE
        confidence = (
            0.35 if verification_status == VerificationStatus.MISSING else 0.5
        )

    finished = result.get("finished_utc")
    if _nonblank(finished):
        try:
            _validate_timestamp(finished, "finished_utc")
            created = str(finished)
        except ExperienceSchemaError:
            created = _utc_now()
    else:
        created = _utc_now()
    if created_at is not None:
        created = _validate_timestamp(created_at, "created_at")

    experience_id = compute_experience_id(
        source_session_id=str(session_id),
        verifier_sha256=verifier_sha,
        gate_decision_id=decision_id,
        finished_utc=created,
        result_status=result.get("status")
        if isinstance(result.get("status"), str)
        else None,
    )

    scene = scene_context_from_result(result, final)
    execution = ExecutionRecord(
        skill_name=FINAL_VERIFICATION_SKILL,
        skill_outcome=_optional_nonblank(
            verifier.get("decision") if isinstance(verifier, Mapping) else None
        ),
        workflow_outcome=_optional_nonblank(result.get("status")),
        task_outcome=_optional_nonblank(
            gate.get("decision") if isinstance(gate, Mapping) else None
        ),
        observation_summary=_observation_summary(verifier),
        strategy_summary=(
            "Session stage chain: " + " -> ".join(_completed_stages(result))
            if _completed_stages(result)
            else "Session stage chain was not recorded"
        ),
        execution_result=_execution_result(
            result, final, collision_count, verification_reasons
        ),
    )
    verification = VerificationRecord(
        verification_status=verification_status,
        verifier_result=dict(verifier) if isinstance(verifier, Mapping) else None,
        completion_gate_result=dict(gate) if isinstance(gate, Mapping) else None,
        collision_count=collision_count,
        verification_evidence_refs=_verification_refs(
            final, verifier_sha, decision_id, collision_count
        ),
    )

    return ParkingExperience(
        schema_version=EXPERIENCE_SCHEMA_VERSION,
        experience_id=experience_id,
        source_session_id=str(session_id),
        source_workflow_id=_source_workflow_id(result),
        source_skill_id=EXPERIENCE_SKILL,
        created_at=created,
        source_evidence_refs=_evidence_refs(
            result, final, verifier_sha, decision_id, result_path
        ),
        scene=scene,
        execution=execution,
        verification=verification,
        confidence=confidence,
        experience_status=experience_status,
        validity_status=ValidityStatus.VALID,
        invalidation_reason=None,
    )
