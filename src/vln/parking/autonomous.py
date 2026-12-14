"""Minimal ``vln.parking.autonomous`` skill: approach -> target verification.

This is the VLN-AVP-side skill layer. The Agent-Kernel in this repository
registers capabilities, not a stageful Skill schema; adding a Kernel
capability for a verification that never moves the vehicle would be an
unnecessary interface change. This module therefore mirrors the existing
``vln.navigation.recovery`` skill style: a pure, deterministic stage machine
that consumes real pipeline observations and returns an explicit artifact.

Only two stages are implemented:

    APPROACH_COMPLETED -> TARGET_VERIFICATION -> TARGET_CONFIRMED
                                                -> ENTRY_AUTHORIZED
                                                -> UNVERIFIED / REJECTED / SAFE_STOP

``TARGET_CONFIRMED`` does not permit entry. A separate deterministic
:func:`authorize_entry` call re-checks the final safety conditions and emits
the permission. The permission is bound to the current task, target, bay, slot,
approach node and the exact observation image hashes; it is never derived from
raw model text and it never moves the vehicle.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.nav.binding_recovery import (
    ACCEPTANCE_ACCEPTED,
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    REASON_UNRESOLVED_OCCUPIED,
    assess_evidence_acceptance,
)
from vln.nav.image_quality import IMAGE_QUALITY_PASS

__all__ = [
    "AUTONOMOUS_PARKING_SKILL",
    "AutonomousParkingStage",
    "REQUEST_PENDING",
    "REQUEST_SKIPPED",
    "REQUEST_FAILED",
    "REQUEST_SUCCESS",
    "EVIDENCE_VALID_VACANT",
    "EVIDENCE_VALID_OCCUPIED",
    "EVIDENCE_INVALID",
    "EVIDENCE_UNKNOWN",
    "MIN_VERIFICATION_OBSERVATIONS",
    "VALID_EVIDENCE_STATUSES",
    "EntryAuthorizationError",
    "ApproachState",
    "VerificationObservation",
    "TargetVerificationResult",
    "EntryAuthorization",
    "approach_state_from_result",
    "observations_still_needed",
    "verify_target",
    "verification_continuation_decision",
    "authorize_entry",
    "post_alignment_reobservation_reasons",
    "reobservation_frame_evidence",
    "refusal_authorization",
    "authorization_is_usable",
    "require_entry_authorization",
    "entry_authorization_from_metadata",
]


AUTONOMOUS_PARKING_SKILL = "vln.parking.autonomous"
REQUEST_PENDING = "PENDING"
REQUEST_SKIPPED = "SKIPPED"
REQUEST_FAILED = "REQUEST_FAILED"
REQUEST_SUCCESS = "SUCCESS"
_REQUEST_STATES = frozenset(
    {REQUEST_PENDING, REQUEST_SKIPPED, REQUEST_FAILED, REQUEST_SUCCESS}
)

EVIDENCE_VALID_VACANT = "VALID_VACANT"
EVIDENCE_VALID_OCCUPIED = "VALID_OCCUPIED"
EVIDENCE_INVALID = "INVALID"
EVIDENCE_UNKNOWN = "UNKNOWN"
_EVIDENCE_STATES = frozenset(
    {
        EVIDENCE_VALID_VACANT,
        EVIDENCE_VALID_OCCUPIED,
        EVIDENCE_INVALID,
        EVIDENCE_UNKNOWN,
    }
)

_OCCUPANCIES = frozenset({"vacant", "occupied", "unknown"})
_DECISIONS = frozenset({"ENTRY_AUTHORIZED", "UNVERIFIED", "REJECTED", "SAFE_STOP"})
_MIN_OCCUPIED_INTRUSION_RATIO = 0.10
_MIN_FRAME_RATIO = 0.999

#: The existing two-view rule. Only independent VALID observations count;
#: skipped views and INVALID evidence never reduce this requirement.
MIN_VERIFICATION_OBSERVATIONS = 2
VALID_EVIDENCE_STATUSES = frozenset(
    {EVIDENCE_VALID_VACANT, EVIDENCE_VALID_OCCUPIED}
)


class AutonomousParkingStage:
    """Explicit stage values; only APPROACH_COMPLETED starts verification."""

    APPROACH_COMPLETED = "APPROACH_COMPLETED"
    VERIFYING_TARGET = "VERIFYING_TARGET"
    TARGET_CONFIRMED = "TARGET_CONFIRMED"
    ENTRY_AUTHORIZED = "ENTRY_AUTHORIZED"
    UNVERIFIED = "UNVERIFIED"
    REJECTED = "REJECTED"
    SAFE_STOP = "SAFE_STOP"

    ALL = frozenset(
        {
            APPROACH_COMPLETED,
            VERIFYING_TARGET,
            TARGET_CONFIRMED,
            ENTRY_AUTHORIZED,
            UNVERIFIED,
            REJECTED,
            SAFE_STOP,
        }
    )


class EntryAuthorizationError(RuntimeError):
    """An entry permission is absent, for another task, or no longer current."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or value.strip() == "":
        raise ValueError(f"{name} must be a non-blank str")
    return value


@dataclass(frozen=True)
class ApproachState:
    """The already-completed CAP-07B-01 approach identity and real pose."""

    task_id: str
    target_id: str
    bay_id: str
    slot_node_id: str
    approach_node_id: str
    stage: str = AutonomousParkingStage.APPROACH_COMPLETED
    pose: Mapping[str, float] = field(default_factory=dict)
    speed_mps: float = 0.0
    source: str = "cap07b-01"
    binding_status: str = "bound"

    def __post_init__(self) -> None:
        for name in (
            "task_id",
            "target_id",
            "bay_id",
            "slot_node_id",
            "approach_node_id",
        ):
            _nonblank(getattr(self, name), name)
        if self.stage != AutonomousParkingStage.APPROACH_COMPLETED:
            raise ValueError("approach state must be APPROACH_COMPLETED")
        if self.binding_status != "bound":
            raise ValueError("approach state requires a bound target")
        if type(self.speed_mps) not in (int, float):
            raise ValueError("speed_mps must be a number")
        if self.speed_mps < 0:
            raise ValueError("speed_mps must be non-negative")
        if not isinstance(self.pose, Mapping):
            raise ValueError("pose must be a mapping")

    def matches_binding(self, binding: object) -> bool:
        return (
            getattr(binding, "status", None) == "bound"
            and getattr(binding, "bay_id", None) == self.bay_id
            and getattr(binding, "slot_node_id", None) == self.slot_node_id
        )

    def to_metadata(self) -> dict:
        return {
            "skill": AUTONOMOUS_PARKING_SKILL,
            "stage": self.stage,
            "task_id": self.task_id,
            "target_id": self.target_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "pose": dict(self.pose),
            "speed_mps": round(float(self.speed_mps), 3),
            "source": self.source,
            "binding_status": self.binding_status,
        }


@dataclass(frozen=True)
class VerificationObservation:
    """One fresh close-range observation with explicit request/evidence state."""

    observation_id: str
    entity_bay_id: str
    image_path: str
    image_sha256: str
    raw_image_path: str
    raw_image_sha256: str
    frame_id: int
    captured_at: str
    pose: Mapping[str, float]
    camera: Mapping[str, float]
    view_signature: str
    model_request_id: str
    server_response_id: Optional[str]
    model_text: str
    occupancy: str
    boundary_clear: bool
    occluded: bool
    evidence_sufficient: bool
    identity_verified: bool
    identity_mismatch: bool
    parse_ok: bool
    request_ok: bool
    reasons: tuple[str, ...] = ()
    model_metadata: Mapping[str, object] = field(default_factory=dict)
    view_name: str = ""
    selected_label: str = ""
    request_status: str = ""
    request_attempted: bool = True
    model_called: bool = True
    skip_reason: str = ""
    all_corners_in_frame: bool = True
    in_frame_ratio: float = 1.0
    edge_clip_px: tuple[float, ...] = ()
    image_quality_status: str = IMAGE_QUALITY_PASS
    image_quality_reasons: tuple[str, ...] = ()
    target_visibility: str = ""
    occlusion_verified: bool = False
    occluder_unknown: bool = False
    critical_occluded_ratio: Optional[float] = None
    boundary_occluded_ratio: Optional[float] = None
    surface_occluded_ratio: Optional[float] = None
    upper_occluded_ratio: Optional[float] = None
    occlusion_method: str = ""
    occlusion_notes: tuple[str, ...] = ()
    target_intrusion_ratio: float = 0.0
    visual_overlap_2d_ratio: float = 0.0
    intrusion_actor_ids: tuple[int, ...] = ()
    evidence_status: str = ""
    evidence_reasons: tuple[str, ...] = ()
    occlusion_metrics: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        for name in (
            "observation_id",
            "entity_bay_id",
            "image_path",
            "image_sha256",
            "raw_image_path",
            "raw_image_sha256",
            "view_signature",
            "model_request_id",
        ):
            _nonblank(getattr(self, name), name)
        if type(self.frame_id) is not int or self.frame_id < 0:
            raise ValueError("frame_id must be a non-negative int")
        _nonblank(self.captured_at, "captured_at")
        if self.occupancy not in _OCCUPANCIES:
            raise ValueError(f"unknown occupancy {self.occupancy!r}")
        for name in (
            "boundary_clear",
            "occluded",
            "evidence_sufficient",
            "identity_verified",
            "identity_mismatch",
            "parse_ok",
            "request_ok",
            "request_attempted",
            "model_called",
            "all_corners_in_frame",
            "occlusion_verified",
            "occluder_unknown",
        ):
            if type(getattr(self, name)) is not bool:
                raise ValueError(f"{name} must be a bool")
        if self.server_response_id is not None and type(self.server_response_id) is not str:
            raise ValueError("server_response_id must be a str or None")
        if type(self.model_text) is not str:
            raise ValueError("model_text must be a str")
        if not math.isfinite(self.in_frame_ratio) or not 0.0 <= self.in_frame_ratio <= 1.0:
            raise ValueError("in_frame_ratio must be in [0, 1]")
        for value, name in (
            (self.target_intrusion_ratio, "target_intrusion_ratio"),
            (self.visual_overlap_2d_ratio, "visual_overlap_2d_ratio"),
        ):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be non-negative and finite")
        for value, name in (
            (self.critical_occluded_ratio, "critical_occluded_ratio"),
            (self.boundary_occluded_ratio, "boundary_occluded_ratio"),
            (self.surface_occluded_ratio, "surface_occluded_ratio"),
            (self.upper_occluded_ratio, "upper_occluded_ratio"),
        ):
            if value is None:
                continue
            if not math.isfinite(value) or not 0.0 <= value <= 1.0:
                raise ValueError(f"{name} must be in [0, 1]")
        if self.occlusion_verified and self.critical_occluded_ratio is None:
            raise ValueError(
                "occlusion_verified requires critical_occluded_ratio"
            )
        if any(type(value) is not int for value in self.intrusion_actor_ids):
            raise ValueError("intrusion_actor_ids must contain ints")
        status = self.request_status or self._derived_request_status()
        if status not in _REQUEST_STATES:
            raise ValueError(f"unknown request_status {status!r}")
        evidence_status, visibility, evidence_reasons = self._derive_evidence(status)
        object.__setattr__(self, "request_status", status)
        object.__setattr__(self, "evidence_status", evidence_status)
        object.__setattr__(self, "target_visibility", visibility)
        object.__setattr__(self, "evidence_reasons", evidence_reasons)
        object.__setattr__(
            self, "reasons", tuple(dict.fromkeys(self.reasons))
        )
        object.__setattr__(
            self,
            "image_quality_reasons",
            tuple(dict.fromkeys(self.image_quality_reasons)),
        )
        object.__setattr__(
            self, "occlusion_notes", tuple(dict.fromkeys(self.occlusion_notes))
        )

    def _derived_request_status(self) -> str:
        if not self.request_attempted or not self.model_called:
            return REQUEST_SKIPPED
        return REQUEST_SUCCESS if self.request_ok else REQUEST_FAILED

    def _derive_evidence(
        self, request_status: str
    ) -> tuple[str, str, tuple[str, ...]]:
        if request_status == REQUEST_SKIPPED:
            return (
                EVIDENCE_UNKNOWN,
                "",
                (self.skip_reason or "request_skipped",),
            )
        if request_status != REQUEST_SUCCESS:
            return (
                EVIDENCE_INVALID,
                "",
                (self.skip_reason or "request_failed",),
            )
        if not self.parse_ok:
            return EVIDENCE_INVALID, "", ("parse_failed",)

        reasons: list[str] = []
        hard_reasons: list[str] = []
        if not self.identity_verified:
            hard_reasons.append("identity_unverified")
        if not self.all_corners_in_frame or self.in_frame_ratio < _MIN_FRAME_RATIO:
            hard_reasons.append("target_not_fully_visible")
        if self.image_quality_status != IMAGE_QUALITY_PASS:
            hard_reasons.append("image_quality_failed")
        if self.occluded:
            hard_reasons.append("view_occluded")
        if not self.boundary_clear:
            hard_reasons.append("boundary_unclear")
        if not self.evidence_sufficient:
            hard_reasons.append("evidence_insufficient")
        reasons.extend(hard_reasons)

        identity_status = (
            IDENTITY_CONFIRMED if self.identity_verified else IDENTITY_UNKNOWN
        )
        acceptance = assess_evidence_acceptance(
            occupancy=self.occupancy,
            identity_status=identity_status,
            all_corners_in_frame=(
                self.all_corners_in_frame
                and self.in_frame_ratio >= _MIN_FRAME_RATIO
            ),
            image_quality_status=self.image_quality_status,
            image_quality_reasons=self.image_quality_reasons,
            intrusion_3d_ratio=self.target_intrusion_ratio,
            visual_overlap_2d_ratio=self.visual_overlap_2d_ratio,
            occluder_unknown=self.occluder_unknown,
            occlusion_verified=self.occlusion_verified,
            critical_occluded_ratio=self.critical_occluded_ratio,
            boundary_occluded_ratio=self.boundary_occluded_ratio,
            surface_occluded_ratio=self.surface_occluded_ratio,
            upper_occluded_ratio=self.upper_occluded_ratio,
            occlusion_method=self.occlusion_method,
        )
        if self.occupancy == "unknown":
            reasons.extend(acceptance.exclusion_reasons)
            reasons.append("occupancy_unverified")
            return (
                EVIDENCE_UNKNOWN,
                acceptance.target_visibility,
                tuple(dict.fromkeys(reasons)),
            )
        if hard_reasons or acceptance.acceptance_status != ACCEPTANCE_ACCEPTED:
            if REASON_UNRESOLVED_OCCUPIED in acceptance.exclusion_reasons:
                reasons.append("occupied_without_spatial_intrusion")
            reasons.extend(
                code
                for code in acceptance.exclusion_reasons
                if code != REASON_UNRESOLVED_OCCUPIED
            )
            return (
                EVIDENCE_INVALID,
                acceptance.target_visibility,
                tuple(dict.fromkeys(reasons)),
            )
        if self.occupancy == "vacant":
            return EVIDENCE_VALID_VACANT, acceptance.target_visibility, ()
        if self.occupancy == "occupied":
            if (
                self.occlusion_verified
                and self.target_intrusion_ratio < _MIN_OCCUPIED_INTRUSION_RATIO
            ):
                reasons.append("occupied_without_spatial_intrusion")
                return (
                    EVIDENCE_INVALID,
                    acceptance.target_visibility,
                    tuple(dict.fromkeys(reasons)),
                )
            return EVIDENCE_VALID_OCCUPIED, acceptance.target_visibility, ()
        reasons.append("occupancy_unverified")
        return (
            EVIDENCE_UNKNOWN,
            acceptance.target_visibility,
            tuple(dict.fromkeys(reasons)),
        )

    @property
    def valid(self) -> bool:
        return self.evidence_status in {
            EVIDENCE_VALID_VACANT,
            EVIDENCE_VALID_OCCUPIED,
        }

    def to_metadata(self) -> dict:
        return {
            "observation_id": self.observation_id,
            "view_name": self.view_name,
            "entity_bay_id": self.entity_bay_id,
            "image_path": self.image_path,
            "image_sha256": self.image_sha256,
            "raw_image_path": self.raw_image_path,
            "raw_image_sha256": self.raw_image_sha256,
            "frame_id": self.frame_id,
            "captured_at": self.captured_at,
            "pose": dict(self.pose),
            "camera": dict(self.camera),
            "view_signature": self.view_signature,
            "model_request_id": self.model_request_id,
            "server_response_id": self.server_response_id,
            "model_text": self.model_text,
            "selected_label": self.selected_label,
            "request_status": self.request_status,
            "request_attempted": self.request_attempted,
            "model_called": self.model_called,
            "skip_reason": self.skip_reason,
            "request_ok": self.request_ok,
            "parse_ok": self.parse_ok,
            "occupancy": self.occupancy,
            "boundary_clear": self.boundary_clear,
            "occluded": self.occluded,
            "evidence_sufficient": self.evidence_sufficient,
            "identity_verified": self.identity_verified,
            "identity_mismatch": self.identity_mismatch,
            "all_corners_in_frame": self.all_corners_in_frame,
            "in_frame_ratio": round(self.in_frame_ratio, 6),
            "edge_clip_px": [
                round(value, 3) if math.isfinite(value) else None
                for value in self.edge_clip_px
            ],
            "image_quality_status": self.image_quality_status,
            "image_quality_reasons": list(self.image_quality_reasons),
            "target_visibility": self.target_visibility,
            "evidence_status": self.evidence_status,
            "evidence_reasons": list(self.evidence_reasons),
            "occlusion_verified": self.occlusion_verified,
            "occluder_unknown": self.occluder_unknown,
            "critical_occluded_ratio": self.critical_occluded_ratio,
            "boundary_occluded_ratio": self.boundary_occluded_ratio,
            "surface_occluded_ratio": self.surface_occluded_ratio,
            "upper_occluded_ratio": self.upper_occluded_ratio,
            "occlusion_method": self.occlusion_method,
            "occlusion_notes": list(self.occlusion_notes),
            "target_intrusion_ratio": round(self.target_intrusion_ratio, 6),
            "visual_overlap_2d_ratio": round(self.visual_overlap_2d_ratio, 6),
            "intrusion_actor_ids": list(self.intrusion_actor_ids),
            "reasons": list(self.reasons),
            "model_metadata": dict(self.model_metadata),
            "occlusion_metrics": dict(self.occlusion_metrics),
        }


@dataclass(frozen=True)
class TargetVerificationResult:
    """The deterministic result of comparing all close-range observations."""

    stage: str
    task_id: str
    target_id: str
    bay_id: str
    slot_node_id: str
    approach_node_id: str
    observation_ids: tuple[str, ...]
    observation_image_hashes: tuple[str, ...]
    identity_verified: bool
    occupancy_verified: bool
    evidence_sufficient: bool
    target_confirmed: bool
    reasons: tuple[str, ...]
    stage_history: tuple[str, ...]
    conflict: bool = False
    evidence_summary: tuple[Mapping[str, object], ...] = ()

    def __post_init__(self) -> None:
        if self.stage not in (
            AutonomousParkingStage.TARGET_CONFIRMED,
            AutonomousParkingStage.UNVERIFIED,
            AutonomousParkingStage.REJECTED,
            AutonomousParkingStage.SAFE_STOP,
        ):
            raise ValueError(f"unexpected verification stage {self.stage!r}")
        for name in (
            "task_id",
            "target_id",
            "bay_id",
            "slot_node_id",
            "approach_node_id",
        ):
            _nonblank(getattr(self, name), name)
        if type(self.conflict) is not bool:
            raise ValueError("conflict must be a bool")
        if self.conflict and self.stage == AutonomousParkingStage.TARGET_CONFIRMED:
            raise ValueError("TARGET_CONFIRMED cannot carry an evidence conflict")
        if self.stage == AutonomousParkingStage.TARGET_CONFIRMED:
            if not self.target_confirmed:
                raise ValueError("TARGET_CONFIRMED must set target_confirmed")
            if self.reasons:
                raise ValueError("TARGET_CONFIRMED cannot carry failure reasons")
        elif self.target_confirmed:
            raise ValueError("target_confirmed is only true for TARGET_CONFIRMED")
        if not self.target_confirmed and not self.reasons:
            raise ValueError("a non-confirmed result must carry at least one reason")

    @property
    def entry_ready(self) -> bool:
        return self.stage == AutonomousParkingStage.TARGET_CONFIRMED

    def to_metadata(self) -> dict:
        return {
            "skill": AUTONOMOUS_PARKING_SKILL,
            "stage": self.stage,
            "task_id": self.task_id,
            "target_id": self.target_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "observation_ids": list(self.observation_ids),
            "observation_image_hashes": list(self.observation_image_hashes),
            "identity_verified": self.identity_verified,
            "occupancy_verified": self.occupancy_verified,
            "evidence_sufficient": self.evidence_sufficient,
            "target_confirmed": self.target_confirmed,
            "conflict": self.conflict,
            "reasons": list(self.reasons),
            "stage_history": list(self.stage_history),
            "evidence_summary": [dict(item) for item in self.evidence_summary],
        }


@dataclass(frozen=True)
class EntryAuthorization:
    """The permission artifact (or an explicit refusal artifact)."""

    authorization_id: str
    task_id: str
    target_id: str
    bay_id: str
    slot_node_id: str
    approach_node_id: str
    verification_status: str
    target_confirmed: bool
    observation_ids: tuple[str, ...]
    observation_image_hashes: tuple[str, ...]
    identity_verified: bool
    occupancy_verified: bool
    evidence_sufficient: bool
    decision: str
    reason: str
    created_at: str
    stage_history: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.verification_status not in _DECISIONS:
            raise ValueError(
                f"unknown verification status {self.verification_status!r}"
            )
        if self.decision not in _DECISIONS:
            raise ValueError(f"unknown decision {self.decision!r}")
        if self.verification_status != self.decision:
            raise ValueError("verification_status and decision must agree")
        for name in (
            "authorization_id",
            "task_id",
            "target_id",
            "bay_id",
            "slot_node_id",
            "approach_node_id",
            "created_at",
        ):
            _nonblank(getattr(self, name), name)
        if len(self.observation_ids) != len(self.observation_image_hashes):
            raise ValueError("observation ids and image hashes must have equal length")
        if self.decision == "ENTRY_AUTHORIZED":
            if not self.target_confirmed:
                raise ValueError("ENTRY_AUTHORIZED requires target_confirmed")
            if len(self.observation_ids) < 2:
                raise ValueError("ENTRY_AUTHORIZED requires at least two observations")
            if len(set(self.observation_image_hashes)) < 2:
                raise ValueError(
                    "ENTRY_AUTHORIZED requires two distinct observation images"
                )
            if not (
                self.identity_verified
                and self.occupancy_verified
                and self.evidence_sufficient
            ):
                raise ValueError(
                    "ENTRY_AUTHORIZED requires identity, occupancy and evidence"
                )

    @property
    def permits_entry(self) -> bool:
        return self.decision == "ENTRY_AUTHORIZED"

    @property
    def executes_motion(self) -> bool:
        """The permission is a decision artifact; it never drives a vehicle."""

        return False

    def is_usable_by(
        self,
        *,
        task_id: str,
        target_id: str,
        bay_id: str,
        slot_node_id: str,
        approach_node_id: str,
    ) -> bool:
        return (
            self.permits_entry
            and self.task_id == task_id
            and self.target_id == target_id
            and self.bay_id == bay_id
            and self.slot_node_id == slot_node_id
            and self.approach_node_id == approach_node_id
        )

    def is_current(
        self,
        *,
        binding_status: str,
        approach_stage: str,
        observation_image_hashes: Sequence[str],
    ) -> bool:
        """False when the bound identity, stage or evidence has changed."""

        if not self.permits_entry:
            return False
        if binding_status != "bound":
            return False
        if approach_stage != AutonomousParkingStage.APPROACH_COMPLETED:
            return False
        current = [hash_value for hash_value in observation_image_hashes]
        return set(current) == set(self.observation_image_hashes)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.parking.entry_authorization.v1",
            "skill": AUTONOMOUS_PARKING_SKILL,
            "authorization_id": self.authorization_id,
            "task_id": self.task_id,
            "target_id": self.target_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "verification_status": self.verification_status,
            "target_confirmed": self.target_confirmed,
            "observation_ids": list(self.observation_ids),
            "observation_image_hashes": list(self.observation_image_hashes),
            "identity_verified": self.identity_verified,
            "occupancy_verified": self.occupancy_verified,
            "evidence_sufficient": self.evidence_sufficient,
            "decision": self.decision,
            "reason": self.reason,
            "created_at": self.created_at,
            "stage_history": list(self.stage_history),
            "permits_entry": self.permits_entry,
            "executes_motion": False,
        }


def approach_state_from_result(result: Mapping[str, object]) -> ApproachState:
    """Recover ``APPROACH_COMPLETED`` from a verified CAP-07B-01 result."""

    if not isinstance(result, Mapping):
        raise ValueError("approach result must be a JSON object")
    if result.get("status") != "PASS":
        raise ValueError("approach result is not PASS")
    if result.get("task_status") != "goal_reached":
        raise ValueError("approach result did not reach the goal")
    verdict = result.get("target_approach_verdict")
    if not isinstance(verdict, Mapping) or verdict.get("ok") is not True:
        raise ValueError("approach target verdict is not ok")
    meta = result.get("meta")
    if not isinstance(meta, Mapping):
        raise ValueError("approach result has no meta")
    binding = meta.get("target_binding")
    approach = meta.get("target_approach")
    final_state = result.get("final_state")
    if not isinstance(binding, Mapping) or binding.get("status") != "bound":
        raise ValueError("approach binding is not bound")
    if not isinstance(approach, Mapping) or not approach.get("enabled"):
        raise ValueError("approach metadata is not enabled")
    if not isinstance(final_state, Mapping):
        raise ValueError("approach result has no final_state")
    identity = {
        "task_id": approach.get("task_id"),
        "target_id": approach.get("target_id"),
        "bay_id": approach.get("bay_id"),
        "slot_node_id": approach.get("slot_node_id"),
        "approach_node_id": approach.get("approach_node_id"),
    }
    if identity["bay_id"] != binding.get("bay_id"):
        raise ValueError("approach bay does not match the binding")
    if identity["slot_node_id"] != binding.get("slot_node_id"):
        raise ValueError("approach slot does not match the binding")
    pose = {
        "x": final_state.get("x"),
        "y": final_state.get("y"),
        "z": final_state.get("z"),
        "yaw": final_state.get("yaw"),
    }
    return ApproachState(
        **identity,
        pose=pose,
        speed_mps=float(final_state.get("speed", 0.0)),
        source="cap07b-01",
        binding_status="bound",
    )


def _observation_summary(item: VerificationObservation) -> dict:
    return {
        "observation_id": item.observation_id,
        "view": item.view_name,
        "frame_id": item.frame_id,
        "image_sha256": item.image_sha256,
        "request_status": item.request_status,
        "model_called": item.model_called,
        "skip_reason": item.skip_reason,
        "evidence_status": item.evidence_status,
        "occupancy": item.occupancy,
        "selected_label": item.selected_label,
        "target_visibility": item.target_visibility,
        "image_quality_status": item.image_quality_status,
        "occlusion_verified": item.occlusion_verified,
        "critical_occluded_ratio": item.critical_occluded_ratio,
        "target_intrusion_ratio": round(item.target_intrusion_ratio, 6),
        "reasons": list(item.evidence_reasons),
    }


def _angle_delta(first: float, second: float) -> float:
    return abs((first - second + 180.0) % 360.0 - 180.0)


def _camera_values(item: VerificationObservation) -> Optional[tuple[float, ...]]:
    try:
        return (
            float(item.camera["x"]),
            float(item.camera["y"]),
            float(item.camera["z"]),
            float(item.camera["yaw"]),
            float(item.camera.get("pitch", 0.0)),
        )
    except (KeyError, TypeError, ValueError):
        return None


def _views_are_independent(
    first: VerificationObservation, second: VerificationObservation
) -> bool:
    if first.frame_id == second.frame_id:
        return False
    if first.image_sha256 == second.image_sha256:
        return False
    if first.view_signature == second.view_signature:
        return False
    first_camera = _camera_values(first)
    second_camera = _camera_values(second)
    if first_camera is None or second_camera is None:
        return True
    distance = math.sqrt(
        sum((a - b) ** 2 for a, b in zip(first_camera[:3], second_camera[:3]))
    )
    return not (
        distance <= 0.5
        and _angle_delta(first_camera[3], second_camera[3]) <= 8.0
        and abs(first_camera[4] - second_camera[4]) <= 8.0
    )


def _verification(
    approach: ApproachState,
    stage: str,
    observations: Sequence[VerificationObservation],
    reasons: Sequence[str],
    *,
    identity_verified: bool,
    occupancy_verified: bool,
    evidence_sufficient: bool,
    conflict: bool = False,
) -> TargetVerificationResult:
    confirmed = stage == AutonomousParkingStage.TARGET_CONFIRMED
    history = [
        AutonomousParkingStage.APPROACH_COMPLETED,
        AutonomousParkingStage.VERIFYING_TARGET,
        stage,
    ]
    return TargetVerificationResult(
        stage=stage,
        task_id=approach.task_id,
        target_id=approach.target_id,
        bay_id=approach.bay_id,
        slot_node_id=approach.slot_node_id,
        approach_node_id=approach.approach_node_id,
        observation_ids=tuple(item.observation_id for item in observations),
        observation_image_hashes=tuple(item.image_sha256 for item in observations),
        identity_verified=identity_verified,
        occupancy_verified=occupancy_verified,
        evidence_sufficient=evidence_sufficient,
        target_confirmed=confirmed,
        reasons=tuple(dict.fromkeys(reasons)),
        stage_history=tuple(history),
        conflict=conflict,
        evidence_summary=tuple(
            _observation_summary(item) for item in observations
        ),
    )


def observations_still_needed(
    observations: Sequence[VerificationObservation],
) -> int:
    """How many more valid observations the two-view rule still requires.

    Skipped views, failed model calls and INVALID evidence are not
    observations of the target state and must not satisfy the rule. The
    verification recovery loop uses this to decide what the next capture must
    supply; it never lowers the requirement itself.
    """

    valid = sum(
        1
        for item in observations
        if item.evidence_status in VALID_EVIDENCE_STATUSES
    )
    return max(0, MIN_VERIFICATION_OBSERVATIONS - valid)


def verify_target(
    approach: ApproachState,
    observations: Sequence[VerificationObservation],
    *,
    binding: object,
    stopped: bool,
    collision_count: int = 0,
    extra_reasons: Sequence[str] = (),
) -> TargetVerificationResult:
    """Apply deterministic, evidence-consistent two-view verification rules."""

    if not isinstance(approach, ApproachState):
        raise TypeError("approach must be an ApproachState")
    if type(stopped) is not bool:
        raise ValueError("stopped must be a bool")
    if type(collision_count) is not int or collision_count < 0:
        raise ValueError("collision_count must be a non-negative int")
    obs = tuple(observations)
    if any(not isinstance(item, VerificationObservation) for item in obs):
        raise TypeError("observations must contain VerificationObservation")
    pre_reasons = tuple(str(reason) for reason in extra_reasons if str(reason))

    if approach.stage != AutonomousParkingStage.APPROACH_COMPLETED:
        return _verification(
            approach,
            AutonomousParkingStage.SAFE_STOP,
            obs,
            ["approach_not_completed"],
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
        )
    if not approach.matches_binding(binding):
        return _verification(
            approach,
            AutonomousParkingStage.REJECTED,
            obs,
            ["binding_identity_mismatch"],
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
        )
    if not stopped or approach.speed_mps >= 0.25 or collision_count:
        reasons = []
        if not stopped or approach.speed_mps >= 0.25:
            reasons.append("vehicle_not_stopped")
        if collision_count:
            reasons.append(f"collision_count={collision_count}")
        return _verification(
            approach,
            AutonomousParkingStage.SAFE_STOP,
            obs,
            reasons,
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
        )
    if len(obs) < MIN_VERIFICATION_OBSERVATIONS:
        return _verification(
            approach,
            AutonomousParkingStage.UNVERIFIED,
            obs,
            [*pre_reasons, "fewer_than_two_observations"],
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
        )

    for item in obs:
        if item.entity_bay_id != approach.bay_id:
            return _verification(
                approach,
                AutonomousParkingStage.REJECTED,
                obs,
                [f"observation_entity_mismatch:{item.observation_id}"],
                identity_verified=False,
                occupancy_verified=False,
                evidence_sufficient=False,
            )
        if item.identity_mismatch:
            return _verification(
                approach,
                AutonomousParkingStage.REJECTED,
                obs,
                [f"identity_mismatch:{item.observation_id}"],
                identity_verified=False,
                occupancy_verified=False,
                evidence_sufficient=False,
            )

    valid_vacant = tuple(
        item for item in obs if item.evidence_status == EVIDENCE_VALID_VACANT
    )
    valid_occupied = tuple(
        item for item in obs if item.evidence_status == EVIDENCE_VALID_OCCUPIED
    )

    if valid_occupied and valid_vacant:
        occupied_ids = ",".join(item.observation_id for item in valid_occupied)
        vacant_ids = ",".join(item.observation_id for item in valid_vacant)
        return _verification(
            approach,
            AutonomousParkingStage.UNVERIFIED,
            obs,
            [
                *pre_reasons,
                f"occupancy_conflict:occupied={occupied_ids}:vacant={vacant_ids}",
            ],
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
            conflict=True,
        )
    if valid_occupied:
        return _verification(
            approach,
            AutonomousParkingStage.REJECTED,
            obs,
            [
                *pre_reasons,
                "target_occupied:"
                + ",".join(item.observation_id for item in valid_occupied),
            ],
            identity_verified=False,
            occupancy_verified=False,
            evidence_sufficient=False,
        )

    reasons: list[str] = list(pre_reasons)
    invalid_occupied_present = False
    for item in obs:
        if item.evidence_status == EVIDENCE_VALID_VACANT:
            continue
        if item.request_status == REQUEST_SKIPPED:
            if item.skip_reason == "target_not_fully_visible":
                reasons.append(f"view_not_fully_visible:{item.observation_id}")
            elif item.skip_reason:
                reasons.append(
                    f"view_skipped:{item.observation_id}:{item.skip_reason}"
                )
            else:
                reasons.append(f"view_skipped:{item.observation_id}")
            continue
        if item.request_status != REQUEST_SUCCESS:
            reasons.append(f"model_request_failed:{item.observation_id}")
            continue
        if not item.parse_ok:
            reasons.append(f"observation_unparseable:{item.observation_id}")
            continue
        if item.occupancy == "occupied":
            invalid_occupied_present = True
            reasons.append(f"invalid_occupied_evidence:{item.observation_id}")
        elif item.occupancy == "unknown":
            reasons.append(f"occupancy_unverified:{item.observation_id}")
        for reason in item.evidence_reasons:
            reasons.append(f"{reason}:{item.observation_id}")

    if len(valid_vacant) >= 2:
        if len({item.image_sha256 for item in valid_vacant}) != len(valid_vacant):
            return _verification(
                approach,
                AutonomousParkingStage.UNVERIFIED,
                obs,
                [*reasons, "duplicate_observation_image"],
                identity_verified=False,
                occupancy_verified=False,
                evidence_sufficient=False,
            )
        for index, first in enumerate(valid_vacant):
            for second in valid_vacant[index + 1 :]:
                if not _views_are_independent(first, second):
                    return _verification(
                        approach,
                        AutonomousParkingStage.UNVERIFIED,
                        obs,
                        [*reasons, "no_independent_view_difference"],
                        identity_verified=False,
                        occupancy_verified=False,
                        evidence_sufficient=False,
                    )
        if invalid_occupied_present:
            return _verification(
                approach,
                AutonomousParkingStage.UNVERIFIED,
                obs,
                [*reasons, "unresolved_occupied_signal"],
                identity_verified=False,
                occupancy_verified=False,
                evidence_sufficient=False,
            )
        return _verification(
            approach,
            AutonomousParkingStage.TARGET_CONFIRMED,
            obs,
            (),
            identity_verified=True,
            occupancy_verified=True,
            evidence_sufficient=True,
        )

    reasons.append("insufficient_valid_vacant_views")
    return _verification(
        approach,
        AutonomousParkingStage.UNVERIFIED,
        obs,
        reasons,
        identity_verified=False,
        occupancy_verified=False,
        evidence_sufficient=False,
    )


def verification_continuation_decision(
    verification: TargetVerificationResult,
    actions: Sequence[Mapping[str, Any]],
) -> tuple[bool, str]:
    """Whether a verification attempt may authorize continuation.

    The authoritative aggregate is ``TargetVerificationResult``. A model
    action on an invalid/occluded view (for example
    ``continue_session=false`` because that single view was occluded) does not
    veto a confirmed aggregate built from enough independent valid views. A
    genuine safety/identity contradiction, an explicit action safe-stop, or an
    aggregate that is not a confirmed two-view verdict still stops.
    """

    if not isinstance(verification, TargetVerificationResult):
        raise TypeError("verification must be a TargetVerificationResult")
    for action in actions:
        if not isinstance(action, Mapping):
            raise TypeError("actions must contain mappings")
        if action.get("safe_stop") is True:
            return False, "action_safe_stop"

    if verification.stage != AutonomousParkingStage.TARGET_CONFIRMED:
        if verification.conflict:
            return False, "aggregate_conflict"
        return False, f"aggregate_{verification.stage}"

    if verification.conflict:
        return False, "aggregate_conflict"
    if not (
        verification.target_confirmed
        and verification.evidence_sufficient
        and verification.identity_verified
        and verification.occupancy_verified
    ):
        return False, "aggregate_not_authoritative"

    for action in actions:
        checks = action.get("checks")
        checks = checks if isinstance(checks, Mapping) else {}
        # An invalid/occluded view is not positive evidence and must not veto.
        # A *valid* action whose own checks contradict the aggregate is a
        # genuine conflict and still stops.
        if action.get("valid") is True and any(
            checks.get(name) is False
            for name in (
                "bay_identity_matches",
                "occupancy_vacant",
                "boundary_clear",
                "not_occluded",
                "evidence_sufficient",
            )
        ):
            return False, "action_valid_checks_conflict"
    return True, "aggregate_target_confirmed"


def _authorization_id(
    *,
    task_id: str,
    target_id: str,
    bay_id: str,
    slot_node_id: str,
    approach_node_id: str,
    decision: str,
    observation_hashes: Sequence[str],
    created_at: str,
) -> str:
    payload = {
        "task_id": task_id,
        "target_id": target_id,
        "bay_id": bay_id,
        "slot_node_id": slot_node_id,
        "approach_node_id": approach_node_id,
        "decision": decision,
        "observation_image_hashes": list(observation_hashes),
        "created_at": created_at,
    }
    encoded = json.dumps(
        payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def authorize_entry(
    verification: TargetVerificationResult,
    *,
    stopped: bool,
    collision_count: int = 0,
    now: Optional[str] = None,
) -> EntryAuthorization:
    """Emit ENTRY_AUTHORIZED only after a confirmed, still-safe stop."""

    if not isinstance(verification, TargetVerificationResult):
        raise TypeError("verification must be a TargetVerificationResult")
    if type(stopped) is not bool:
        raise ValueError("stopped must be a bool")
    if type(collision_count) is not int or collision_count < 0:
        raise ValueError("collision_count must be a non-negative int")
    created_at = now or _utc_now()
    decision = verification.stage
    reason = (
        "two independent close-range observations confirm the bound target is "
        "vacant and the vehicle is stopped"
        if verification.stage == AutonomousParkingStage.TARGET_CONFIRMED
        else "; ".join(verification.reasons)
    )
    if verification.stage == AutonomousParkingStage.TARGET_CONFIRMED:
        if not stopped or collision_count:
            decision = AutonomousParkingStage.SAFE_STOP
            reason = (
                "vehicle_not_stopped"
                if not stopped
                else f"collision_count={collision_count}"
            )
        else:
            decision = AutonomousParkingStage.ENTRY_AUTHORIZED
    history = list(verification.stage_history)
    if decision not in history:
        history.append(decision)
    return EntryAuthorization(
        authorization_id=_authorization_id(
            task_id=verification.task_id,
            target_id=verification.target_id,
            bay_id=verification.bay_id,
            slot_node_id=verification.slot_node_id,
            approach_node_id=verification.approach_node_id,
            decision=decision,
            observation_hashes=verification.observation_image_hashes,
            created_at=created_at,
        ),
        task_id=verification.task_id,
        target_id=verification.target_id,
        bay_id=verification.bay_id,
        slot_node_id=verification.slot_node_id,
        approach_node_id=verification.approach_node_id,
        verification_status=decision,
        target_confirmed=verification.target_confirmed,
        observation_ids=verification.observation_ids,
        observation_image_hashes=verification.observation_image_hashes,
        identity_verified=verification.identity_verified,
        occupancy_verified=verification.occupancy_verified,
        evidence_sufficient=verification.evidence_sufficient,
        decision=decision,
        reason=reason,
        created_at=created_at,
        stage_history=tuple(history),
    )


def reobservation_frame_evidence(
    attempts: Sequence[Mapping[str, Any]],
) -> tuple[tuple[int, ...], tuple[str, ...]]:
    """Collect measured frames and observation ids from verification attempts.

    A verification attempt record keeps ``views`` as view-name strings; the
    measured frame, observation id and request status live in the paired
    ``requests`` records. Reading ``views`` as mappings crashed the mandatory
    post-Alignment reobservation after a successful TARGET_CONFIRMED verdict.
    """

    frames: list[int] = []
    observation_ids: list[str] = []
    for attempt in attempts or ():
        if not isinstance(attempt, Mapping):
            continue
        for request in attempt.get("requests") or ():
            if not isinstance(request, Mapping):
                continue
            frame_id = request.get("frame_id")
            if isinstance(frame_id, int) and not isinstance(frame_id, bool):
                if frame_id not in frames:
                    frames.append(frame_id)
            observation_id = request.get("observation_id")
            if isinstance(observation_id, str) and observation_id:
                observation_ids.append(observation_id)
    return tuple(frames), tuple(dict.fromkeys(observation_ids))


def post_alignment_reobservation_reasons(
    *,
    verification: Optional[TargetVerificationResult],
    frame_ids: Sequence[int],
    alignment_final_frame: Optional[int],
    bay_id: str,
    slot_node_id: str,
    authorization: Optional[EntryAuthorization] = None,
) -> tuple[str, ...]:
    """Fail-closed checks for the mandatory post-Alignment reobservation.

    The evidence frames must be newer than the Alignment final frame, the
    grounded target must match the bound target, and Entry must be authorized
    from the fresh verdict. Missing or stale evidence is never accepted.
    """

    reasons: list[str] = []
    if verification is None:
        reasons.append("post_alignment_verification_missing")
    else:
        if verification.stage != AutonomousParkingStage.TARGET_CONFIRMED:
            reasons.append(
                f"post_alignment_verification_stage:{verification.stage}"
            )
        if verification.conflict:
            reasons.append("post_alignment_occupancy_conflict")
        if verification.bay_id != bay_id or (
            verification.slot_node_id != slot_node_id
        ):
            reasons.append("post_alignment_target_identity_mismatch")
    frames = tuple(
        int(value)
        for value in frame_ids
        if isinstance(value, int) and not isinstance(value, bool)
    )
    if not frames:
        reasons.append("post_alignment_no_fresh_frame")
    elif alignment_final_frame is not None and any(
        frame_id <= int(alignment_final_frame) for frame_id in frames
    ):
        reasons.append(
            "post_alignment_frame_not_after_alignment:"
            f"{min(frames)}<={int(alignment_final_frame)}"
        )
    if authorization is None:
        reasons.append("post_alignment_entry_authorization_missing")
    elif authorization.decision != "ENTRY_AUTHORIZED":
        reasons.append(
            "post_alignment_entry_authorization:"
            f"{authorization.decision}"
        )
    return tuple(dict.fromkeys(reasons))


def refusal_authorization(
    approach: ApproachState,
    decision: str,
    reason: str,
    *,
    now: Optional[str] = None,
) -> EntryAuthorization:
    """Build an explicit refusal artifact for a setup/safety gate failure."""

    if decision not in (
        AutonomousParkingStage.UNVERIFIED,
        AutonomousParkingStage.REJECTED,
        AutonomousParkingStage.SAFE_STOP,
    ):
        raise ValueError("refusal decision must be UNVERIFIED/REJECTED/SAFE_STOP")
    verification = TargetVerificationResult(
        stage=decision,
        task_id=approach.task_id,
        target_id=approach.target_id,
        bay_id=approach.bay_id,
        slot_node_id=approach.slot_node_id,
        approach_node_id=approach.approach_node_id,
        observation_ids=(),
        observation_image_hashes=(),
        identity_verified=False,
        occupancy_verified=False,
        evidence_sufficient=False,
        target_confirmed=False,
        reasons=(reason,),
        stage_history=(
            AutonomousParkingStage.APPROACH_COMPLETED,
            AutonomousParkingStage.VERIFYING_TARGET,
            decision,
        ),
    )
    return authorize_entry(verification, stopped=True, collision_count=0, now=now)


def authorization_is_usable(
    authorization: EntryAuthorization,
    *,
    task_id: str,
    target_id: str,
    bay_id: str,
    slot_node_id: str,
    approach_node_id: str,
    binding_status: str,
    approach_stage: str,
    observation_image_hashes: Sequence[str],
) -> bool:
    """Check task/identity/evidence freshness before any future entry stage."""

    if not isinstance(authorization, EntryAuthorization):
        return False
    return authorization.is_usable_by(
        task_id=task_id,
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id=approach_node_id,
    ) and authorization.is_current(
        binding_status=binding_status,
        approach_stage=approach_stage,
        observation_image_hashes=observation_image_hashes,
    )


def require_entry_authorization(
    authorization: EntryAuthorization,
    *,
    task_id: str,
    target_id: str,
    bay_id: str,
    slot_node_id: str,
    approach_node_id: str,
    binding_status: str,
    approach_stage: str,
    observation_image_hashes: Sequence[str],
) -> None:
    """Raise unless the permission is authorized, for this target and current."""

    if not authorization_is_usable(
        authorization,
        task_id=task_id,
        target_id=target_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id=approach_node_id,
        binding_status=binding_status,
        approach_stage=approach_stage,
        observation_image_hashes=observation_image_hashes,
    ):
        raise EntryAuthorizationError(
            "entry authorization is absent, for another task/target, or no "
            "longer current"
        )


def entry_authorization_from_metadata(
    metadata: Mapping[str, object],
) -> EntryAuthorization:
    """Validate an on-disk CAP-07B-02 permission before consuming it.

    This is an additive reader: it does not change the historical artifact
    contract. Missing fields, wrong types, a refusal decision or an
    ``executes_motion`` flag are refused by the dataclass invariants instead of
    being repaired.
    """

    if not isinstance(metadata, Mapping):
        raise ValueError("entry authorization must be a JSON object")
    schema = metadata.get("schema")
    if schema not in (None, "vln.parking.entry_authorization.v1"):
        raise ValueError(f"unexpected entry authorization schema {schema!r}")
    observation_ids = metadata.get("observation_ids")
    hashes = metadata.get("observation_image_hashes")
    history = metadata.get("stage_history")
    if not isinstance(observation_ids, list):
        raise ValueError("observation_ids must be a list")
    if not isinstance(hashes, list):
        raise ValueError("observation_image_hashes must be a list")
    if not isinstance(history, list):
        raise ValueError("stage_history must be a list")
    if metadata.get("executes_motion") not in (None, False):
        raise ValueError("entry authorization claims to execute motion")
    return EntryAuthorization(
        authorization_id=metadata.get("authorization_id"),
        task_id=metadata.get("task_id"),
        target_id=metadata.get("target_id"),
        bay_id=metadata.get("bay_id"),
        slot_node_id=metadata.get("slot_node_id"),
        approach_node_id=metadata.get("approach_node_id"),
        verification_status=metadata.get("verification_status"),
        target_confirmed=metadata.get("target_confirmed"),
        observation_ids=tuple(observation_ids),
        observation_image_hashes=tuple(hashes),
        identity_verified=metadata.get("identity_verified"),
        occupancy_verified=metadata.get("occupancy_verified"),
        evidence_sufficient=metadata.get("evidence_sufficient"),
        decision=metadata.get("decision"),
        reason=metadata.get("reason", ""),
        created_at=metadata.get("created_at"),
        stage_history=tuple(history),
    )
