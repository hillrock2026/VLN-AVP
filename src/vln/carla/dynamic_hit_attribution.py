"""Ego-aware dynamic-actor evidence attribution for the CARLA occupancy capture.

CAP-15-06-03-06. The production occupancy capture uses ``world.cast_ray``,
which on CARLA 0.10 returns :class:`carla.LabelledPoint` values carrying only
``location`` and ``label`` (verified against the binding and the server-side
``URayTracer::CastRay``). A ray hit therefore has **no actor identity**, and the
old dynamic-actor rule could only ask "does a live actor's bounding box overlap
this cell square?". That conflates the ego (whose box necessarily overlaps its
own boundary cells) with a real third-party obstacle and with an unverifiable
hit.

The only CARLA 0.10 interface that exposes a *ray hit actor identity* is
``sensor.lidar.ray_cast_semantic``: every :class:`carla.SemanticLidarDetection`
carries ``object_idx``, which is the CARLA actor id for registered actors and
``0`` for the environment. This module runs semantic-lidar fans around each
dynamic actor: downward fans above the actor's long axis and side fans at two
vehicle-body heights. Every sampled point keeps the exact actor id. The side
fans give body-band coverage for the collision-box boundary cells that a
downward ray cannot reach (the mesh's side surface is inside the cell square).

Nothing here guesses an identity from a bounding box, a cell centre or a
footprint polygon. A hit whose actor id is missing, destroyed, unresolvable or
comes from an invalid rig is ``INVALID_HIT`` / ``UNATTRIBUTED_HIT`` and the
production status stays ``UNKNOWN`` (fail closed).

Only explicitly attributed evidence may change a cell:
``EGO_HIT_CONFIRMED`` lets the existing ego-exclusion semantics drop the ego
hit and keeps evaluating the other measured evidence; any non-ego, mixed,
unattributed or invalid hit keeps the cell ``UNKNOWN``.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "PROBE_SENSOR_TYPE",
    "ATTRIBUTION_NO_OVERLAP",
    "ATTRIBUTION_EGO_CONFIRMED",
    "ATTRIBUTION_NON_EGO_CONFIRMED",
    "ATTRIBUTION_MIXED",
    "ATTRIBUTION_UNATTRIBUTED",
    "ATTRIBUTION_INVALID",
    "ATTRIBUTION_NO_BODY_HIT",
    "ATTRIBUTION_STATIC_BODY_HIT",
    "CLASSIFICATIONS",
    "PROVENANCE_VALID",
    "PROVENANCE_INVALID",
    "STATE_NO_ACTOR_OVERLAP",
    "STATE_AABB_OVERLAP_CONFIRMED",
    "STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT",
    "STATE_SEMANTIC_EGO",
    "STATE_SEMANTIC_NON_EGO",
    "STATE_SEMANTIC_STATIC_BODY",
    "STATE_MIXED_IDENTITY",
    "STATE_UNATTRIBUTED_HIT",
    "STATE_INVALID_PROBE",
    "STATE_NO_USABLE_IDENTITY_EVIDENCE",
    "IDENTITY_EVIDENCE_STATES",
    "identity_evidence_state",
    "ActorBox",
    "ProbeHit",
    "ProbeRigEvidence",
    "ProbeFrameProvenance",
    "DynamicIdentityEvidence",
    "CellDynamicAttribution",
    "DynamicIdentityEvidenceSerializationError",
    "canonical_json_bytes",
    "verify_identity_evidence_digest",
    "classify_cell_dynamic_attribution",
    "SemanticLidarIdentityProbe",
]

PROBE_SENSOR_TYPE = "sensor.lidar.ray_cast_semantic"

ATTRIBUTION_NO_OVERLAP = "NO_DYNAMIC_OVERLAP"
ATTRIBUTION_EGO_CONFIRMED = "EGO_HIT_CONFIRMED"
ATTRIBUTION_NON_EGO_CONFIRMED = "NON_EGO_HIT_CONFIRMED"
ATTRIBUTION_MIXED = "MIXED_HITS"
ATTRIBUTION_UNATTRIBUTED = "UNATTRIBUTED_HIT"
ATTRIBUTION_INVALID = "INVALID_HIT"
ATTRIBUTION_NO_BODY_HIT = "NO_BODY_BAND_HIT"
ATTRIBUTION_STATIC_BODY_HIT = "STATIC_BODY_HIT_PRESENT"

CLASSIFICATIONS = (
    ATTRIBUTION_NO_OVERLAP,
    ATTRIBUTION_EGO_CONFIRMED,
    ATTRIBUTION_NON_EGO_CONFIRMED,
    ATTRIBUTION_MIXED,
    ATTRIBUTION_UNATTRIBUTED,
    ATTRIBUTION_INVALID,
    ATTRIBUTION_NO_BODY_HIT,
    ATTRIBUTION_STATIC_BODY_HIT,
)

#: Hit validity after resolving ``object_idx`` against the live world.
HIT_VALID_ACTOR = "VALID_ACTOR"
HIT_ENVIRONMENT = "ENVIRONMENT"
HIT_INVALID = "INVALID"

#: Capture-frame provenance status of one identity-probe evidence object.
PROVENANCE_VALID = "VALID"
PROVENANCE_INVALID = "INVALID"

#: Structured actor-to-cell evidence states. AABB overlap and semantic ray-hit
#: attribution are deliberately separate states and never conflated.
STATE_NO_ACTOR_OVERLAP = "NO_ACTOR_OVERLAP"
STATE_AABB_OVERLAP_CONFIRMED = "ACTOR_AABB_OVERLAP_CONFIRMED"
STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT = (
    "ACTOR_AABB_OVERLAP_CONFIRMED_NO_SEMANTIC_BODY_HIT"
)
STATE_SEMANTIC_EGO = "SEMANTIC_HIT_ATTRIBUTED_TO_EGO"
STATE_SEMANTIC_NON_EGO = "SEMANTIC_HIT_ATTRIBUTED_TO_NON_EGO"
STATE_SEMANTIC_STATIC_BODY = "SEMANTIC_STATIC_BODY_HIT_PRESENT"
STATE_MIXED_IDENTITY = "MIXED_IDENTITY_EVIDENCE"
STATE_UNATTRIBUTED_HIT = "UNATTRIBUTED_HIT"
STATE_INVALID_PROBE = "INVALID_PROBE"
STATE_NO_USABLE_IDENTITY_EVIDENCE = "NO_USABLE_IDENTITY_EVIDENCE"

IDENTITY_EVIDENCE_STATES = (
    STATE_NO_ACTOR_OVERLAP,
    STATE_AABB_OVERLAP_CONFIRMED,
    STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT,
    STATE_SEMANTIC_EGO,
    STATE_SEMANTIC_NON_EGO,
    STATE_SEMANTIC_STATIC_BODY,
    STATE_MIXED_IDENTITY,
    STATE_UNATTRIBUTED_HIT,
    STATE_INVALID_PROBE,
    STATE_NO_USABLE_IDENTITY_EVIDENCE,
)


def identity_evidence_state(
    classification: Optional[str],
    *,
    overlap_confirmed: bool,
    probe_present: bool,
) -> str:
    """Map one cell's dynamic classification to the explicit evidence state."""

    if not overlap_confirmed:
        if classification in (None, ATTRIBUTION_NO_OVERLAP):
            return STATE_NO_ACTOR_OVERLAP
        return STATE_NO_ACTOR_OVERLAP
    if not probe_present or classification is None:
        return STATE_NO_USABLE_IDENTITY_EVIDENCE
    if classification == ATTRIBUTION_EGO_CONFIRMED:
        return STATE_SEMANTIC_EGO
    if classification == ATTRIBUTION_NON_EGO_CONFIRMED:
        return STATE_SEMANTIC_NON_EGO
    if classification == ATTRIBUTION_MIXED:
        return STATE_MIXED_IDENTITY
    if classification == ATTRIBUTION_UNATTRIBUTED:
        return STATE_UNATTRIBUTED_HIT
    if classification == ATTRIBUTION_INVALID:
        return STATE_INVALID_PROBE
    if classification == ATTRIBUTION_STATIC_BODY_HIT:
        return STATE_SEMANTIC_STATIC_BODY
    if classification == ATTRIBUTION_NO_BODY_HIT:
        return STATE_AABB_OVERLAP_NO_SEMANTIC_BODY_HIT
    if classification == ATTRIBUTION_NO_OVERLAP:
        return STATE_NO_ACTOR_OVERLAP
    return STATE_NO_USABLE_IDENTITY_EVIDENCE

_EPS = 1e-9


class DynamicIdentityEvidenceSerializationError(ValueError):
    """Raised when probe evidence cannot be serialized deterministically."""


def canonical_json_bytes(payload: Any) -> bytes:
    """Deterministic JSON encoding used for evidence digests."""

    try:
        text = json.dumps(
            payload,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            allow_nan=False,
        )
    except (TypeError, ValueError) as exc:
        raise DynamicIdentityEvidenceSerializationError(
            f"dynamic identity evidence serialization failed: "
            f"{type(exc).__name__}: {exc}"
        ) from exc
    return text.encode("utf-8")

#: Default downward fans. 91 channels over +/-80 deg relative to straight down,
#: 600k points/s at 10 Hz and two ticks covers a full azimuth circle. One fan is
#: placed above each segment of the actor's long axis (<= 1.8 m): a single fan
#: at the box centre under-samples the 0.14 m sliver cells at the far ends, so
#: the actor is split into segments and each segment gets its own rig.
DEFAULT_FAN_CONFIG: Mapping[str, Any] = {
    "channels": 91,
    "range": 20.0,
    "upper_fov": 80.0,
    "lower_fov": -80.0,
    "horizontal_fov": 360.0,
    "points_per_second": 600000,
    "rotation_frequency": 10.0,
    "sensor_tick": 0.0,
    "ticks": 2,
    "roof_clearance_m": 0.75,
    "ceiling_check_m": 0.50,
    "segment_length_m": 1.80,
}

#: Default side fans for multi-direction/multi-height body-band evidence. Four
#: sides per actor at two heights inside the vehicle body band; each fan is
#: aimed at the actor and returns the actor's side-surface hits with real ids.
DEFAULT_LATERAL_CONFIG: Mapping[str, Any] = {
    "enabled": True,
    "channels": 7,
    "range": 12.0,
    "upper_fov": 8.0,
    "lower_fov": -8.0,
    "horizontal_fov": 140.0,
    "points_per_second": 40000,
    "rotation_frequency": 10.0,
    "sensor_tick": 0.0,
    "ticks": 2,
    "side_distance_m": 1.00,
    "height_fractions": (0.30, 0.70),
    "origin_clearance_m": 0.25,
}


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _round_xyz(values: Sequence[float]) -> list[float]:
    return [round(float(value), 6) for value in values]


@dataclass(frozen=True)
class ActorBox:
    """One dynamic actor's world-space AABB plus a stable identity."""

    actor_id: str
    type_id: str
    x_span: tuple[float, float]
    y_span: tuple[float, float]
    z_span: tuple[float, float]
    is_ego: bool = False

    def __post_init__(self) -> None:
        if not self.actor_id:
            raise ValueError("actor_id must be non-blank")
        for name in ("x_span", "y_span", "z_span"):
            span = getattr(self, name)
            if len(span) != 2 or not all(math.isfinite(float(v)) for v in span):
                raise ValueError(f"{name} must be two finite numbers")
            if float(span[0]) > float(span[1]):
                raise ValueError(f"{name} must be ordered")

    def overlaps_cell(self, x: float, y: float, resolution_m: float) -> bool:
        half = 0.5 * resolution_m
        return (
            self.x_span[1] >= x - half
            and self.x_span[0] <= x + half
            and self.y_span[1] >= y - half
            and self.y_span[0] <= y + half
        )

    def same_geometry(self, other: "ActorBox", tolerance: float = 1e-6) -> bool:
        return all(
            abs(a - b) <= tolerance
            for a, b in zip(
                self.x_span + self.y_span + self.z_span,
                other.x_span + other.y_span + other.z_span,
            )
        )

    def to_metadata(self) -> dict:
        return {
            "actor_id": self.actor_id,
            "type_id": self.type_id,
            "x_span_m": _round_xyz(self.x_span),
            "y_span_m": _round_xyz(self.y_span),
            "z_span_m": _round_xyz(self.z_span),
            "is_ego": self.is_ego,
        }


@dataclass(frozen=True)
class ProbeHit:
    """One semantic-lidar sample with its resolved actor identity."""

    world_xyz: tuple[float, float, float]
    object_idx: int
    object_tag: int
    actor_id: Optional[str]
    validity: str
    cos_inc_angle: float
    frame: Optional[int] = None
    rig_id: Optional[str] = None

    def __post_init__(self) -> None:
        if len(self.world_xyz) != 3 or not all(
            math.isfinite(float(v)) for v in self.world_xyz
        ):
            raise ValueError("world_xyz must be three finite numbers")
        if self.validity not in (HIT_VALID_ACTOR, HIT_ENVIRONMENT, HIT_INVALID):
            raise ValueError(f"unknown hit validity {self.validity!r}")
        if self.frame is not None and type(self.frame) is not int:
            raise ValueError("hit frame must be an int or None")

    def to_metadata(self) -> dict:
        return {
            "world_xyz_m": _round_xyz(self.world_xyz),
            "object_idx": int(self.object_idx),
            "object_tag": int(self.object_tag),
            "actor_id": self.actor_id,
            "validity": self.validity,
            "classification": self.validity,
            "cos_inc_angle": round(float(self.cos_inc_angle), 6),
            "frame": self.frame,
            "rig_id": self.rig_id,
        }


@dataclass(frozen=True)
class ProbeRigEvidence:
    """One semantic-lidar rig and whether its measurements are usable."""

    actor_id: str
    origin_world: tuple[float, float, float]
    frames: tuple[int, ...]
    detection_count: int
    actor_returns: int
    valid: bool
    reasons: tuple[str, ...]
    mode: str = "vertical_fan"
    config: Mapping[str, Any] = field(default_factory=dict)
    rig_id: str = ""

    def to_metadata(self) -> dict:
        return {
            "rig_id": self.rig_id,
            "actor_id": self.actor_id,
            "origin_world_m": _round_xyz(self.origin_world),
            "frames": list(self.frames),
            "frame_before": self.frames[0] if self.frames else None,
            "frame_after": self.frames[-1] if self.frames else None,
            "detection_count": self.detection_count,
            "actor_returns": self.actor_returns,
            "valid": self.valid,
            "reasons": list(self.reasons),
            "mode": self.mode,
            "config": {key: value for key, value in self.config.items()},
        }


@dataclass(frozen=True)
class ProbeFrameProvenance:
    """Temporal association between one probe pass and one occupancy capture.

    The semantic-lidar probe ticks the simulator across
    ``probe_frame_before..probe_frame_after``. The occupancy capture is
    read-only and must run inside one stable frame window. The evidence is
    only usable for that capture when:

    * the probe frame range is valid and non-regressing;
    * the capture window is stable (``capture_frame_before ==
      capture_frame_after``);
    * the probe ended at the capture frame (``probe_frame_after ==
      capture_frame_before`` when ``max_gap_frames == 0``);
    * every hit and every valid rig carries a frame inside the probe range.

    Anything else is ``INVALID`` and keeps dynamic-overlap cells UNKNOWN.
    """

    probe_frame_before: int
    probe_frame_after: int
    capture_frame_before: Optional[int]
    capture_frame_after: Optional[int]
    capture_timestamp_utc: Optional[str]
    max_gap_frames: int
    status: str
    reasons: tuple[str, ...] = ()
    hit_count: int = 0
    hit_missing_frame_count: int = 0
    hit_out_of_range_count: int = 0
    rig_count: int = 0
    rig_missing_frame_count: int = 0
    rig_out_of_range_count: int = 0

    def __post_init__(self) -> None:
        if self.status not in (PROVENANCE_VALID, PROVENANCE_INVALID):
            raise ValueError(f"unknown provenance status {self.status!r}")

    @property
    def valid(self) -> bool:
        return self.status == PROVENANCE_VALID

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.probe_frame_provenance.v1",
            "status": self.status,
            "valid": self.valid,
            "temporal_rule": (
                "probe_frame_after == capture_frame_before == "
                "capture_frame_after; every hit and valid rig frame inside "
                "[probe_frame_before, probe_frame_after]"
            ),
            "probe_frame_before": self.probe_frame_before,
            "probe_frame_after": self.probe_frame_after,
            "capture_frame_before": self.capture_frame_before,
            "capture_frame_after": self.capture_frame_after,
            "capture_timestamp_utc": self.capture_timestamp_utc,
            "max_gap_frames": self.max_gap_frames,
            "frame_gap": (
                None
                if self.capture_frame_before is None
                else self.capture_frame_before - self.probe_frame_after
            ),
            "hit_count": self.hit_count,
            "hit_missing_frame_count": self.hit_missing_frame_count,
            "hit_out_of_range_count": self.hit_out_of_range_count,
            "rig_count": self.rig_count,
            "rig_missing_frame_count": self.rig_missing_frame_count,
            "rig_out_of_range_count": self.rig_out_of_range_count,
            "reasons": list(self.reasons),
        }


@dataclass(frozen=True)
class CellDynamicAttribution:
    """Per-cell dynamic evidence derived only from resolved ray-hit identities."""

    classification: str
    overlap_actor_ids: tuple[str, ...]
    ego_overlap: bool
    non_ego_overlap_ids: tuple[str, ...]
    ego_hit_count: int
    non_ego_hit_counts: Mapping[str, int]
    static_body_hit_count: int
    unattributed_hit_count: int
    invalid_hit_count: int
    sample_count: int
    rig_valid: bool
    reasons: tuple[str, ...] = ()
    #: Indices into ``DynamicIdentityEvidence.hits`` that fall in this cell.
    hit_indices: tuple[int, ...] = ()
    ego_hit_indices: tuple[int, ...] = ()
    non_ego_hit_indices: Mapping[str, tuple[int, ...]] = field(
        default_factory=dict
    )
    unattributed_hit_indices: tuple[int, ...] = ()
    invalid_hit_indices: tuple[int, ...] = ()

    def __post_init__(self) -> None:
        if self.classification not in CLASSIFICATIONS:
            raise ValueError(
                f"unknown dynamic attribution {self.classification!r}"
            )

    @property
    def resolved(self) -> bool:
        return self.classification in (
            ATTRIBUTION_EGO_CONFIRMED,
            ATTRIBUTION_NON_EGO_CONFIRMED,
            ATTRIBUTION_MIXED,
            ATTRIBUTION_STATIC_BODY_HIT,
        )

    @property
    def allows_ego_exclusion(self) -> bool:
        """Only a cell whose sole dynamic hit is the ego may drop that hit."""

        return self.classification == ATTRIBUTION_EGO_CONFIRMED

    def to_metadata(self) -> dict:
        return {
            "classification": self.classification,
            "overlap_actor_ids": list(self.overlap_actor_ids),
            "ego_overlap": self.ego_overlap,
            "non_ego_overlap_ids": list(self.non_ego_overlap_ids),
            "ego_hit_count": self.ego_hit_count,
            "non_ego_hit_counts": dict(self.non_ego_hit_counts),
            "static_body_hit_count": self.static_body_hit_count,
            "unattributed_hit_count": self.unattributed_hit_count,
            "invalid_hit_count": self.invalid_hit_count,
            "sample_count": self.sample_count,
            "rig_valid": self.rig_valid,
            "reasons": list(self.reasons),
            "hit_indices": list(self.hit_indices),
            "ego_hit_indices": list(self.ego_hit_indices),
            "non_ego_hit_indices": {
                str(key): list(value)
                for key, value in self.non_ego_hit_indices.items()
            },
            "unattributed_hit_indices": list(self.unattributed_hit_indices),
            "invalid_hit_indices": list(self.invalid_hit_indices),
        }


def classify_cell_dynamic_attribution(
    *,
    overlap_actor_ids: Sequence[str],
    ego_actor_id: Optional[int],
    ego_hit_count: int,
    non_ego_hit_counts: Mapping[str, int],
    static_body_hit_count: int,
    unattributed_hit_count: int,
    invalid_hit_count: int,
    sample_count: int,
    rig_valid: bool,
    probe_available: bool,
) -> CellDynamicAttribution:
    """Conservative cell state from per-hit identities.

    ``probe_available=False`` reproduces the pre-CAP-15-06-03-06 behaviour: a
    dynamic overlap without an identity capability stays unattributed.
    """

    overlaps = tuple(str(value) for value in overlap_actor_ids)
    ego_id = None if ego_actor_id is None else str(ego_actor_id)
    ego_overlap = ego_id is not None and ego_id in overlaps
    non_ego_overlaps = tuple(
        value for value in overlaps if ego_id is None or value != ego_id
    )
    reasons: list[str] = []
    if not overlaps:
        classification = ATTRIBUTION_NO_OVERLAP
        return CellDynamicAttribution(
            classification=classification,
            overlap_actor_ids=(),
            ego_overlap=False,
            non_ego_overlap_ids=(),
            ego_hit_count=int(ego_hit_count),
            non_ego_hit_counts=dict(non_ego_hit_counts),
            static_body_hit_count=int(static_body_hit_count),
            unattributed_hit_count=int(unattributed_hit_count),
            invalid_hit_count=int(invalid_hit_count),
            sample_count=int(sample_count),
            rig_valid=bool(rig_valid),
            reasons=(),
        )
    if not probe_available:
        reasons.append("NO_RAY_HIT_IDENTITY_CAPABILITY")
        classification = ATTRIBUTION_UNATTRIBUTED
    elif not rig_valid:
        reasons.append("IDENTITY_PROBE_INVALID")
        classification = ATTRIBUTION_INVALID
    elif invalid_hit_count > 0:
        reasons.append("UNRESOLVED_ACTOR_REFERENCE")
        classification = ATTRIBUTION_INVALID
    elif sample_count <= 0:
        reasons.append("NO_PROBE_SAMPLES_IN_CELL")
        classification = ATTRIBUTION_UNATTRIBUTED
    else:
        ego_hits = int(ego_hit_count)
        non_ego_hits = {
            str(key): int(value)
            for key, value in non_ego_hit_counts.items()
            if int(value) > 0
        }
        if non_ego_overlaps:
            if ego_hits > 0 and non_ego_hits:
                reasons.append("EGO_AND_NON_EGO_HITS_IN_CELL")
                classification = ATTRIBUTION_MIXED
            elif non_ego_hits:
                reasons.append("NON_EGO_ACTOR_HITS_IN_CELL")
                classification = ATTRIBUTION_NON_EGO_CONFIRMED
            elif ego_hits > 0:
                reasons.append("EGO_HIT_WITH_UNATTRIBUTED_NON_EGO_OVERLAP")
                classification = ATTRIBUTION_MIXED
            else:
                reasons.append("NON_EGO_OVERLAP_WITHOUT_RESOLVED_HIT")
                classification = ATTRIBUTION_UNATTRIBUTED
        elif int(unattributed_hit_count) > 0:
            reasons.append("UNATTRIBUTED_BODY_HIT")
            classification = ATTRIBUTION_UNATTRIBUTED
        elif int(static_body_hit_count) > 0:
            reasons.append("STATIC_BODY_HIT_REQUIRES_STATIC_EVIDENCE")
            classification = ATTRIBUTION_STATIC_BODY_HIT
        elif ego_hits > 0:
            reasons.append("ONLY_EGO_HITS_IN_CELL")
            classification = ATTRIBUTION_EGO_CONFIRMED
        else:
            reasons.append("NO_DYNAMIC_BODY_BAND_HIT")
            classification = ATTRIBUTION_NO_BODY_HIT
    return CellDynamicAttribution(
        classification=classification,
        overlap_actor_ids=overlaps,
        ego_overlap=ego_overlap,
        non_ego_overlap_ids=non_ego_overlaps,
        ego_hit_count=int(ego_hit_count),
        non_ego_hit_counts=dict(non_ego_hit_counts),
        static_body_hit_count=int(static_body_hit_count),
        unattributed_hit_count=int(unattributed_hit_count),
        invalid_hit_count=int(invalid_hit_count),
        sample_count=int(sample_count),
        rig_valid=bool(rig_valid),
        reasons=tuple(reasons),
    )


@dataclass(frozen=True)
class DynamicIdentityEvidence:
    """All fingerprint evidence from one identity-probe pass."""

    scene_id: str
    ego_actor_id: int
    captured_at_utc: str
    frame_before: int
    frame_after: int
    rigs: tuple[ProbeRigEvidence, ...]
    hits: tuple[ProbeHit, ...]
    actor_boxes: Mapping[str, ActorBox]
    valid: bool
    reasons: tuple[str, ...] = ()
    frame_provenance: Optional[ProbeFrameProvenance] = None

    def __post_init__(self) -> None:
        if not self.scene_id:
            raise ValueError("scene_id must be non-blank")
        if type(self.ego_actor_id) is not int:
            raise ValueError("ego_actor_id must be an int")
        if not self.captured_at_utc:
            raise ValueError("captured_at_utc must be non-blank")
        if type(self.frame_before) is not int or type(self.frame_after) is not int:
            raise ValueError("probe frames must be ints")
        if self.frame_before < 0 or self.frame_after < self.frame_before:
            raise ValueError("probe frame range must be ordered and non-negative")

    def rigs_for(self, actor_id: str) -> tuple[ProbeRigEvidence, ...]:
        return tuple(
            rig for rig in self.rigs if rig.actor_id == str(actor_id)
        )

    def box_for(self, actor_id: str) -> Optional[ActorBox]:
        return self.actor_boxes.get(str(actor_id))

    def evidence_digest(self) -> str:
        """SHA-256 of the canonical full evidence (including every hit)."""

        return str(self.to_metadata(include_hits=True)["evidence_digest"])

    def bind_capture_frame(
        self,
        *,
        capture_frame_before: int,
        capture_frame_after: int,
        capture_timestamp_utc: Optional[str] = None,
        max_gap_frames: int = 0,
    ) -> "DynamicIdentityEvidence":
        """Bind this probe pass to one occupancy capture's frame window.

        Fail closed: any missing/invalid frame, unstable capture window, frame
        gap, or hit/rig frame outside the probe frame range marks the returned
        evidence invalid. ``same_geometry`` alone never establishes freshness.
        """

        reasons: list[str] = []
        if type(max_gap_frames) is not int or max_gap_frames < 0:
            raise ValueError("max_gap_frames must be a non-negative int")
        if type(capture_frame_before) is not int or type(capture_frame_after) is not int:
            reasons.append("CAPTURE_FRAME_MISSING")
        else:
            if capture_frame_before < 0 or capture_frame_after < 0:
                reasons.append("CAPTURE_FRAME_INVALID")
            if capture_frame_before != capture_frame_after:
                reasons.append(
                    "CAPTURE_FRAME_WINDOW_UNSTABLE:"
                    f"{capture_frame_before}->{capture_frame_after}"
                )
            if self.frame_after > capture_frame_before:
                reasons.append(
                    "PROBE_AFTER_CAPTURE_FRAME:"
                    f"probe_after={self.frame_after}:"
                    f"capture_before={capture_frame_before}"
                )
            elif capture_frame_before - self.frame_after > max_gap_frames:
                reasons.append(
                    "PROBE_CAPTURE_FRAME_GAP:"
                    f"{capture_frame_before - self.frame_after}"
                )
        hit_missing = 0
        hit_out_of_range = 0
        for hit in self.hits:
            if hit.frame is None:
                hit_missing += 1
            elif not (self.frame_before <= hit.frame <= self.frame_after):
                hit_out_of_range += 1
        if hit_missing:
            reasons.append(f"HIT_FRAME_MISSING:{hit_missing}")
        if hit_out_of_range:
            reasons.append(f"HIT_FRAME_OUT_OF_PROBE_RANGE:{hit_out_of_range}")
        rig_missing = 0
        rig_out_of_range = 0
        for rig in self.rigs:
            frame_list = tuple(int(value) for value in rig.frames)
            if rig.valid and not frame_list:
                rig_missing += 1
            if any(
                not (self.frame_before <= value <= self.frame_after)
                for value in frame_list
            ):
                rig_out_of_range += 1
        if rig_missing:
            reasons.append(f"RIG_FRAME_MISSING:{rig_missing}")
        if rig_out_of_range:
            reasons.append(f"RIG_FRAME_OUT_OF_PROBE_RANGE:{rig_out_of_range}")
        status = PROVENANCE_INVALID if reasons else PROVENANCE_VALID
        provenance = ProbeFrameProvenance(
            probe_frame_before=self.frame_before,
            probe_frame_after=self.frame_after,
            capture_frame_before=(
                capture_frame_before
                if type(capture_frame_before) is int
                else None
            ),
            capture_frame_after=(
                capture_frame_after
                if type(capture_frame_after) is int
                else None
            ),
            capture_timestamp_utc=capture_timestamp_utc,
            max_gap_frames=max_gap_frames,
            status=status,
            reasons=tuple(reasons),
            hit_count=len(self.hits),
            hit_missing_frame_count=hit_missing,
            hit_out_of_range_count=hit_out_of_range,
            rig_count=len(self.rigs),
            rig_missing_frame_count=rig_missing,
            rig_out_of_range_count=rig_out_of_range,
        )
        merged_reasons = tuple(self.reasons) + (
            tuple(f"FRAME_PROVENANCE:{reason}" for reason in reasons)
            if reasons
            else ()
        )
        return replace(
            self,
            frame_provenance=provenance,
            valid=bool(self.valid and provenance.valid),
            reasons=merged_reasons,
        )

    def classify_cell(
        self,
        *,
        x: float,
        y: float,
        resolution_m: float,
        overlap_actor_ids: Sequence[str],
        live_actor_boxes: Optional[Mapping[str, ActorBox]] = None,
        body_lower_m: float,
        body_top_m: float,
    ) -> CellDynamicAttribution:
        overlaps = tuple(str(value) for value in overlap_actor_ids)
        rig_valid = bool(self.valid)
        reasons: list[str] = []
        if not rig_valid:
            reasons.append("PROBE_GLOBAL_INVALID")
        frame_range_ok = True
        if self.frame_provenance is not None:
            provenance = self.frame_provenance
            if not provenance.valid:
                frame_range_ok = False
                reasons.append(
                    "PROBE_FRAME_PROVENANCE_INVALID:"
                    + ("|".join(provenance.reasons) or provenance.status)
                )
            elif (
                provenance.probe_frame_before != self.frame_before
                or provenance.probe_frame_after != self.frame_after
            ):
                frame_range_ok = False
                reasons.append("PROBE_FRAME_PROVENANCE_RANGE_MISMATCH")
            else:
                missing = sum(1 for hit in self.hits if hit.frame is None)
                out_of_range = sum(
                    1
                    for hit in self.hits
                    if hit.frame is not None
                    and not (
                        self.frame_before <= hit.frame <= self.frame_after
                    )
                )
                if missing:
                    frame_range_ok = False
                    reasons.append(f"HIT_FRAME_MISSING:{missing}")
                if out_of_range:
                    frame_range_ok = False
                    reasons.append(
                        f"HIT_FRAME_OUT_OF_PROBE_RANGE:{out_of_range}"
                    )
            if not frame_range_ok:
                rig_valid = False
        for actor_id in overlaps:
            actor_rigs = self.rigs_for(actor_id)
            if not actor_rigs:
                rig_valid = False
                reasons.append(f"RIG_MISSING:{actor_id}")
                continue
            if not any(rig.valid for rig in actor_rigs):
                rig_valid = False
                reasons.append(f"RIG_INVALID:{actor_id}")
            box = self.actor_boxes.get(actor_id)
            if box is None:
                rig_valid = False
                reasons.append(f"PROBE_BOX_MISSING:{actor_id}")
                continue
            if live_actor_boxes is not None:
                live = live_actor_boxes.get(actor_id)
                if live is None:
                    rig_valid = False
                    reasons.append(f"ACTOR_GEOMETRY_MISSING:{actor_id}")
                else:
                    if str(live.actor_id) != str(box.actor_id):
                        rig_valid = False
                        reasons.append(f"ACTOR_IDENTITY_MISMATCH:{actor_id}")
                    if str(live.type_id) != str(box.type_id):
                        rig_valid = False
                        reasons.append(f"ACTOR_TYPE_MISMATCH:{actor_id}")
                    if not box.same_geometry(live):
                        rig_valid = False
                        reasons.append(f"ACTOR_GEOMETRY_CHANGED:{actor_id}")
        half = 0.5 * resolution_m
        ego_id = str(self.ego_actor_id)
        ego_hits = 0
        non_ego_hits: dict[str, int] = {}
        static_body = 0
        invalid = 0
        unattributed = 0
        samples = 0
        hit_indices: list[int] = []
        ego_hit_indices: list[int] = []
        non_ego_hit_indices: dict[str, list[int]] = {}
        unattributed_hit_indices: list[int] = []
        invalid_hit_indices: list[int] = []
        for hit_index, hit in enumerate(self.hits):
            hx, hy, hz = hit.world_xyz
            if abs(hx - x) > half + _EPS or abs(hy - y) > half + _EPS:
                continue
            samples += 1
            hit_indices.append(hit_index)
            in_band = body_lower_m + _EPS < hz <= body_top_m + _EPS
            if hit.validity == HIT_INVALID:
                if in_band:
                    invalid += 1
                    invalid_hit_indices.append(hit_index)
                continue
            if not in_band:
                continue
            if hit.validity == HIT_ENVIRONMENT:
                static_body += 1
            elif hit.actor_id == ego_id:
                ego_hits += 1
                ego_hit_indices.append(hit_index)
            elif hit.actor_id is not None:
                hit_box = self.actor_boxes.get(str(hit.actor_id))
                live_box = (
                    None
                    if live_actor_boxes is None
                    else live_actor_boxes.get(str(hit.actor_id))
                )
                identity_ok = hit_box is not None and (
                    live_actor_boxes is None
                    or (
                        live_box is not None
                        and str(live_box.type_id) == str(hit_box.type_id)
                        and live_box.same_geometry(hit_box)
                    )
                )
                if not identity_ok:
                    invalid += 1
                    invalid_hit_indices.append(hit_index)
                    rig_valid = False
                    reasons.append(
                        f"HIT_ACTOR_IDENTITY_UNRESOLVED:{hit.actor_id}"
                    )
                    continue
                non_ego_hits[str(hit.actor_id)] = (
                    non_ego_hits.get(str(hit.actor_id), 0) + 1
                )
                non_ego_hit_indices.setdefault(str(hit.actor_id), []).append(
                    hit_index
                )
            else:
                unattributed += 1
                unattributed_hit_indices.append(hit_index)
        result = classify_cell_dynamic_attribution(
            overlap_actor_ids=overlaps,
            ego_actor_id=self.ego_actor_id,
            ego_hit_count=ego_hits,
            non_ego_hit_counts=non_ego_hits,
            static_body_hit_count=static_body,
            unattributed_hit_count=unattributed,
            invalid_hit_count=invalid,
            sample_count=samples,
            rig_valid=rig_valid,
            probe_available=True,
        )
        result = replace(
            result,
            hit_indices=tuple(hit_indices),
            ego_hit_indices=tuple(ego_hit_indices),
            non_ego_hit_indices={
                key: tuple(value) for key, value in non_ego_hit_indices.items()
            },
            unattributed_hit_indices=tuple(unattributed_hit_indices),
            invalid_hit_indices=tuple(invalid_hit_indices),
        )
        if not reasons:
            return result
        return replace(
            result,
            classification=(
                result.classification
                if result.classification != ATTRIBUTION_NO_OVERLAP
                else ATTRIBUTION_INVALID
            ),
            rig_valid=False,
            reasons=tuple(reasons) + result.reasons,
        )

    def hit_summary(self) -> dict:
        valid_actor_hits = sum(
            1 for hit in self.hits if hit.validity == HIT_VALID_ACTOR
        )
        environment_hits = sum(
            1 for hit in self.hits if hit.validity == HIT_ENVIRONMENT
        )
        invalid_hits = sum(
            1 for hit in self.hits if hit.validity == HIT_INVALID
        )
        unattributed_hits = sum(
            1
            for hit in self.hits
            if hit.validity == HIT_VALID_ACTOR and hit.actor_id is None
        )
        attributed_actor_hits = sum(
            1
            for hit in self.hits
            if hit.validity == HIT_VALID_ACTOR and hit.actor_id is not None
        )
        return {
            "hit_count": len(self.hits),
            "valid_actor_hit_count": valid_actor_hits,
            "attributed_actor_hit_count": attributed_actor_hits,
            "environment_hit_count": environment_hits,
            "invalid_hit_count": invalid_hits,
            "unattributed_hit_count": unattributed_hits,
            "hit_validity_counts": {
                HIT_VALID_ACTOR: valid_actor_hits,
                HIT_ENVIRONMENT: environment_hits,
                HIT_INVALID: invalid_hits,
            },
            "hit_actor_counts": _hit_actor_counts(self.hits),
            "hit_frame_min": (
                None
                if not self.hits
                else min(
                    hit.frame for hit in self.hits if hit.frame is not None
                )
                if any(hit.frame is not None for hit in self.hits)
                else None
            ),
            "hit_frame_max": (
                None
                if not self.hits
                else max(
                    hit.frame for hit in self.hits if hit.frame is not None
                )
                if any(hit.frame is not None for hit in self.hits)
                else None
            ),
            "hits_missing_frame_count": sum(
                1 for hit in self.hits if hit.frame is None
            ),
            "hit_rig_ids": sorted(
                {hit.rig_id for hit in self.hits if hit.rig_id}
            ),
        }

    def to_metadata(self, *, include_hits: bool = False) -> dict:
        payload = {
            "schema": "vln.carla.dynamic_identity_evidence.v1",
            "scene_id": self.scene_id,
            "ego_actor_id": self.ego_actor_id,
            "captured_at_utc": self.captured_at_utc,
            "probe_frame_before": self.frame_before,
            "probe_frame_after": self.frame_after,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "valid": self.valid,
            "reasons": list(self.reasons),
            "frame_provenance": (
                None
                if self.frame_provenance is None
                else self.frame_provenance.to_metadata()
            ),
            "rigs": [rig.to_metadata() for rig in self.rigs],
            "actor_boxes": {
                key: value.to_metadata() for key, value in self.actor_boxes.items()
            },
            "hit_count": len(self.hits),
            "hit_validity_counts": {
                validity: sum(1 for hit in self.hits if hit.validity == validity)
                for validity in (HIT_VALID_ACTOR, HIT_ENVIRONMENT, HIT_INVALID)
            },
            "hit_actor_counts": _hit_actor_counts(self.hits),
            "hit_summary": self.hit_summary(),
            "hit_evidence_provenance": {
                "origin": "sensor.lidar.ray_cast_semantic object_idx",
                "per_hit_fields": [
                    "world_xyz_m",
                    "object_idx",
                    "object_tag",
                    "actor_id",
                    "validity",
                    "cos_inc_angle",
                    "frame",
                    "rig_id",
                ],
                "raw_hits_included_in_this_payload": bool(include_hits),
                "evidence_digest_note": (
                    "digest is SHA-256 over canonical JSON of "
                    "to_metadata(include_hits=True)"
                ),
            },
        }
        if include_hits:
            payload["hits"] = [hit.to_metadata() for hit in self.hits]
            payload["evidence_digest"] = hashlib.sha256(
                canonical_json_bytes(payload)
            ).hexdigest()
        return payload


def verify_identity_evidence_digest(payload: Mapping[str, Any]) -> tuple[bool, str]:
    """Recompute the digest of a serialized full-evidence document."""

    if not isinstance(payload, Mapping):
        return False, "not_a_mapping"
    recorded = payload.get("evidence_digest")
    if not isinstance(recorded, str) or not recorded:
        return False, "missing_evidence_digest"
    body = {key: value for key, value in payload.items() if key != "evidence_digest"}
    try:
        recomputed = hashlib.sha256(canonical_json_bytes(body)).hexdigest()
    except DynamicIdentityEvidenceSerializationError as exc:
        return False, f"digest_recompute_failed:{exc}"
    if recomputed != recorded:
        return False, "evidence_digest_mismatch"
    return True, "evidence_digest_verified"


def _hit_actor_counts(hits: Sequence[ProbeHit]) -> dict[str, int]:
    counts: dict[str, int] = {}
    for hit in hits:
        key = "ENVIRONMENT" if hit.actor_id is None else str(hit.actor_id)
        counts[key] = counts.get(key, 0) + 1
    return counts


class SemanticLidarIdentityProbe:
    """Run downward and side semantic-lidar fans around each dynamic actor.

    Each rig is spawned, measured for a fixed number of ticks, destroyed and
    verified gone. Every returned hit keeps the exact ``object_idx`` and the
    resolved actor id; nothing is inferred from a box. A rig is only valid when
    the server returned one measurement per requested tick, the fan saw the
    target actor, and the rig origin is clear (read-only casts: upward for the
    downward fans, forward for the side fans). The side fans run at two heights
    inside the vehicle body band and return the actor's side-surface hits.
    """

    def __init__(
        self,
        world: Any,
        carla_module: Any,
        *,
        scene_id: str,
        ego_actor_id: int,
        captured_at_utc: str,
        body_lower_m: Optional[float] = None,
        body_top_m: Optional[float] = None,
        config: Optional[Mapping[str, Any]] = None,
        lateral_config: Optional[Mapping[str, Any]] = None,
    ) -> None:
        if type(ego_actor_id) is not int:
            raise ValueError("ego_actor_id must be an int")
        self._world = world
        self._carla = carla_module
        self._scene_id = scene_id
        self._ego_actor_id = ego_actor_id
        self._captured_at_utc = captured_at_utc
        merged = dict(DEFAULT_FAN_CONFIG)
        if config:
            merged.update(config)
        self._config = merged
        lateral = dict(DEFAULT_LATERAL_CONFIG)
        if lateral_config:
            lateral.update(lateral_config)
        self._lateral_config = lateral
        self._body_lower_m = body_lower_m
        self._body_top_m = body_top_m
        self._live_actor_ids: frozenset[int] = frozenset()

    @property
    def config(self) -> Mapping[str, Any]:
        return dict(self._config)

    def capture(self, actor_boxes: Sequence[ActorBox]) -> DynamicIdentityEvidence:
        world = self._world
        carla = self._carla
        self._live_actor_ids = frozenset(
            int(actor.id) for actor in world.get_actors()
        )
        frame_before = int(world.get_snapshot().frame)
        rigs: list[ProbeRigEvidence] = []
        hits: list[ProbeHit] = []
        global_reasons: list[str] = []
        boxes: dict[str, ActorBox] = {}
        for box in actor_boxes:
            boxes[box.actor_id] = box
            for segment_index, origin_xy in enumerate(
                self._segment_origins(box)
            ):
                transform = self._vertical_transform(box, origin_xy)
                rig, rig_hits, reasons = self._measure_rig(
                    box,
                    transform,
                    mode="vertical_fan",
                    precheck=self._vertical_origin_check,
                    fan_config=self._config,
                    rig_id=(
                        f"{box.actor_id}:vertical:{segment_index}"
                    ),
                )
                rigs.append(rig)
                hits.extend(rig_hits)
                global_reasons.extend(reasons)
            for lateral_index, (
                origin_xyz,
                yaw_deg,
                side,
                height,
            ) in enumerate(self._lateral_rig_specs(box)):
                transform = self._carla.Transform(
                    self._carla.Location(*origin_xyz),
                    self._carla.Rotation(pitch=0.0, yaw=yaw_deg, roll=0.0),
                )
                rig, rig_hits, reasons = self._measure_rig(
                    box,
                    transform,
                    mode=f"lateral_fan:{side}:z{height:.3f}",
                    precheck=self._lateral_origin_check,
                    fan_config=self._lateral_config,
                    rig_id=(
                        f"{box.actor_id}:lateral:{side}:"
                        f"z{height:.3f}:{lateral_index}"
                    ),
                    extra_config={
                        "side": side,
                        "height_m": round(height, 6),
                        "yaw_deg": yaw_deg,
                    },
                )
                rigs.append(rig)
                hits.extend(rig_hits)
                global_reasons.extend(reasons)
        frame_after = int(world.get_snapshot().frame)
        valid = bool(rigs) and frame_after >= frame_before
        if frame_after < frame_before:
            global_reasons.append("PROBE_FRAME_REGRESSION")
        if not rigs:
            global_reasons.append("NO_DYNAMIC_ACTORS_IN_CAPTURE_REGION")
        if rigs and not any(rig.frames for rig in rigs):
            global_reasons.append("NO_PROBE_MEASUREMENTS")
            valid = False
        return DynamicIdentityEvidence(
            scene_id=self._scene_id,
            ego_actor_id=self._ego_actor_id,
            captured_at_utc=self._captured_at_utc,
            frame_before=frame_before,
            frame_after=frame_after,
            rigs=tuple(rigs),
            hits=tuple(hits),
            actor_boxes=boxes,
            valid=valid,
            reasons=tuple(global_reasons),
        )

    # ------------------------------------------------------------------ #
    # Sensor rig
    # ------------------------------------------------------------------ #

    def _segment_origins(
        self, box: ActorBox
    ) -> tuple[tuple[float, float], ...]:
        span_x = float(box.x_span[1]) - float(box.x_span[0])
        span_y = float(box.y_span[1]) - float(box.y_span[0])
        length = max(span_x, span_y)
        if length <= 0.0:
            return (
                (
                    0.5 * (box.x_span[0] + box.x_span[1]),
                    0.5 * (box.y_span[0] + box.y_span[1]),
                ),
            )
        segment = float(self._config["segment_length_m"])
        count = max(1, int(math.ceil(length / segment - 1e-9)))
        size = length / count
        origins = []
        for index in range(count):
            offset = (index + 0.5) * size
            if span_x >= span_y:
                origins.append((float(box.x_span[0]) + offset, 0.5 * (box.y_span[0] + box.y_span[1])))
            else:
                origins.append((0.5 * (box.x_span[0] + box.x_span[1]), float(box.y_span[0]) + offset))
        return tuple(origins)

    def _vertical_transform(
        self, box: ActorBox, origin_xy: tuple[float, float]
    ) -> Any:
        x, y = float(origin_xy[0]), float(origin_xy[1])
        z = float(box.z_span[1]) + float(self._config["roof_clearance_m"])
        return self._carla.Transform(
            self._carla.Location(x=x, y=y, z=z),
            self._carla.Rotation(pitch=-90.0, yaw=0.0, roll=0.0),
        )

    def _lateral_rig_specs(
        self, box: ActorBox
    ) -> tuple[tuple[tuple[float, float, float], float, str, float], ...]:
        lateral = self._lateral_config
        if not lateral.get("enabled", False):
            return ()
        if self._body_lower_m is None or self._body_top_m is None:
            return ()
        lower = float(self._body_lower_m)
        top = float(self._body_top_m)
        if top <= lower:
            return ()
        distance = float(lateral["side_distance_m"])
        xc = 0.5 * (float(box.x_span[0]) + float(box.x_span[1]))
        yc = 0.5 * (float(box.y_span[0]) + float(box.y_span[1]))
        sides = (
            ("left", (float(box.x_span[0]) - distance, yc), 0.0),
            ("right", (float(box.x_span[1]) + distance, yc), 180.0),
            ("front", (xc, float(box.y_span[0]) - distance), 90.0),
            ("rear", (xc, float(box.y_span[1]) + distance), 270.0),
        )
        specs = []
        for side, (x, y), yaw_deg in sides:
            for fraction in lateral["height_fractions"]:
                height = lower + float(fraction) * (top - lower)
                specs.append(((x, y, height), float(yaw_deg), side, height))
        return tuple(specs)

    def _measure_rig(
        self,
        box: ActorBox,
        transform: Any,
        *,
        mode: str,
        precheck: Any,
        fan_config: Mapping[str, Any],
        rig_id: str,
        extra_config: Optional[Mapping[str, Any]] = None,
    ) -> tuple[ProbeRigEvidence, list[ProbeHit], list[str]]:
        world = self._world
        carla = self._carla
        origin = (
            float(transform.location.x),
            float(transform.location.y),
            float(transform.location.z),
        )
        yaw_deg = float(transform.rotation.yaw)
        reasons: list[str] = []
        soft_reasons: list[str] = []
        control_keys = {
            "ticks",
            "roof_clearance_m",
            "ceiling_check_m",
            "segment_length_m",
            "enabled",
            "side_distance_m",
            "height_fractions",
            "origin_clearance_m",
        }
        rig_config: dict[str, Any] = {
            key: value
            for key, value in fan_config.items()
            if key not in control_keys
        }
        rig_config["ticks"] = int(fan_config["ticks"])
        if extra_config:
            rig_config.update(extra_config)

        def _invalid() -> tuple[ProbeRigEvidence, list[ProbeHit], list[str]]:
            return (
                ProbeRigEvidence(
                    actor_id=box.actor_id,
                    origin_world=origin,
                    frames=(),
                    detection_count=0,
                    actor_returns=0,
                    valid=False,
                    reasons=tuple(reasons),
                    mode=mode,
                    config=rig_config,
                    rig_id=rig_id,
                ),
                [],
                reasons,
            )

        if not precheck(origin, yaw_deg, reasons):
            return _invalid()
        blueprint_library = world.get_blueprint_library()
        blueprint = blueprint_library.find(PROBE_SENSOR_TYPE)
        for key, value in rig_config.items():
            if key in ("ticks", "side", "height_m", "yaw_deg"):
                continue
            try:
                blueprint.set_attribute(key, str(value))
            except Exception as exc:  # pragma: no cover - real binding only
                reasons.append(f"SENSOR_ATTRIBUTE_REJECTED:{key}:{exc}")
                return _invalid()
        sensor = None
        measurements: list[Any] = []
        frames: list[int] = []
        sensor_transform = None
        try:
            sensor = world.spawn_actor(blueprint, transform)
            if sensor is None:
                reasons.append("SENSOR_SPAWN_FAILED")
            else:
                queue: list[Any] = []

                def _on_data(data: Any) -> None:
                    queue.append(data)

                sensor.listen(_on_data)
                ticks = int(fan_config["ticks"])
                for _ in range(ticks):
                    world.tick()
                    deadline = time.monotonic() + 5.0
                    measurement = None
                    while time.monotonic() < deadline:
                        if queue:
                            measurement = queue.pop(0)
                            break
                        time.sleep(0.005)
                    if measurement is None:
                        reasons.append("SENSOR_MEASUREMENT_TIMEOUT")
                        break
                    frames.append(int(getattr(measurement, "frame", -1)))
                    measurements.append(measurement)
                # CARLA returns an identity transform for a freshly spawned
                # sensor until the first tick; read it after the measurements.
                sensor_transform = sensor.get_transform()
        except Exception as exc:  # pragma: no cover - real binding only
            reasons.append(f"SENSOR_ERROR:{type(exc).__name__}:{exc}")
        finally:
            if sensor is not None:
                try:
                    sensor.stop()
                except Exception:
                    pass
                try:
                    sensor.destroy()
                    world.tick()
                except Exception as exc:  # pragma: no cover
                    reasons.append(f"SENSOR_DESTROY_ERROR:{type(exc).__name__}:{exc}")
                try:
                    if any(
                        int(actor.id) == int(sensor.id)
                        for actor in world.get_actors()
                    ):
                        reasons.append("SENSOR_NOT_DESTROYED")
                except Exception:
                    pass
        if len(frames) != int(fan_config["ticks"]):
            reasons.append("INCOMPLETE_MEASUREMENT_SET")
        if any(frames[index] <= frames[index - 1] for index in range(1, len(frames))):
            reasons.append("FRAME_DID_NOT_ADVANCE")
        detections: list[tuple[Any, Optional[int]]] = []
        for measurement_index, measurement in enumerate(measurements):
            measurement_frame = (
                frames[measurement_index]
                if measurement_index < len(frames)
                else None
            )
            try:
                detections.extend(
                    (detection, measurement_frame)
                    for detection in list(measurement)
                )
            except Exception as exc:  # pragma: no cover
                reasons.append(f"MEASUREMENT_PARSE_ERROR:{type(exc).__name__}")
        if not detections:
            reasons.append("NO_DETECTIONS")
        probe_hits: list[ProbeHit] = []
        actor_returns = 0
        for detection, measurement_frame in detections:
            point = getattr(detection, "point", None)
            if point is None:
                soft_reasons.append("DETECTION_WITHOUT_POINT")
                continue
            local = carla.Vector3D(
                float(point.x), float(point.y), float(point.z)
            )
            if not all(
                math.isfinite(value)
                for value in (local.x, local.y, local.z)
            ) or math.sqrt(local.x**2 + local.y**2 + local.z**2) <= 0.05:
                soft_reasons.append("DETECTION_AT_SENSOR_ORIGIN")
                continue
            if sensor_transform is None:
                reasons.append("SENSOR_TRANSFORM_UNAVAILABLE")
                break
            world_vec = sensor_transform.transform(local)
            world_xyz = (world_vec.x, world_vec.y, world_vec.z)
            object_idx = int(getattr(detection, "object_idx", -1))
            object_tag = int(getattr(detection, "object_tag", -1))
            cos_inc = float(getattr(detection, "cos_inc_angle", float("nan")))
            actor_id, validity = self._resolve_identity(object_idx)
            if validity == HIT_VALID_ACTOR and actor_id == box.actor_id:
                actor_returns += 1
            probe_hits.append(
                ProbeHit(
                    world_xyz=world_xyz,
                    object_idx=object_idx,
                    object_tag=object_tag,
                    actor_id=actor_id,
                    validity=validity,
                    cos_inc_angle=cos_inc if math.isfinite(cos_inc) else 0.0,
                    frame=measurement_frame,
                    rig_id=rig_id,
                )
            )
        if actor_returns <= 0:
            reasons.append("TARGET_ACTOR_NOT_OBSERVED")
        if mode == "vertical_fan":
            max_angle = max(
                abs(float(fan_config["upper_fov"])),
                abs(float(fan_config["lower_fov"])),
            )
            height = origin[2] - min(5.0, box.z_span[0])
            reach = height * math.tan(math.radians(min(89.0, max_angle)))
            half_diag = math.hypot(
                0.5 * (box.x_span[1] - box.x_span[0]),
                0.5 * (box.y_span[1] - box.y_span[0]),
            )
            if reach < half_diag:
                reasons.append(
                    f"FAN_DOES_NOT_COVER_TARGET:reach={reach:.3f}:half_diag={half_diag:.3f}"
                )
        rig = ProbeRigEvidence(
            actor_id=box.actor_id,
            origin_world=origin,
            frames=tuple(frames),
            detection_count=len(probe_hits),
            actor_returns=actor_returns,
            valid=not reasons,
            reasons=tuple(reasons) + tuple(soft_reasons),
            mode=mode,
            config=rig_config,
            rig_id=rig_id,
        )
        return rig, probe_hits, reasons

    def _vertical_origin_check(
        self,
        origin: tuple[float, float, float],
        yaw_deg: float,
        reasons: list[str],
    ) -> bool:
        world = self._world
        carla = self._carla
        clearance = float(self._config["ceiling_check_m"])
        start = carla.Location(x=origin[0], y=origin[1], z=origin[2])
        end = carla.Location(x=origin[0], y=origin[1], z=origin[2] + clearance)
        try:
            hits = world.cast_ray(start, end)
        except Exception as exc:
            reasons.append(f"CEILING_CHECK_FAILED:{type(exc).__name__}:{exc}")
            return False
        for hit in hits:
            distance = math.dist(
                (origin[0], origin[1], origin[2]),
                (hit.location.x, hit.location.y, hit.location.z),
            )
            if distance <= 0.08:
                reasons.append(
                    f"SENSOR_TOO_CLOSE_TO_STRUCTURE:{distance:.3f}"
                )
                return False
        return True

    def _lateral_origin_check(
        self,
        origin: tuple[float, float, float],
        yaw_deg: float,
        reasons: list[str],
    ) -> bool:
        world = self._world
        carla = self._carla
        clearance = float(self._lateral_config["origin_clearance_m"])
        yaw = math.radians(yaw_deg)
        start = carla.Location(x=origin[0], y=origin[1], z=origin[2])
        end = carla.Location(
            x=origin[0] + clearance * math.cos(yaw),
            y=origin[1] + clearance * math.sin(yaw),
            z=origin[2],
        )
        try:
            hits = world.cast_ray(start, end)
        except Exception as exc:
            reasons.append(f"ORIGIN_CHECK_FAILED:{type(exc).__name__}:{exc}")
            return False
        for hit in hits:
            distance = math.dist(
                (origin[0], origin[1], origin[2]),
                (hit.location.x, hit.location.y, hit.location.z),
            )
            if distance <= 0.08:
                reasons.append(
                    f"SENSOR_TOO_CLOSE_TO_STRUCTURE:{distance:.3f}"
                )
                return False
        return True

    def _resolve_identity(self, object_idx: int) -> tuple[Optional[str], str]:
        if object_idx == 0:
            return None, HIT_ENVIRONMENT
        if object_idx < 0 or object_idx > 2**31 - 1:
            return None, HIT_INVALID
        # world.get_actor() keeps returning a stale handle after destruction on
        # this build; the live actor list is the authoritative liveness source.
        if object_idx not in self._live_actor_ids:
            return None, HIT_INVALID
        return str(object_idx), HIT_VALID_ACTOR