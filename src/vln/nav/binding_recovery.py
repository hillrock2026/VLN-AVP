"""Bounded, evidence-based Target Binding recovery.

The ordinary binding round lets the VLM judge several adjacent bays in one
frame. From a low camera a car parked in one bay can project over the painted
floor of the next bay, so a multi-bay answer can swap the two. Recovery
therefore observes **one target bay at a time** as a 3D volume, with the bay
identity fixed by map projection before the image is sent to the model.

The fusion rules are deliberately conservative and explainable:

* only fully visible, target-only views count;
* duplicate image hashes/frames are one piece of evidence;
* stale views are ignored;
* any fresh OCCUPIED view rejects the target;
* VACANT needs at least two independent agreeing views;
* a VACANT/OCCUPIED conflict is rejected, never resolved by majority;
* identity uncertainty or insufficient evidence leaves the target UNKNOWN.

No vehicle motion is involved in this observation path. It is a bounded
sub-step of the existing Target Binding skill under the same Agent-Kernel
Session.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Sequence

from vln.nav.target_binding import (
    BindingStatus,
    CandidateObservation,
    TargetBinding,
    INTERNAL_OCCUPIED,
    INTERNAL_UNKNOWN,
    INTERNAL_VACANT,
)
from vln.nav.image_quality import (
    IMAGE_QUALITY_FAIL,
    IMAGE_QUALITY_PASS,
)

__all__ = [
    "VISIBILITY_VISIBLE",
    "VISIBILITY_PARTIALLY_VISIBLE",
    "VISIBILITY_OCCLUDED",
    "VISIBILITY_NOT_VISIBLE",
    "IDENTITY_CONFIRMED",
    "IDENTITY_UNKNOWN",
    "RECOVERY_VACANT",
    "RECOVERY_OCCUPIED",
    "RECOVERY_UNKNOWN",
    "EVIDENCE_SOURCE_NORMAL",
    "EVIDENCE_SOURCE_RECOVERY",
    "EVIDENCE_SOURCE_ACTIVE_OBSERVATION",
    "TARGETED_OBSERVATION_KIND",
    "TARGETED_LINK_SCHEMA",
    "TARGETED_POSE_TOLERANCE_M",
    "TARGETED_POSE_TOLERANCE_DEG",
    "ACCEPTANCE_ACCEPTED",
    "ACCEPTANCE_DEGRADED",
    "ACCEPTANCE_EXCLUDED",
    "OBSERVABILITY_OBSERVABLE",
    "OBSERVABILITY_DEGRADED",
    "OBSERVABILITY_NOT_OBSERVABLE",
    "OBSERVABILITY_UNKNOWN",
    "REASON_WRONG_BAY",
    "REASON_IDENTITY_UNCONFIRMED",
    "REASON_STALE",
    "REASON_DUPLICATE",
    "REASON_IMAGE_QUALITY",
    "REASON_TARGET_NOT_VISIBLE",
    "REASON_VISUAL_ADJACENCY",
    "REASON_TARGET_VOLUME_INTRUSION",
    "REASON_TARGET_REGION_OCCLUDED",
    "REASON_CRITICAL_REGION_OCCLUDED",
    "REASON_PROJECTED_OVERLAP_ONLY",
    "REASON_BOUNDARY_OCCLUDED",
    "REASON_OCCLUSION_UNVERIFIED",
    "REASON_INSUFFICIENT_VACANT",
    "REASON_CONFLICT",
    "REASON_UNRESOLVED_OCCUPIED",
    "REASON_TARGETED_RESOLVED",
    "REASON_TARGETED_LINK_MISSING",
    "REASON_TARGETED_LINK_INVALID",
    "REASON_TARGETED_CLAIM_MISMATCH",
    "REASON_TARGETED_NOT_NEWER",
    "REASON_TARGETED_DUPLICATE_IMAGE",
    "REASON_TARGETED_NOT_ACCEPTED",
    "REASON_TARGETED_NOT_VACANT",
    "REASON_TARGETED_NOT_CLEARLY_VISIBLE",
    "REASON_TARGETED_IDENTITY_UNCONFIRMED",
    "REASON_TARGETED_OCCLUSION_UNVERIFIED",
    "REASON_TARGETED_OCCLUSION_UNCHANGED",
    "REASON_TARGETED_NOT_INDEPENDENT",
    "REASON_TARGETED_POSE_MISMATCH",
    "REASON_TARGETED_OCCLUDER_MISMATCH",
    "REASON_TARGETED_STALE",
    "REASON_TARGETED_INSUFFICIENT_VIEWS",
    "REASON_TARGETED_CLAIM_NOT_OCCLUSION_ATTRIBUTED",
    "CRITICAL_OCCLUSION_EXCLUDE_RATIO",
    "CRITICAL_OCCLUSION_OCCLUDED_RATIO",
    "BOUNDARY_OCCLUSION_NOTE_RATIO",
    "EVIDENCE_DIAGNOSTICS_SCHEMA",
    "TargetIdentityObservation",
    "TargetOccupancyEvidence",
    "TargetOccupancyAssessment",
    "EvidenceAcceptance",
    "assess_evidence_acceptance",
    "assess_target_occupancy",
    "assessment_diagnostics",
    "build_recovery_binding",
]

VISIBILITY_VISIBLE = "VISIBLE"
VISIBILITY_PARTIALLY_VISIBLE = "PARTIALLY_VISIBLE"
VISIBILITY_OCCLUDED = "OCCLUDED"
VISIBILITY_NOT_VISIBLE = "NOT_VISIBLE"
_VISIBILITIES = frozenset(
    {
        VISIBILITY_VISIBLE,
        VISIBILITY_PARTIALLY_VISIBLE,
        VISIBILITY_OCCLUDED,
        VISIBILITY_NOT_VISIBLE,
    }
)
IDENTITY_CONFIRMED = "CONFIRMED"
IDENTITY_UNKNOWN = "UNKNOWN"
IDENTITY_STATES = frozenset({IDENTITY_CONFIRMED, IDENTITY_UNKNOWN})
RECOVERY_VACANT = "VACANT"
RECOVERY_OCCUPIED = "OCCUPIED"
RECOVERY_UNKNOWN = "UNKNOWN"
RECOVERY_STATES = frozenset({RECOVERY_VACANT, RECOVERY_OCCUPIED, RECOVERY_UNKNOWN})
_OCCUPANCIES = frozenset({INTERNAL_VACANT, INTERNAL_OCCUPIED, INTERNAL_UNKNOWN})

EVIDENCE_SOURCE_NORMAL = "NORMAL_BINDING"
EVIDENCE_SOURCE_RECOVERY = "RECOVERY"
#: Evidence acquired by a directed active-observation acquisition. It is a
#: distinct source so a targeted re-observation is never confused with an
#: ordinary recovery view when the evidence is summarised.
EVIDENCE_SOURCE_ACTIVE_OBSERVATION = "ACTIVE_OBSERVATION"
EVIDENCE_SOURCES = frozenset(
    {
        EVIDENCE_SOURCE_NORMAL,
        EVIDENCE_SOURCE_RECOVERY,
        EVIDENCE_SOURCE_ACTIVE_OBSERVATION,
    }
)

#: Provenance contract for a directed observation that targets one unresolved
#: OCCUPIED claim. A record without this link can never retire the claim.
TARGETED_OBSERVATION_KIND = "TARGETED_ACTIVE_OBSERVATION"
TARGETED_LINK_SCHEMA = "vln.nav.targeted_observation_link.v1"
#: The acquired camera must be at the pose whose line of sight was evaluated.
TARGETED_POSE_TOLERANCE_M = 0.15
TARGETED_POSE_TOLERANCE_DEG = 1.5
#: Camera-pose independence rule. These mirror the production values in
#: ``vln.carla.target_view_selection`` / ``vln.parking.autonomous``; they are
#: repeated here only to keep the fusion layer free of a CARLA-side import.
_INDEPENDENCE_MIN_DISTANCE_M = 0.5
_INDEPENDENCE_MIN_ANGLE_DEG = 8.0

ACCEPTANCE_ACCEPTED = "ACCEPTED"
ACCEPTANCE_DEGRADED = "DEGRADED"
ACCEPTANCE_EXCLUDED = "EXCLUDED"
ACCEPTANCE_STATES = frozenset(
    {ACCEPTANCE_ACCEPTED, ACCEPTANCE_DEGRADED, ACCEPTANCE_EXCLUDED}
)

OBSERVABILITY_OBSERVABLE = "OBSERVABLE"
OBSERVABILITY_DEGRADED = "DEGRADED"
OBSERVABILITY_NOT_OBSERVABLE = "NOT_OBSERVABLE"
OBSERVABILITY_UNKNOWN = "UNKNOWN"
OBSERVABILITY_STATES = frozenset(
    {
        OBSERVABILITY_OBSERVABLE,
        OBSERVABILITY_DEGRADED,
        OBSERVABILITY_NOT_OBSERVABLE,
        OBSERVABILITY_UNKNOWN,
    }
)

REASON_WRONG_BAY = "WRONG_BAY"
REASON_IDENTITY_UNCONFIRMED = "IDENTITY_UNCONFIRMED"
REASON_STALE = "stale"
REASON_DUPLICATE = "duplicate image/frame"
REASON_IMAGE_QUALITY = "IMAGE_QUALITY_FAILED"
REASON_TARGET_NOT_VISIBLE = "TARGET_NOT_VISIBLE"
REASON_VISUAL_ADJACENCY = "VISUAL_ADJACENCY"
REASON_TARGET_VOLUME_INTRUSION = "TARGET_VOLUME_INTRUSION"
REASON_TARGET_REGION_OCCLUDED = "TARGET_REGION_OCCLUDED"
REASON_CRITICAL_REGION_OCCLUDED = "CRITICAL_REGION_PARTIALLY_OCCLUDED"
REASON_PROJECTED_OVERLAP_ONLY = "PROJECTED_OVERLAP_ONLY"
REASON_BOUNDARY_OCCLUDED = "BOUNDARY_OCCLUDED"
REASON_OCCLUSION_UNVERIFIED = "OCCLUSION_UNVERIFIED"
REASON_INSUFFICIENT_VACANT = "INSUFFICIENT_INDEPENDENT_VACANT_VIEWS"
REASON_CONFLICT = "CONFLICTING_OCCUPANCY"
REASON_UNRESOLVED_OCCUPIED = "UNRESOLVED_OCCUPIED_SIGNAL"
REASON_EXCLUDED = "EXCLUDED"

#: Targeted-claim resolution codes. They describe why a directed observation
#: did or did not retire one unresolved OCCUPIED claim; the claim itself stays
#: in the evidence set either way.
REASON_TARGETED_RESOLVED = "RESOLVED_BY_TARGETED_OBSERVATION"
REASON_TARGETED_LINK_MISSING = "TARGETED_LINK_MISSING"
REASON_TARGETED_LINK_INVALID = "TARGETED_LINK_INVALID"
REASON_TARGETED_CLAIM_MISMATCH = "TARGETED_CLAIM_MISMATCH"
REASON_TARGETED_NOT_NEWER = "TARGETED_VIEW_NOT_NEWER"
REASON_TARGETED_DUPLICATE_IMAGE = "TARGETED_DUPLICATE_IMAGE"
REASON_TARGETED_NOT_ACCEPTED = "TARGETED_VIEW_NOT_ACCEPTED"
REASON_TARGETED_NOT_VACANT = "TARGETED_VIEW_NOT_VACANT"
REASON_TARGETED_NOT_CLEARLY_VISIBLE = "TARGETED_VIEW_NOT_CLEARLY_VISIBLE"
REASON_TARGETED_IDENTITY_UNCONFIRMED = "TARGETED_IDENTITY_UNCONFIRMED"
REASON_TARGETED_OCCLUSION_UNVERIFIED = "TARGETED_OCCLUSION_UNVERIFIED"
REASON_TARGETED_OCCLUSION_UNCHANGED = "TARGETED_OCCLUSION_NOT_IMPROVED"
REASON_TARGETED_NOT_INDEPENDENT = "TARGETED_VIEW_NOT_INDEPENDENT"
REASON_TARGETED_POSE_MISMATCH = "TARGETED_POSE_MISMATCH"
REASON_TARGETED_OCCLUDER_MISMATCH = "TARGETED_OCCLUDER_MISMATCH"
REASON_TARGETED_STALE = "TARGETED_VIEW_STALE"
REASON_TARGETED_INSUFFICIENT_VIEWS = "TARGETED_INDEPENDENT_VIEWS_INSUFFICIENT"
REASON_TARGETED_CLAIM_NOT_OCCLUSION_ATTRIBUTED = (
    "TARGETED_CLAIM_NOT_OCCLUSION_ATTRIBUTED"
)

# CAP-10B-01C policy thresholds. They apply only to measured geometric
# line-of-sight ratios (never to a raw 2D bbox overlap):
# * 10% of the occupancy-critical interior hidden already prevents VACANT:
#   parking occupancy is a binary hazard and a blind patch can hide a wheel,
#   a motorcycle or a child;
# * at 50% the region is treated as OCCLUDED rather than partially visible;
# * 50% of the painted-edge band hidden is recorded as a note only, because
#   the interior still decides occupancy.
CRITICAL_OCCLUSION_EXCLUDE_RATIO = 0.10
CRITICAL_OCCLUSION_OCCLUDED_RATIO = 0.50
BOUNDARY_OCCLUSION_NOTE_RATIO = 0.50

#: Machine-readable diagnostics carried with a binding failure. They are a
#: read-only projection of the assessment and never alter its decision.
EVIDENCE_DIAGNOSTICS_SCHEMA = "vln.cap18_01c03.evidence_diagnostics.v1"


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    if not math.isfinite(float(value)):
        raise ValueError(f"{name} must be finite")
    return float(value)


@dataclass(frozen=True)
class TargetIdentityObservation:
    """Map-projected identity for one target-only observation.

    ``parking_bay_id`` is supplied by the map/geometry layer; a model answer
    never appears in this record and cannot override it.
    """

    parking_bay_id: str
    slot_node_id: str
    label: str
    frame_id: int
    image_sha256: str
    viewpoint: str
    identity_status: str
    all_corners_in_frame: bool
    image_bbox: Optional[tuple[float, float, float, float]] = None
    side: str = ""
    bearing_deg: float = math.nan
    distance_m: float = math.nan
    source: str = "map_geometry_projection"

    def __post_init__(self) -> None:
        _nonblank(self.parking_bay_id, "parking_bay_id")
        _nonblank(self.slot_node_id, "slot_node_id")
        _nonblank(self.label, "label")
        _nonblank(self.image_sha256, "image_sha256")
        _nonblank(self.viewpoint, "viewpoint")
        _nonblank(self.source, "source")
        if type(self.frame_id) is not int or self.frame_id < 0:
            raise ValueError("frame_id must be a non-negative int")
        if self.identity_status not in IDENTITY_STATES:
            raise ValueError(f"unknown identity_status {self.identity_status!r}")
        if type(self.all_corners_in_frame) is not bool:
            raise ValueError("all_corners_in_frame must be a bool")
        if self.image_bbox is not None:
            if len(self.image_bbox) != 4 or not all(
                math.isfinite(float(value)) for value in self.image_bbox
            ):
                raise ValueError("image_bbox must be four finite numbers")
            object.__setattr__(
                self,
                "image_bbox",
                tuple(float(value) for value in self.image_bbox),
            )
        if self.side and self.side not in {"LEFT", "RIGHT", "AHEAD", "BEHIND"}:
            raise ValueError(f"unknown side {self.side!r}")
        if not (math.isfinite(self.bearing_deg) and math.isfinite(self.distance_m)):
            raise ValueError("bearing_deg/distance_m must be finite")

    def to_metadata(self) -> dict:
        return {
            "parking_bay_id": self.parking_bay_id,
            "slot_node_id": self.slot_node_id,
            "label": self.label,
            "frame_id": self.frame_id,
            "image_sha256": self.image_sha256,
            "viewpoint": self.viewpoint,
            "identity_status": self.identity_status,
            "all_corners_in_frame": self.all_corners_in_frame,
            "image_bbox": list(self.image_bbox) if self.image_bbox else None,
            "side": self.side,
            "bearing_deg": round(self.bearing_deg, 3),
            "distance_m": round(self.distance_m, 3),
            "source": self.source,
        }


@dataclass(frozen=True)
class EvidenceAcceptance:
    """Quality/visibility/identity gate for one occupancy observation."""

    target_visibility: str
    occupancy_observability: str
    acceptance_status: str
    exclusion_reasons: tuple[str, ...]
    occlusion_verified: bool = False
    critical_occluded_ratio: Optional[float] = None
    boundary_occluded_ratio: Optional[float] = None
    surface_occluded_ratio: Optional[float] = None
    upper_occluded_ratio: Optional[float] = None
    occlusion_notes: tuple[str, ...] = ()
    occlusion_method: str = ""

    def __post_init__(self) -> None:
        if self.target_visibility not in _VISIBILITIES:
            raise ValueError(f"unknown target_visibility {self.target_visibility!r}")
        if self.occupancy_observability not in OBSERVABILITY_STATES:
            raise ValueError(
                f"unknown occupancy_observability {self.occupancy_observability!r}"
            )
        if self.acceptance_status not in ACCEPTANCE_STATES:
            raise ValueError(f"unknown acceptance_status {self.acceptance_status!r}")
        if type(self.occlusion_verified) is not bool:
            raise ValueError("occlusion_verified must be a bool")
        for value, name in (
            (self.critical_occluded_ratio, "critical_occluded_ratio"),
            (self.boundary_occluded_ratio, "boundary_occluded_ratio"),
            (self.surface_occluded_ratio, "surface_occluded_ratio"),
            (self.upper_occluded_ratio, "upper_occluded_ratio"),
        ):
            if value is not None:
                _finite(value, name)
                if not 0.0 <= float(value) <= 1.0:
                    raise ValueError(f"{name} must be in [0, 1]")
        if self.occlusion_verified and self.critical_occluded_ratio is None:
            raise ValueError(
                "occlusion_verified requires critical_occluded_ratio"
            )
        object.__setattr__(
            self, "exclusion_reasons", tuple(dict.fromkeys(self.exclusion_reasons))
        )
        object.__setattr__(
            self, "occlusion_notes", tuple(dict.fromkeys(self.occlusion_notes))
        )

    def to_metadata(self) -> dict:
        return {
            "target_visibility": self.target_visibility,
            "occupancy_observability": self.occupancy_observability,
            "acceptance_status": self.acceptance_status,
            "exclusion_reasons": list(self.exclusion_reasons),
            "occlusion_verified": self.occlusion_verified,
            "critical_occluded_ratio": self.critical_occluded_ratio,
            "boundary_occluded_ratio": self.boundary_occluded_ratio,
            "surface_occluded_ratio": self.surface_occluded_ratio,
            "upper_occluded_ratio": self.upper_occluded_ratio,
            "occlusion_notes": list(self.occlusion_notes),
            "occlusion_method": self.occlusion_method,
        }


def assess_evidence_acceptance(
    *,
    occupancy: str,
    identity_status: str,
    all_corners_in_frame: bool,
    image_quality_status: str = "",
    image_quality_reasons: Sequence[str] = (),
    intrusion_3d_ratio: float = 0.0,
    visual_overlap_2d_ratio: float = 0.0,
    occluder_unknown: bool = False,
    occlusion_verified: bool = False,
    critical_occluded_ratio: Optional[float] = None,
    boundary_occluded_ratio: Optional[float] = None,
    surface_occluded_ratio: Optional[float] = None,
    upper_occluded_ratio: Optional[float] = None,
    occlusion_method: str = "",
) -> EvidenceAcceptance:
    """Decide whether one observation may support a VACANT/OCCUPIED conclusion.

    Hard image-quality defects and geometric occlusion cannot be offset by a
    high aggregate score. A partially visible view may still support OCCUPIED
    (a visible vehicle is positive evidence), but never VACANT.

    ``occlusion_verified`` selects the CAP-10B-01C rule set: when the caller has
    measured geometric line-of-sight ratios, a raw 2D bbox overlap no longer
    rejects VACANT by itself. Only a measured occlusion of the
    occupancy-critical region (or physical volume intrusion) does. The default
    ``False`` keeps the CAP-10B-01B behaviour byte-for-byte for callers that
    have no geometric measurement.

    An OCCUPIED answer is accepted as positive evidence unless the same
    measurement attributes the projection to a known neighbour outside the
    target volume: verified geometry, no unreadable occluder, zero measured 3D
    intrusion, and a nonzero 2D projection overlap. Such an answer cannot prove
    that the target's 3D space is occupied, so it is excluded as an unresolved
    OCCUPIED signal rather than accepted or converted to VACANT.
    """

    if occupancy not in _OCCUPANCIES:
        raise ValueError(f"unknown occupancy {occupancy!r}")
    if identity_status not in IDENTITY_STATES:
        raise ValueError(f"unknown identity_status {identity_status!r}")
    for value, name in (
        (intrusion_3d_ratio, "intrusion_3d_ratio"),
        (visual_overlap_2d_ratio, "visual_overlap_2d_ratio"),
    ):
        _finite(value, name)
        if value < 0.0:
            raise ValueError(f"{name} must be non-negative")
    if type(occlusion_verified) is not bool:
        raise ValueError("occlusion_verified must be a bool")
    for value, name in (
        (critical_occluded_ratio, "critical_occluded_ratio"),
        (boundary_occluded_ratio, "boundary_occluded_ratio"),
        (surface_occluded_ratio, "surface_occluded_ratio"),
        (upper_occluded_ratio, "upper_occluded_ratio"),
    ):
        if value is None:
            continue
        _finite(value, name)
        if not 0.0 <= float(value) <= 1.0:
            raise ValueError(f"{name} must be in [0, 1]")
    if occlusion_verified and critical_occluded_ratio is None:
        raise ValueError(
            "occlusion_verified requires a measured critical_occluded_ratio"
        )

    quality_failed = image_quality_status == IMAGE_QUALITY_FAIL
    reasons: list[str] = []
    notes: list[str] = []

    if not all_corners_in_frame:
        target_visibility = VISIBILITY_NOT_VISIBLE
        reasons.append(REASON_TARGET_NOT_VISIBLE)
    elif quality_failed:
        target_visibility = VISIBILITY_NOT_VISIBLE
        reasons.extend(image_quality_reasons or (REASON_IMAGE_QUALITY,))
    elif intrusion_3d_ratio >= 0.10:
        target_visibility = VISIBILITY_OCCLUDED
        reasons.append(REASON_TARGET_VOLUME_INTRUSION)
    elif occlusion_verified:
        critical = float(critical_occluded_ratio)
        if critical >= CRITICAL_OCCLUSION_OCCLUDED_RATIO:
            target_visibility = VISIBILITY_OCCLUDED
            reasons.append(REASON_TARGET_REGION_OCCLUDED)
        elif critical >= CRITICAL_OCCLUSION_EXCLUDE_RATIO:
            target_visibility = VISIBILITY_PARTIALLY_VISIBLE
            reasons.append(REASON_CRITICAL_REGION_OCCLUDED)
        elif occluder_unknown:
            target_visibility = VISIBILITY_PARTIALLY_VISIBLE
            reasons.append(REASON_OCCLUSION_UNVERIFIED)
        elif intrusion_3d_ratio > 0.0:
            # Physical intrusion below the strong threshold is still a
            # footprint conflict: a neighbour is hanging into the bay.
            target_visibility = VISIBILITY_PARTIALLY_VISIBLE
            reasons.append(REASON_VISUAL_ADJACENCY)
        else:
            target_visibility = VISIBILITY_VISIBLE
            if visual_overlap_2d_ratio >= 0.05:
                notes.append(REASON_PROJECTED_OVERLAP_ONLY)
            if (
                boundary_occluded_ratio is not None
                and boundary_occluded_ratio >= BOUNDARY_OCCLUSION_NOTE_RATIO
            ):
                notes.append(REASON_BOUNDARY_OCCLUDED)
    elif intrusion_3d_ratio > 0.0 or visual_overlap_2d_ratio >= 0.05:
        target_visibility = VISIBILITY_PARTIALLY_VISIBLE
        reasons.append(REASON_VISUAL_ADJACENCY)
    elif occluder_unknown:
        target_visibility = VISIBILITY_PARTIALLY_VISIBLE
        reasons.append(REASON_OCCLUSION_UNVERIFIED)
    else:
        target_visibility = VISIBILITY_VISIBLE

    if target_visibility in {VISIBILITY_NOT_VISIBLE, VISIBILITY_OCCLUDED}:
        observability = OBSERVABILITY_NOT_OBSERVABLE
    elif target_visibility == VISIBILITY_PARTIALLY_VISIBLE:
        observability = (
            OBSERVABILITY_UNKNOWN
            if REASON_OCCLUSION_UNVERIFIED in reasons
            else OBSERVABILITY_DEGRADED
        )
    else:
        observability = OBSERVABILITY_OBSERVABLE

    if identity_status != IDENTITY_CONFIRMED:
        acceptance = ACCEPTANCE_EXCLUDED
        reasons.append(REASON_IDENTITY_UNCONFIRMED)
    elif quality_failed:
        acceptance = ACCEPTANCE_EXCLUDED
    elif occupancy == INTERNAL_OCCUPIED:
        if target_visibility == VISIBILITY_NOT_VISIBLE:
            acceptance = ACCEPTANCE_EXCLUDED
            reasons.append(REASON_TARGET_NOT_VISIBLE)
        elif (
            occlusion_verified
            and not occluder_unknown
            and intrusion_3d_ratio == 0.0
            and visual_overlap_2d_ratio >= 0.05
        ):
            # Verified geometry finds no object inside the target volume while
            # a known neighbour's measured cuboid projects over the bay. The
            # OCCUPIED answer is then attributable to that neighbour and cannot
            # prove the target's 3D space is occupied; keep it as an
            # unresolved signal instead of accepting or rejecting the target.
            acceptance = ACCEPTANCE_EXCLUDED
            reasons.append(REASON_UNRESOLVED_OCCUPIED)
        else:
            acceptance = ACCEPTANCE_ACCEPTED
    elif occupancy == INTERNAL_VACANT:
        if (
            target_visibility != VISIBILITY_VISIBLE
            or observability != OBSERVABILITY_OBSERVABLE
        ):
            acceptance = ACCEPTANCE_EXCLUDED
            if target_visibility in {
                VISIBILITY_NOT_VISIBLE,
                VISIBILITY_OCCLUDED,
            }:
                reasons.append(REASON_TARGET_NOT_VISIBLE)
            elif REASON_CRITICAL_REGION_OCCLUDED in reasons:
                reasons.append(REASON_CRITICAL_REGION_OCCLUDED)
            elif REASON_VISUAL_ADJACENCY in reasons:
                reasons.append(REASON_VISUAL_ADJACENCY)
            elif REASON_OCCLUSION_UNVERIFIED in reasons:
                reasons.append(REASON_OCCLUSION_UNVERIFIED)
            else:
                reasons.append(REASON_EXCLUDED)
        else:
            acceptance = ACCEPTANCE_ACCEPTED
    else:
        if target_visibility == VISIBILITY_NOT_VISIBLE:
            acceptance = ACCEPTANCE_EXCLUDED
            reasons.append(REASON_TARGET_NOT_VISIBLE)
        else:
            acceptance = ACCEPTANCE_ACCEPTED

    if acceptance == ACCEPTANCE_EXCLUDED and not reasons:
        reasons.append(REASON_EXCLUDED)
    return EvidenceAcceptance(
        target_visibility=target_visibility,
        occupancy_observability=observability,
        acceptance_status=acceptance,
        exclusion_reasons=tuple(reasons),
        occlusion_verified=occlusion_verified,
        critical_occluded_ratio=critical_occluded_ratio,
        boundary_occluded_ratio=boundary_occluded_ratio,
        surface_occluded_ratio=surface_occluded_ratio,
        upper_occluded_ratio=upper_occluded_ratio,
        occlusion_notes=tuple(notes),
        occlusion_method=occlusion_method,
    )


@dataclass(frozen=True)
class TargetOccupancyEvidence:
    """One target-only visual occupancy observation."""

    observation_id: str
    frame_id: int
    timestamp: str
    parking_bay_id: str
    slot_node_id: str
    label: str
    viewpoint: str
    camera_pose: Mapping[str, Any]
    image_ref: str
    image_sha256: str
    visibility: str
    occupancy: str
    supporting_text: str
    model_text: str
    quality_score: float = 1.0
    evidence_source: str = EVIDENCE_SOURCE_RECOVERY
    evidence_id: str = ""
    observed_at: str = ""
    raw_model_output: str = ""
    identity_status: str = IDENTITY_CONFIRMED
    image_quality_metrics: Optional[Mapping[str, Any]] = None
    image_quality_status: str = ""
    target_visibility: str = ""
    occupancy_observability: str = OBSERVABILITY_OBSERVABLE
    acceptance_status: str = ACCEPTANCE_ACCEPTED
    exclusion_reasons: tuple[str, ...] = ()
    raw_image_ref: str = ""
    raw_image_sha256: str = ""
    independence_group: str = ""
    correlation_note: str = ""
    occlusion_metrics: Optional[Mapping[str, Any]] = None
    #: Provenance of a directed active observation. Present only on evidence
    #: acquired to re-observe one specific unresolved OCCUPIED claim; it is
    #: what allows that claim to be retired (never the image alone).
    targeted_observation: Optional[Mapping[str, Any]] = None

    def __post_init__(self) -> None:
        for name in (
            "observation_id",
            "timestamp",
            "parking_bay_id",
            "slot_node_id",
            "label",
            "viewpoint",
            "image_ref",
            "image_sha256",
        ):
            _nonblank(getattr(self, name), name)
        if type(self.frame_id) is not int or self.frame_id < 0:
            raise ValueError("frame_id must be a non-negative int")
        if not isinstance(self.camera_pose, Mapping):
            raise ValueError("camera_pose must be an object")
        if self.visibility not in _VISIBILITIES:
            raise ValueError(f"unknown visibility {self.visibility!r}")
        if self.occupancy not in _OCCUPANCIES:
            raise ValueError(f"unknown occupancy {self.occupancy!r}")
        if not isinstance(self.supporting_text, str) or not isinstance(
            self.model_text, str
        ):
            raise ValueError("supporting_text/model_text must be strings")
        _finite(self.quality_score, "quality_score")
        if self.quality_score < 0.0:
            raise ValueError("quality_score must be non-negative")
        if self.evidence_source not in EVIDENCE_SOURCES:
            raise ValueError(f"unknown evidence_source {self.evidence_source!r}")
        if self.identity_status not in IDENTITY_STATES:
            raise ValueError(f"unknown identity_status {self.identity_status!r}")
        if self.image_quality_status not in {
            "",
            IMAGE_QUALITY_PASS,
            IMAGE_QUALITY_FAIL,
            "UNKNOWN",
        }:
            raise ValueError(
                f"unknown image_quality_status {self.image_quality_status!r}"
            )
        if self.image_quality_metrics is not None and not isinstance(
            self.image_quality_metrics, Mapping
        ):
            raise ValueError("image_quality_metrics must be an object or None")
        if self.occlusion_metrics is not None and not isinstance(
            self.occlusion_metrics, Mapping
        ):
            raise ValueError("occlusion_metrics must be an object or None")
        if self.targeted_observation is not None and not isinstance(
            self.targeted_observation, Mapping
        ):
            raise ValueError("targeted_observation must be an object or None")
        target_visibility = self.target_visibility or self.visibility
        if target_visibility not in _VISIBILITIES:
            raise ValueError(f"unknown target_visibility {target_visibility!r}")
        object.__setattr__(self, "target_visibility", target_visibility)
        if self.occupancy_observability not in OBSERVABILITY_STATES:
            raise ValueError(
                f"unknown occupancy_observability "
                f"{self.occupancy_observability!r}"
            )
        if self.acceptance_status not in ACCEPTANCE_STATES:
            raise ValueError(
                f"unknown acceptance_status {self.acceptance_status!r}"
            )
        object.__setattr__(
            self, "exclusion_reasons", tuple(dict.fromkeys(self.exclusion_reasons))
        )
        object.__setattr__(self, "evidence_id", self.evidence_id or self.observation_id)
        object.__setattr__(self, "observed_at", self.observed_at or self.timestamp)
        object.__setattr__(
            self, "raw_model_output", self.raw_model_output or self.model_text
        )

    @property
    def is_visible(self) -> bool:
        return self.target_visibility == VISIBILITY_VISIBLE

    def to_metadata(self) -> dict:
        return {
            "evidence_id": self.evidence_id,
            "evidence_source": self.evidence_source,
            "observation_id": self.observation_id,
            "frame_id": self.frame_id,
            "timestamp": self.timestamp,
            "observed_at": self.observed_at,
            "parking_bay_id": self.parking_bay_id,
            "slot_node_id": self.slot_node_id,
            "label": self.label,
            "viewpoint": self.viewpoint,
            "camera_pose": dict(self.camera_pose),
            "image_ref": self.image_ref,
            "image_sha256": self.image_sha256,
            "raw_image_ref": self.raw_image_ref,
            "raw_image_sha256": self.raw_image_sha256,
            "visibility": self.visibility,
            "target_visibility": self.target_visibility,
            "occupancy_observability": self.occupancy_observability,
            "occupancy": self.occupancy,
            "identity_status": self.identity_status,
            "acceptance_status": self.acceptance_status,
            "exclusion_reasons": list(self.exclusion_reasons),
            "supporting_text": self.supporting_text,
            "model_text": self.model_text,
            "raw_model_output": self.raw_model_output,
            "image_quality_status": self.image_quality_status,
            "image_quality_metrics": (
                dict(self.image_quality_metrics)
                if self.image_quality_metrics is not None
                else None
            ),
            "occlusion_metrics": (
                dict(self.occlusion_metrics)
                if self.occlusion_metrics is not None
                else None
            ),
            "quality_score": self.quality_score,
            "independence_group": self.independence_group,
            "correlation_note": self.correlation_note,
            "targeted_observation": (
                dict(self.targeted_observation)
                if self.targeted_observation is not None
                else None
            ),
        }


@dataclass(frozen=True)
class TargetOccupancyAssessment:
    target_bay_id: str
    target_slot_node_id: str
    identity_status: str
    occupancy: str
    sufficient: bool
    independent_view_count: int
    evidence: tuple[TargetOccupancyEvidence, ...]
    identity_observations: tuple[TargetIdentityObservation, ...]
    ignored: tuple[Mapping[str, Any], ...]
    reasons: tuple[str, ...]
    frame_ids: tuple[int, ...]
    decision_code: str = ""
    raw_evidence_count: int = 0
    accepted_count: int = 0
    excluded_count: int = 0
    degraded_count: int = 0
    vacant_evidence_ids: tuple[str, ...] = ()
    occupied_evidence_ids: tuple[str, ...] = ()
    unknown_evidence_ids: tuple[str, ...] = ()
    identity_uncertain_ids: tuple[str, ...] = ()
    quality_issue_ids: tuple[str, ...] = ()
    unresolved_occupied_ids: tuple[str, ...] = ()
    source_counts: Mapping[str, Any] = field(default_factory=dict)
    cross_stage_conflict: bool = False
    cross_view_conflict: bool = False
    correlated_groups: Mapping[str, tuple[str, ...]] = field(default_factory=dict)
    excluded: tuple[Mapping[str, Any], ...] = ()
    duplicate_evidence: tuple[Mapping[str, Any], ...] = ()
    #: Unresolved OCCUPIED claims retired by a verified directed observation.
    #: The claim records remain in ``evidence``/``excluded``; these ids only
    #: stop them from blocking the decision.
    resolved_occupied_claim_ids: tuple[str, ...] = ()
    claim_resolutions: tuple[Mapping[str, Any], ...] = ()
    targeted_resolution_checks: tuple[Mapping[str, Any], ...] = ()

    def to_summary(self) -> dict:
        """Compact, Context-safe view of the assessment.

        Full prompts, model text and raw metric dictionaries stay in the
        evidence files; this summary keeps every decision-relevant id, count,
        conflict flag and exclusion reason.
        """

        return {
            "schema": "vln.cap10b01b.occupancy_assessment_summary.v1",
            "target_bay_id": self.target_bay_id,
            "target_slot_node_id": self.target_slot_node_id,
            "identity_status": self.identity_status,
            "occupancy": self.occupancy,
            "sufficient": self.sufficient,
            "independent_view_count": self.independent_view_count,
            "decision_code": self.decision_code,
            "raw_evidence_count": self.raw_evidence_count,
            "accepted_count": self.accepted_count,
            "excluded_count": self.excluded_count,
            "degraded_count": self.degraded_count,
            "source_counts": {
                key: dict(value) for key, value in self.source_counts.items()
            },
            "vacant_evidence_ids": list(self.vacant_evidence_ids),
            "occupied_evidence_ids": list(self.occupied_evidence_ids),
            "unknown_evidence_ids": list(self.unknown_evidence_ids),
            "identity_uncertain_ids": list(self.identity_uncertain_ids),
            "quality_issue_ids": list(self.quality_issue_ids),
            "unresolved_occupied_ids": list(self.unresolved_occupied_ids),
            "resolved_occupied_claim_ids": list(
                self.resolved_occupied_claim_ids
            ),
            "targeted_resolution_checks": [
                dict(item) for item in self.targeted_resolution_checks
            ],
            "cross_stage_conflict": self.cross_stage_conflict,
            "cross_view_conflict": self.cross_view_conflict,
            "correlated_groups": {
                key: list(value) for key, value in self.correlated_groups.items()
            },
            "evidence": [
                {
                    "evidence_id": item.evidence_id,
                    "evidence_source": item.evidence_source,
                    "frame_id": item.frame_id,
                    "occupancy": item.occupancy,
                    "identity_status": item.identity_status,
                    "target_visibility": item.target_visibility,
                    "occupancy_observability": item.occupancy_observability,
                    "acceptance_status": item.acceptance_status,
                    "image_quality_status": item.image_quality_status,
                    "exclusion_reasons": list(item.exclusion_reasons),
                    "quality_score": item.quality_score,
                    "occlusion_verified": bool(
                        (item.occlusion_metrics or {}).get("verified")
                    ),
                    "critical_occluded_ratio": (
                        (item.occlusion_metrics or {}).get(
                            "critical_occluded_ratio"
                        )
                    ),
                }
                for item in self.evidence
            ],
            "excluded": [
                {
                    "evidence_id": entry.get("evidence_id"),
                    "source": entry.get("source"),
                    "occupancy": entry.get("occupancy"),
                    "reason_codes": list(entry.get("reason_codes") or ()),
                }
                for entry in self.excluded
            ],
            "ignored": [
                {
                    "evidence_id": entry.get("evidence_id"),
                    "source": entry.get("source"),
                    "reason": entry.get("reason"),
                }
                for entry in self.ignored
            ],
            "reasons": list(self.reasons),
            "frame_ids": list(self.frame_ids),
        }

    def to_metadata(self) -> dict:
        return {
            "target_bay_id": self.target_bay_id,
            "target_slot_node_id": self.target_slot_node_id,
            "identity_status": self.identity_status,
            "occupancy": self.occupancy,
            "sufficient": self.sufficient,
            "independent_view_count": self.independent_view_count,
            "decision_code": self.decision_code,
            "raw_evidence_count": self.raw_evidence_count,
            "accepted_count": self.accepted_count,
            "excluded_count": self.excluded_count,
            "degraded_count": self.degraded_count,
            "source_counts": {
                key: dict(value) for key, value in self.source_counts.items()
            },
            "vacant_evidence_ids": list(self.vacant_evidence_ids),
            "occupied_evidence_ids": list(self.occupied_evidence_ids),
            "unknown_evidence_ids": list(self.unknown_evidence_ids),
            "identity_uncertain_ids": list(self.identity_uncertain_ids),
            "quality_issue_ids": list(self.quality_issue_ids),
            "unresolved_occupied_ids": list(self.unresolved_occupied_ids),
            "resolved_occupied_claim_ids": list(
                self.resolved_occupied_claim_ids
            ),
            "claim_resolutions": [
                dict(item) for item in self.claim_resolutions
            ],
            "targeted_resolution_checks": [
                dict(item) for item in self.targeted_resolution_checks
            ],
            "cross_stage_conflict": self.cross_stage_conflict,
            "cross_view_conflict": self.cross_view_conflict,
            "correlated_groups": {
                key: list(value) for key, value in self.correlated_groups.items()
            },
            "evidence": [item.to_metadata() for item in self.evidence],
            "identity_observations": [
                item.to_metadata() for item in self.identity_observations
            ],
            "ignored": [dict(item) for item in self.ignored],
            "excluded": [dict(item) for item in self.excluded],
            "duplicate_evidence": [dict(item) for item in self.duplicate_evidence],
            "reasons": list(self.reasons),
            "frame_ids": list(self.frame_ids),
        }


def assessment_diagnostics(
    assessment: TargetOccupancyAssessment,
) -> dict:
    """Preserve the exact refusal reason codes of one assessment.

    This is a read-only projection. It does not reinterpret the decision, does
    not change occupancy or identity state, and does not promote an excluded
    view. It exists so an upstream failure can keep ``decision_code`` and every
    per-evidence reason code instead of collapsing to one generic message.
    """

    if not isinstance(assessment, TargetOccupancyAssessment):
        raise TypeError("assessment must be a TargetOccupancyAssessment")
    reason_codes: list[str] = list(assessment.reasons)
    excluded: list[dict] = []
    for entry in assessment.excluded:
        codes = [str(code) for code in (entry.get("reason_codes") or ())]
        reason_codes.extend(codes)
        excluded.append(
            {
                "evidence_id": entry.get("evidence_id"),
                "source": entry.get("source"),
                "occupancy": entry.get("occupancy"),
                "identity_status": entry.get("identity_status"),
                "target_visibility": entry.get("target_visibility"),
                "acceptance_status": entry.get("acceptance_status"),
                "image_quality_status": entry.get("image_quality_status"),
                "reason_codes": codes,
            }
        )
    ignored = [
        {
            "evidence_id": entry.get("evidence_id"),
            "source": entry.get("source"),
            "reason": entry.get("reason"),
        }
        for entry in assessment.ignored
    ]
    return {
        "schema": EVIDENCE_DIAGNOSTICS_SCHEMA,
        "authority": (
            "read-only projection of the production assessment; the "
            "assessment decision is unchanged"
        ),
        "target_bay_id": assessment.target_bay_id,
        "target_slot_node_id": assessment.target_slot_node_id,
        "decision_code": assessment.decision_code,
        "identity_status": assessment.identity_status,
        "occupancy": assessment.occupancy,
        "sufficient": assessment.sufficient,
        "reason_codes": list(dict.fromkeys(reason_codes)),
        "reasons": list(assessment.reasons),
        "identity_uncertain_ids": list(assessment.identity_uncertain_ids),
        "quality_issue_ids": list(assessment.quality_issue_ids),
        "unresolved_occupied_ids": list(assessment.unresolved_occupied_ids),
        "accepted_count": assessment.accepted_count,
        "excluded_count": assessment.excluded_count,
        "degraded_count": assessment.degraded_count,
        "raw_evidence_count": assessment.raw_evidence_count,
        "independent_view_count": assessment.independent_view_count,
        "excluded": excluded,
        "ignored": ignored,
        "occupancy_unchanged": True,
    }


def _identity_status_map(
    evidence: Sequence[TargetOccupancyEvidence],
    identities: Sequence[TargetIdentityObservation],
) -> dict[str, str]:
    mapping: dict[str, str] = {}
    for item in evidence:
        matches = [
            identity
            for identity in identities
            if identity.frame_id == item.frame_id
            and (
                identity.image_sha256 == item.image_sha256
                or identity.viewpoint == item.viewpoint
            )
        ]
        mapping[item.evidence_id] = (
            matches[0].identity_status if matches else item.identity_status
        )
    return mapping


def _pose_tuple(
    evidence: TargetOccupancyEvidence,
) -> Optional[tuple[float, float, float, float, float]]:
    pose = evidence.camera_pose
    try:
        return (
            float(pose["x"]),
            float(pose["y"]),
            float(pose["z"]),
            float(pose.get("yaw", 0.0)),
            float(pose.get("pitch", 0.0)),
        )
    except (KeyError, TypeError, ValueError):
        return None


def _angle_delta(first: float, second: float) -> float:
    return abs((first - second + 180.0) % 360.0 - 180.0)


def _views_are_related(
    first: TargetOccupancyEvidence, second: TargetOccupancyEvidence
) -> bool:
    first_pose = _pose_tuple(first)
    second_pose = _pose_tuple(second)
    if first_pose is None or second_pose is None:
        return False
    distance = math.sqrt(
        sum((a - b) ** 2 for a, b in zip(first_pose[:3], second_pose[:3]))
    )
    return (
        distance <= 0.5
        and _angle_delta(first_pose[3], second_pose[3]) <= 8.0
        and abs(first_pose[4] - second_pose[4]) <= 8.0
    )


def _assign_view_groups(
    evidence: Sequence[TargetOccupancyEvidence],
) -> tuple[dict[str, str], dict[str, tuple[str, ...]]]:
    groups: list[dict[str, Any]] = []
    assignment: dict[str, str] = {}
    for item in evidence:
        for group in groups:
            if _views_are_related(item, group["representative"]):
                group["ids"].append(item.evidence_id)
                assignment[item.evidence_id] = group["id"]
                break
        else:
            group_id = f"view-{len(groups)}"
            groups.append(
                {
                    "id": group_id,
                    "representative": item,
                    "ids": [item.evidence_id],
                }
            )
            assignment[item.evidence_id] = group_id
    correlated = {
        group["id"]: tuple(group["ids"])
        for group in groups
        if len(group["ids"]) > 1
    }
    return assignment, correlated


def _visibility_exclusion_reason(
    evidence: TargetOccupancyEvidence,
) -> Optional[str]:
    if evidence.target_visibility in {
        VISIBILITY_NOT_VISIBLE,
        VISIBILITY_OCCLUDED,
    }:
        return REASON_TARGET_NOT_VISIBLE
    if evidence.target_visibility == VISIBILITY_PARTIALLY_VISIBLE:
        return REASON_VISUAL_ADJACENCY
    return None


def _pose_values(
    pose: Mapping[str, Any],
) -> Optional[tuple[float, float, float, float, float]]:
    try:
        return (
            float(pose["x"]),
            float(pose["y"]),
            float(pose["z"]),
            float(pose.get("yaw", 0.0)),
            float(pose.get("pitch", 0.0)),
        )
    except (KeyError, TypeError, ValueError):
        return None


def _camera_poses_are_independent(
    first: Mapping[str, Any], second: Mapping[str, Any]
) -> bool:
    first_values = _pose_values(first)
    second_values = _pose_values(second)
    if first_values is None or second_values is None:
        return False
    distance = math.sqrt(
        sum(
            (a - b) ** 2
            for a, b in zip(first_values[:3], second_values[:3])
        )
    )
    yaw_delta = _angle_delta(first_values[3], second_values[3])
    pitch_delta = abs(first_values[4] - second_values[4])
    return not (
        distance <= _INDEPENDENCE_MIN_DISTANCE_M
        and yaw_delta <= _INDEPENDENCE_MIN_ANGLE_DEG
        and pitch_delta <= _INDEPENDENCE_MIN_ANGLE_DEG
    )


def _claim_occluder_ids(claim: TargetOccupancyEvidence) -> tuple[int, ...]:
    metrics = claim.occlusion_metrics or {}
    ids: set[int] = set()
    for occluder in metrics.get("occluders") or ():
        if not isinstance(occluder, Mapping):
            continue
        actor_id = occluder.get("actor_id")
        if type(actor_id) is int and actor_id >= 0:
            ids.add(actor_id)
    return tuple(sorted(ids))


def _verified_critical_ratio(
    evidence: TargetOccupancyEvidence,
) -> Optional[float]:
    metrics = evidence.occlusion_metrics or {}
    if metrics.get("verified") is not True:
        return None
    value = metrics.get("critical_occluded_ratio")
    if type(value) not in (int, float) or not math.isfinite(float(value)):
        return None
    return float(value)


def _targeted_link_proof(
    claim: TargetOccupancyEvidence,
    candidate: TargetOccupancyEvidence,
    *,
    accepted_ids: set[str],
    identity_status_by_id: Mapping[str, str],
    current_frame: int,
    max_frame_age: int,
    claim_ratio: float,
) -> tuple[Optional[dict], dict]:
    """Validate one directed observation against one unresolved claim.

    Everything is checked from the records themselves: the link, the newer
    frame, the accepted VACANT verdict, the measured line of sight, the
    acquired camera pose and the occluder attribution. Any missing or
    inconsistent item keeps the claim blocking.
    """

    link = candidate.targeted_observation
    if not isinstance(link, Mapping):
        return None, {
            "reason_codes": [REASON_TARGETED_LINK_MISSING],
        }
    if (
        str(link.get("schema") or "") != TARGETED_LINK_SCHEMA
        or str(link.get("observation_kind") or "")
        != TARGETED_OBSERVATION_KIND
        or candidate.evidence_source != EVIDENCE_SOURCE_ACTIVE_OBSERVATION
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_LINK_INVALID],
        }
    if (
        str(link.get("claim_evidence_id") or "") != claim.evidence_id
        or str(link.get("target_bay_id") or "") != claim.parking_bay_id
        or str(link.get("target_slot_node_id") or "") != claim.slot_node_id
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_CLAIM_MISMATCH],
        }
    link_frames = (
        link.get("claim_frame_id"),
        link.get("actual_frame_id"),
    )
    if (
        type(link_frames[0]) is not int
        or link_frames[0] != claim.frame_id
        or type(link_frames[1]) is not int
        or link_frames[1] != candidate.frame_id
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_CLAIM_MISMATCH],
        }
    if str(link.get("selected_view") or "").strip() == "" or str(
        link.get("plan_id") or ""
    ).strip() == "":
        return None, {
            "reason_codes": [REASON_TARGETED_LINK_INVALID],
        }

    claim_occluders = set(_claim_occluder_ids(claim))
    linked_occluders = {
        int(value)
        for value in (link.get("occluder_actor_ids") or ())
        if type(value) is int and value >= 0
    }
    if not claim_occluders <= linked_occluders:
        return None, {
            "reason_codes": [REASON_TARGETED_OCCLUDER_MISMATCH],
            "claim_occluder_actor_ids": sorted(claim_occluders),
            "link_occluder_actor_ids": sorted(linked_occluders),
        }

    evaluated = link.get("evaluated")
    evaluated_ratio = (
        evaluated.get("critical_occluded_ratio")
        if isinstance(evaluated, Mapping)
        else None
    )
    if (
        type(evaluated_ratio) not in (int, float)
        or not math.isfinite(float(evaluated_ratio))
        or float(evaluated_ratio) > CRITICAL_OCCLUSION_EXCLUDE_RATIO
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_LINK_INVALID],
        }

    planned_pose = link.get("planned_camera_pose")
    actual_pose = candidate.camera_pose
    if not isinstance(planned_pose, Mapping):
        return None, {
            "reason_codes": [REASON_TARGETED_POSE_MISMATCH],
        }
    planned_values = _pose_values(planned_pose)
    actual_values = _pose_values(actual_pose)
    if planned_values is None or actual_values is None:
        return None, {
            "reason_codes": [REASON_TARGETED_POSE_MISMATCH],
        }
    pose_distance = math.sqrt(
        sum((a - b) ** 2 for a, b in zip(planned_values[:3], actual_values[:3]))
    )
    yaw_gap = _angle_delta(planned_values[3], actual_values[3])
    pitch_gap = abs(planned_values[4] - actual_values[4])
    if (
        pose_distance > TARGETED_POSE_TOLERANCE_M
        or yaw_gap > TARGETED_POSE_TOLERANCE_DEG
        or pitch_gap > TARGETED_POSE_TOLERANCE_DEG
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_POSE_MISMATCH],
            "planned_camera_pose": dict(planned_pose),
            "actual_camera_pose": dict(actual_pose),
            "pose_distance_m": round(pose_distance, 4),
            "yaw_gap_deg": round(yaw_gap, 4),
            "pitch_gap_deg": round(pitch_gap, 4),
        }

    if candidate.frame_id <= claim.frame_id:
        return None, {
            "reason_codes": [REASON_TARGETED_NOT_NEWER],
        }
    if current_frame - candidate.frame_id > max_frame_age:
        return None, {
            "reason_codes": [REASON_TARGETED_STALE],
        }
    if (
        candidate.image_sha256 == claim.image_sha256
        or int(candidate.frame_id) == int(claim.frame_id)
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_DUPLICATE_IMAGE],
        }
    if identity_status_by_id.get(candidate.evidence_id) != IDENTITY_CONFIRMED:
        return None, {
            "reason_codes": [REASON_TARGETED_IDENTITY_UNCONFIRMED],
        }
    if candidate.occupancy != INTERNAL_VACANT:
        return None, {
            "reason_codes": [REASON_TARGETED_NOT_VACANT],
        }
    if (
        candidate.target_visibility != VISIBILITY_VISIBLE
        or candidate.occupancy_observability != OBSERVABILITY_OBSERVABLE
    ):
        return None, {
            "reason_codes": [REASON_TARGETED_NOT_CLEARLY_VISIBLE],
        }
    if candidate.evidence_id not in accepted_ids:
        return None, {
            "reason_codes": [REASON_TARGETED_NOT_ACCEPTED],
        }
    resolver_ratio = _verified_critical_ratio(candidate)
    if resolver_ratio is None:
        return None, {
            "reason_codes": [REASON_TARGETED_OCCLUSION_UNVERIFIED],
        }
    if resolver_ratio > CRITICAL_OCCLUSION_EXCLUDE_RATIO:
        return None, {
            "reason_codes": [REASON_TARGETED_OCCLUSION_UNVERIFIED],
            "measured_critical_occluded_ratio": round(resolver_ratio, 6),
        }
    if resolver_ratio >= claim_ratio:
        return None, {
            "reason_codes": [REASON_TARGETED_OCCLUSION_UNCHANGED],
            "measured_critical_occluded_ratio": round(resolver_ratio, 6),
            "claim_critical_occluded_ratio": round(claim_ratio, 6),
        }
    if not _camera_poses_are_independent(claim.camera_pose, actual_pose):
        return None, {
            "reason_codes": [REASON_TARGETED_NOT_INDEPENDENT],
        }

    proof = {
        "claim_evidence_id": claim.evidence_id,
        "claim_frame_id": claim.frame_id,
        "claim_critical_occluded_ratio": round(claim_ratio, 6),
        "resolving_evidence_id": candidate.evidence_id,
        "resolving_frame_id": candidate.frame_id,
        "resolving_critical_occluded_ratio": round(resolver_ratio, 6),
        "resolving_camera_pose": dict(actual_pose),
        "plan_id": str(link.get("plan_id")),
        "request_id": str(link.get("request_id") or ""),
        "selected_view": str(link.get("selected_view")),
        "occluder_actor_ids": sorted(claim_occluders),
        "planned_critical_occluded_ratio": round(float(evaluated_ratio), 6),
        "pose_distance_m": round(pose_distance, 4),
        "reason_codes": [REASON_TARGETED_RESOLVED],
    }
    return proof, {"reason_codes": [REASON_TARGETED_RESOLVED]}


def _targeted_claim_resolution(
    claim: TargetOccupancyEvidence,
    candidates: Sequence[TargetOccupancyEvidence],
    *,
    accepted_ids: set[str],
    identity_status_by_id: Mapping[str, str],
    current_frame: int,
    max_frame_age: int,
) -> tuple[Optional[dict], list[dict]]:
    """Try to retire one unresolved OCCUPIED claim with directed evidence."""

    claim_ratio = _verified_critical_ratio(claim)
    claim_occluders = _claim_occluder_ids(claim)
    if (
        REASON_UNRESOLVED_OCCUPIED not in claim.exclusion_reasons
        or claim.occupancy != INTERNAL_OCCUPIED
        or claim_ratio is None
        or claim_ratio <= CRITICAL_OCCLUSION_EXCLUDE_RATIO
        or not claim_occluders
    ):
        return None, [
            {
                "claim_evidence_id": claim.evidence_id,
                "resolvable": False,
                "reason_codes": [REASON_TARGETED_CLAIM_NOT_OCCLUSION_ATTRIBUTED],
            }
        ]

    checks: list[dict] = []
    proofs: list[tuple[int, dict]] = []
    for candidate in candidates:
        link = candidate.targeted_observation
        if not isinstance(link, Mapping) or str(
            link.get("claim_evidence_id") or ""
        ) != claim.evidence_id:
            continue
        proof, check = _targeted_link_proof(
            claim,
            candidate,
            accepted_ids=accepted_ids,
            identity_status_by_id=identity_status_by_id,
            current_frame=current_frame,
            max_frame_age=max_frame_age,
            claim_ratio=claim_ratio,
        )
        checks.append(
            {
                "claim_evidence_id": claim.evidence_id,
                "evidence_id": candidate.evidence_id,
                **check,
            }
        )
        if proof is not None:
            proofs.append((candidate.frame_id, proof))

    if not proofs:
        if not checks:
            checks.append(
                {
                    "claim_evidence_id": claim.evidence_id,
                    "evidence_id": None,
                    "reason_codes": [REASON_TARGETED_LINK_MISSING],
                }
            )
        return None, checks
    # A claim that rests on a model OCCUPIED answer is retired only by two
    # independent directed views; one new picture cannot outvote it.
    independent_poses: list[Mapping[str, Any]] = []
    for _, proof in sorted(proofs, key=lambda item: item[0]):
        pose = proof["resolving_camera_pose"]
        if all(
            _camera_poses_are_independent(pose, prior)
            for prior in independent_poses
        ):
            independent_poses.append(pose)
    if len(independent_poses) < 2:
        checks.append(
            {
                "claim_evidence_id": claim.evidence_id,
                "evidence_id": None,
                "reason_codes": [REASON_TARGETED_INSUFFICIENT_VIEWS],
                "valid_proof_count": len(proofs),
                "independent_view_count": len(independent_poses),
            }
        )
        return None, checks
    proofs.sort(key=lambda item: item[0])
    primary = proofs[-1][1]
    primary["resolving_evidence_ids"] = [
        proof["resolving_evidence_id"] for _, proof in proofs
    ]
    primary["resolving_frame_ids"] = [
        proof["resolving_frame_id"] for _, proof in proofs
    ]
    primary["independent_view_count"] = len(independent_poses)
    return primary, checks


def assess_target_occupancy(
    evidence: Sequence[TargetOccupancyEvidence],
    *,
    target_bay_id: str,
    target_slot_node_id: str,
    identity_observations: Sequence[TargetIdentityObservation] = (),
    current_frame: Optional[int] = None,
    min_views: int = 2,
    max_frame_age: int = 300,
) -> TargetOccupancyAssessment:
    """Fuse NORMAL_BINDING and RECOVERY evidence into one conservative result.

    Accepted OCCUPIED evidence always rejects the target. VACANT needs enough
    independent, accepted VACANT views and no unresolved occupancy signal.
    Excluded evidence stays in the output with explicit reason codes.
    """

    _nonblank(target_bay_id, "target_bay_id")
    _nonblank(target_slot_node_id, "target_slot_node_id")
    if type(min_views) is not int or min_views < 2:
        raise ValueError("min_views must be an int >= 2")
    if type(max_frame_age) is not int or max_frame_age < 0:
        raise ValueError("max_frame_age must be a non-negative int")

    all_evidence = list(evidence)
    target_evidence = [
        item
        for item in all_evidence
        if item.parking_bay_id == target_bay_id
        and item.slot_node_id == target_slot_node_id
    ]
    target_identity = [
        item
        for item in identity_observations
        if item.parking_bay_id == target_bay_id
        and item.slot_node_id == target_slot_node_id
    ]
    ignored: list[Mapping[str, Any]] = []
    excluded_entries: list[Mapping[str, Any]] = []
    duplicate_entries: list[Mapping[str, Any]] = []
    reasons: list[str] = []

    for item in all_evidence:
        if item not in target_evidence:
            ignored.append(
                {
                    "evidence_id": item.evidence_id,
                    "source": item.evidence_source,
                    "reason": REASON_WRONG_BAY,
                    "frame_id": item.frame_id,
                }
            )

    if not target_identity:
        reasons.append("no map-projected identity for the target bay")

    identity_status_by_id = _identity_status_map(target_evidence, target_identity)
    # A view that never saw the target (out of frame, black frame, quality
    # failure) is not an identity observation of the target: its map-projected
    # identity is UNKNOWN because there was nothing to verify. It must not
    # overwrite identity evidence from other views that did see the target.
    # Identity is still UNKNOWN if a visible observation itself is unverified.
    identity_relevant = [
        item
        for item in target_evidence
        if item.target_visibility != VISIBILITY_NOT_VISIBLE
        and item.image_quality_status != IMAGE_QUALITY_FAIL
    ]
    identity_uncertain_ids = tuple(
        item.evidence_id
        for item in identity_relevant
        if identity_status_by_id[item.evidence_id] != IDENTITY_CONFIRMED
    )
    if identity_uncertain_ids:
        reasons.append(
            "target identity is not confirmed for "
            f"{len(identity_uncertain_ids)} observation(s)"
        )
    overall_identity = (
        IDENTITY_CONFIRMED
        if target_identity and identity_relevant and not identity_uncertain_ids
        else IDENTITY_UNKNOWN
    )

    if target_evidence:
        if current_frame is None:
            current_frame = max(item.frame_id for item in target_evidence)
        if type(current_frame) is not int or current_frame < 0:
            raise ValueError("current_frame must be a non-negative int")
    else:
        reasons.append("no target evidence")
        return TargetOccupancyAssessment(
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
            identity_status=overall_identity,
            occupancy=RECOVERY_UNKNOWN,
            sufficient=False,
            independent_view_count=0,
            evidence=(),
            identity_observations=tuple(target_identity),
            ignored=tuple(ignored),
            reasons=tuple(dict.fromkeys(reasons)),
            frame_ids=(),
            decision_code="NO_TARGET_EVIDENCE",
            raw_evidence_count=0,
            accepted_count=0,
            excluded_count=0,
            degraded_count=0,
            source_counts={},
        )

    unique: list[TargetOccupancyEvidence] = []
    seen_hashes: set[str] = set()
    seen_frames: set[int] = set()
    for item in target_evidence:
        if current_frame - item.frame_id > max_frame_age:
            ignored.append(
                {
                    "evidence_id": item.evidence_id,
                    "source": item.evidence_source,
                    "reason": "stale",
                    "frame_id": item.frame_id,
                }
            )
            continue
        if item.image_sha256 in seen_hashes or item.frame_id in seen_frames:
            entry = {
                "evidence_id": item.evidence_id,
                "source": item.evidence_source,
                "reason": "duplicate image/frame",
                "frame_id": item.frame_id,
            }
            ignored.append(entry)
            duplicate_entries.append(entry)
            continue
        seen_hashes.add(item.image_sha256)
        seen_frames.add(item.frame_id)
        unique.append(item)

    accepted: list[TargetOccupancyEvidence] = []
    quality_issue_ids: list[str] = []
    degraded_count = 0
    for item in unique:
        evidence_reasons: list[str] = []
        identity_status = identity_status_by_id[item.evidence_id]
        if identity_status != IDENTITY_CONFIRMED:
            evidence_reasons.append(REASON_IDENTITY_UNCONFIRMED)
        if item.acceptance_status == ACCEPTANCE_EXCLUDED:
            evidence_reasons.extend(item.exclusion_reasons or (REASON_EXCLUDED,))
        elif item.acceptance_status == ACCEPTANCE_DEGRADED:
            evidence_reasons.extend(item.exclusion_reasons or (REASON_EXCLUDED,))
        if item.image_quality_status == IMAGE_QUALITY_FAIL:
            degrade_reason = REASON_IMAGE_QUALITY
            if degrade_reason not in evidence_reasons:
                evidence_reasons.append(degrade_reason)
        if item.occupancy == INTERNAL_VACANT and item.target_visibility != (
            VISIBILITY_VISIBLE
        ):
            visibility_reason = _visibility_exclusion_reason(item)
            if visibility_reason is not None:
                evidence_reasons.append(visibility_reason)
        if item.occupancy == INTERNAL_VACANT:
            occlusion = item.occlusion_metrics or {}
            measured = occlusion.get("critical_occluded_ratio")
            if (
                occlusion.get("verified") is True
                and type(measured) in (int, float)
                and measured >= CRITICAL_OCCLUSION_EXCLUDE_RATIO
            ):
                # Defence in depth: even a record that claims VISIBLE cannot
                # prove VACANT when its own measured region metric says the
                # occupancy-critical interior was hidden.
                evidence_reasons.append(REASON_CRITICAL_REGION_OCCLUDED)
        if (
            item.occupancy in {INTERNAL_OCCUPIED, INTERNAL_UNKNOWN}
            and item.target_visibility == VISIBILITY_NOT_VISIBLE
        ):
            evidence_reasons.append(REASON_TARGET_NOT_VISIBLE)

        if evidence_reasons:
            excluded_entries.append(
                {
                    "evidence_id": item.evidence_id,
                    "source": item.evidence_source,
                    "occupancy": item.occupancy,
                    "frame_id": item.frame_id,
                    "identity_status": identity_status,
                    "target_visibility": item.target_visibility,
                    "occupancy_observability": item.occupancy_observability,
                    "acceptance_status": item.acceptance_status,
                    "image_quality_status": item.image_quality_status,
                    "reason_codes": list(dict.fromkeys(evidence_reasons)),
                }
            )
            non_identity = [
                code
                for code in evidence_reasons
                if code != REASON_IDENTITY_UNCONFIRMED
            ]
            if non_identity or item.image_quality_status == IMAGE_QUALITY_FAIL:
                quality_issue_ids.append(item.evidence_id)
        else:
            accepted.append(item)
        if item.acceptance_status == ACCEPTANCE_DEGRADED:
            degraded_count += 1

    excluded_ids = {entry["evidence_id"] for entry in excluded_entries}
    accepted_ids = {item.evidence_id for item in accepted}
    group_assignment, correlated_groups = _assign_view_groups(accepted)
    accepted_grouped = tuple(
        replace(
            item,
            independence_group=group_assignment.get(item.evidence_id, ""),
        )
        for item in accepted
    )
    grouped_by_id = {item.evidence_id: item for item in accepted_grouped}
    evidence_out = tuple(
        grouped_by_id.get(item.evidence_id, item) for item in unique
    )

    accepted_occupied = [
        item for item in accepted_grouped if item.occupancy == INTERNAL_OCCUPIED
    ]
    accepted_vacant = [
        item for item in accepted_grouped if item.occupancy == INTERNAL_VACANT
    ]
    accepted_unknown = [
        item for item in accepted_grouped if item.occupancy == INTERNAL_UNKNOWN
    ]
    unresolved_occupied = [
        item
        for item in unique
        if item.occupancy == INTERNAL_OCCUPIED
        and item.evidence_id not in accepted_ids
        and item.evidence_id in excluded_ids
    ]
    claim_resolutions: list[dict] = []
    resolution_checks: list[dict] = []
    remaining_unresolved: list[TargetOccupancyEvidence] = []
    for claim in unresolved_occupied:
        proof, checks = _targeted_claim_resolution(
            claim,
            unique,
            accepted_ids=accepted_ids,
            identity_status_by_id=identity_status_by_id,
            current_frame=current_frame,
            max_frame_age=max_frame_age,
        )
        resolution_checks.extend(checks)
        if proof is not None:
            claim_resolutions.append(proof)
        else:
            remaining_unresolved.append(claim)
    resolved_claim_ids = {
        item["claim_evidence_id"] for item in claim_resolutions
    }
    unresolved_occupied = remaining_unresolved

    vacant_groups = {group_assignment[item.evidence_id] for item in accepted_vacant}
    occupied_groups = {group_assignment[item.evidence_id] for item in accepted_occupied}

    sources = sorted({item.evidence_source for item in unique})
    source_counts: dict[str, dict[str, int]] = {}
    for source in sources:
        source_all = [item for item in target_evidence if item.evidence_source == source]
        source_unique = [item for item in unique if item.evidence_source == source]
        source_accepted = [item for item in accepted if item.evidence_source == source]
        source_counts[source] = {
            "raw": len(source_all),
            "unique": len(source_unique),
            "accepted": len(source_accepted),
            "excluded": len(source_unique) - len(source_accepted),
            "vacant": sum(
                1 for item in source_accepted if item.occupancy == INTERNAL_VACANT
            ),
            "occupied": sum(
                1 for item in source_accepted if item.occupancy == INTERNAL_OCCUPIED
            ),
            "unknown": sum(
                1 for item in source_accepted if item.occupancy == INTERNAL_UNKNOWN
            ),
        }

    # A retired claim stays in the evidence/excluded records but no longer
    # counts as live disagreement: the directed observation explained it.
    conflict_evidence = [
        item for item in unique if item.evidence_id not in resolved_claim_ids
    ]
    source_occupancies: dict[str, set[str]] = {}
    for item in conflict_evidence:
        source_occupancies.setdefault(item.evidence_source, set()).add(
            item.occupancy
        )
    cross_view_conflict = any(
        {INTERNAL_VACANT, INTERNAL_OCCUPIED} <= occupancies
        for occupancies in source_occupancies.values()
    )
    cross_stage_conflict = False
    for source, occupancies in source_occupancies.items():
        if INTERNAL_VACANT not in occupancies:
            continue
        for other_source, other_occupancies in source_occupancies.items():
            if (
                other_source != source
                and INTERNAL_OCCUPIED in other_occupancies
            ):
                cross_stage_conflict = True
                break

    if claim_resolutions:
        reasons.append(
            "unresolved OCCUPIED claim(s) retired by directed observation: "
            f"{len(claim_resolutions)}"
        )
        resolution_by_claim = {
            item["claim_evidence_id"]: item for item in claim_resolutions
        }
        for entry in excluded_entries:
            proof = resolution_by_claim.get(str(entry.get("evidence_id")))
            if proof is not None:
                entry["resolution"] = dict(proof)

    if accepted_occupied:
        occupancy = RECOVERY_OCCUPIED
        sufficient = True
        decision_code = (
            "OCCUPANCY_CONFLICT" if accepted_vacant else "OCCUPIED_CONFIRMED"
        )
        reasons.append(
            f"accepted OCCUPIED evidence: {len(accepted_occupied)} observation(s)"
        )
        if accepted_vacant:
            reasons.append(
                "conflicting VACANT/OCCUPIED evidence is not resolved by majority"
            )
    elif unresolved_occupied:
        occupancy = RECOVERY_UNKNOWN
        sufficient = False
        decision_code = "UNRESOLVED_OCCUPIED_SIGNAL"
        reasons.append(
            "OCCUPIED evidence is present but not accepted; "
            "the target cannot be confirmed VACANT"
        )
    elif accepted_vacant and not accepted_unknown:
        if len(vacant_groups) >= min_views:
            occupancy = RECOVERY_VACANT
            sufficient = True
            decision_code = "VACANT_SUFFICIENT"
            reasons.append(
                f"VACANT confirmed by {len(vacant_groups)} independent "
                "accepted view(s)"
            )
        else:
            occupancy = RECOVERY_UNKNOWN
            sufficient = False
            decision_code = "INSUFFICIENT_VACANT"
            reasons.append(
                f"VACANT requires {min_views} independent target views; "
                f"got {len(vacant_groups)}"
            )
    else:
        occupancy = RECOVERY_UNKNOWN
        sufficient = False
        if accepted_unknown:
            decision_code = "OCCUPANCY_UNKNOWN"
            reasons.append("some accepted views report UNKNOWN occupancy")
        elif not accepted:
            decision_code = (
                "IDENTITY_UNKNOWN"
                if identity_uncertain_ids
                else "NO_ACCEPTED_EVIDENCE"
            )
            reasons.append("no accepted target evidence")
        else:
            decision_code = "INSUFFICIENT_VACANT"
            reasons.append("insufficient accepted target evidence")

    if occupancy == RECOVERY_OCCUPIED:
        independent_view_count = len(occupied_groups)
    elif occupancy == RECOVERY_VACANT:
        independent_view_count = len(vacant_groups)
    else:
        independent_view_count = len(set(group_assignment.values()))

    frame_ids = tuple(sorted({item.frame_id for item in unique}))
    return TargetOccupancyAssessment(
        target_bay_id=target_bay_id,
        target_slot_node_id=target_slot_node_id,
        identity_status=overall_identity,
        occupancy=occupancy,
        sufficient=sufficient,
        independent_view_count=independent_view_count,
        evidence=evidence_out,
        identity_observations=tuple(target_identity),
        ignored=tuple(ignored),
        reasons=tuple(dict.fromkeys(reasons)) or ("insufficient target evidence",),
        frame_ids=frame_ids,
        decision_code=decision_code,
        raw_evidence_count=len(target_evidence),
        accepted_count=len(accepted_grouped),
        excluded_count=len(target_evidence) - len(accepted_grouped),
        degraded_count=degraded_count,
        vacant_evidence_ids=tuple(
            item.evidence_id for item in accepted_vacant
        ),
        occupied_evidence_ids=tuple(
            item.evidence_id for item in accepted_occupied
        ),
        unknown_evidence_ids=tuple(
            item.evidence_id for item in accepted_unknown
        ),
        identity_uncertain_ids=identity_uncertain_ids,
        quality_issue_ids=tuple(dict.fromkeys(quality_issue_ids)),
        unresolved_occupied_ids=tuple(
            item.evidence_id for item in unresolved_occupied
        ),
        source_counts=source_counts,
        cross_stage_conflict=cross_stage_conflict,
        cross_view_conflict=cross_view_conflict,
        correlated_groups=correlated_groups,
        excluded=tuple(excluded_entries),
        duplicate_evidence=tuple(duplicate_entries),
        resolved_occupied_claim_ids=tuple(
            item["claim_evidence_id"] for item in claim_resolutions
        ),
        claim_resolutions=tuple(claim_resolutions),
        targeted_resolution_checks=tuple(resolution_checks),
    )


def build_recovery_binding(
    request: Any,
    *,
    target_bay_id: str,
    target_slot_node_id: str,
    assessment: TargetOccupancyAssessment,
    candidate: CandidateObservation,
    round_index: int = 0,
    prior: Optional[TargetBinding] = None,
    evidence: Optional[Mapping[str, Any]] = None,
) -> TargetBinding:
    """Convert a target-only assessment into the existing Binding value type."""

    if not isinstance(assessment, TargetOccupancyAssessment):
        raise TypeError("assessment must be a TargetOccupancyAssessment")
    if not isinstance(candidate, CandidateObservation):
        raise TypeError("candidate must be a CandidateObservation")
    if (
        candidate.bay_id != target_bay_id
        or candidate.slot_node_id != target_slot_node_id
    ):
        raise ValueError("candidate identity does not match the recovery target")
    if assessment.target_bay_id != target_bay_id or (
        assessment.target_slot_node_id != target_slot_node_id
    ):
        raise ValueError("assessment identity does not match the recovery target")

    recovery_evidence = dict(evidence or {})
    recovery_evidence["recovery_assessment"] = assessment.to_metadata()

    if assessment.occupancy == RECOVERY_VACANT and assessment.sufficient:
        resolved = replace(candidate, occupancy=INTERNAL_VACANT, visible=True)
        return TargetBinding(
            status=BindingStatus.BOUND,
            instruction=getattr(request, "raw", ""),
            round_index=round_index,
            bay_id=target_bay_id,
            slot_node_id=target_slot_node_id,
            selected_label=candidate.label,
            reason=(
                "unified occupancy evidence: VACANT across "
                f"{assessment.independent_view_count} independent view(s)"
            ),
            candidates=(resolved,),
            prior_bay_id=None if prior is None else prior.bay_id,
            evidence=recovery_evidence,
        )
    if assessment.occupancy == RECOVERY_OCCUPIED:
        resolved = replace(candidate, occupancy=INTERNAL_OCCUPIED, visible=True)
        return TargetBinding(
            status=BindingStatus.REFUSED,
            instruction=getattr(request, "raw", ""),
            round_index=round_index,
            bay_id=None,
            slot_node_id=None,
            selected_label=candidate.label,
            reason=(
                "unified occupancy evidence reports OCCUPIED; target refused"
            ),
            candidates=(resolved,),
            prior_bay_id=None if prior is None else prior.bay_id,
            evidence=recovery_evidence,
        )
    resolved = replace(candidate, occupancy=INTERNAL_UNKNOWN, visible=True)
    return TargetBinding(
        status=BindingStatus.UNVERIFIED,
        instruction=getattr(request, "raw", ""),
        round_index=round_index,
        bay_id=None,
        slot_node_id=None,
        selected_label=candidate.label,
        reason=(
            "unified occupancy assessment is insufficient or unresolved "
            f"({assessment.decision_code}): "
            + "; ".join(assessment.reasons)
        ),
        candidates=(resolved,),
        prior_bay_id=None if prior is None else prior.bay_id,
        evidence=recovery_evidence,
    )
