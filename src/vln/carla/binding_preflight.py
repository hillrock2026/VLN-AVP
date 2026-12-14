"""Session-start geometric preflight for Target Binding observations.

CAP-18.01B showed that the live bay-03 binding was started even though the
parked bay-11 vehicle hid 23-68% of the occupancy-critical interior from every
candidate view. The formal evidence gate correctly refused the result, but the
failure was only discovered after a Kernel Session already existed.

This module evaluates the *planned* binding camera candidates before a Kernel
Session is created. It uses the same production line-of-sight evaluator as the
binding itself:

* :func:`vln.carla.occlusion_geometry.assess_local_occlusion` (through
  :func:`vln.carla.target_view_selection.evaluate_candidate`);
* the same critical-interior definition and sample grid;
* the same ``CRITICAL_OCCLUSION_EXCLUDE_RATIO = 0.10`` threshold.

The result is deliberately only an observation-eligibility statement. It has
no occupancy verdict and cannot produce VACANT/CLEAR. Formal Evidence
Validation remains the only occupancy authority.

A candidate is ``PREFLIGHT_VISIBLE`` only when every measured condition is
known and below threshold. Missing occluder geometry, stale geometry, a failed
assessment or an uncomputable projection stays ``PREFLIGHT_UNKNOWN`` and is
never treated as clear.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from .occlusion_geometry import OccluderBox
from .parking_entities import EgoPose2D, bay_entity, project_bay_volume
from .target_view_selection import (
    CameraCandidate,
    ViewEvaluation,
    evaluate_candidate,
)
from ..nav.binding_recovery import CRITICAL_OCCLUSION_EXCLUDE_RATIO

__all__ = [
    "PREFLIGHT_SCHEMA",
    "PREFLIGHT_VISIBLE",
    "PREFLIGHT_OCCLUDED",
    "PREFLIGHT_UNKNOWN",
    "PREFLIGHT_UNUSABLE",
    "PREFLIGHT_PASS",
    "PREFLIGHT_BLOCKED",
    "PREFLIGHT_PENDING_EVIDENCE",
    "PREFLIGHT_STATUSES",
    "REASON_PREFLIGHT_TARGET_MISMATCH",
    "REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN",
    "REASON_PREFLIGHT_OCCLUDER_GEOMETRY_STALE",
    "REASON_PREFLIGHT_NO_ENTITY",
    "REASON_PREFLIGHT_NO_CANDIDATES",
    "REASON_PREFLIGHT_ALL_OCCLUDED",
    "REASON_PREFLIGHT_NO_ELIGIBLE_VIEW",
    "REASON_PREFLIGHT_CANDIDATE_UNKNOWN",
    "PreflightViewAssessment",
    "BindingPreflightResult",
    "preflight_binding_views",
]

PREFLIGHT_SCHEMA = "vln.cap18_01c03.binding_preflight.v1"

PREFLIGHT_VISIBLE = "PREFLIGHT_VISIBLE"
PREFLIGHT_OCCLUDED = "PREFLIGHT_OCCLUDED"
PREFLIGHT_UNKNOWN = "PREFLIGHT_UNKNOWN"
PREFLIGHT_UNUSABLE = "PREFLIGHT_UNUSABLE"
PREFLIGHT_STATUSES = frozenset(
    {
        PREFLIGHT_VISIBLE,
        PREFLIGHT_OCCLUDED,
        PREFLIGHT_UNKNOWN,
        PREFLIGHT_UNUSABLE,
    }
)

PREFLIGHT_PASS = "PASS"
PREFLIGHT_BLOCKED = "BLOCKED"
PREFLIGHT_PENDING_EVIDENCE = "PENDING_EVIDENCE"
_PREFLIGHT_RESULT_STATUSES = frozenset(
    {PREFLIGHT_PASS, PREFLIGHT_BLOCKED, PREFLIGHT_PENDING_EVIDENCE}
)

REASON_PREFLIGHT_TARGET_MISMATCH = "PREFLIGHT_TARGET_MISMATCH"
REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN = (
    "PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN"
)
REASON_PREFLIGHT_OCCLUDER_GEOMETRY_STALE = (
    "PREFLIGHT_OCCLUDER_GEOMETRY_STALE"
)
REASON_PREFLIGHT_NO_ENTITY = "PREFLIGHT_TARGET_ENTITY_UNAVAILABLE"
REASON_PREFLIGHT_NO_CANDIDATES = "PREFLIGHT_NO_CANDIDATES"
REASON_PREFLIGHT_ALL_OCCLUDED = "PREFLIGHT_ALL_CANDIDATES_OCCLUDED"
REASON_PREFLIGHT_NO_ELIGIBLE_VIEW = "PREFLIGHT_NO_ELIGIBLE_VIEW"
REASON_PREFLIGHT_CANDIDATE_UNKNOWN = "PREFLIGHT_CANDIDATE_UNKNOWN"


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank str")
    return value


@dataclass(frozen=True)
class PreflightViewAssessment:
    """One planned binding camera's production LOS assessment."""

    candidate: CameraCandidate
    status: str
    eligible: bool
    reasons: tuple[str, ...]
    evaluation: Optional[ViewEvaluation] = None

    def __post_init__(self) -> None:
        if self.status not in PREFLIGHT_STATUSES:
            raise ValueError(f"unknown preflight view status {self.status!r}")
        if self.eligible != (self.status == PREFLIGHT_VISIBLE):
            raise ValueError("only PREFLIGHT_VISIBLE candidates are eligible")
        if self.eligible and self.reasons:
            raise ValueError("a visible candidate cannot carry rejection reasons")
        if not self.eligible and not self.reasons:
            raise ValueError("an ineligible candidate needs a reason")

    @property
    def name(self) -> str:
        return self.candidate.name

    @property
    def critical_occluded_ratio(self) -> Optional[float]:
        return (
            None
            if self.evaluation is None
            else self.evaluation.critical_occluded_ratio
        )

    def to_metadata(self) -> dict:
        payload = {
            "candidate": self.candidate.to_metadata(),
            "status": self.status,
            "eligible": self.eligible,
            "reasons": list(self.reasons),
            "critical_occluded_ratio": (
                None
                if self.critical_occluded_ratio is None
                else round(self.critical_occluded_ratio, 6)
            ),
        }
        if self.evaluation is not None:
            payload["evaluation"] = self.evaluation.to_metadata()
        return payload


@dataclass(frozen=True)
class BindingPreflightResult:
    """The pre-Session candidate assessment and the views worth trying."""

    target_bay_id: str
    target_slot_node_id: str
    status: str
    assessments: tuple[PreflightViewAssessment, ...]
    selected_view_names: tuple[str, ...]
    reason_codes: tuple[str, ...]
    critical_occlusion_limit: float
    occluder_unknown: bool
    occluder_frame_id: Optional[int]
    scene_frame_id: Optional[int]
    occluder_count: int

    def __post_init__(self) -> None:
        _nonblank(self.target_bay_id, "target_bay_id")
        _nonblank(self.target_slot_node_id, "target_slot_node_id")
        if self.status not in _PREFLIGHT_RESULT_STATUSES:
            raise ValueError(f"unknown preflight status {self.status!r}")
        if (self.status == PREFLIGHT_PASS) != bool(self.selected_view_names):
            raise ValueError("only a PASS preflight selects views")
        if (
            not math.isfinite(self.critical_occlusion_limit)
            or not 0.0 < self.critical_occlusion_limit <= 1.0
        ):
            raise ValueError("critical_occlusion_limit must be in (0, 1]")
        if type(self.occluder_unknown) is not bool:
            raise ValueError("occluder_unknown must be a bool")
        if type(self.occluder_count) is not int or self.occluder_count < 0:
            raise ValueError("occluder_count must be non-negative")

    @property
    def occupancy_verdict(self) -> None:
        """Preflight never decides occupancy; this is intentionally ``None``."""

        return None

    @property
    def claims_occupancy(self) -> bool:
        return False

    @property
    def blocking(self) -> bool:
        return self.status != PREFLIGHT_PASS

    def allows(self, view_name: str) -> bool:
        return view_name in self.selected_view_names

    def to_metadata(self) -> dict:
        return {
            "schema": PREFLIGHT_SCHEMA,
            "authority": (
                "geometric observation-eligibility only; formal Evidence "
                "Validation remains the sole occupancy authority"
            ),
            "target_bay_id": self.target_bay_id,
            "target_slot_node_id": self.target_slot_node_id,
            "status": self.status,
            "blocking": self.blocking,
            "reason_codes": list(self.reason_codes),
            "critical_occlusion_limit": self.critical_occlusion_limit,
            "occluder_unknown": self.occluder_unknown,
            "occluder_frame_id": self.occluder_frame_id,
            "scene_frame_id": self.scene_frame_id,
            "occluder_count": self.occluder_count,
            "candidate_count": len(self.assessments),
            "visible_count": sum(
                1 for item in self.assessments if item.eligible
            ),
            "occluded_count": sum(
                1
                for item in self.assessments
                if item.status == PREFLIGHT_OCCLUDED
            ),
            "unknown_count": sum(
                1
                for item in self.assessments
                if item.status == PREFLIGHT_UNKNOWN
            ),
            "unusable_count": sum(
                1
                for item in self.assessments
                if item.status == PREFLIGHT_UNUSABLE
            ),
            "selected_view_names": list(self.selected_view_names),
            "assessments": [item.to_metadata() for item in self.assessments],
            "occupancy_verdict": None,
            "claims_occupancy": False,
        }


def _result(
    *,
    target_bay_id: str,
    target_slot_node_id: str,
    status: str,
    assessments: Sequence[PreflightViewAssessment],
    selected: Sequence[str],
    reason_codes: Sequence[str],
    limit: float,
    occluder_unknown: bool,
    occluder_frame_id: Optional[int],
    scene_frame_id: Optional[int],
    occluder_count: int,
) -> BindingPreflightResult:
    return BindingPreflightResult(
        target_bay_id=target_bay_id,
        target_slot_node_id=target_slot_node_id,
        status=status,
        assessments=tuple(assessments),
        selected_view_names=tuple(selected),
        reason_codes=tuple(dict.fromkeys(reason_codes)),
        critical_occlusion_limit=float(limit),
        occluder_unknown=bool(occluder_unknown),
        occluder_frame_id=occluder_frame_id,
        scene_frame_id=scene_frame_id,
        occluder_count=int(occluder_count),
    )


def _classify(
    evaluation: ViewEvaluation, critical_limit: float
) -> tuple[str, tuple[str, ...]]:
    if not evaluation.projected.all_in_frame:
        return PREFLIGHT_UNUSABLE, ("target_not_fully_visible",)
    if evaluation.projected.in_frame_ratio < 0.999:
        return PREFLIGHT_UNUSABLE, ("target_partially_out_of_frame",)
    if evaluation.occluder_unknown:
        return PREFLIGHT_UNKNOWN, ("occlusion_unverified",)
    if evaluation.critical_occluded_ratio >= float(critical_limit):
        return PREFLIGHT_OCCLUDED, ("critical_region_occluded",)
    return PREFLIGHT_VISIBLE, ()


#: Same target volume height the production binding capture projects and
#: requires to be fully in frame before it will ask the model.
TARGET_VOLUME_HEIGHT_M = 2.2


def preflight_binding_views(
    *,
    target_bay_id: str,
    target_slot_node_id: str,
    ego: EgoPose2D,
    ego_z: float,
    floor_z: float,
    candidates: Sequence[CameraCandidate],
    occluders: Sequence[OccluderBox] = (),
    occluder_unknown: bool = False,
    width: int,
    height: int,
    critical_occlusion_limit: float = CRITICAL_OCCLUSION_EXCLUDE_RATIO,
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
    scene_frame_id: Optional[int] = None,
    occluder_frame_id: Optional[int] = None,
) -> BindingPreflightResult:
    """Assess planned binding views with the production LOS evaluator.

    This does not capture images, call a model, move the vehicle or create a
    Kernel Session. It is fail-closed: an unavailable/unknown/stale assessment
    is never eligible.
    """

    target_bay_id = _nonblank(target_bay_id, "target_bay_id")
    target_slot_node_id = _nonblank(
        target_slot_node_id, "target_slot_node_id"
    )
    if not isinstance(ego, EgoPose2D):
        raise TypeError("ego must be an EgoPose2D")
    if type(ego_z) is not int and type(ego_z) is not float:
        raise ValueError("ego_z must be a number")
    if not math.isfinite(float(ego_z)):
        raise ValueError("ego_z must be finite")
    if type(floor_z) is not int and type(floor_z) is not float:
        raise ValueError("floor_z must be a number")
    if not math.isfinite(float(floor_z)):
        raise ValueError("floor_z must be finite")
    if type(width) is not int or type(height) is not int:
        raise ValueError("width and height must be ints")
    if width < 1 or height < 1:
        raise ValueError("width and height must be positive")
    if (
        type(critical_occlusion_limit) not in (int, float)
        or not math.isfinite(float(critical_occlusion_limit))
        or not 0.0 < float(critical_occlusion_limit) <= 1.0
    ):
        raise ValueError("critical_occlusion_limit must be in (0, 1]")
    for name, value in (
        ("ego_pitch", ego_pitch),
        ("ego_roll", ego_roll),
    ):
        if type(value) not in (int, float) or not math.isfinite(float(value)):
            raise ValueError(f"{name} must be finite")
    for name, value in (
        ("scene_frame_id", scene_frame_id),
        ("occluder_frame_id", occluder_frame_id),
    ):
        if value is not None and (type(value) is not int or value < 0):
            raise ValueError(f"{name} must be a non-negative int or None")
    if type(occluder_unknown) is not bool:
        raise ValueError("occluder_unknown must be a bool")

    if not candidates:
        return _result(
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
            status=PREFLIGHT_PENDING_EVIDENCE,
            assessments=(),
            selected=(),
            reason_codes=(REASON_PREFLIGHT_NO_CANDIDATES,),
            limit=float(critical_occlusion_limit),
            occluder_unknown=occluder_unknown,
            occluder_frame_id=occluder_frame_id,
            scene_frame_id=scene_frame_id,
            occluder_count=len(occluders),
        )

    try:
        entity = bay_entity(target_bay_id)
    except (KeyError, ValueError, TypeError):
        return _result(
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
            status=PREFLIGHT_BLOCKED,
            assessments=(),
            selected=(),
            reason_codes=(REASON_PREFLIGHT_NO_ENTITY,),
            limit=float(critical_occlusion_limit),
            occluder_unknown=occluder_unknown,
            occluder_frame_id=occluder_frame_id,
            scene_frame_id=scene_frame_id,
            occluder_count=len(occluders),
        )
    if (
        entity.bay_id != target_bay_id
        or entity.slot_node_id != target_slot_node_id
    ):
        return _result(
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
            status=PREFLIGHT_BLOCKED,
            assessments=(),
            selected=(),
            reason_codes=(REASON_PREFLIGHT_TARGET_MISMATCH,),
            limit=float(critical_occlusion_limit),
            occluder_unknown=occluder_unknown,
            occluder_frame_id=occluder_frame_id,
            scene_frame_id=scene_frame_id,
            occluder_count=len(occluders),
        )

    stale = (
        scene_frame_id is not None
        and occluder_frame_id is not None
        and scene_frame_id != occluder_frame_id
    )
    frame_unverified = (scene_frame_id is None) != (occluder_frame_id is None)
    if stale or frame_unverified:
        reason = (
            REASON_PREFLIGHT_OCCLUDER_GEOMETRY_STALE
            if stale
            else REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN
        )
        stale_assessments = tuple(
            PreflightViewAssessment(
                candidate=candidate,
                status=PREFLIGHT_UNKNOWN,
                eligible=False,
                reasons=(reason,),
            )
            for candidate in candidates
            if isinstance(candidate, CameraCandidate)
        )
        return _result(
            target_bay_id=target_bay_id,
            target_slot_node_id=target_slot_node_id,
            status=PREFLIGHT_PENDING_EVIDENCE,
            assessments=stale_assessments,
            selected=(),
            reason_codes=(reason,),
            limit=float(critical_occlusion_limit),
            occluder_unknown=True,
            occluder_frame_id=occluder_frame_id,
            scene_frame_id=scene_frame_id,
            occluder_count=len(occluders),
        )

    assessments: list[PreflightViewAssessment] = []
    for candidate in candidates:
        if not isinstance(candidate, CameraCandidate):
            raise TypeError("every candidate must be a CameraCandidate")
        if occluder_unknown:
            assessments.append(
                PreflightViewAssessment(
                    candidate=candidate,
                    status=PREFLIGHT_UNKNOWN,
                    eligible=False,
                    reasons=(REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN,),
                )
            )
            continue
        try:
            evaluation = evaluate_candidate(
                candidate,
                ego=ego,
                entity=entity,
                ego_z=float(ego_z),
                floor_z=float(floor_z),
                width=width,
                height=height,
                occluders=tuple(occluders),
                ego_pitch=float(ego_pitch),
                ego_roll=float(ego_roll),
                critical_limit=float(critical_occlusion_limit),
            )
        except (TypeError, ValueError, ArithmeticError) as error:
            assessments.append(
                PreflightViewAssessment(
                    candidate=candidate,
                    status=PREFLIGHT_UNKNOWN,
                    eligible=False,
                    reasons=(
                        f"{REASON_PREFLIGHT_CANDIDATE_UNKNOWN}:"
                        f"{type(error).__name__}",
                    ),
                )
            )
            continue
        status, reasons = _classify(
            evaluation, float(critical_occlusion_limit)
        )
        if status != PREFLIGHT_UNUSABLE:
            volume = project_bay_volume(
                evaluation.camera_pose,
                entity,
                fov_deg=candidate.fov,
                width=width,
                height=height,
                floor_z=float(floor_z),
                height_m=TARGET_VOLUME_HEIGHT_M,
            )
            volume_in_frame = bool(
                volume is not None
                and all(
                    0.0 <= point[0] < width
                    and 0.0 <= point[1] < height
                    and point[2] > 0.0
                    for point in volume
                )
            )
            if not volume_in_frame:
                status = PREFLIGHT_UNUSABLE
                reasons = ("target_volume_not_fully_visible",)
        if evaluation.occluder_unknown and status != PREFLIGHT_UNUSABLE:
            status = PREFLIGHT_UNKNOWN
            reasons = ("occlusion_unverified",)
        assessments.append(
            PreflightViewAssessment(
                candidate=candidate,
                status=status,
                eligible=status == PREFLIGHT_VISIBLE,
                reasons=reasons,
                evaluation=evaluation,
            )
        )

    visible = [item for item in assessments if item.eligible]
    visible.sort(
        key=lambda item: (
            item.critical_occluded_ratio
            if item.critical_occluded_ratio is not None
            else math.inf,
            -item.evaluation.score if item.evaluation is not None else math.inf,
            item.name,
        )
    )
    selected = tuple(item.name for item in visible)
    unknown = [item for item in assessments if item.status == PREFLIGHT_UNKNOWN]
    occluded = [
        item for item in assessments if item.status == PREFLIGHT_OCCLUDED
    ]
    if selected:
        status = PREFLIGHT_PASS
        reason_codes: list[str] = []
        if unknown:
            reason_codes.append(REASON_PREFLIGHT_CANDIDATE_UNKNOWN)
        if occluder_unknown:
            reason_codes.append(REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN)
    elif unknown:
        status = PREFLIGHT_PENDING_EVIDENCE
        reason_codes = [REASON_PREFLIGHT_NO_ELIGIBLE_VIEW]
        if occluder_unknown:
            reason_codes.append(REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN)
    else:
        status = PREFLIGHT_BLOCKED
        reason_codes = [
            REASON_PREFLIGHT_ALL_OCCLUDED
            if len(occluded) == len(assessments)
            else REASON_PREFLIGHT_NO_ELIGIBLE_VIEW
        ]
    return _result(
        target_bay_id=target_bay_id,
        target_slot_node_id=target_slot_node_id,
        status=status,
        assessments=assessments,
        selected=selected,
        reason_codes=reason_codes,
        limit=float(critical_occlusion_limit),
        occluder_unknown=occluder_unknown,
        occluder_frame_id=occluder_frame_id,
        scene_frame_id=scene_frame_id,
        occluder_count=len(occluders),
    )