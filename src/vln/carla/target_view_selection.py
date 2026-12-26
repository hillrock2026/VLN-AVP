"""Geometry-only recovery-view selection for target verification.

The recovery camera must be chosen from the measured ego/bay geometry and the
measured occluder cuboids, not from a fixed offset that can point hundreds of
pixels away from the target. This module does not capture frames and does not
call a model; it projects the bay and tests line-of-sight visibility with the
same helpers used by the binding path.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from .occlusion_geometry import OccluderBox, assess_local_occlusion
from .parking_entities import (
    BayEntity,
    CameraPose,
    EgoPose2D,
    ProjectedBay,
    project_bay,
)

__all__ = [
    "NO_VALID_VIEW",
    "CANDIDATE_INDEPENDENCE_MARGIN_M",
    "CameraCandidate",
    "CapturedView",
    "ViewEvaluation",
    "camera_pose_from_ego",
    "candidates_from_ego",
    "captured_view_is_independent",
    "coverage_candidates_from_ego",
    "evaluate_candidate",
    "poses_are_independent",
    "select_recovery_views",
    "select_recovery_views_from_ego",
    "select_verification_views_from_ego",
]

NO_VALID_VIEW = "NO_VALID_VIEW"
_MIN_FRAME_RATIO = 0.999
_DEFAULT_CRITICAL_LIMIT = 0.10

#: Production independence thresholds. The final judge in
#: ``vln.parking.autonomous`` uses the same values; they are not relaxed here.
_INDEPENDENCE_MIN_DISTANCE_M = 0.5
_INDEPENDENCE_MIN_ANGLE_DEG = 8.0

#: Extra distance required only while choosing synthetic candidates. REAL-02
#: showed a pair whose synthetic poses were 0.5000 m apart (floating point)
#: while the measured cameras were 0.499983 m apart. A 1 cm reserve rejects
#: such boundary pairs before a camera is spawned, without changing the
#: production rule applied to the measured poses.
CANDIDATE_INDEPENDENCE_MARGIN_M = 0.01

#: A candidate is preferred when at least one separation is clearly beyond the
#: minimum, so selection does not settle for a pair that only barely qualifies.
_STRONG_INDEPENDENCE_DISTANCE_M = 0.7
_STRONG_INDEPENDENCE_ANGLE_DEG = 12.0

#: Measured camera offsets shared by the standard and wide-angle sweeps
#: (behind, side and forward-left positions).
_RECOVERY_OFFSETS = (
    (-5.0, -1.0, 1.6),
    (-5.0, -0.2, 2.0),
    (-6.0, 0.4, 2.2),
    (-4.5, -1.8, 1.9),
    (-3.0, -3.0, 2.4),
    (0.0, -2.5, 1.8),
    (0.0, -3.0, 1.8),
    (-1.0, -3.0, 1.8),
    (-0.5, -3.0, 1.8),
)

#: Bay-mouth offsets used only by the wide-angle verification sweep. They
#: place the camera near the open end of the bay, looking along the empty row.
#: The approach pose sits north of the bay, so ``forward-right`` reaches the
#: mouth; a neighbouring row's parked vehicle then stays outside the target's
#: visual neighbourhood instead of overlapping it. Offsets are ego-local
#: (forward, right, up), like every other candidate; all of them still pass the
#: same projection, occlusion and independence checks.
_VERIFICATION_MOUTH_OFFSETS = (
    (3.5, 3.5, 1.8),
    (4.5, 3.5, 1.8),
    (3.5, 4.5, 2.0),
    (5.0, 3.5, 2.0),
    (4.0, 2.5, 2.0),
)


@dataclass(frozen=True)
class CameraCandidate:
    """A camera pose expressed as a local transform on the ego vehicle."""

    name: str
    offset: tuple[float, float, float]
    pitch: float
    yaw: float
    fov: float

    def __post_init__(self) -> None:
        if type(self.name) is not str or self.name.strip() == "":
            raise ValueError("name must be a non-blank str")
        if len(self.offset) != 3 or not all(
            math.isfinite(float(value)) for value in self.offset
        ):
            raise ValueError("offset must be three finite numbers")
        if not all(
            math.isfinite(float(value))
            for value in (self.pitch, self.yaw, self.fov)
        ):
            raise ValueError("pitch/yaw/fov must be finite")

    def to_metadata(self) -> dict:
        return {
            "name": self.name,
            "offset": [round(float(value), 4) for value in self.offset],
            "pitch": round(float(self.pitch), 4),
            "yaw": round(float(self.yaw), 4),
            "fov": round(float(self.fov), 4),
        }


@dataclass(frozen=True)
class CapturedView:
    """A measured camera view, used to close the loop after real capture.

    ``camera`` is the real CARLA world transform of the spawned camera, not
    the synthetic composition used during candidate selection.
    """

    frame_id: int
    image_sha256: Optional[str]
    view_signature: Optional[str]
    camera: Optional[CameraPose]


@dataclass(frozen=True)
class ViewEvaluation:
    """One candidate's projection and measured visibility."""

    candidate: CameraCandidate
    camera_pose: CameraPose
    projected: ProjectedBay
    critical_occluded_ratio: float
    boundary_occluded_ratio: float
    surface_occluded_ratio: float
    upper_occluded_ratio: float
    occluder_unknown: bool
    eligible: bool
    reasons: tuple[str, ...]
    score: float

    def to_metadata(self) -> dict:
        return {
            "candidate": self.candidate.to_metadata(),
            "camera_pose": {
                "x": round(self.camera_pose.x, 4),
                "y": round(self.camera_pose.y, 4),
                "z": round(self.camera_pose.z, 4),
                "yaw": round(self.camera_pose.yaw_deg, 4),
                "pitch": round(self.camera_pose.pitch_deg, 4),
                "roll": round(self.camera_pose.roll_deg, 4),
            },
            "all_in_frame": self.projected.all_in_frame,
            "visible_corners": self.projected.visible_corners,
            "in_frame_ratio": round(self.projected.in_frame_ratio, 6),
            "edge_clip_px": [
                round(value, 3) if math.isfinite(value) else None
                for value in self.projected.edge_clip_px
            ],
            "critical_occluded_ratio": round(self.critical_occluded_ratio, 6),
            "boundary_occluded_ratio": round(self.boundary_occluded_ratio, 6),
            "surface_occluded_ratio": round(self.surface_occluded_ratio, 6),
            "upper_occluded_ratio": round(self.upper_occluded_ratio, 6),
            "occluder_unknown": self.occluder_unknown,
            "eligible": self.eligible,
            "reasons": list(self.reasons),
            "score": round(self.score, 6),
        }


def camera_pose_from_ego(
    ego: EgoPose2D,
    candidate: CameraCandidate,
    *,
    ego_z: float,
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
) -> CameraPose:
    """Compose a CARLA local camera transform with the real ego pose.

    CARLA's attached-camera composition on flat ground is reproduced here
    without importing ``carla`` so the selection is unit-testable. The
    regression tests compare this against the real r3 camera world transforms.
    """

    if not math.isfinite(ego_z):
        raise ValueError("ego_z must be finite")
    yaw = math.radians(ego.yaw_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    right = (-math.sin(yaw), math.cos(yaw))
    x = ego.x + candidate.offset[0] * forward[0] + candidate.offset[1] * right[0]
    y = ego.y + candidate.offset[0] * forward[1] + candidate.offset[1] * right[1]
    z = ego_z + candidate.offset[2]
    return CameraPose(
        x,
        y,
        z,
        ego.yaw_deg + candidate.yaw,
        ego_pitch + candidate.pitch,
        ego_roll,
    )


def _target_bearing_relative(ego: EgoPose2D, entity: BayEntity) -> float:
    dx = entity.center[0] - ego.x
    dy = entity.center[1] - ego.y
    bearing = math.degrees(math.atan2(dy, dx)) - ego.yaw_deg
    return (bearing + 180.0) % 360.0 - 180.0


def _camera_target_bearing(
    ego: EgoPose2D,
    entity: BayEntity,
    offset: tuple[float, float, float],
) -> float:
    """Yaw (relative to the ego) from the composed camera position to the bay.

    ``CameraCandidate.yaw`` is added to the ego yaw, so a camera offset in
    front/behind the vehicle must aim from its own position, not from the ego.
    """

    yaw = math.radians(ego.yaw_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    right = (-math.sin(yaw), math.cos(yaw))
    x = ego.x + offset[0] * forward[0] + offset[1] * right[0]
    y = ego.y + offset[0] * forward[1] + offset[1] * right[1]
    bearing = math.degrees(
        math.atan2(entity.center[1] - y, entity.center[0] - x)
    )
    return (bearing - ego.yaw_deg + 180.0) % 360.0 - 180.0


def candidates_from_ego(
    ego: EgoPose2D,
    entity: BayEntity,
) -> tuple[CameraCandidate, ...]:
    """Generate deterministic target-directed camera candidates.

    Offsets cover behind, side and forward-left positions. Yaw is expressed
    relative to the target bearing so the target stays in the field of view
    across different approach poses.
    """

    target = _target_bearing_relative(ego, entity)
    offsets = _RECOVERY_OFFSETS
    yaws = tuple(target + delta for delta in (-40, -30, -20, -10, 0, 10, 20, 30, 40))
    pitches = (-12.0, -20.0, -22.0)
    fovs = (110.0, 100.0)
    candidates: list[CameraCandidate] = []
    index = 0
    for offset in offsets:
        for yaw in yaws:
            for pitch in pitches:
                for fov in fovs:
                    index += 1
                    candidates.append(
                        CameraCandidate(
                            name=f"recovery_{index:03d}",
                            offset=offset,
                            pitch=pitch,
                            yaw=round(yaw, 6),
                            fov=fov,
                        )
                    )
    return tuple(candidates)


def coverage_candidates_from_ego(
    ego: EgoPose2D,
    entity: BayEntity,
    *,
    include_mouth: bool = False,
) -> tuple[CameraCandidate, ...]:
    """Wide-angle coverage candidates for close-range staging poses.

    The standard sweep uses 100/110 deg FOV and yaw within +-40 deg. At a
    close staging pose the bay can fill that frame even when a clear line of
    sight exists, so the sweep only one independent eligible view. This
    escalation keeps the measured offset table, adds bay-mouth offsets,
    widens the FOV to 120 deg, extends yaw to +-50 deg and pitch down to
    -30 deg, so the whole bay polygon stays in frame from a second,
    independent position. It is a geometry-driven search, not an extra fixed
    view: every candidate is still projected and occlusion-checked by the
    same production helpers.

    Yaw is aimed from the *composed camera position* at the bay centre, not
    from the ego. An offset that moves several metres away from the ego must
    not keep the ego-relative bearing, or a mouth-axis camera would point away
    from the bay. The per-offset bearing is what makes an axial view of the
    empty row possible; it changes no acceptance rule.
    """

    yaws_offset = tuple(range(-50, 51, 10))
    pitches = (-30.0, -22.0, -12.0)
    fov = 120.0
    candidates: list[CameraCandidate] = []
    index = 0
    offsets = (
        (*_RECOVERY_OFFSETS, *_VERIFICATION_MOUTH_OFFSETS)
        if include_mouth
        else _RECOVERY_OFFSETS
    )
    for offset in offsets:
        bearing = _camera_target_bearing(ego, entity, offset)
        for delta in yaws_offset:
            for pitch in pitches:
                index += 1
                candidates.append(
                    CameraCandidate(
                        name=f"coverage_{index:03d}",
                        offset=offset,
                        pitch=pitch,
                        yaw=round(bearing + delta, 6),
                        fov=fov,
                    )
                )
    return tuple(candidates)


def _center_score(projected: ProjectedBay, width: int, height: int) -> float:
    u, v = projected.center_image
    if not (math.isfinite(u) and math.isfinite(v)):
        return 0.0
    dx = (u - width / 2.0) / (width / 2.0)
    dy = (v - height / 2.0) / (height / 2.0)
    return max(0.0, 1.0 - math.hypot(dx, dy))


def evaluate_candidate(
    candidate: CameraCandidate,
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox] = (),
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
    edge_margin_px: float = 2.0,
    critical_limit: float = _DEFAULT_CRITICAL_LIMIT,
) -> ViewEvaluation:
    """Project one candidate and measure its target visibility/occlusion."""

    pose = camera_pose_from_ego(
        ego,
        candidate,
        ego_z=ego_z,
        ego_pitch=ego_pitch,
        ego_roll=ego_roll,
    )
    projected = project_bay(
        entity,
        pose,
        fov_deg=candidate.fov,
        width=width,
        height=height,
        floor_z=floor_z,
        ego=ego,
        edge_margin_px=edge_margin_px,
    )
    local = assess_local_occlusion(
        camera_pose=pose,
        polygon=entity.polygon,
        floor_z=floor_z,
        fov_deg=candidate.fov,
        width=width,
        height=height,
        occluders=occluders,
    )
    reasons: list[str] = []
    if not projected.all_in_frame:
        reasons.append("target_not_fully_visible")
    if projected.in_frame_ratio < _MIN_FRAME_RATIO:
        reasons.append("target_partially_out_of_frame")
    if local.occluder_unknown:
        reasons.append("occlusion_unverified")
    if local.critical_occluded_ratio >= critical_limit:
        reasons.append("critical_region_occluded")
    score = (
        4.0 * (1.0 - local.critical_occluded_ratio)
        + 0.5 * (1.0 - local.boundary_occluded_ratio)
        + 0.5 * projected.in_frame_ratio
        + 0.5 * _center_score(projected, width, height)
        - 0.01 * projected.distance_m
    )
    return ViewEvaluation(
        candidate=candidate,
        camera_pose=pose,
        projected=projected,
        critical_occluded_ratio=local.critical_occluded_ratio,
        boundary_occluded_ratio=local.boundary_occluded_ratio,
        surface_occluded_ratio=local.surface_occluded_ratio,
        upper_occluded_ratio=local.upper_occluded_ratio,
        occluder_unknown=local.occluder_unknown,
        eligible=not reasons,
        reasons=tuple(reasons),
        score=score,
    )


def _pose_separation(
    first: CameraPose, second: CameraPose
) -> tuple[float, float, float]:
    distance = math.sqrt(
        (first.x - second.x) ** 2
        + (first.y - second.y) ** 2
        + (first.z - second.z) ** 2
    )
    yaw_delta = abs(
        (first.yaw_deg - second.yaw_deg + 180.0) % 360.0 - 180.0
    )
    pitch_delta = abs(first.pitch_deg - second.pitch_deg)
    return distance, yaw_delta, pitch_delta


def poses_are_independent(
    first: CameraPose,
    second: CameraPose,
    *,
    distance_margin_m: float = 0.0,
) -> bool:
    """Production camera-pose independence rule.

    The rule is unchanged at ``distance_margin_m=0``: two poses are dependent
    only when they are within 0.5 m in all three axes *and* within 8 deg in
    both yaw and pitch. The optional margin is used only by candidate
    selection to keep synthetic poses away from the inclusive boundary.
    """

    if not math.isfinite(distance_margin_m) or distance_margin_m < 0.0:
        raise ValueError("distance_margin_m must be finite and non-negative")
    distance, yaw_delta, pitch_delta = _pose_separation(first, second)
    return not (
        distance <= _INDEPENDENCE_MIN_DISTANCE_M + distance_margin_m
        and yaw_delta <= _INDEPENDENCE_MIN_ANGLE_DEG
        and pitch_delta <= _INDEPENDENCE_MIN_ANGLE_DEG
    )


def _poses_are_candidate_independent(
    first: CameraPose, second: CameraPose
) -> bool:
    return poses_are_independent(
        first, second, distance_margin_m=CANDIDATE_INDEPENDENCE_MARGIN_M
    )


def _poses_are_strongly_independent(
    first: CameraPose, second: CameraPose
) -> bool:
    distance, yaw_delta, pitch_delta = _pose_separation(first, second)
    return (
        distance >= _STRONG_INDEPENDENCE_DISTANCE_M
        or yaw_delta >= _STRONG_INDEPENDENCE_ANGLE_DEG
        or pitch_delta >= _STRONG_INDEPENDENCE_ANGLE_DEG
    )


def _poses_are_independent(
    first: CameraPose, second: CameraPose
) -> bool:
    return poses_are_independent(first, second)


def captured_view_is_independent(
    view: CapturedView,
    prior_views: Sequence[CapturedView],
) -> tuple[bool, tuple[str, ...]]:
    """Check a measured capture against every already-captured view.

    This mirrors the production ``_views_are_independent`` identity checks
    (frame, image hash, view signature) and then applies the unchanged
    camera-pose rule to the real world transforms. It runs before any model
    call, so a duplicate or near-duplicate capture never becomes evidence.
    """

    if view.camera is None:
        return False, ("camera_pose_unavailable",)
    for prior in prior_views:
        if view.frame_id == prior.frame_id:
            return False, (f"duplicate_frame:{prior.frame_id}",)
        if (
            view.image_sha256
            and prior.image_sha256
            and view.image_sha256 == prior.image_sha256
        ):
            return False, ("duplicate_image_hash",)
        if (
            view.view_signature
            and prior.view_signature
            and view.view_signature == prior.view_signature
        ):
            return False, ("duplicate_view_signature",)
        if prior.camera is None:
            return False, ("prior_camera_pose_unavailable",)
        if not poses_are_independent(view.camera, prior.camera):
            return False, ("no_independent_actual_view",)
    return True, ()


def select_recovery_views(
    candidates: Sequence[CameraCandidate],
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox] = (),
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
    prior_camera_poses: Sequence[CameraPose] = (),
    max_views: int = 2,
    edge_margin_px: float = 2.0,
    critical_limit: float = _DEFAULT_CRITICAL_LIMIT,
) -> tuple[tuple[ViewEvaluation, ...], tuple[ViewEvaluation, ...]]:
    """Return up to ``max_views`` independent, eligible recovery views.

    The second value contains every evaluated candidate so the caller can
    persist why a view was rejected, including ``NO_VALID_VIEW``.
    """

    if type(max_views) is not int or max_views < 1:
        raise ValueError("max_views must be a positive int")
    evaluations = tuple(
        evaluate_candidate(
            candidate,
            ego=ego,
            entity=entity,
            ego_z=ego_z,
            floor_z=floor_z,
            width=width,
            height=height,
            occluders=occluders,
            ego_pitch=ego_pitch,
            ego_roll=ego_roll,
            edge_margin_px=edge_margin_px,
            critical_limit=critical_limit,
        )
        for candidate in candidates
    )
    ordered = sorted(
        evaluations,
        key=lambda item: (item.eligible, item.score),
        reverse=True,
    )
    selected: list[ViewEvaluation] = []
    prior = list(prior_camera_poses)
    while len(selected) < max_views:
        acceptable = [
            item
            for item in ordered
            if item.eligible
            and item not in selected
            and all(
                _poses_are_candidate_independent(item.camera_pose, pose)
                for pose in prior
            )
        ]
        if not acceptable:
            break
        robust = [
            item
            for item in acceptable
            if all(
                _poses_are_strongly_independent(item.camera_pose, pose)
                for pose in prior
            )
        ]
        # Prefer a clearly separated view over one that only clears the
        # inclusive threshold; fall back when the geometry offers no such pair.
        chosen = (robust or acceptable)[0]
        selected.append(chosen)
        prior.append(chosen.camera_pose)
    return tuple(selected), evaluations


def select_recovery_views_from_ego(
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox] = (),
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
    prior_camera_poses: Sequence[CameraPose] = (),
    max_views: int = 2,
    edge_margin_px: float = 2.0,
    critical_limit: float = _DEFAULT_CRITICAL_LIMIT,
) -> tuple[tuple[ViewEvaluation, ...], tuple[ViewEvaluation, ...]]:
    """Convenience wrapper using :func:`candidates_from_ego`."""

    return select_recovery_views(
        candidates_from_ego(ego, entity),
        ego=ego,
        entity=entity,
        ego_z=ego_z,
        floor_z=floor_z,
        width=width,
        height=height,
        occluders=occluders,
        ego_pitch=ego_pitch,
        ego_roll=ego_roll,
        prior_camera_poses=prior_camera_poses,
        max_views=max_views,
        edge_margin_px=edge_margin_px,
        critical_limit=critical_limit,
    )


def select_verification_views_from_ego(
    *,
    ego: EgoPose2D,
    entity: BayEntity,
    ego_z: float,
    floor_z: float,
    width: int,
    height: int,
    occluders: Sequence[OccluderBox] = (),
    ego_pitch: float = 0.0,
    ego_roll: float = 0.0,
    prior_camera_poses: Sequence[CameraPose] = (),
    max_views: int = 2,
    edge_margin_px: float = 2.0,
    critical_limit: float = _DEFAULT_CRITICAL_LIMIT,
    allow_mouth_views: bool = False,
) -> tuple[
    tuple[ViewEvaluation, ...], tuple[ViewEvaluation, ...], dict
]:
    """Select independent verification views with a wide-angle escalation.

    The standard sweep runs first, so every accepted pose keeps its measured
    behaviour. Only when it cannot supply ``max_views`` independent eligible
    views does the wide-angle coverage sweep run, seeded with the already
    selected poses so a second view cannot duplicate the first. The third
    return value records whether the escalation ran and why.
    """

    shared = dict(
        ego=ego,
        entity=entity,
        ego_z=ego_z,
        floor_z=floor_z,
        width=width,
        height=height,
        occluders=occluders,
        ego_pitch=ego_pitch,
        ego_roll=ego_roll,
        edge_margin_px=edge_margin_px,
        critical_limit=critical_limit,
    )
    selected, evaluations = select_recovery_views(
        candidates_from_ego(ego, entity),
        prior_camera_poses=prior_camera_poses,
        max_views=max_views,
        **shared,
    )
    selected_views = list(selected)
    all_evaluations = list(evaluations)
    coverage = {
        "used": False,
        "reason": "standard_sweep_supplied_all_views",
        "candidate_count": 0,
        "selected": [],
    }
    if len(selected_views) < max_views:
        coverage_prior = list(prior_camera_poses) + [
            item.camera_pose for item in selected_views
        ]
        coverage_selected, coverage_evaluations = select_recovery_views(
            coverage_candidates_from_ego(
                ego, entity, include_mouth=allow_mouth_views
            ),
            prior_camera_poses=coverage_prior,
            max_views=max_views - len(selected_views),
            **shared,
        )
        all_evaluations.extend(coverage_evaluations)
        selected_views.extend(coverage_selected)
        coverage = {
            "used": True,
            "reason": (
                "standard_sweep_supplied_"
                f"{len(selected)}_of_{max_views}_views"
            ),
            "candidate_count": len(coverage_evaluations),
            "selected": [
                item.candidate.name for item in coverage_selected
            ],
        }
    return tuple(selected_views), tuple(all_evaluations), coverage
