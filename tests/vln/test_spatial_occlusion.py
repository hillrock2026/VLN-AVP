"""CAP-10B-01C spatial-occlusion and positive-binding tests.

The geometry fixtures use the real S2 scene measured in CAP-10B-01B:
camera poses from ``docs/evidence/vln-avp-cap-10b-01b/S2_rerun/run_02``,
the declared bay03/bay11 polygons, and the parked charger cuboid at
``(-9.5013, -16.14)`` with the CARLA ``2.503 x 0.94 x 0.70`` half extents.

These tests prove the separation the task requires:

* a projected bbox overlap alone never rejects VACANT;
* measured occlusion of the occupancy-critical region still does;
* a physical 3-D intrusion still does;
* edge-only occlusion leaves the interior observable;
* near-black / low-quality and identity-uncertain evidence keep the
  conservative CAP-10B-01B behaviour.
"""

from __future__ import annotations

import hashlib
import math

import pytest

from vln.carla.occlusion_geometry import (
    REGION_BOUNDARY,
    REGION_CRITICAL,
    REGION_SURFACE,
    REGION_UPPER,
    OCCLUSION_METHOD_GEOMETRIC_LOS,
    OccluderBox,
    assess_local_occlusion,
)
from vln.carla.parking_entities import (
    CameraPose,
    EgoPose2D,
    bay_entity,
    bbox_intersection_ratio,
    project_bay,
    project_point,
)
from vln.carla.parking_verdict import BAY03_POLYGON
from vln.nav.binding_recovery import (
    ACCEPTANCE_ACCEPTED,
    ACCEPTANCE_EXCLUDED,
    CRITICAL_OCCLUSION_EXCLUDE_RATIO,
    EVIDENCE_SOURCE_NORMAL,
    EVIDENCE_SOURCE_RECOVERY,
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    OBSERVABILITY_OBSERVABLE,
    REASON_BOUNDARY_OCCLUDED,
    REASON_CRITICAL_REGION_OCCLUDED,
    REASON_PROJECTED_OVERLAP_ONLY,
    REASON_TARGET_REGION_OCCLUDED,
    REASON_TARGET_VOLUME_INTRUSION,
    REASON_UNRESOLVED_OCCUPIED,
    REASON_VISUAL_ADJACENCY,
    RECOVERY_OCCUPIED,
    RECOVERY_UNKNOWN,
    RECOVERY_VACANT,
    VISIBILITY_NOT_VISIBLE,
    VISIBILITY_OCCLUDED,
    VISIBILITY_PARTIALLY_VISIBLE,
    VISIBILITY_VISIBLE,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_evidence_acceptance,
    assess_target_occupancy,
    build_recovery_binding,
)
from vln.nav.image_quality import (
    IMAGE_QUALITY_FAIL,
    IMAGE_QUALITY_PASS,
    analyze_image_quality,
    evaluate_image_quality,
)
from vln.nav.parking_request import parse_parking_instruction
from vln.nav.target_binding import CandidateObservation

FLOOR_Z = 5.78
FOV = 110.0
WIDTH = 1280
HEIGHT = 720
TARGET_BAY = "bay03"
TARGET_SLOT = "park_slot"
INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"

# Real S2 camera poses (world transform) from the CAP-10B-01B run_02 evidence.
S2_CAMERA_V1 = CameraPose(-4.7601, -10.3351, 7.3934, -104.9398, -19.8792, -0.1768)
S2_CAMERA_V_HIGH = CameraPose(
    -4.7629, -10.3316, 8.5934, -104.923, -24.879, -0.183
)
S2_EGO = EgoPose2D(-6.2992, -8.501, -50.0)


def _sha(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _box(
    *,
    center: tuple[float, float, float],
    half_extents: tuple[float, float, float] = (2.503, 0.94, 0.7),
    yaw_deg: float = 0.0,
    actor_id: int = 1443,
    distance_m: float = 5.0,
) -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=actor_id,
        role_name="vln_cap07a_parked_bay11",
        type_id="vehicle.dodge.charger",
        center=center,
        yaw_deg=yaw_deg,
        half_extents=half_extents,
        distance_m=distance_m,
    )


def _parked_bay11_box() -> OccluderBox:
    return _box(
        center=(-9.5013, -16.14, FLOOR_Z + 0.7),
        yaw_deg=179.9999,
        distance_m=5.0,
    )


def _assess_geometry(pose: CameraPose, boxes):
    return assess_local_occlusion(
        camera_pose=pose,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        fov_deg=FOV,
        width=WIDTH,
        height=HEIGHT,
        occluders=boxes,
    )


def _acceptance(
    occupancy: str,
    *,
    critical: float | None = None,
    boundary: float | None = None,
    surface: float | None = None,
    upper: float | None = None,
    visual_overlap: float = 0.0,
    intrusion: float = 0.0,
    verified: bool = True,
    quality: str = IMAGE_QUALITY_PASS,
    identity: str = IDENTITY_CONFIRMED,
    occluder_unknown: bool = False,
):
    return assess_evidence_acceptance(
        occupancy=occupancy,
        identity_status=identity,
        all_corners_in_frame=True,
        image_quality_status=quality,
        image_quality_reasons=(
            ("NEAR_BLACK",) if quality == IMAGE_QUALITY_FAIL else ()
        ),
        intrusion_3d_ratio=intrusion,
        visual_overlap_2d_ratio=visual_overlap,
        occluder_unknown=occluder_unknown,
        occlusion_verified=verified,
        critical_occluded_ratio=critical,
        boundary_occluded_ratio=boundary,
        surface_occluded_ratio=surface,
        upper_occluded_ratio=upper,
        occlusion_method=(
            OCCLUSION_METHOD_GEOMETRIC_LOS if verified else ""
        ),
    )


def _evidence(
    occupancy: str,
    *,
    frame: int,
    viewpoint: str,
    acceptance,
    source: str = EVIDENCE_SOURCE_RECOVERY,
    pose_x: float,
    image_sha: str | None = None,
    identity_status: str = IDENTITY_CONFIRMED,
    quality_status: str = IMAGE_QUALITY_PASS,
    occlusion_metrics=None,
) -> TargetOccupancyEvidence:
    evidence_id = f"{source}-{viewpoint}-{frame}"
    image_sha = image_sha or _sha(evidence_id)
    return TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame,
        timestamp="2026-11-01T00:00:00+00:00",
        parking_bay_id=TARGET_BAY,
        slot_node_id=TARGET_SLOT,
        label="A",
        viewpoint=viewpoint,
        camera_pose={
            "x": pose_x,
            "y": -9.0,
            "z": 7.5,
            "yaw": -105.0,
            "pitch": -20.0,
        },
        image_ref=f"/tmp/{evidence_id}.png",
        image_sha256=image_sha,
        visibility=acceptance.target_visibility,
        occupancy=occupancy,
        supporting_text=f"A: {occupancy}",
        model_text=f"A: {occupancy}\nSelected: A",
        quality_score=0.97,
        evidence_source=source,
        evidence_id=evidence_id,
        observed_at="2026-11-01T00:00:00+00:00",
        raw_model_output=f"A: {occupancy}\nSelected: A",
        identity_status=identity_status,
        image_quality_metrics={
            "mean_luma": 80.0,
            "dynamic_range": 90.0,
            "valid_pixel_ratio": 0.98,
            "mean_abs_gradient": 4.0,
        },
        image_quality_status=quality_status,
        target_visibility=acceptance.target_visibility,
        occupancy_observability=acceptance.occupancy_observability,
        acceptance_status=acceptance.acceptance_status,
        exclusion_reasons=acceptance.exclusion_reasons,
        occlusion_metrics=occlusion_metrics,
        raw_image_ref=f"/tmp/{evidence_id}_raw.png",
        raw_image_sha256=image_sha,
    )


def _identity_for(evidence: TargetOccupancyEvidence, *, status=None):
    return TargetIdentityObservation(
        parking_bay_id=evidence.parking_bay_id,
        slot_node_id=evidence.slot_node_id,
        label=evidence.label,
        frame_id=evidence.frame_id,
        image_sha256=evidence.image_sha256,
        viewpoint=evidence.viewpoint,
        identity_status=status or evidence.identity_status,
        all_corners_in_frame=True,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
        side="LEFT",
        bearing_deg=-54.0,
        distance_m=11.0,
    )


def _assess(evidence, *, min_views: int = 2):
    identities = [_identity_for(item) for item in evidence]
    return assess_target_occupancy(
        evidence,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=identities,
        current_frame=max(item.frame_id for item in evidence),
        min_views=min_views,
        max_frame_age=300,
    )


def _candidate() -> CandidateObservation:
    return CandidateObservation(
        label="A",
        bay_id=TARGET_BAY,
        slot_node_id=TARGET_SLOT,
        occupancy="unknown",
        visible=True,
        side="LEFT",
        bearing_deg=-54.0,
        distance_m=11.0,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
    )


def _binding(assessment):
    return build_recovery_binding(
        parse_parking_instruction(INSTRUCTION),
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )


def _occlusion_payload(assessment) -> dict:
    return assessment.to_metadata()


# ---------------------------------------------------------------------------
# 1. Projected overlap is not visual occlusion
# ---------------------------------------------------------------------------


def test_projected_overlap_without_real_occlusion_does_not_exclude_vacant() -> None:
    """A car behind the bay overlaps its ROI but blocks nothing."""

    entity = bay_entity(TARGET_BAY)
    projected_bay = project_bay(
        entity,
        S2_CAMERA_V1,
        fov_deg=FOV,
        width=WIDTH,
        height=HEIGHT,
        floor_z=FLOOR_Z,
        ego=S2_EGO,
    )
    behind = _box(
        center=(-9.5, -24.0, FLOOR_Z + 0.7),
        yaw_deg=0.0,
        distance_m=2.86,
        actor_id=9001,
    )
    corners = [
        point
        for point in (
            project_point(
                S2_CAMERA_V1, corner, fov_deg=FOV, width=WIDTH, height=HEIGHT
            )
            for corner in behind.corners
        )
        if point is not None
    ]
    us = [point[0] for point in corners]
    vs = [point[1] for point in corners]
    other_bbox = (min(us), min(vs), max(us), max(vs))
    overlap = bbox_intersection_ratio(projected_bay.bbox, other_bbox)
    assert overlap >= 0.05

    local = _assess_geometry(S2_CAMERA_V1, [behind])
    assert local.critical_occluded_ratio == 0.0
    assert local.upper_occluded_ratio == 0.0
    assert local.verified is True

    acceptance = _acceptance(
        "vacant",
        critical=local.critical_occluded_ratio,
        boundary=local.boundary_occluded_ratio,
        surface=local.surface_occluded_ratio,
        upper=local.upper_occluded_ratio,
        visual_overlap=overlap,
    )
    assert acceptance.target_visibility == VISIBILITY_VISIBLE
    assert acceptance.occupancy_observability == OBSERVABILITY_OBSERVABLE
    assert acceptance.acceptance_status == ACCEPTANCE_ACCEPTED
    assert REASON_PROJECTED_OVERLAP_ONLY in acceptance.occlusion_notes
    assert acceptance.exclusion_reasons == ()


def test_two_clear_views_with_projection_overlap_bind_vacant() -> None:
    clear = _acceptance(
        "vacant",
        critical=0.0,
        boundary=0.0,
        surface=0.0,
        upper=0.0,
        visual_overlap=0.56,
    )
    assert clear.acceptance_status == ACCEPTANCE_ACCEPTED
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="v1_volume",
            acceptance=clear,
            pose_x=-4.76,
            occlusion_metrics={
                "verified": True,
                "critical_occluded_ratio": 0.0,
            },
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="left_volume",
            acceptance=clear,
            pose_x=-4.13,
            occlusion_metrics={
                "verified": True,
                "critical_occluded_ratio": 0.0,
            },
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_VACANT
    assert assessment.sufficient is True
    assert assessment.decision_code == "VACANT_SUFFICIENT"
    binding = _binding(assessment)
    assert binding.status == "bound"
    assert binding.executable is True


# ---------------------------------------------------------------------------
# 2/3/4/5. Real occlusion, intrusion, edge-only, fully visible
# ---------------------------------------------------------------------------


def test_real_neighbor_occludes_occupancy_critical_region() -> None:
    local = _assess_geometry(S2_CAMERA_V1, [_parked_bay11_box()])
    assert 0.4 < local.critical_occluded_ratio < 0.75
    assert local.verified is True
    acceptance = _acceptance(
        "vacant",
        critical=local.critical_occluded_ratio,
        boundary=local.boundary_occluded_ratio,
        surface=local.surface_occluded_ratio,
        upper=local.upper_occluded_ratio,
        visual_overlap=0.565317,
    )
    assert acceptance.target_visibility == VISIBILITY_OCCLUDED
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED
    assert REASON_TARGET_REGION_OCCLUDED in acceptance.exclusion_reasons


def test_physical_volume_intrusion_is_still_rejected() -> None:
    acceptance = _acceptance(
        "vacant",
        critical=0.0,
        intrusion=0.40,
        visual_overlap=0.10,
    )
    assert acceptance.target_visibility == VISIBILITY_OCCLUDED
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED
    assert REASON_TARGET_VOLUME_INTRUSION in acceptance.exclusion_reasons

    small_overhang = _acceptance(
        "vacant",
        critical=0.0,
        intrusion=0.02,
        visual_overlap=0.10,
    )
    assert small_overhang.target_visibility == VISIBILITY_PARTIALLY_VISIBLE
    assert small_overhang.acceptance_status == ACCEPTANCE_EXCLUDED


def test_edge_only_occlusion_keeps_interior_observable() -> None:
    """A small car just outside the north edge clips the band, not the inside."""

    corner = _box(
        center=(-5.0, -19.4, FLOOR_Z + 0.9),
        half_extents=(0.6, 0.2, 0.9),
        yaw_deg=0.0,
        distance_m=4.6,
        actor_id=9002,
    )
    local = _assess_geometry(
        CameraPose(-9.5, -10.0, 8.0, -90.0, -20.0, 0.0), [corner]
    )
    assert local.critical_occluded_ratio < CRITICAL_OCCLUSION_EXCLUDE_RATIO
    assert local.regions[REGION_BOUNDARY].occluded_ratio > 0.0
    acceptance = _acceptance(
        "vacant",
        critical=local.critical_occluded_ratio,
        boundary=local.boundary_occluded_ratio,
        surface=local.surface_occluded_ratio,
        upper=local.upper_occluded_ratio,
        visual_overlap=0.30,
    )
    assert acceptance.target_visibility == VISIBILITY_VISIBLE
    assert acceptance.acceptance_status == ACCEPTANCE_ACCEPTED
    assert REASON_PROJECTED_OVERLAP_ONLY in acceptance.occlusion_notes


def test_boundary_heavy_occlusion_is_recorded_without_hiding_interior() -> None:
    acceptance = _acceptance(
        "vacant",
        critical=0.05,
        boundary=0.70,
        visual_overlap=0.40,
    )
    assert acceptance.target_visibility == VISIBILITY_VISIBLE
    assert acceptance.acceptance_status == ACCEPTANCE_ACCEPTED
    assert REASON_BOUNDARY_OCCLUDED in acceptance.occlusion_notes


def test_clear_view_keeps_full_surface_and_interior_visible() -> None:
    local = _assess_geometry(S2_CAMERA_V1, [])
    for name in (REGION_SURFACE, REGION_CRITICAL, REGION_BOUNDARY, REGION_UPPER):
        region = local.regions[name]
        assert region.sample_count > 0
        assert region.in_frame_count > 0
        assert region.occluded_ratio == 0.0
        assert region.visible_ratio == 1.0


def test_high_view_sees_upper_volume_but_still_checks_low_band() -> None:
    local = _assess_geometry(S2_CAMERA_V_HIGH, [_parked_bay11_box()])
    assert local.upper_occluded_ratio == 0.0
    assert local.critical_occluded_ratio >= CRITICAL_OCCLUSION_EXCLUDE_RATIO
    acceptance = _acceptance(
        "vacant",
        critical=local.critical_occluded_ratio,
        boundary=local.boundary_occluded_ratio,
        surface=local.surface_occluded_ratio,
        upper=local.upper_occluded_ratio,
    )
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED


# ---------------------------------------------------------------------------
# 6/7/10. Critical occlusion, quality and score independence
# ---------------------------------------------------------------------------


def test_critical_region_occlusion_prevents_vacant_sufficient() -> None:
    local = _assess_geometry(S2_CAMERA_V1, [_parked_bay11_box()])
    blocked = _acceptance(
        "vacant",
        critical=local.critical_occluded_ratio,
        boundary=local.boundary_occluded_ratio,
        surface=local.surface_occluded_ratio,
        upper=local.upper_occluded_ratio,
    )
    assert blocked.acceptance_status == ACCEPTANCE_EXCLUDED
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="v1_volume",
            acceptance=blocked,
            pose_x=-4.76,
            occlusion_metrics=_occlusion_payload(local),
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="left_volume",
            acceptance=blocked,
            pose_x=-4.13,
            occlusion_metrics=_occlusion_payload(local),
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy != RECOVERY_VACANT
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.accepted_count == 0
    binding = _binding(assessment)
    assert binding.status == "unverified"


def test_near_black_evidence_with_verified_geometry_is_still_rejected() -> None:
    acceptance = _acceptance(
        "vacant",
        critical=0.0,
        quality=IMAGE_QUALITY_FAIL,
    )
    assert acceptance.target_visibility == VISIBILITY_NOT_VISIBLE
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED


def test_high_quality_score_cannot_mask_critical_occlusion() -> None:
    acceptance = _acceptance("vacant", critical=0.60, quality=IMAGE_QUALITY_PASS)
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED
    assert acceptance.target_visibility == VISIBILITY_OCCLUDED
    assert REASON_TARGET_REGION_OCCLUDED in acceptance.exclusion_reasons


def test_unknown_occluder_geometry_is_not_treated_as_clear() -> None:
    local = assess_local_occlusion(
        camera_pose=S2_CAMERA_V1,
        polygon=BAY03_POLYGON,
        floor_z=FLOOR_Z,
        fov_deg=FOV,
        width=WIDTH,
        height=HEIGHT,
        occluders=[],
        occluder_unknown=True,
    )
    assert local.verified is False
    acceptance = _acceptance(
        "vacant",
        critical=local.critical_occluded_ratio,
        boundary=local.boundary_occluded_ratio,
        surface=local.surface_occluded_ratio,
        upper=local.upper_occluded_ratio,
        visual_overlap=0.0,
        verified=local.verified,
        occluder_unknown=True,
    )
    assert acceptance.target_visibility == VISIBILITY_PARTIALLY_VISIBLE
    assert acceptance.acceptance_status == ACCEPTANCE_EXCLUDED


def test_occlusion_verified_requires_a_measured_ratio() -> None:
    with pytest.raises(ValueError):
        assess_evidence_acceptance(
            occupancy="vacant",
            identity_status=IDENTITY_CONFIRMED,
            all_corners_in_frame=True,
            occlusion_verified=True,
        )


# ---------------------------------------------------------------------------
# 11/12/13. Fusion safety and unresolved occupied signals
# ---------------------------------------------------------------------------


def test_vacant_occupied_conflict_is_not_bound_with_verified_metrics() -> None:
    accepted_vacant = _acceptance("vacant", critical=0.0, visual_overlap=0.4)
    accepted_occupied = _acceptance("occupied", critical=0.0)
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="clear-a",
            acceptance=accepted_vacant,
            pose_x=-4.76,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="clear-b",
            acceptance=accepted_vacant,
            pose_x=-4.13,
        ),
        _evidence(
            "occupied",
            frame=102,
            viewpoint="occupied",
            acceptance=accepted_occupied,
            pose_x=-4.5,
            source=EVIDENCE_SOURCE_NORMAL,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.decision_code == "OCCUPANCY_CONFLICT"
    assert _binding(assessment).status == "refused"


def test_unresolved_occupied_excluded_by_quality_blocks_vacant_binding() -> None:
    clear = _acceptance("vacant", critical=0.0)
    unresolved = _acceptance(
        "occupied", critical=0.0, quality=IMAGE_QUALITY_FAIL
    )
    assert unresolved.acceptance_status == ACCEPTANCE_EXCLUDED
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="clear-a",
            acceptance=clear,
            pose_x=-4.76,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="clear-b",
            acceptance=clear,
            pose_x=-4.13,
        ),
        _evidence(
            "occupied",
            frame=102,
            viewpoint="dark-occupied",
            acceptance=unresolved,
            pose_x=-4.5,
            quality_status=IMAGE_QUALITY_FAIL,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.sufficient is False
    assert assessment.decision_code == "UNRESOLVED_OCCUPIED_SIGNAL"
    assert len(assessment.unresolved_occupied_ids) == 1
    assert len(assessment.occupied_evidence_ids) == 0
    binding = _binding(assessment)
    assert binding.status == "unverified"
    assert binding.executable is False


def test_unresolved_occupied_excluded_by_identity_blocks_vacant_binding() -> None:
    clear = _acceptance("vacant", critical=0.0)
    unresolved = _acceptance(
        "occupied",
        critical=0.0,
        identity=IDENTITY_UNKNOWN,
    )
    assert unresolved.acceptance_status == ACCEPTANCE_EXCLUDED
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="clear-a",
            acceptance=clear,
            pose_x=-4.76,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="clear-b",
            acceptance=clear,
            pose_x=-4.13,
        ),
        _evidence(
            "occupied",
            frame=102,
            viewpoint="unknown-identity",
            acceptance=unresolved,
            pose_x=-4.5,
            identity_status=IDENTITY_UNKNOWN,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.sufficient is False
    assert assessment.decision_code == "UNRESOLVED_OCCUPIED_SIGNAL"
    assert len(assessment.unresolved_occupied_ids) == 1
    assert _binding(assessment).status == "unverified"


def test_fusion_rejects_vacant_record_whose_own_metrics_are_occluded() -> None:
    """Defence in depth: a forged VISIBLE flag cannot override measured data."""

    claimed_visible = _acceptance("vacant", critical=0.0)
    assert claimed_visible.target_visibility == VISIBILITY_VISIBLE
    occluded_metrics = {
        "verified": True,
        "critical_occluded_ratio": 0.42,
        "regions": {},
    }
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="claim-a",
            acceptance=claimed_visible,
            pose_x=-4.76,
            occlusion_metrics=occluded_metrics,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="claim-b",
            acceptance=claimed_visible,
            pose_x=-4.13,
            occlusion_metrics=occluded_metrics,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy != RECOVERY_VACANT
    assert assessment.accepted_count == 0
    assert all(
        REASON_CRITICAL_REGION_OCCLUDED in entry["reason_codes"]
        for entry in assessment.excluded
    )


# ---------------------------------------------------------------------------
# Region-masked image quality remains separate from occlusion
# ---------------------------------------------------------------------------


def _textured_image(width: int, height: int, scale: float = 1.0) -> bytes:
    values = bytearray()
    for y in range(height):
        for x in range(width):
            base = 40 + (x * 3 + y * 2) % 120
            checker = 24 if ((x // 4 + y // 4) % 2 == 0) else 0
            channel = max(0, min(255, int(round((base + checker) * scale))))
            values.extend((channel, channel, channel))
    return bytes(values)


def test_region_mask_measures_only_its_own_pixels() -> None:
    rgb = _textured_image(64, 64)
    left = analyze_image_quality(
        rgb,
        64,
        64,
        roi=(0, 0, 64, 64),
        mask_polygons=[[(0, 0), (32, 0), (32, 64), (0, 64)]],
    )
    right = analyze_image_quality(
        rgb,
        64,
        64,
        roi=(0, 0, 64, 64),
        mask_polygons=[[(32, 0), (64, 0), (64, 64), (32, 64)]],
    )
    full = analyze_image_quality(rgb, 64, 64, roi=(0, 0, 64, 64))
    assert left.sample_count + right.sample_count == full.sample_count
    assert left.valid_pixel_ratio > 0.9
    assert right.valid_pixel_ratio > 0.9
    assert evaluate_image_quality(left, profile="target").status == IMAGE_QUALITY_PASS


def test_masked_near_black_region_is_rejected() -> None:
    rgb = _textured_image(64, 64, scale=0.03)
    metrics = analyze_image_quality(
        rgb,
        64,
        64,
        roi=(0, 0, 64, 64),
        mask_polygons=[[(16, 16), (48, 16), (48, 48), (16, 48)]],
    )
    decision = evaluate_image_quality(metrics, profile="target")
    assert decision.status == IMAGE_QUALITY_FAIL


def _camera_from_start(
    *,
    start_x: float,
    start_y: float,
    start_yaw_deg: float,
    offset: tuple[float, float, float],
    pitch_deg: float,
    local_yaw_deg: float,
) -> CameraPose:
    yaw = math.radians(start_yaw_deg)
    ox, oy, oz = offset
    return CameraPose(
        x=start_x + math.cos(yaw) * ox - math.sin(yaw) * oy,
        y=start_y + math.sin(yaw) * ox + math.cos(yaw) * oy,
        z=FLOOR_Z + 0.01 + oz,
        yaw_deg=start_yaw_deg + local_yaw_deg,
        pitch_deg=pitch_deg,
        roll_deg=0.0,
    )


def _parked_bay11_box() -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=1497,
        role_name="vln_cap07a_parked_bay11",
        type_id="vehicle.dodge.charger",
        center=(-9.4923, -16.14, 6.5476),
        yaw_deg=180.0,
        half_extents=(2.503, 0.9405, 0.7702),
        distance_m=5.0,
    )


def test_s1_accepted_view_is_really_occluded_in_the_far_half() -> None:
    """The historical S1 view saw only the near half of bay03.

    A car parked nose-in in bay03 occupies exactly the hidden far half, so the
    CAP-10B refusal is a correct safety decision, not a lifecycle/fusion bug.
    """

    entity = bay_entity("bay03")
    camera = _camera_from_start(
        start_x=-5.1,
        start_y=-9.9,
        start_yaw_deg=-75.0,
        offset=(2.4, 0.0, 1.6),
        pitch_deg=-20.0,
        local_yaw_deg=-55.0,
    )
    local = assess_local_occlusion(
        camera_pose=camera,
        polygon=entity.polygon,
        floor_z=FLOOR_Z,
        fov_deg=110.0,
        width=WIDTH,
        height=720,
        occluders=[_parked_bay11_box()],
    )
    assert local.critical_occluded_ratio > CRITICAL_OCCLUSION_EXCLUDE_RATIO
    assert local.regions[REGION_CRITICAL].occluder_hits == {"1497": 492}


def test_s4_high_oblique_view_is_clear_and_eligible_for_vacant() -> None:
    """The replacement recovery view sees the far half below the ceiling.

    At the valid S4/w7 start with bay11 occupied, the old overhead view was
    out of frame / black.  This oblique view keeps all four bay corners in
    frame and has near-zero critical occlusion.
    """

    entity = bay_entity("bay03")
    ego = EgoPose2D(-4.2, -11.7, -83.0)
    camera = _camera_from_start(
        start_x=-4.2,
        start_y=-11.7,
        start_yaw_deg=-83.0,
        offset=(2.4, 2.0, 2.8),
        pitch_deg=-25.0,
        local_yaw_deg=-55.0,
    )
    local = assess_local_occlusion(
        camera_pose=camera,
        polygon=entity.polygon,
        floor_z=FLOOR_Z,
        fov_deg=100.0,
        width=WIDTH,
        height=720,
        occluders=[_parked_bay11_box()],
    )
    projected = project_bay(
        entity,
        camera,
        fov_deg=100.0,
        width=WIDTH,
        height=720,
        floor_z=FLOOR_Z,
        ego=ego,
    )
    assert projected.all_in_frame is True
    assert projected.visible_corners == 4
    assert local.critical_occluded_ratio < CRITICAL_OCCLUSION_EXCLUDE_RATIO
    acceptance = assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_quality_status=IMAGE_QUALITY_PASS,
        occlusion_verified=True,
        critical_occluded_ratio=local.critical_occluded_ratio,
        boundary_occluded_ratio=local.boundary_occluded_ratio,
        surface_occluded_ratio=local.surface_occluded_ratio,
        upper_occluded_ratio=local.upper_occluded_ratio,
        occlusion_method=OCCLUSION_METHOD_GEOMETRIC_LOS,
    )
    assert acceptance.target_visibility == VISIBILITY_VISIBLE
    assert acceptance.acceptance_status == ACCEPTANCE_ACCEPTED


# ---------------------------------------------------------------------------
# 14. Neighbour-attributed OCCUPIED is unresolved, never VACANT
# ---------------------------------------------------------------------------


def test_neighbour_overlap_without_volume_intrusion_is_unresolved_occupied() -> None:
    """Real RUN-01 numbers: bay11 projects over bay03, no 3D intrusion."""

    neighbour_occupied = _acceptance(
        "occupied",
        critical=0.3375,
        boundary=0.382759,
        surface=0.30,
        upper=0.0,
        visual_overlap=0.210724,
        intrusion=0.0,
        verified=True,
    )
    assert neighbour_occupied.acceptance_status == ACCEPTANCE_EXCLUDED
    assert REASON_UNRESOLVED_OCCUPIED in neighbour_occupied.exclusion_reasons

    clear = _acceptance("vacant", critical=0.02)
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="clear-a",
            acceptance=clear,
            pose_x=-4.76,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="clear-b",
            acceptance=clear,
            pose_x=-4.13,
        ),
        _evidence(
            "occupied",
            frame=102,
            viewpoint="low-neighbour-overlap",
            acceptance=neighbour_occupied,
            pose_x=-4.5,
            source=EVIDENCE_SOURCE_NORMAL,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.sufficient is False
    assert assessment.decision_code == "UNRESOLVED_OCCUPIED_SIGNAL"
    assert assessment.occupied_evidence_ids == ()
    assert len(assessment.unresolved_occupied_ids) == 1
    binding = _binding(assessment)
    assert binding.status == "unverified"
    assert binding.executable is False


def test_real_volume_intrusion_keeps_occupied_accepted() -> None:
    intruded = _acceptance(
        "occupied",
        critical=0.10,
        visual_overlap=0.40,
        intrusion=0.40,
        verified=True,
    )
    assert intruded.target_visibility == VISIBILITY_OCCLUDED
    assert intruded.acceptance_status == ACCEPTANCE_ACCEPTED
    assert REASON_TARGET_VOLUME_INTRUSION in intruded.exclusion_reasons

    assessment = _assess(
        [
            _evidence(
                "occupied",
                frame=100,
                viewpoint="intruded",
                acceptance=intruded,
                pose_x=-4.5,
            )
        ],
        min_views=2,
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.sufficient is True


def test_unknown_occluder_keeps_occupied_and_never_becomes_vacant() -> None:
    unknown = _acceptance(
        "occupied",
        visual_overlap=0.21,
        verified=False,
        occluder_unknown=True,
    )
    assert unknown.target_visibility == VISIBILITY_PARTIALLY_VISIBLE
    assert unknown.acceptance_status == ACCEPTANCE_ACCEPTED

    clear = _acceptance("vacant", critical=0.02)
    assessment = _assess(
        [
            _evidence(
                "vacant",
                frame=100,
                viewpoint="clear-a",
                acceptance=clear,
                pose_x=-4.76,
            ),
            _evidence(
                "vacant",
                frame=101,
                viewpoint="clear-b",
                acceptance=clear,
                pose_x=-4.13,
            ),
            _evidence(
                "occupied",
                frame=102,
                viewpoint="unknown-occluder",
                acceptance=unknown,
                pose_x=-4.5,
            ),
        ]
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.decision_code == "OCCUPANCY_CONFLICT"


def test_unverified_zero_intrusion_is_not_measured_proof() -> None:
    """A default 0.0 intrusion without verified geometry must not downgrade."""

    unmeasured = _acceptance("occupied", visual_overlap=0.21, verified=False)
    assert unmeasured.acceptance_status == ACCEPTANCE_ACCEPTED
    assert REASON_VISUAL_ADJACENCY in unmeasured.exclusion_reasons

    assessment = _assess(
        [
            _evidence(
                "occupied",
                frame=100,
                viewpoint="unmeasured-overlap",
                acceptance=unmeasured,
                pose_x=-4.5,
            )
        ]
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.sufficient is True
