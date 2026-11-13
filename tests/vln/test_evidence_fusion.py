"""CAP-10B-01B cross-source target occupancy evidence fusion tests."""

from __future__ import annotations

import hashlib

from vln.nav.binding_recovery import (
    ACCEPTANCE_ACCEPTED,
    ACCEPTANCE_EXCLUDED,
    EVIDENCE_SOURCE_NORMAL,
    EVIDENCE_SOURCE_RECOVERY,
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    RECOVERY_OCCUPIED,
    RECOVERY_UNKNOWN,
    RECOVERY_VACANT,
    REASON_STALE,
    REASON_TARGET_VOLUME_INTRUSION,
    REASON_VISUAL_ADJACENCY,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_evidence_acceptance,
    assess_target_occupancy,
    build_recovery_binding,
)
from vln.nav.image_quality import IMAGE_QUALITY_FAIL, IMAGE_QUALITY_PASS
from vln.nav.parking_request import parse_parking_instruction
from vln.nav.target_binding import CandidateObservation

TARGET_BAY = "bay03"
TARGET_SLOT = "park_slot"
OTHER_BAY = "bay11"
OTHER_SLOT = "bay11_slot"
INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"


def _sha(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _acceptance(
    occupancy: str,
    *,
    identity_status: str = IDENTITY_CONFIRMED,
    quality_status: str = IMAGE_QUALITY_PASS,
    intrusion_3d_ratio: float = 0.0,
    visual_overlap_2d_ratio: float = 0.0,
    occluder_unknown: bool = False,
):
    return assess_evidence_acceptance(
        occupancy=occupancy,
        identity_status=identity_status,
        all_corners_in_frame=True,
        image_quality_status=quality_status,
        image_quality_reasons=(
            ("NEAR_BLACK",) if quality_status == IMAGE_QUALITY_FAIL else ()
        ),
        intrusion_3d_ratio=intrusion_3d_ratio,
        visual_overlap_2d_ratio=visual_overlap_2d_ratio,
        occluder_unknown=occluder_unknown,
    )


def _evidence(
    occupancy: str,
    *,
    source: str = EVIDENCE_SOURCE_RECOVERY,
    frame: int = 10,
    viewpoint: str = "view",
    pose_x: float | None = None,
    image_sha: str | None = None,
    identity_status: str = IDENTITY_CONFIRMED,
    quality_status: str = IMAGE_QUALITY_PASS,
    intrusion_3d_ratio: float = 0.0,
    visual_overlap_2d_ratio: float = 0.0,
    occluder_unknown: bool = False,
    acceptance=None,
    bay_id: str = TARGET_BAY,
    slot: str = TARGET_SLOT,
) -> TargetOccupancyEvidence:
    acceptance = acceptance or _acceptance(
        occupancy,
        identity_status=identity_status,
        quality_status=quality_status,
        intrusion_3d_ratio=intrusion_3d_ratio,
        visual_overlap_2d_ratio=visual_overlap_2d_ratio,
        occluder_unknown=occluder_unknown,
    )
    image_sha = image_sha or _sha(f"{source}-{viewpoint}-{frame}")
    evidence_id = f"{source}-{viewpoint}-{frame}"
    return TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame,
        timestamp="2026-10-31T14:24:00+00:00",
        parking_bay_id=bay_id,
        slot_node_id=slot,
        label="A",
        viewpoint=viewpoint,
        camera_pose={
            "x": -4.0 if pose_x is None else pose_x,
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
        quality_score=0.95,
        evidence_source=source,
        evidence_id=evidence_id,
        observed_at="2026-10-31T14:24:00+00:00",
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
        raw_image_ref=f"/tmp/{evidence_id}_raw.png",
        raw_image_sha256=image_sha,
    )


def _identity_for(
    evidence: TargetOccupancyEvidence,
    *,
    status: str | None = None,
) -> TargetIdentityObservation:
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


def _assess(evidence, identities=None, *, current_frame=None, min_views=2):
    identities = identities or [_identity_for(item) for item in evidence]
    if current_frame is None:
        current_frame = max(item.frame_id for item in evidence)
    return assess_target_occupancy(
        evidence,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=identities,
        current_frame=current_frame,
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


def test_three_normal_occupied_plus_two_recovery_vacant_is_not_bound() -> None:
    evidence = [
        _evidence(
            "occupied",
            source=EVIDENCE_SOURCE_NORMAL,
            frame=100,
            viewpoint="v_left",
            pose_x=-5.0,
        ),
        _evidence(
            "occupied",
            source=EVIDENCE_SOURCE_NORMAL,
            frame=101,
            viewpoint="v_left2",
            pose_x=-6.0,
        ),
        _evidence(
            "occupied",
            source=EVIDENCE_SOURCE_NORMAL,
            frame=102,
            viewpoint="v_high",
            pose_x=-7.0,
        ),
        _evidence(
            "vacant",
            source=EVIDENCE_SOURCE_RECOVERY,
            frame=103,
            viewpoint="v1_volume",
            pose_x=-8.0,
        ),
        _evidence(
            "vacant",
            source=EVIDENCE_SOURCE_RECOVERY,
            frame=104,
            viewpoint="overhead_volume",
            pose_x=-9.0,
        ),
    ]
    assessment = _assess(evidence, current_frame=104)
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.sufficient is True
    assert assessment.decision_code == "OCCUPANCY_CONFLICT"
    assert assessment.cross_stage_conflict is True
    assert len(assessment.occupied_evidence_ids) == 3
    assert len(assessment.vacant_evidence_ids) == 2
    assert any("majority" in reason for reason in assessment.reasons)
    binding = build_recovery_binding(
        parse_parking_instruction(INSTRUCTION),
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "refused"
    assert binding.executable is False


def test_fresh_credible_occupied_alone_is_refused() -> None:
    assessment = _assess(
        [
            _evidence(
                "occupied",
                source=EVIDENCE_SOURCE_NORMAL,
                frame=100,
                pose_x=-5.0,
            )
        ]
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    binding = build_recovery_binding(
        parse_parking_instruction(INSTRUCTION),
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "refused"


def test_occupied_vacant_conflict_is_not_resolved_by_majority() -> None:
    evidence = [
        _evidence("occupied", frame=100, viewpoint="occupied", pose_x=-5.0),
        _evidence("vacant", frame=101, viewpoint="vacant-a", pose_x=-6.0),
        _evidence("vacant", frame=102, viewpoint="vacant-b", pose_x=-7.0),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert any("majority" in reason for reason in assessment.reasons)
    assert assessment.cross_view_conflict is True


def test_low_quality_vacant_is_not_counted() -> None:
    evidence = [
        _evidence("vacant", frame=100, viewpoint="good", pose_x=-5.0),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="dark",
            pose_x=-6.0,
            quality_status=IMAGE_QUALITY_FAIL,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.independent_view_count == 1
    assert assessment.accepted_count == 1
    assert any(
        entry["evidence_id"].endswith("dark-101")
        for entry in assessment.excluded
    )


def test_near_black_evidence_cannot_be_visible() -> None:
    evidence = _evidence(
        "vacant",
        frame=100,
        viewpoint="overhead",
        pose_x=-5.0,
        quality_status=IMAGE_QUALITY_FAIL,
    )
    assert evidence.target_visibility != "VISIBLE"
    assert evidence.acceptance_status == ACCEPTANCE_EXCLUDED
    assessment = _assess([evidence])
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.accepted_count == 0


def test_severe_occlusion_cannot_be_masked_by_high_quality_score() -> None:
    occluded = _evidence(
        "vacant",
        frame=100,
        viewpoint="occluded",
        pose_x=-5.0,
        intrusion_3d_ratio=0.40,
    )
    assert occluded.quality_score >= 0.9
    assert occluded.acceptance_status == ACCEPTANCE_EXCLUDED
    assert REASON_TARGET_VOLUME_INTRUSION in occluded.exclusion_reasons
    good = _evidence("vacant", frame=101, viewpoint="good", pose_x=-6.0)
    assessment = _assess([occluded, good])
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.independent_view_count == 1


def test_neighbor_intrusion_blocks_vacant_confirmation() -> None:
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="v1",
            pose_x=-5.0,
            visual_overlap_2d_ratio=0.20,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="v2",
            pose_x=-6.0,
            visual_overlap_2d_ratio=0.20,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert all(
        REASON_VISUAL_ADJACENCY in entry["reason_codes"]
        for entry in assessment.excluded
    )


def test_same_frame_is_not_an_independent_view() -> None:
    evidence = [
        _evidence("vacant", frame=100, viewpoint="a", pose_x=-5.0),
        _evidence("vacant", frame=100, viewpoint="b", pose_x=-6.0),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.independent_view_count == 1
    assert any(
        entry["reason"] == "duplicate image/frame"
        for entry in assessment.ignored
    )


def test_same_image_hash_is_not_an_independent_view() -> None:
    shared = _sha("shared")
    evidence = [
        _evidence(
            "vacant", frame=100, viewpoint="a", pose_x=-5.0, image_sha=shared
        ),
        _evidence(
            "vacant", frame=101, viewpoint="b", pose_x=-6.0, image_sha=shared
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.independent_view_count == 1


def test_correlated_views_are_not_independent() -> None:
    evidence = [
        _evidence("vacant", frame=100, viewpoint="a", pose_x=-5.0),
        _evidence("vacant", frame=101, viewpoint="b", pose_x=-5.05),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.independent_view_count == 1
    assert assessment.correlated_groups
    group = next(iter(assessment.correlated_groups.values()))
    assert len(group) == 2


def test_stale_evidence_has_explicit_reason() -> None:
    assessment = _assess(
        [_evidence("vacant", frame=1, pose_x=-5.0)],
        current_frame=1000,
    )
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert any(entry["reason"] == REASON_STALE for entry in assessment.ignored)


def test_identity_unknown_cannot_prove_vacant() -> None:
    evidence = [
        _evidence(
            "vacant",
            frame=100,
            viewpoint="a",
            pose_x=-5.0,
            identity_status=IDENTITY_UNKNOWN,
        ),
        _evidence(
            "vacant",
            frame=101,
            viewpoint="b",
            pose_x=-6.0,
            identity_status=IDENTITY_UNKNOWN,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.identity_status == IDENTITY_UNKNOWN
    assert assessment.accepted_count == 0
    binding = build_recovery_binding(
        parse_parking_instruction(INSTRUCTION),
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "unverified"


def test_only_sufficient_independent_credible_vacant_binds() -> None:
    evidence = [
        _evidence("vacant", frame=100, viewpoint="a", pose_x=-5.0),
        _evidence("vacant", frame=101, viewpoint="b", pose_x=-7.0),
    ]
    assessment = _assess(evidence)
    assert assessment.occupancy == RECOVERY_VACANT
    assert assessment.sufficient is True
    assert assessment.independent_view_count == 2
    binding = build_recovery_binding(
        parse_parking_instruction(INSTRUCTION),
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "bound"
    assert binding.executable is True


def test_assessment_json_matches_evaluated_evidence() -> None:
    evidence = [
        _evidence("vacant", frame=100, viewpoint="a", pose_x=-5.0),
        _evidence("vacant", frame=101, viewpoint="b", pose_x=-6.0),
        _evidence(
            "vacant",
            frame=102,
            viewpoint="dark",
            pose_x=-7.0,
            quality_status=IMAGE_QUALITY_FAIL,
        ),
        _evidence(
            "vacant",
            frame=103,
            viewpoint="other",
            pose_x=-8.0,
            bay_id=OTHER_BAY,
            slot=OTHER_SLOT,
        ),
    ]
    assessment = _assess(evidence)
    metadata = assessment.to_metadata()
    target_ids = {item.evidence_id for item in evidence if item.parking_bay_id == TARGET_BAY}
    assert {item["evidence_id"] for item in metadata["evidence"]} == target_ids
    assert any(
        item["reason"] == "WRONG_BAY" for item in metadata["ignored"]
    )
    assert metadata["accepted_count"] + metadata["excluded_count"] == len(target_ids)
    assert metadata["raw_evidence_count"] == len(target_ids)
    for item in metadata["evidence"]:
        assert "acceptance_status" in item
        assert "target_visibility" in item
        assert "image_quality_metrics" in item


def test_cross_stage_conflict_is_recorded() -> None:
    evidence = [
        _evidence(
            "occupied",
            source=EVIDENCE_SOURCE_NORMAL,
            frame=100,
            viewpoint="normal",
            pose_x=-5.0,
        ),
        _evidence(
            "vacant",
            source=EVIDENCE_SOURCE_RECOVERY,
            frame=101,
            viewpoint="recovery",
            pose_x=-6.0,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.cross_stage_conflict is True
    assert assessment.cross_view_conflict is False


def test_cross_view_conflict_is_recorded() -> None:
    evidence = [
        _evidence(
            "occupied",
            source=EVIDENCE_SOURCE_NORMAL,
            frame=100,
            viewpoint="normal-a",
            pose_x=-5.0,
        ),
        _evidence(
            "vacant",
            source=EVIDENCE_SOURCE_NORMAL,
            frame=101,
            viewpoint="normal-b",
            pose_x=-6.0,
        ),
    ]
    assessment = _assess(evidence)
    assert assessment.cross_view_conflict is True
    assert assessment.cross_stage_conflict is False


def test_excluded_not_visible_view_does_not_poison_confirmed_identity() -> None:
    """An out-of-frame/black recovery view is not an identity observation.

    A view that never saw the target must keep its own exclusion reason, but it
    must not turn an otherwise confirmed multi-view target into
    IDENTITY_UNKNOWN.
    """

    visible_a = _evidence("vacant", frame=100, viewpoint="clear-a", pose_x=-5.0)
    visible_b = _evidence(
        "vacant",
        frame=101,
        viewpoint="clear-b",
        pose_x=-6.0,
        image_sha=_sha("clear-b-unique"),
    )
    blind_acceptance = assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=IDENTITY_UNKNOWN,
        all_corners_in_frame=False,
        image_quality_status=IMAGE_QUALITY_FAIL,
        image_quality_reasons=("NEAR_BLACK",),
    )
    blind = _evidence(
        "vacant",
        frame=102,
        viewpoint="blind",
        pose_x=-4.0,
        image_sha=_sha("blind-unique"),
        identity_status=IDENTITY_UNKNOWN,
        quality_status=IMAGE_QUALITY_FAIL,
        acceptance=blind_acceptance,
    )
    assessment = _assess([visible_a, visible_b, blind])
    assert assessment.identity_status == IDENTITY_CONFIRMED
    assert assessment.occupancy == RECOVERY_VACANT
    assert assessment.sufficient is True
    assert blind.evidence_id in assessment.quality_issue_ids
    assert blind.evidence_id not in assessment.identity_uncertain_ids
