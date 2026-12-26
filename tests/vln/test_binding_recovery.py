"""CAP-10B-01A target-only identity / occupancy / binding fusion tests."""

from __future__ import annotations

import math

import pytest

from vln.nav.binding_recovery import (
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    RECOVERY_OCCUPIED,
    RECOVERY_UNKNOWN,
    RECOVERY_VACANT,
    VISIBILITY_NOT_VISIBLE,
    VISIBILITY_OCCLUDED,
    VISIBILITY_VISIBLE,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_target_occupancy,
    build_recovery_binding,
)
from vln.nav.parking_request import parse_parking_instruction
from vln.nav.target_binding import CandidateObservation
from vln.vlm.binding_prompt import build_target_occupancy_prompt

TARGET_BAY = "bay03"
TARGET_SLOT = "park_slot"
OTHER_BAY = "bay11"
OTHER_SLOT = "bay11_slot"


def _identity(
    *,
    bay_id: str = TARGET_BAY,
    slot: str = TARGET_SLOT,
    label: str = "A",
    frame: int = 10,
    image_sha: str = "a" * 64,
    status: str = IDENTITY_CONFIRMED,
    all_corners: bool = True,
) -> TargetIdentityObservation:
    return TargetIdentityObservation(
        parking_bay_id=bay_id,
        slot_node_id=slot,
        label=label,
        frame_id=frame,
        image_sha256=image_sha,
        viewpoint="test",
        identity_status=status,
        all_corners_in_frame=all_corners,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
        side="LEFT",
        bearing_deg=-45.0,
        distance_m=10.0,
    )


def _evidence(
    occupancy: str,
    *,
    bay_id: str = TARGET_BAY,
    slot: str = TARGET_SLOT,
    frame: int = 10,
    image_sha: str = "a" * 64,
    visibility: str = VISIBILITY_VISIBLE,
    label: str = "A",
) -> TargetOccupancyEvidence:
    return TargetOccupancyEvidence(
        observation_id=f"obs-{frame}-{image_sha[:4]}",
        frame_id=frame,
        timestamp="2026-10-31T12:00:00Z",
        parking_bay_id=bay_id,
        slot_node_id=slot,
        label=label,
        viewpoint="v1_volume",
        camera_pose={
            "x": -4.0 - float(frame),
            "y": -10.0,
            "z": 7.4,
            "yaw": -100.0 + 15.0 * float(frame),
            "pitch": -20.0,
        },
        image_ref=f"/tmp/{frame}.png",
        image_sha256=image_sha,
        visibility=visibility,
        occupancy=occupancy,
        supporting_text=f"A: {occupancy}",
        model_text=f"A: {occupancy}\nSelected: A",
        quality_score=1.0,
    )


def test_two_agreeing_target_views_are_vacant() -> None:
    assessment = assess_target_occupancy(
        [_evidence("vacant", frame=10), _evidence("vacant", frame=11, image_sha="b" * 64)],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=10), _identity(frame=11, image_sha="b" * 64)],
        current_frame=11,
    )
    assert assessment.occupancy == RECOVERY_VACANT
    assert assessment.sufficient is True
    assert assessment.independent_view_count == 2
    assert assessment.identity_status == IDENTITY_CONFIRMED


def test_temporary_label_change_does_not_change_bay_identity() -> None:
    first = _evidence("vacant", frame=10, label="A")
    second = _evidence("vacant", frame=11, image_sha="b" * 64, label="B")
    assessment = assess_target_occupancy(
        [first, second],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[
            _identity(frame=10, label="A"),
            _identity(frame=11, image_sha="b" * 64, label="B"),
        ],
        current_frame=11,
    )
    assert assessment.occupancy == RECOVERY_VACANT
    assert assessment.identity_status == IDENTITY_CONFIRMED
    assert all(
        item.parking_bay_id == TARGET_BAY for item in assessment.evidence
    )


def test_one_vacant_view_is_insufficient() -> None:
    assessment = assess_target_occupancy(
        [_evidence("vacant", frame=10)],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=10)],
        current_frame=10,
    )
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.sufficient is False


def test_occupied_view_blocks_binding_even_with_vacant_agreement() -> None:
    assessment = assess_target_occupancy(
        [
            _evidence("occupied", frame=10),
            _evidence("vacant", frame=11, image_sha="b" * 64),
        ],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=10), _identity(frame=11, image_sha="b" * 64)],
        current_frame=11,
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.sufficient is True
    assert any("majority" in reason for reason in assessment.reasons)


def test_occluded_or_not_visible_view_is_not_vacant() -> None:
    for visibility in (VISIBILITY_OCCLUDED, VISIBILITY_NOT_VISIBLE):
        assessment = assess_target_occupancy(
            [_evidence("vacant", frame=10, visibility=visibility)],
            target_bay_id=TARGET_BAY,
            target_slot_node_id=TARGET_SLOT,
            identity_observations=[_identity(frame=10)],
            current_frame=10,
        )
        assert assessment.occupancy == RECOVERY_UNKNOWN
        assert assessment.sufficient is False


def test_duplicate_image_is_one_evidence_not_two() -> None:
    assessment = assess_target_occupancy(
        [
            _evidence("vacant", frame=10, image_sha="c" * 64),
            _evidence("vacant", frame=10, image_sha="c" * 64),
        ],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=10, image_sha="c" * 64)],
        current_frame=10,
    )
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.independent_view_count == 1
    assert any(item["reason"] == "duplicate image/frame" for item in assessment.ignored)


def test_stale_view_cannot_override_fresh_target() -> None:
    assessment = assess_target_occupancy(
        [_evidence("vacant", frame=1)],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=1)],
        current_frame=1000,
        max_frame_age=300,
    )
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert any(item["reason"] == "stale" for item in assessment.ignored)


def test_unknown_identity_never_binds() -> None:
    assessment = assess_target_occupancy(
        [_evidence("vacant", frame=10), _evidence("vacant", frame=11, image_sha="b" * 64)],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[
            _identity(frame=10, status=IDENTITY_UNKNOWN),
            _identity(frame=11, image_sha="b" * 64, status=IDENTITY_UNKNOWN),
        ],
        current_frame=11,
    )
    assert assessment.occupancy == RECOVERY_UNKNOWN
    assert assessment.sufficient is False
    assert any("identity" in reason for reason in assessment.reasons)


def test_different_bay_evidence_does_not_satisfy_target() -> None:
    assessment = assess_target_occupancy(
        [
            _evidence("vacant", bay_id=OTHER_BAY, slot=OTHER_SLOT, frame=10),
            _evidence("vacant", bay_id=OTHER_BAY, slot=OTHER_SLOT, frame=11, image_sha="b" * 64),
        ],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=10)],
        current_frame=11,
    )
    assert assessment.occupancy == RECOVERY_UNKNOWN


def _assessment(status: str, frames=(10, 11), sufficient=True):
    evidence = [
        _evidence(status.lower(), frame=frame, image_sha=("a" if i == 0 else "b") * 64)
        for i, frame in enumerate(frames)
    ]
    identities = [
        _identity(frame=frame, image_sha=("a" if i == 0 else "b") * 64)
        for i, frame in enumerate(frames)
    ]
    return assess_target_occupancy(
        evidence,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=identities,
        current_frame=max(frames),
    )


def _candidate() -> CandidateObservation:
    return CandidateObservation(
        label="A",
        bay_id=TARGET_BAY,
        slot_node_id=TARGET_SLOT,
        occupancy="unknown",
        visible=True,
        side="LEFT",
        bearing_deg=-45.0,
        distance_m=10.0,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
    )


def test_recovery_binding_vacant_is_bound() -> None:
    request = parse_parking_instruction("请将车辆停入左侧靠近出口的空闲车位")
    assessment = _assessment("VACANT")
    binding = build_recovery_binding(
        request,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "bound"
    assert binding.executable is True
    assert binding.bay_id == TARGET_BAY
    assert binding.slot_node_id == TARGET_SLOT
    assert "VACANT" in binding.reason


def test_recovery_binding_occupied_is_refused() -> None:
    request = parse_parking_instruction("请将车辆停入左侧靠近出口的空闲车位")
    assessment = _assessment("OCCUPIED")
    binding = build_recovery_binding(
        request,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "refused"
    assert binding.executable is False
    assert binding.bay_id is None


def test_recovery_binding_unknown_is_unverified() -> None:
    request = parse_parking_instruction("请将车辆停入左侧靠近出口的空闲车位")
    assessment = assess_target_occupancy(
        [_evidence("vacant", frame=10)],
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=[_identity(frame=10)],
        current_frame=10,
    )
    binding = build_recovery_binding(
        request,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        assessment=assessment,
        candidate=_candidate(),
    )
    assert binding.status == "unverified"
    assert binding.executable is False


def test_recovery_binding_rejects_wrong_candidate_identity() -> None:
    request = parse_parking_instruction("请将车辆停入左侧靠近出口的空闲车位")
    candidate = CandidateObservation(
        label="A",
        bay_id=OTHER_BAY,
        slot_node_id=OTHER_SLOT,
        occupancy="unknown",
        visible=True,
        side="LEFT",
        bearing_deg=-45.0,
        distance_m=10.0,
    )
    with pytest.raises(ValueError):
        build_recovery_binding(
            request,
            target_bay_id=TARGET_BAY,
            target_slot_node_id=TARGET_SLOT,
            assessment=_assessment("VACANT"),
            candidate=candidate,
        )


def test_target_occupancy_prompt_is_closed_vocabulary() -> None:
    prompt = build_target_occupancy_prompt("A", "请将车辆停入左侧靠近出口的空闲车位")
    assert "A: 空闲/占用/无法确定" in prompt
    assert "Selected: A" in prompt
    assert "不要因为线框外或相邻车位上的车辆判断本车位" in prompt
    with pytest.raises(ValueError):
        build_target_occupancy_prompt("Z", "task")
