"""CAP-12-01-04B request/evidence state and aggregation tests."""

from __future__ import annotations

from vln.nav.target_binding import BindingArtifact
from vln.parking.autonomous import (
    EVIDENCE_INVALID,
    EVIDENCE_UNKNOWN,
    EVIDENCE_VALID_OCCUPIED,
    EVIDENCE_VALID_VACANT,
    REQUEST_FAILED,
    REQUEST_SKIPPED,
    REQUEST_SUCCESS,
    ApproachState,
    AutonomousParkingStage,
    VerificationObservation,
    verify_target,
)


def _binding():
    return BindingArtifact(
        status="bound",
        instruction="请将车辆停入左侧靠近出口的空闲车位",
        bay_id="bay03",
        slot_node_id="park_slot",
        round_index=0,
        selected_label="B",
        reason="unique",
    )


def _approach():
    return ApproachState(
        task_id="cap12-01-04b",
        target_id="bay03",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        pose={"x": -3.9847, "y": -17.1479, "z": 5.7908, "yaw": -91.2341},
        speed_mps=0.0,
    )


def _observation(index: int, **overrides):
    values = dict(
        observation_id=f"obs-{index}",
        view_name=f"view_{index}",
        entity_bay_id="bay03",
        image_path=f"/tmp/obs-{index}-overlay.png",
        image_sha256=f"sha-overlay-{index}",
        raw_image_path=f"/tmp/obs-{index}-raw.png",
        raw_image_sha256=f"sha-raw-{index}",
        frame_id=5000 + index,
        captured_at="2026-11-07T00:00:00+00:00",
        pose={"x": -3.9847, "y": -17.1479, "yaw": -91.2341},
        camera={
            "x": -4.8 + 0.6 * index,
            "y": -12.1 + 0.5 * index,
            "z": 7.5 + 0.1 * index,
            "yaw": -146.0 + 9.0 * index,
            "pitch": -20.0 - 2.0 * index,
        },
        view_signature=f"view-signature-{index}",
        model_request_id=f"req-{index}",
        server_response_id=f"resp-{index}",
        model_text="Decision: CONTINUE_CURRENT_STAGE\nA: 空闲\n边界: 清晰\n遮挡: 无\n证据: 充分\nSelected: A",
        occupancy="vacant",
        boundary_clear=True,
        occluded=False,
        evidence_sufficient=True,
        identity_verified=True,
        identity_mismatch=False,
        parse_ok=True,
        request_ok=True,
        selected_label="A",
        all_corners_in_frame=True,
        in_frame_ratio=1.0,
        image_quality_status="PASS",
        occlusion_verified=True,
        occluder_unknown=False,
        critical_occluded_ratio=0.0,
        boundary_occluded_ratio=0.0,
        surface_occluded_ratio=0.0,
        upper_occluded_ratio=0.0,
        occlusion_method="geometric_line_of_sight_v1",
        target_intrusion_ratio=0.0,
        visual_overlap_2d_ratio=0.0,
        reasons=(),
    )
    values.update(overrides)
    return VerificationObservation(**values)


def _skipped(index: int, **overrides):
    values = dict(
        request_ok=False,
        parse_ok=False,
        request_attempted=False,
        model_called=False,
        request_status=REQUEST_SKIPPED,
        skip_reason="target_not_fully_visible",
        occupancy="unknown",
        boundary_clear=False,
        occluded=False,
        evidence_sufficient=False,
        identity_verified=False,
        all_corners_in_frame=False,
        in_frame_ratio=0.0,
        image_quality_status="UNKNOWN",
        reasons=("target_not_fully_visible",),
    )
    values.update(overrides)
    return _observation(index, **values)


def _verify(*observations):
    return verify_target(
        _approach(),
        observations,
        binding=_binding(),
        stopped=True,
    )


def test_skipped_view_is_not_vacant_and_not_request_failure() -> None:
    observation = _skipped(2)
    assert observation.request_status == REQUEST_SKIPPED
    assert observation.evidence_status == EVIDENCE_UNKNOWN
    result = _verify(_observation(1), observation)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("view_not_fully_visible")
        for reason in result.reasons
    )
    assert not any(
        reason.startswith("model_request_failed")
        for reason in result.reasons
    )
    assert "insufficient_valid_vacant_views" in result.reasons


def test_request_failure_is_not_vacant() -> None:
    observation = _observation(
        2,
        request_ok=False,
        parse_ok=False,
        request_status=REQUEST_FAILED,
        skip_reason="model_call_failed",
        occupancy="unknown",
        boundary_clear=False,
        evidence_sufficient=False,
        identity_verified=False,
        selected_label="",
        reasons=("model_call_failed",),
    )
    assert observation.evidence_status == EVIDENCE_INVALID
    result = _verify(_observation(1), observation)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("model_request_failed")
        for reason in result.reasons
    )


def test_success_with_invalid_evidence_does_not_vote() -> None:
    observations = (
        _observation(1, image_quality_status="FAIL"),
        _observation(2, image_quality_status="FAIL"),
    )
    assert all(
        item.evidence_status == EVIDENCE_INVALID for item in observations
    )
    result = _verify(*observations)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("image_quality_failed")
        for reason in result.reasons
    )


def test_parse_failure_keeps_successful_request_status() -> None:
    observation = _observation(
        2,
        parse_ok=False,
        occupancy="unknown",
        boundary_clear=False,
        evidence_sufficient=False,
        identity_verified=False,
        selected_label="",
        reasons=("parse_error",),
    )
    assert observation.request_status == REQUEST_SUCCESS
    assert observation.evidence_status == EVIDENCE_INVALID
    result = _verify(_observation(1), observation)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("observation_unparseable")
        for reason in result.reasons
    )


def test_valid_vacant_and_valid_occupied_are_conflict_not_last_write() -> None:
    vacant = _observation(1)
    occupied = _observation(
        2,
        occupancy="occupied",
        target_intrusion_ratio=0.5,
        model_text="Decision: CONTINUE_CURRENT_STAGE\nA: 占用\n边界: 清晰\n遮挡: 无\n证据: 充分\nSelected: A",
    )
    assert vacant.evidence_status == EVIDENCE_VALID_VACANT
    assert occupied.evidence_status == EVIDENCE_VALID_OCCUPIED
    result = _verify(vacant, occupied)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert result.conflict is True
    assert any(
        reason.startswith("occupancy_conflict")
        for reason in result.reasons
    )
    summary = {item["observation_id"]: item for item in result.evidence_summary}
    assert summary["obs-1"]["evidence_status"] == EVIDENCE_VALID_VACANT
    assert summary["obs-2"]["evidence_status"] == EVIDENCE_VALID_OCCUPIED


def test_two_valid_occupied_views_reject() -> None:
    observations = (
        _observation(1, occupancy="occupied", target_intrusion_ratio=0.6),
        _observation(2, occupancy="occupied", target_intrusion_ratio=0.6),
    )
    result = _verify(*observations)
    assert result.stage == AutonomousParkingStage.REJECTED
    assert any(
        reason.startswith("target_occupied")
        for reason in result.reasons
    )


def test_occupied_without_spatial_intrusion_is_invalid() -> None:
    observation = _observation(
        2,
        occupancy="occupied",
        target_intrusion_ratio=0.0,
        visual_overlap_2d_ratio=0.42,
    )
    assert observation.evidence_status == EVIDENCE_INVALID
    assert "occupied_without_spatial_intrusion" in observation.evidence_reasons
    result = _verify(_observation(1), observation)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("invalid_occupied_evidence")
        for reason in result.reasons
    )


def test_measured_critical_occlusion_invalidates_vacant() -> None:
    observation = _observation(1, critical_occluded_ratio=0.67)
    assert observation.evidence_status == EVIDENCE_INVALID
    result = _verify(
        observation,
        _observation(2, critical_occluded_ratio=0.67),
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("TARGET_REGION_OCCLUDED")
        or reason.startswith("TARGET_NOT_VISIBLE")
        or reason.startswith("target_region")
        for reason in result.reasons
    )


def test_same_camera_pose_is_not_independent() -> None:
    first = _observation(1)
    second = _observation(
        2,
        camera=dict(first.camera),
        view_signature="different-signature-same-pose",
    )
    result = _verify(first, second)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "no_independent_view_difference" in result.reasons


def test_same_frame_is_not_independent() -> None:
    first = _observation(1)
    second = _observation(2, frame_id=first.frame_id)
    result = _verify(first, second)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "no_independent_view_difference" in result.reasons


def test_unknown_mixed_with_valid_is_unverified() -> None:
    unknown = _observation(
        2,
        occupancy="unknown",
        boundary_clear=False,
        evidence_sufficient=False,
        selected_label="A",
    )
    assert unknown.evidence_status == EVIDENCE_UNKNOWN
    result = _verify(_observation(1), unknown)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert any(
        reason.startswith("occupancy_unverified")
        for reason in result.reasons
    )


def test_invalid_occupied_signal_blocks_two_valid_vacant_views() -> None:
    invalid_occupied = _observation(
        3,
        occupancy="occupied",
        target_intrusion_ratio=0.0,
        visual_overlap_2d_ratio=0.3,
    )
    result = _verify(_observation(1), _observation(2), invalid_occupied)
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "unresolved_occupied_signal" in result.reasons


def test_two_skipped_views_are_not_vacant() -> None:
    result = _verify(_skipped(1), _skipped(2))
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert all(
        item["request_status"] == REQUEST_SKIPPED
        for item in result.evidence_summary
    )
    assert not any(
        reason.startswith("model_request_failed")
        for reason in result.reasons
    )
