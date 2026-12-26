"""CAP-18.03-08-19 WP2: authoritative verification continuation.

Run-01 pattern: two independent VALID_VACANT views confirmed the target, while
one additional occluded/invalid view's model action said
``continue_session=false``. The invalid action must not veto the confirmed
aggregate, but genuine conflicts/safe-stops still stop.
"""

from __future__ import annotations

from dataclasses import replace

import pytest

from vln.nav.target_binding import BindingArtifact
from vln.parking.autonomous import (
    EVIDENCE_INVALID,
    EVIDENCE_VALID_VACANT,
    REQUEST_SKIPPED,
    ApproachState,
    AutonomousParkingStage,
    VerificationObservation,
    verification_continuation_decision,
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
        task_id="cap18-03-08-19",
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
        captured_at="2026-12-14T00:00:00+00:00",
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


def _skipped(index: int):
    return _observation(
        index,
        request_ok=False,
        parse_ok=False,
        request_attempted=False,
        model_called=False,
        request_status=REQUEST_SKIPPED,
        skip_reason="target_not_fully_visible",
        occupancy="unknown",
        boundary_clear=False,
        evidence_sufficient=False,
        identity_verified=False,
        all_corners_in_frame=False,
        in_frame_ratio=0.0,
        image_quality_status="UNKNOWN",
        reasons=("target_not_fully_visible",),
    )


def _occluded(index: int, **overrides):
    return _observation(
        index,
        occupancy="vacant",
        occluded=True,
        boundary_clear=True,
        evidence_sufficient=True,
        identity_verified=True,
        reasons=("view_occluded",),
        **overrides,
    )


def _verify(*observations):
    return verify_target(
        _approach(),
        observations,
        binding=_binding(),
        stopped=True,
    )


def _valid_action():
    return {
        "valid": True,
        "continue_session": True,
        "safe_stop": False,
        "checks": {
            "bay_identity_matches": True,
            "selected_label": True,
            "occupancy_vacant": True,
            "boundary_clear": True,
            "not_occluded": True,
            "evidence_sufficient": True,
        },
    }


def _invalid_occluded_action():
    return {
        "valid": False,
        "continue_session": False,
        "safe_stop": False,
        "checks": {
            "bay_identity_matches": True,
            "selected_label": True,
            "occupancy_vacant": True,
            "boundary_clear": True,
            "not_occluded": False,
            "evidence_sufficient": True,
        },
    }


def test_run01_invalid_occluded_action_does_not_veto_confirmed_aggregate():
    result = _verify(_observation(1), _observation(2), _occluded(3))

    assert result.stage == AutonomousParkingStage.TARGET_CONFIRMED
    assert result.evidence_sufficient is True
    assert _occluded(3).evidence_status == EVIDENCE_INVALID
    ok, reason = verification_continuation_decision(
        result,
        [_valid_action(), _valid_action(), _invalid_occluded_action()],
    )

    assert ok is True
    assert reason == "aggregate_target_confirmed"


def test_invalid_occluded_view_is_not_counted_as_positive_evidence():
    result = _verify(_observation(1), _occluded(2))

    assert _occluded(2).evidence_status == EVIDENCE_INVALID
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "insufficient_valid_vacant_views" in result.reasons
    ok, _ = verification_continuation_decision(result, [_valid_action()])
    assert ok is False


def test_action_safe_stop_still_stops_even_when_aggregate_is_confirmed():
    result = _verify(_observation(1), _observation(2))
    assert result.stage == AutonomousParkingStage.TARGET_CONFIRMED

    action = _invalid_occluded_action()
    action["safe_stop"] = True
    ok, reason = verification_continuation_decision(result, [action])

    assert ok is False
    assert reason == "action_safe_stop"


def test_valid_action_contradicting_the_aggregate_is_a_genuine_conflict():
    result = _verify(_observation(1), _observation(2))
    action = _valid_action()
    action["checks"]["occupancy_vacant"] = False

    ok, reason = verification_continuation_decision(result, [action])

    assert ok is False
    assert reason == "action_valid_checks_conflict"


def test_aggregate_flags_remain_mandatory():
    result = _verify(_observation(1), _observation(2))
    assert result.stage == AutonomousParkingStage.TARGET_CONFIRMED

    for replacement in (
        {"identity_verified": False},
        {"occupancy_verified": False},
        {"evidence_sufficient": False},
    ):
        ok, reason = verification_continuation_decision(
            replace(result, **replacement), [_valid_action()]
        )
        assert ok is False, replacement
        assert reason == "aggregate_not_authoritative"


def test_occupancy_conflict_and_skipped_coverage_still_stop():
    conflict = _verify(
        _observation(1),
        _observation(2, occupancy="occupied", target_intrusion_ratio=0.5),
    )
    assert conflict.stage == AutonomousParkingStage.UNVERIFIED
    assert conflict.conflict is True
    ok, reason = verification_continuation_decision(
        conflict, [_valid_action()]
    )
    assert ok is False
    assert reason == "aggregate_conflict"

    skipped = _verify(_observation(1), _skipped(2))
    assert skipped.stage == AutonomousParkingStage.UNVERIFIED
    ok, _ = verification_continuation_decision(skipped, [_valid_action()])
    assert ok is False
