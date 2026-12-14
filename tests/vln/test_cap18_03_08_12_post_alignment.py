"""CAP-18.03-08-12: post-Alignment reobservation and executed-clearance gates."""

from __future__ import annotations

import math
from types import SimpleNamespace

from vln.carla.entry_maneuvers import (
    ENTRY_CANDIDATE_VALIDATED,
    EntryCandidate,
    _preview_hard_reasons,
    _tracking_preview,
)
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    build_reposition_phases,
    derive_reposition_maneuvers,
)
from vln.parking.autonomous import (
    AutonomousParkingStage,
    TargetVerificationResult,
    authorize_entry,
    post_alignment_reobservation_reasons,
    reobservation_frame_evidence,
)
from vln.parking.entry import EntryBudget, EntryTolerances


def _verification(
    *,
    bay_id: str = "bay03",
    slot_node_id: str = "park_slot",
    stage: str = AutonomousParkingStage.TARGET_CONFIRMED,
) -> TargetVerificationResult:
    confirmed = stage == AutonomousParkingStage.TARGET_CONFIRMED
    return TargetVerificationResult(
        stage=stage,
        task_id="cap18-03-08-12",
        target_id="bay03",
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id="park_entry",
        observation_ids=("fresh_a", "fresh_b"),
        observation_image_hashes=("sha_a", "sha_b"),
        identity_verified=confirmed,
        occupancy_verified=confirmed,
        evidence_sufficient=confirmed,
        target_confirmed=confirmed,
        reasons=() if confirmed else ("target_occupied",),
        stage_history=("TARGET_VERIFICATION", stage),
    )


def _reasons(**overrides):
    verification = overrides.pop("verification", _verification())
    frames = overrides.pop("frame_ids", (101, 102))
    alignment_frame = overrides.pop("alignment_final_frame", 100)
    bay_id = overrides.pop("bay_id", "bay03")
    slot_node_id = overrides.pop("slot_node_id", "park_slot")
    authorization = overrides.pop("authorization", None)
    if authorization is None and verification is not None:
        authorization = authorize_entry(
            verification, stopped=True, collision_count=0
        )
    return post_alignment_reobservation_reasons(
        verification=verification,
        frame_ids=frames,
        alignment_final_frame=alignment_frame,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        authorization=authorization,
    )


def test_fresh_same_target_reobservation_authorizes_entry():
    assert _reasons() == ()


def test_pre_alignment_frame_is_rejected():
    reasons = _reasons(frame_ids=(100, 101))
    assert any(
        reason.startswith("post_alignment_frame_not_after_alignment")
        for reason in reasons
    )


def test_wrong_target_identity_is_rejected():
    reasons = _reasons(bay_id="bay11")
    assert "post_alignment_target_identity_mismatch" in reasons


def test_missing_frames_and_authorization_fail_closed():
    reasons = _reasons(frame_ids=(), authorization=None, verification=None)
    assert "post_alignment_verification_missing" in reasons
    assert "post_alignment_no_fresh_frame" in reasons
    assert "post_alignment_entry_authorization_missing" in reasons


def test_occupied_verification_cannot_authorize_entry():
    occupied = _verification(stage=AutonomousParkingStage.REJECTED)
    reasons = _reasons(verification=occupied, authorization=None)
    assert any("post_alignment_verification_stage" in reason for reason in reasons)


def test_tracking_preview_measures_executed_obstacle_clearance():
    start = (-4.0, -17.0, -math.pi / 2.0)
    # A point just outside the right side of the straight footprint at start.
    obstacle = (-5.09, -17.0)
    route, _audit = build_bay03_entry_route(
        task_id="cap18-03-08-12",
        actual_pose=start,
        obstacle_points=(obstacle,),
    )
    preview = _tracking_preview(
        route,
        start,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    assert preview["min_obstacle_clearance_m"] is not None
    assert preview["min_obstacle_clearance_m"] < (
        EntryTolerances().obstacle_clearance_m
    )
    candidate = EntryCandidate(
        candidate_id="preview_test",
        family="test",
        status=ENTRY_CANDIDATE_VALIDATED,
        reasons=(),
        execution_supported=True,
        route=route,
        audit={
            "turn": {
                "max_required_steer_deg": 0.0,
                "min_radius_m": 1e9,
            },
            "local_curvature_required_steer_deg": 0.0,
            "planned_max_wall_penetration_m": 0.0,
        },
    )
    reasons = _preview_hard_reasons(
        candidate, preview, EntryTolerances()
    )
    assert any(
        reason.startswith("preview_obstacle_clearance") for reason in reasons
    )

def test_curved_forward_phases_use_shorter_handoffs():
    start = (-4.0, -17.0, -math.pi / 2.0)
    goal = (-3.0, -16.0, -math.pi / 2.0)
    maneuver = next(
        item
        for item in derive_reposition_maneuvers(
            start_pose=start,
            goal_pose=goal,
            max_path_length_m=15.0,
        )
        if item.topology == "FORWARD_S_CURVE" and "REVERSE" in item.gear_sequence
    )
    phases = build_reposition_phases(maneuver)
    forward = [phase for phase in phases if phase.direction == "FORWARD"]
    assert forward
    assert max(phase.length_m for phase in forward) <= 0.61
    assert len(forward) >= 6


def test_reobservation_reads_frames_from_requests_not_view_names():
    """run-03 crashed after TARGET_CONFIRMED because ``views`` are strings."""

    attempts = [
        {
            "views": ["view_a", "view_b"],
            "requests": [
                {
                    "observation_id": "attempt01_01_view_a",
                    "view": "view_a",
                    "frame_id": 79249423,
                    "request_status": "SUCCESS",
                }
            ],
        },
        {
            "views": ["recovery_315"],
            "requests": [
                {
                    "observation_id": "attempt02_01_recovery_315",
                    "view": "recovery_315",
                    "frame_id": 79249473,
                    "request_status": "SUCCESS",
                },
                {
                    "observation_id": "attempt02_02_recovery_311",
                    "view": "recovery_311",
                    "frame_id": 79249498,
                    "request_status": "SUCCESS",
                },
            ],
        },
    ]

    frames, observation_ids = reobservation_frame_evidence(attempts)

    assert frames == (79249423, 79249473, 79249498)
    assert observation_ids == (
        "attempt01_01_view_a",
        "attempt02_01_recovery_315",
        "attempt02_02_recovery_311",
    )


def test_reobservation_ignores_malformed_attempts_and_requests():
    assert reobservation_frame_evidence(
        [
            "not-an-attempt",
            {"views": ["view_a"]},
            {"requests": ["not-a-request"]},
            {"requests": [{"frame_id": None, "observation_id": ""}]},
        ]
    ) == ((), ())


def test_reobservation_handles_mapping_views_and_missing_requests():
    attempts = [
        {
            "views": [{"frame_id": 1, "observation_id": "a"}],
            "requests": [],
        },
        {"views": [], "requests": None},
        {"views": "view_a"},
    ]

    assert reobservation_frame_evidence(attempts) == ((), ())


def test_reobservation_ignores_bool_frames_and_deduplicates():
    attempts = [
        {
            "views": ["view_a", "view_b"],
            "requests": [
                {"observation_id": "a", "frame_id": 10},
                {"observation_id": "b", "frame_id": True},
                {"observation_id": "a", "frame_id": 10},
                {"observation_id": "c", "frame_id": 11},
                {"observation_id": "", "frame_id": 12},
            ],
        }
    ]

    assert reobservation_frame_evidence(attempts) == ((10, 11, 12), ("a", "b", "c"))


def test_reobservation_empty_attempts_fail_closed():
    assert reobservation_frame_evidence([]) == ((), ())
    assert reobservation_frame_evidence(None) == ((), ())
