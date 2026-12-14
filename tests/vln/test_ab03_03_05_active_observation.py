"""AB-03-03-05: conflict-driven active observation tests (offline)."""

from __future__ import annotations

import pytest

from vln.carla.active_observation import (
    build_conflict_reobserve_request,
    frames_are_independent,
    plan_active_observation,
    region_from_bay,
)
from vln.carla.parking_entities import EgoPose2D, bay_entity
from vln.carla.parking_verdict import BAY03_ID, PARKING_SLOT_NODE_ID
from vln.nav.binding_recovery import (
    ACCEPTANCE_ACCEPTED,
    ACCEPTANCE_EXCLUDED,
    EVIDENCE_SOURCE_RECOVERY,
    IDENTITY_CONFIRMED,
    IMAGE_QUALITY_PASS,
    OBSERVABILITY_OBSERVABLE,
    VISIBILITY_PARTIALLY_VISIBLE,
    VISIBILITY_VISIBLE,
    RECOVERY_VACANT,
    RECOVERY_OCCUPIED,
    TargetOccupancyEvidence,
    assess_target_occupancy,
)

TS = "2026-01-01T00:00:00+00:00"


def _evidence(
    evidence_id: str,
    *,
    frame_id: int,
    occupancy: str,
    visibility: str = VISIBILITY_VISIBLE,
    critical: float = 0.0,
    acceptance: str = ACCEPTANCE_ACCEPTED,
    observability: str = OBSERVABILITY_OBSERVABLE,
    pose=None,
) -> TargetOccupancyEvidence:
    return TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame_id,
        timestamp=TS,
        parking_bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        label="A",
        viewpoint=evidence_id,
        camera_pose=pose
        or {"x": -2.2, "y": -14.1, "z": 8.6, "yaw": -145.0, "pitch": -25.0, "roll": 0.0},
        image_ref=f"/tmp/{evidence_id}.png",
        image_sha256=(evidence_id * 64)[:64],
        visibility=visibility,
        occupancy=occupancy,
        supporting_text="A",
        model_text="A",
        quality_score=1.0,
        evidence_source=EVIDENCE_SOURCE_RECOVERY,
        evidence_id=evidence_id,
        observed_at=TS,
        identity_status=IDENTITY_CONFIRMED,
        image_quality_status=IMAGE_QUALITY_PASS,
        target_visibility=visibility,
        occupancy_observability=observability,
        acceptance_status=acceptance,
        exclusion_reasons=(),
        occlusion_metrics={
            "verified": True,
            "critical_occluded_ratio": critical,
            "occluders": [
                {
                    "actor_id": 1604,
                    "role_name": "vln_cap07a_parked_bay11",
                    "center": [-9.4923, -16.14, 6.5476],
                }
            ],
        },
    )


def _conflict_assessment():
    occupied = _evidence(
        "occupied",
        frame_id=100,
        occupancy="occupied",
        visibility=VISIBILITY_PARTIALLY_VISIBLE,
        critical=0.3375,
        observability="DEGRADED",
    )
    vacant = _evidence("vacant", frame_id=101, occupancy="vacant", critical=0.02)
    assessment = assess_target_occupancy(
        [occupied, vacant],
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        current_frame=101,
        min_views=2,
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.cross_view_conflict is True
    return assessment, [occupied, vacant]


def test_conflict_builds_a_region_scoped_request():
    assessment, evidence = _conflict_assessment()
    entity = bay_entity(BAY03_ID)
    request = build_conflict_reobserve_request(
        assessment.to_metadata(),
        evidence,
        entity=entity,
        floor_z_m=5.78,
        min_new_views=2,
    )
    assert request is not None
    assert "OCCUPANCY_CONFLICT" in request.reason_codes
    assert set(request.conflict_evidence_ids) == {"occupied", "vacant"}
    assert request.evidence_states == {"occupied": "OCCUPIED", "vacant": "VACANT"}
    occupied_detail = request.evidence_details["occupied"]
    assert occupied_detail["target_visibility"] == VISIBILITY_PARTIALLY_VISIBLE
    assert occupied_detail["critical_occluded_ratio"] == pytest.approx(0.3375)
    assert occupied_detail["acceptance_status"] == ACCEPTANCE_ACCEPTED
    assert occupied_detail["frame_id"] == 100
    assert request.region.bay_id == BAY03_ID
    assert request.region.polygon == entity.polygon
    assert request.required_observation_coverage[
        "max_critical_occluded_ratio"
    ] == pytest.approx(0.10)
    assert request.required_observation_coverage[
        "may_not_use_majority_to_remove_conflict"
    ] is True
    assert request.prior_frame_ids == (100, 101)
    assert any(item["actor_id"] == 1604 for item in request.occluders)


def test_unknown_evidence_builds_a_request_without_conflict():
    unknown = _evidence(
        "unknown", frame_id=200, occupancy="unknown", visibility=VISIBILITY_VISIBLE
    )
    assessment = assess_target_occupancy(
        [unknown],
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        current_frame=200,
        min_views=2,
    )
    assert assessment.occupancy != RECOVERY_VACANT
    request = build_conflict_reobserve_request(
        assessment.to_metadata(),
        [unknown],
        entity=bay_entity(BAY03_ID),
        floor_z_m=5.78,
    )
    assert request is not None
    assert "OCCUPANCY_UNKNOWN" in request.reason_codes or any(
        "UNKNOWN" in code for code in request.reason_codes
    )
    assert request.conflict_evidence_ids == ("unknown",)


def test_scene_driven_selection_chooses_new_eligible_poses():
    _, evidence = _conflict_assessment()
    request = build_conflict_reobserve_request(
        _conflict_assessment()[0].to_metadata(),
        evidence,
        entity=bay_entity(BAY03_ID),
        floor_z_m=5.78,
    )
    entity = bay_entity(BAY03_ID)
    ego = EgoPose2D(-4.2, -11.7, -90.0)
    plan = plan_active_observation(
        request,
        ego=ego,
        entity=entity,
        ego_z=6.7,
        floor_z=5.78,
        width=1280,
        height=720,
        occluders=(),
        max_views=2,
    )
    assert plan.ready is True
    assert 1 <= len(plan.selected_views) <= 2
    prior = {
        (item["x"], item["y"], item["z"])
        for item in request.source_camera_poses
    }
    for view in plan.selected_views:
        assert view.eligible is True
        assert (
            view.critical_occluded_ratio
            <= request.region.required_critical_occluded_ratio_max
        )
        pose = view.camera_pose
        assert (pose.x, pose.y, pose.z) not in prior
    # Rejected candidates keep their machine-readable reasons.
    assert any(not item.eligible for item in plan.evaluated_candidates)


def test_new_frame_must_not_reuse_a_prior_frame():
    ok, reason = frames_are_independent(300, (100, 101))
    assert ok is True and reason == "NEW_FRAME"
    ok, reason = frames_are_independent(101, (100, 101))
    assert ok is False and reason == "DUPLICATE_FRAME_ID"
    ok, reason = frames_are_independent(-1, ())
    assert ok is False and reason == "INVALID_FRAME_ID"


def test_new_vacant_evidence_cannot_overwrite_accepted_occupied():
    occupied = _evidence(
        "occupied",
        frame_id=100,
        occupancy="occupied",
        visibility=VISIBILITY_PARTIALLY_VISIBLE,
        critical=0.3375,
        observability="DEGRADED",
    )
    new_vacant = _evidence(
        "new_vacant", frame_id=300, occupancy="vacant", critical=0.0
    )
    assessment = assess_target_occupancy(
        [occupied, new_vacant],
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        current_frame=300,
        min_views=2,
    )
    assert assessment.occupancy == RECOVERY_OCCUPIED
    assert assessment.cross_view_conflict is True
    assert "occupied" in assessment.occupied_evidence_ids


def test_occluded_new_vacant_view_is_not_accepted():
    occluded_vacant = _evidence(
        "occluded_vacant",
        frame_id=400,
        occupancy="vacant",
        visibility=VISIBILITY_PARTIALLY_VISIBLE,
        critical=0.30,
        acceptance=ACCEPTANCE_EXCLUDED,
        observability="DEGRADED",
    )
    assessment = assess_target_occupancy(
        [occluded_vacant],
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        current_frame=400,
        min_views=2,
    )
    assert assessment.occupancy != RECOVERY_VACANT
    assert getattr(assessment, "vacant_evidence_ids") == ()