"""CAP-15-05-06-02: directed active observation of an occluded bay claim.

These tests use the CAP-15-05-06-01B geometry (bay03, bay11 Charger at actor
1840) and the real archived records where available. They assert the safety
semantics, not a desired VACANT outcome.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.occlusion_geometry import OccluderBox
from vln.carla.parking_entities import EgoPose2D, bay_entity
from vln.carla.targeted_observation import (
    MAX_TARGETED_VIEWS,
    build_targeted_observation_link,
    build_targeted_observation_request,
    plan_targeted_observation,
)
from vln.nav.binding_recovery import (
    ACCEPTANCE_ACCEPTED,
    ACCEPTANCE_EXCLUDED,
    EVIDENCE_SOURCE_ACTIVE_OBSERVATION,
    EVIDENCE_SOURCE_NORMAL,
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    IMAGE_QUALITY_PASS,
    OBSERVABILITY_DEGRADED,
    OBSERVABILITY_OBSERVABLE,
    REASON_CRITICAL_REGION_OCCLUDED,
    REASON_TARGETED_CLAIM_MISMATCH,
    REASON_TARGETED_IDENTITY_UNCONFIRMED,
    REASON_TARGETED_INSUFFICIENT_VIEWS,
    REASON_TARGETED_LINK_MISSING,
    REASON_TARGETED_OCCLUDER_MISMATCH,
    REASON_TARGETED_POSE_MISMATCH,
    REASON_UNRESOLVED_OCCUPIED,
    RECOVERY_OCCUPIED,
    RECOVERY_UNKNOWN,
    RECOVERY_VACANT,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_target_occupancy,
)
from vln.carla.parking_verdict import BAY03_ID, PARKING_SLOT_NODE_ID

TS = "2026-11-26T14:33:00+00:00"
EGO = EgoPose2D(-4.200021, -11.70131, -90.000114)
EGO_Z = 5.784849
FLOOR_Z = 5.785045531233032
CLAIM_FRAME = 170549991
CLAIM_POSE = {
    "x": -4.1999,
    "y": -14.0956,
    "z": 7.3934,
    "yaw": -144.9398,
    "pitch": -19.8792,
    "roll": -0.1768,
}
ARCHIVE = (
    Path(__file__).resolve().parents[2]
    / "docs/evidence/cap-15-05-06-01b/run-01/target_binding"
    / "active_observation/occupancy_reassessment.json"
)

CHARGER_METRIC = {
    "actor_id": 1840,
    "role_name": "vln_cap07a_parked_bay11",
    "type_id": "vehicle.dodge.charger",
    "center": [-9.4923, -16.14, 6.5476],
    "half_extents": [2.503, 0.9405, 0.7702],
    "z_min": 5.7684,
    "z_max": 7.3268,
    "distance_m": 5.0,
}


def _charger_box(
    *, actor_id: int = 1840, center=(-9.4923, -16.14, 6.5476), yaw: float = 180.0
) -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=actor_id,
        role_name="vln_cap07a_parked_bay11",
        type_id="vehicle.dodge.charger",
        center=center,
        yaw_deg=yaw,
        half_extents=(2.503, 0.9405, 0.7702),
        distance_m=5.0,
    )


def _evidence(
    evidence_id: str,
    *,
    frame_id: int,
    occupancy: str,
    pose: dict,
    critical: float = 0.02,
    visibility: str = "VISIBLE",
    observability: str = OBSERVABILITY_OBSERVABLE,
    acceptance: str = ACCEPTANCE_ACCEPTED,
    reasons: tuple[str, ...] = (),
    source: str = EVIDENCE_SOURCE_NORMAL,
    link: dict | None = None,
    occluders=(CHARGER_METRIC,),
    identity: str = IDENTITY_CONFIRMED,
) -> TargetOccupancyEvidence:
    return TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame_id,
        timestamp=TS,
        parking_bay_id=BAY03_ID,
        slot_node_id=PARKING_SLOT_NODE_ID,
        label="A",
        viewpoint=evidence_id,
        camera_pose=dict(pose),
        image_ref=f"/tmp/{evidence_id}.png",
        image_sha256=(evidence_id * 8)[:64],
        visibility=visibility,
        occupancy=occupancy,
        supporting_text="A",
        model_text="A",
        quality_score=1.0,
        evidence_source=source,
        evidence_id=evidence_id,
        observed_at=TS,
        identity_status=identity,
        image_quality_status=IMAGE_QUALITY_PASS,
        target_visibility=visibility,
        occupancy_observability=observability,
        acceptance_status=acceptance,
        exclusion_reasons=reasons,
        occlusion_metrics={
            "verified": True,
            "critical_occluded_ratio": critical,
            "occluders": [dict(item) for item in occluders],
        },
        targeted_observation=link,
    )


def _identity(evidence: TargetOccupancyEvidence, status: str = IDENTITY_CONFIRMED):
    return TargetIdentityObservation(
        parking_bay_id=evidence.parking_bay_id,
        slot_node_id=evidence.slot_node_id,
        label=evidence.label,
        frame_id=evidence.frame_id,
        image_sha256=evidence.image_sha256,
        viewpoint=evidence.viewpoint,
        identity_status=status,
        all_corners_in_frame=evidence.target_visibility != "NOT_VISIBLE",
        side="AHEAD",
        bearing_deg=0.0,
        distance_m=0.0,
    )


def _claim(**overrides) -> TargetOccupancyEvidence:
    values = dict(
        evidence_id="normal_03_v1_170549991",
        frame_id=CLAIM_FRAME,
        occupancy="occupied",
        pose=CLAIM_POSE,
        critical=0.3375,
        visibility="PARTIALLY_VISIBLE",
        observability=OBSERVABILITY_DEGRADED,
        acceptance=ACCEPTANCE_EXCLUDED,
        reasons=(REASON_CRITICAL_REGION_OCCLUDED, REASON_UNRESOLVED_OCCUPIED),
    )
    values.update(overrides)
    return _evidence(**values)


def _vacant_normal() -> list[TargetOccupancyEvidence]:
    poses = [
        (-2.2, -14.091, 8.593, -144.923, -24.879),
        (-2.2, -12.694, 7.788, -149.936, -19.894),
        (-1.2, -11.694, 7.785, -144.956, -14.879),
        (-3.2, -14.091, 8.593, -139.938, -21.865),
    ]
    return [
        _evidence(
            f"vac{i}",
            frame_id=170549966 + i,
            occupancy="vacant",
            pose={"x": x, "y": y, "z": z, "yaw": yw, "pitch": pt, "roll": 0.0},
        )
        for i, (x, y, z, yw, pt) in enumerate(poses)
    ]


def _base() -> tuple[list[TargetOccupancyEvidence], dict]:
    claim = _claim()
    items = [claim, *_vacant_normal()]
    assessment = assess_target_occupancy(
        items,
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        identity_observations=[_identity(item) for item in items],
        current_frame=CLAIM_FRAME,
        min_views=2,
    )
    assert assessment.unresolved_occupied_ids == (claim.evidence_id,)
    return items, assessment.to_metadata()


def _request_and_plan(items, assessment, *, occluders=(None,)):
    entity = bay_entity(BAY03_ID)
    request = build_targeted_observation_request(
        assessment,
        items,
        entity=entity,
        floor_z_m=FLOOR_Z,
        max_views=MAX_TARGETED_VIEWS,
    )
    assert request is not None
    boxes = (_charger_box(),) if occluders == (None,) else tuple(occluders)
    plan = plan_targeted_observation(
        request,
        ego=EGO,
        entity=entity,
        ego_z=EGO_Z,
        floor_z=FLOOR_Z,
        width=1280,
        height=720,
        occluders=boxes,
        max_views=MAX_TARGETED_VIEWS,
    )
    return request, plan


def _targeted(
    request,
    plan,
    index: int,
    frame_id: int,
    *,
    occupancy: str = "vacant",
    critical: float = 0.0,
    visibility: str = "VISIBLE",
    observability: str = OBSERVABILITY_OBSERVABLE,
    acceptance: str = ACCEPTANCE_ACCEPTED,
    reasons: tuple[str, ...] = (),
    source: str = EVIDENCE_SOURCE_ACTIVE_OBSERVATION,
    pose_override: dict | None = None,
    drop_link: bool = False,
    link_overrides: dict | None = None,
) -> TargetOccupancyEvidence:
    view = plan.selected_views[index]
    pose = _pose_of(view)
    if pose_override:
        pose.update(pose_override)
    link = None
    if not drop_link:
        link = build_targeted_observation_link(
            request,
            plan,
            view,
            actual_frame_id=frame_id,
            actual_camera_pose=pose,
        )
        if link_overrides:
            link.update(link_overrides)
    return _evidence(
        f"targeted_{index}_{frame_id}",
        frame_id=frame_id,
        occupancy=occupancy,
        pose=pose,
        critical=critical,
        visibility=visibility,
        observability=observability,
        acceptance=acceptance,
        reasons=reasons,
        source=source,
        link=link,
    )


def _pose_of(view) -> dict:
    return {
        "x": round(view.camera_pose.x, 4),
        "y": round(view.camera_pose.y, 4),
        "z": round(view.camera_pose.z, 4),
        "yaw": round(view.camera_pose.yaw_deg, 4),
        "pitch": round(view.camera_pose.pitch_deg, 4),
        "roll": round(view.camera_pose.roll_deg, 4),
    }


def _assess(items, current_frame):
    identities = [_identity(item) for item in items]
    return assess_target_occupancy(
        list(items),
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        identity_observations=identities,
        current_frame=current_frame,
        min_views=2,
        max_frame_age=300,
    )


# 1. The archived 06-01B unresolved occupied view is identified.
def test_identifies_archived_unresolved_occupied_claim():
    if not ARCHIVE.exists():
        pytest.skip("CAP-15-05-06-01B archive is not present")
    data = json.loads(ARCHIVE.read_text(encoding="utf-8"))
    items = [
        TargetOccupancyEvidence(
            **{
                key: entry[key]
                for key in (
                    "observation_id",
                    "frame_id",
                    "timestamp",
                    "parking_bay_id",
                    "slot_node_id",
                    "label",
                    "viewpoint",
                    "camera_pose",
                    "image_ref",
                    "image_sha256",
                    "visibility",
                    "occupancy",
                    "supporting_text",
                    "model_text",
                    "quality_score",
                    "evidence_source",
                    "evidence_id",
                    "observed_at",
                    "identity_status",
                    "image_quality_status",
                    "target_visibility",
                    "occupancy_observability",
                    "acceptance_status",
                    "exclusion_reasons",
                    "occlusion_metrics",
                )
                if key in entry
            }
        )
        for entry in data["evidence"]
    ]
    request = build_targeted_observation_request(
        data,
        items,
        entity=bay_entity(BAY03_ID),
        floor_z_m=FLOOR_Z,
    )
    assert request is not None
    assert request.claim.evidence_id == "normal_03_v1_170549991"
    assert request.claim.frame_id == CLAIM_FRAME
    assert request.claim.critical_occluded_ratio == pytest.approx(0.3375)
    assert request.required_critical_occluded_ratio_max == pytest.approx(0.10)
    assert MAX_TARGETED_VIEWS == 3
    assert request.max_views <= 3


# 2. The bay11 Charger is identified as the occluder source.
def test_identifies_bay11_charger_as_occluder():
    items, assessment = _base()
    request = build_targeted_observation_request(
        assessment, items, entity=bay_entity(BAY03_ID), floor_z_m=FLOOR_Z
    )
    assert request is not None
    actors = [item.actor_id for item in request.claim.occluders]
    assert actors == [1840]
    assert request.claim.occluders[0].role_name == "vln_cap07a_parked_bay11"
    assert request.claim.occluders[0].type_id == "vehicle.dodge.charger"

    # The planner refuses to claim a geometric proof when the live measured
    # cuboid for that actor is unavailable.
    plan = plan_targeted_observation(
        request,
        ego=EGO,
        entity=bay_entity(BAY03_ID),
        ego_z=EGO_Z,
        floor_z=FLOOR_Z,
        width=1280,
        height=720,
        occluders=(),
    )
    assert plan.ready is False
    assert plan.planning["not_ready_reason"] == "OCCLUDER_GEOMETRY_UNAVAILABLE"


def _in_intervals(bearing: float, intervals) -> bool:
    for start, end in intervals:
        if start <= end:
            if start <= bearing <= end:
                return True
        elif bearing >= start or bearing <= end:
            return True
    return False


# 3. Candidate directions follow measured geometry and line of sight.
def test_candidates_are_geometry_and_los_driven_not_fixed_angles():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    assert plan.ready is True
    assert 1 <= len(plan.selected_views) <= MAX_TARGETED_VIEWS

    region = bay_entity(BAY03_ID).center
    forbidden = plan.planning["avoidance"]["forbidden_bearing_intervals_deg"]
    for view in plan.selected_views:
        pose = view.camera_pose
        world_bearing = math.degrees(
            math.atan2(region[1] - pose.y, region[0] - pose.x)
        )
        assert not _in_intervals(world_bearing % 360.0, forbidden)
        # The camera yaw is the geometric bearing from the composed camera
        # position to the region, not a value copied from a fixed table.
        yaw_gap = (pose.yaw_deg - world_bearing + 180.0) % 360.0 - 180.0
        assert abs(yaw_gap) < 0.01
        assert view.evaluation.critical_occluded_ratio <= 0.10
        assert view.target_volume_in_frame is True
        assert view.occluder_projected_overlap == 0.0
    # The same search rejects occluded candidates: eligibility comes from the
    # measured ray tests, never from an assumed angle.
    assert any(not item.eligible for item in plan.evaluated_candidates)
    assert any(
        "critical_region_occluded" in item.reasons
        for item in plan.evaluated_candidates
    )


def test_occluder_geometry_changes_the_forbidden_sector():
    items, assessment = _base()
    _, baseline = _request_and_plan(items, assessment)
    mirrored = _charger_box(center=(-9.4923, -26.14, 6.5476), yaw=0.0)
    mirrored_metric = {
        **CHARGER_METRIC,
        "center": [-9.4923, -26.14, 6.5476],
    }
    mirrored_items = [
        _claim(occluders=(mirrored_metric,)),
        *_vacant_normal(),
    ]
    request_b = build_targeted_observation_request(
        {"unresolved_occupied_ids": ["normal_03_v1_170549991"]},
        mirrored_items,
        entity=bay_entity(BAY03_ID),
        floor_z_m=FLOOR_Z,
    )
    assert request_b is not None
    plan_b = plan_targeted_observation(
        request_b,
        ego=EGO,
        entity=bay_entity(BAY03_ID),
        ego_z=EGO_Z,
        floor_z=FLOOR_Z,
        width=1280,
        height=720,
        occluders=(mirrored,),
    )
    assert plan_b.ready is True
    baseline_sector = baseline.planning["avoidance"][
        "forbidden_bearing_intervals_deg"
    ]
    mirrored_sector = plan_b.planning["avoidance"][
        "forbidden_bearing_intervals_deg"
    ]
    assert baseline_sector != mirrored_sector
    baseline_poses = {_pose_of(view)["x"] for view in baseline.selected_views}
    mirrored_poses = {_pose_of(view)["x"] for view in plan_b.selected_views}
    assert baseline_poses != mirrored_poses


# 4. New views are genuinely new frames at different camera transforms.
def test_new_views_have_new_frames_and_different_transforms():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    first = _targeted(request, plan, 0, CLAIM_FRAME + 209)
    assert first.frame_id > CLAIM_FRAME
    assert first.camera_pose["x"] != CLAIM_POSE["x"] or (
        first.camera_pose["y"] != CLAIM_POSE["y"]
    )
    assert first.image_sha256 != items[0].image_sha256
    link = first.targeted_observation
    assert link["actual_frame_id"] == first.frame_id
    assert link["claim_frame_id"] == CLAIM_FRAME
    assert link["actual_camera_pose"] == first.camera_pose
    assert link["planned_camera_pose"] != dict(CLAIM_POSE)


# 5. The new image is linked to the original claim and plan.
def test_targeted_evidence_resolves_claim_and_keeps_old_record():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *new], CLAIM_FRAME + 210)
    assert result.occupancy == RECOVERY_VACANT
    assert result.sufficient is True
    assert result.resolved_occupied_claim_ids == (items[0].evidence_id,)
    resolution = dict(result.claim_resolutions[0])
    assert resolution["claim_evidence_id"] == items[0].evidence_id
    assert set(resolution["resolving_evidence_ids"]) == {
        item.evidence_id for item in new
    }
    assert resolution["plan_id"] == plan.plan_id
    # The original claim is still present, still EXCLUDED, with its reason and
    # an explicit resolution note; it was not deleted or re-labelled VACANT.
    claim_out = next(
        item for item in result.evidence if item.evidence_id == items[0].evidence_id
    )
    assert claim_out.occupancy == "occupied"
    assert claim_out.acceptance_status == ACCEPTANCE_EXCLUDED
    assert REASON_UNRESOLVED_OCCUPIED in claim_out.exclusion_reasons
    excluded = next(
        entry
        for entry in result.excluded
        if entry["evidence_id"] == items[0].evidence_id
    )
    assert excluded["resolution"]["resolving_evidence_ids"]


# 6. A truly VACANT directed observation lets the existing fusion decide.
def test_two_independent_vacant_targeted_views_allow_vacant():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *new], CLAIM_FRAME + 210)
    assert result.decision_code == "VACANT_SUFFICIENT"
    assert result.cross_view_conflict is False
    assert result.cross_stage_conflict is False


def test_one_targeted_vacant_view_is_not_enough():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    result = _assess(
        [*items, _targeted(request, plan, 0, CLAIM_FRAME + 209)],
        CLAIM_FRAME + 209,
    )
    assert result.occupancy == RECOVERY_UNKNOWN
    assert result.decision_code == "UNRESOLVED_OCCUPIED_SIGNAL"
    assert result.resolved_occupied_claim_ids == ()
    assert any(
        REASON_TARGETED_INSUFFICIENT_VIEWS in check["reason_codes"]
        for check in result.targeted_resolution_checks
    )


# 7. A directed OCCUPIED answer still blocks.
def test_targeted_occupied_evidence_still_blocks():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209, occupancy="occupied"),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *new], CLAIM_FRAME + 210)
    assert result.occupancy in {RECOVERY_OCCUPIED, RECOVERY_UNKNOWN}
    assert result.occupancy != RECOVERY_VACANT
    assert result.resolved_occupied_claim_ids == ()
    assert items[0].evidence_id in result.unresolved_occupied_ids


def test_targeted_unknown_or_still_occluded_keeps_claim_blocking():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    unknown = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209, occupancy="unknown"),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *unknown], CLAIM_FRAME + 210)
    assert result.occupancy == RECOVERY_UNKNOWN
    assert result.resolved_occupied_claim_ids == ()
    assert items[0].evidence_id in result.unresolved_occupied_ids

    still_occluded = [
        _targeted(
            request,
            plan,
            0,
            CLAIM_FRAME + 211,
            critical=0.30,
            visibility="PARTIALLY_VISIBLE",
            observability=OBSERVABILITY_DEGRADED,
            acceptance=ACCEPTANCE_EXCLUDED,
            reasons=(REASON_CRITICAL_REGION_OCCLUDED,),
        ),
        _targeted(request, plan, 1, CLAIM_FRAME + 212),
    ]
    result = _assess([*items, *still_occluded], CLAIM_FRAME + 212)
    assert result.resolved_occupied_claim_ids == ()
    assert items[0].evidence_id in result.unresolved_occupied_ids


# 9. Missing or inconsistent provenance cannot lift the block.
def test_missing_provenance_cannot_resolve():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209, drop_link=True),
        _targeted(request, plan, 1, CLAIM_FRAME + 210, drop_link=True),
    ]
    result = _assess([*items, *new], CLAIM_FRAME + 210)
    assert result.resolved_occupied_claim_ids == ()
    assert items[0].evidence_id in result.unresolved_occupied_ids
    assert any(
        REASON_TARGETED_LINK_MISSING in check["reason_codes"]
        for check in result.targeted_resolution_checks
    )


def test_pose_mismatch_cannot_resolve():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(
            request,
            plan,
            0,
            CLAIM_FRAME + 209,
            pose_override={"x": -1.0},
        ),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *new], CLAIM_FRAME + 210)
    assert result.resolved_occupied_claim_ids == ()
    assert any(
        REASON_TARGETED_POSE_MISMATCH in check["reason_codes"]
        for check in result.targeted_resolution_checks
    )


def test_occluder_or_claim_provenance_mismatch_cannot_resolve():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    occluder_bad = [
        _targeted(
            request,
            plan,
            0,
            CLAIM_FRAME + 209,
            link_overrides={"occluder_actor_ids": []},
        ),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *occluder_bad], CLAIM_FRAME + 210)
    assert result.resolved_occupied_claim_ids == ()
    assert any(
        REASON_TARGETED_OCCLUDER_MISMATCH in check["reason_codes"]
        for check in result.targeted_resolution_checks
    )

    claim_bad = [
        _targeted(
            request,
            plan,
            0,
            CLAIM_FRAME + 211,
            link_overrides={"claim_frame_id": 1},
        ),
        _targeted(request, plan, 1, CLAIM_FRAME + 212),
    ]
    result = _assess([*items, *claim_bad], CLAIM_FRAME + 212)
    assert result.resolved_occupied_claim_ids == ()
    assert any(
        REASON_TARGETED_CLAIM_MISMATCH in check["reason_codes"]
        for check in result.targeted_resolution_checks
    )


def test_identity_mismatch_cannot_resolve():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    identities = []
    for item in items:
        identities.append(_identity(item))
    for item in new:
        identities.append(_identity(item, status=IDENTITY_UNKNOWN))
    result = assess_target_occupancy(
        [*items, *new],
        target_bay_id=BAY03_ID,
        target_slot_node_id=PARKING_SLOT_NODE_ID,
        identity_observations=identities,
        current_frame=CLAIM_FRAME + 210,
        min_views=2,
    )
    assert result.resolved_occupied_claim_ids == ()
    assert result.occupancy != RECOVERY_VACANT
    assert any(
        REASON_TARGETED_IDENTITY_UNCONFIRMED in check["reason_codes"]
        for check in result.targeted_resolution_checks
    )


def test_stale_evidence_cannot_resolve():
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    new = [
        _targeted(request, plan, 0, CLAIM_FRAME + 209),
        _targeted(request, plan, 1, CLAIM_FRAME + 210),
    ]
    result = _assess([*items, *new], CLAIM_FRAME + 900)
    assert result.resolved_occupied_claim_ids == ()
    assert result.occupancy != RECOVERY_VACANT
    assert result.sufficient is False


def test_non_occlusion_claim_is_not_targeted():
    unknown_identity_claim = _evidence(
        "unresolved_identity",
        frame_id=CLAIM_FRAME,
        occupancy="occupied",
        pose=CLAIM_POSE,
        critical=0.0,
        visibility="VISIBLE",
        acceptance=ACCEPTANCE_EXCLUDED,
        reasons=(REASON_UNRESOLVED_OCCUPIED,),
        identity=IDENTITY_UNKNOWN,
    )
    items = [unknown_identity_claim, *_vacant_normal()]
    request = build_targeted_observation_request(
        {"unresolved_occupied_ids": ["unresolved_identity"]},
        items,
        entity=bay_entity(BAY03_ID),
        floor_z_m=FLOOR_Z,
    )
    assert request is None


# 10. The directed planner itself cannot create a session, skill or motion.
def test_planner_has_no_motion_or_session_side_effects():
    import vln.carla.targeted_observation as module

    source = Path(module.__file__).read_text(encoding="utf-8")
    for forbidden in (
        "import carla",
        "spawn_actor",
        "apply_control",
        "HostClient",
        "parking_completed",
        "run_state",
    ):
        assert forbidden not in source
    items, assessment = _base()
    request, plan = _request_and_plan(items, assessment)
    assert plan.to_dict()["ready"] is True
    assert not hasattr(plan, "session")
    assert plan.planning["candidate_count"] > 0


def test_unreachable_view_records_ego_motion_requirement_without_motion():
    items, assessment = _base()
    entity = bay_entity(BAY03_ID)
    request = build_targeted_observation_request(
        assessment, items, entity=entity, floor_z_m=FLOOR_Z
    )
    assert request is not None
    far_ego = EgoPose2D(20.0, 20.0, -90.0)
    plan = plan_targeted_observation(
        request,
        ego=far_ego,
        entity=entity,
        ego_z=EGO_Z,
        floor_z=FLOOR_Z,
        width=1280,
        height=720,
        occluders=(_charger_box(),),
    )
    assert plan.ready is False
    motion = plan.planning["ego_motion"]
    assert motion["policy"] == "CAMERA_ONLY_NO_VEHICLE_MOTION"
    assert motion["requires_ego_motion"] is True
    assert motion["kernel_authorization_required"] is True
    assert motion["unreachable_observation_positions"]
    assert plan.planning["not_ready_reason"] == "NO_ELIGIBLE_VIEW"