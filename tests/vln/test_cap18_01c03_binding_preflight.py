"""CAP-18.01C-03: pre-Session LOS preflight and evidence diagnostics.

The geometric fixtures are the real CAP-18.01B bay-03 observations:

* w6: ``v_high`` 0.260417 ... ``v1`` 0.5125 critical occlusion;
* w4: ``v_high`` 0.575 ... ``v_left2`` 0.684375;
* yaw100: ``v_left2`` 0.240625;
* yaw90: ``v_high_oblique`` 0.015625 and ``v_high_recovery`` 0.025.

The production evaluator is called directly; no simplified preflight is
substituted.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

from vln.carla.binding_preflight import (
    PREFLIGHT_BLOCKED,
    PREFLIGHT_OCCLUDED,
    PREFLIGHT_PASS,
    PREFLIGHT_PENDING_EVIDENCE,
    PREFLIGHT_UNKNOWN,
    PREFLIGHT_VISIBLE,
    REASON_PREFLIGHT_OCCLUDER_GEOMETRY_STALE,
    REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN,
    REASON_PREFLIGHT_TARGET_MISMATCH,
    preflight_binding_views,
)
from vln.carla.occlusion_geometry import OccluderBox
from vln.carla.parking_entities import EgoPose2D
from vln.carla.target_view_selection import CameraCandidate
from vln.nav.binding_recovery import (
    ACCEPTANCE_EXCLUDED,
    CRITICAL_OCCLUSION_EXCLUDE_RATIO,
    EVIDENCE_SOURCE_NORMAL,
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    RECOVERY_UNKNOWN,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_evidence_acceptance,
    assess_target_occupancy,
    assessment_diagnostics,
)
from vln.nav.image_quality import (
    IMAGE_QUALITY_FAIL,
    IMAGE_QUALITY_PASS,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"

FLOOR_Z = 5.78
WIDTH = 1280
HEIGHT = 720
TARGET_BAY = "bay03"
TARGET_SLOT = "park_slot"

# Production live-Binding view table plus the recovery table.
NORMAL_VIEWS = (
    ("v_high", (2.4, 0.0, 2.8), -25.0, -55.0, 100.0),
    ("v_high_oblique", (2.4, 2.0, 2.8), -25.0, -55.0, 100.0),
    ("v1", (2.4, 0.0, 1.6), -20.0, -55.0, 110.0),
    ("v_left", (1.0, 2.0, 2.0), -20.0, -60.0, 110.0),
    ("v_left2", (0.0, 3.0, 2.0), -15.0, -55.0, 100.0),
)
RECOVERY_VIEWS = (
    ("v1_volume", (2.4, 0.0, 1.6), -20.0, -55.0, 110.0),
    ("v_high_recovery", (2.4, 1.0, 2.8), -22.0, -50.0, 110.0),
    ("left_volume", (1.0, 2.0, 2.0), -20.0, -60.0, 110.0),
)

# Real scenario/ego poses for the CAP-18.01B runs.
W6_EGO = (EgoPose2D(-5.0997, -9.9013, -75.0), 5.7848)
W4_EGO = (EgoPose2D(-7.6, -7.6, -35.0), 5.78)
YAW90_EGO = (EgoPose2D(-4.1999, -11.6913, -90.0), 5.7933)
YAW100_EGO = (EgoPose2D(-4.208, -11.6967, -100.0), 5.8046)


def _parked_bay11_box() -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=373,
        role_name="vln_cap07a_parked_bay11",
        type_id="vehicle.dodge.charger",
        center=(-9.4923, -16.14, FLOOR_Z + 0.7676),
        yaw_deg=180.0,
        half_extents=(2.503, 0.9405, 0.7702),
        distance_m=5.0,
    )


def _candidates():
    return tuple(
        CameraCandidate(name, offset, pitch, yaw, fov)
        for name, offset, pitch, yaw, fov in (*NORMAL_VIEWS, *RECOVERY_VIEWS)
    )


def _preflight(ego_case, *, candidates=None, boxes=None, **kwargs):
    ego, ego_z = ego_case
    kwargs.setdefault("scene_frame_id", 100)
    kwargs.setdefault("occluder_frame_id", 100)
    return preflight_binding_views(
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        ego=ego,
        ego_z=ego_z,
        floor_z=FLOOR_Z,
        candidates=candidates or _candidates(),
        occluders=(
            (_parked_bay11_box(),) if boxes is None else tuple(boxes)
        ),
        width=WIDTH,
        height=HEIGHT,
        **kwargs,
    )


def _assessment_of(result, name):
    return next(item for item in result.assessments if item.name == name)


# ---------------------------------------------------------------------------
# Real CAP-18.01B geometry
# ---------------------------------------------------------------------------


def test_w6_high_occlusion_candidates_are_blocked_before_a_session():
    result = _preflight(W6_EGO)

    assert result.status == PREFLIGHT_BLOCKED
    assert result.selected_view_names == ()
    assert "PREFLIGHT_ALL_CANDIDATES_OCCLUDED" in result.reason_codes
    high = _assessment_of(result, "v_high")
    oblique = _assessment_of(result, "v_high_oblique")
    v1 = _assessment_of(result, "v1")
    assert high.status == PREFLIGHT_OCCLUDED
    assert high.critical_occluded_ratio == pytest.approx(0.260417, abs=1e-6)
    assert oblique.critical_occluded_ratio == pytest.approx(0.228125, abs=1e-6)
    assert v1.critical_occluded_ratio == pytest.approx(0.5125, abs=1e-6)
    assert "critical_region_occluded" in high.reasons


def test_w4_high_occlusion_candidates_are_blocked():
    result = _preflight(W4_EGO)

    assert result.status == PREFLIGHT_BLOCKED
    assert result.selected_view_names == ()
    high = _assessment_of(result, "v_high")
    left2 = _assessment_of(result, "v_left2")
    assert high.critical_occluded_ratio == pytest.approx(0.575, abs=1e-6)
    assert left2.critical_occluded_ratio == pytest.approx(0.684375, abs=1e-6)
    assert high.status == left2.status == PREFLIGHT_OCCLUDED


def test_yaw100_high_occlusion_leaves_no_eligible_view():
    result = _preflight(YAW100_EGO)

    assert result.status == PREFLIGHT_BLOCKED
    assert result.selected_view_names == ()
    left2 = _assessment_of(result, "v_left2")
    assert left2.critical_occluded_ratio == pytest.approx(0.240625, abs=1e-6)
    assert left2.critical_occluded_ratio >= CRITICAL_OCCLUSION_EXCLUDE_RATIO
    assert left2.status in (PREFLIGHT_OCCLUDED, "PREFLIGHT_UNUSABLE")


def test_yaw90_low_occlusion_views_are_retained():
    result = _preflight(YAW90_EGO)

    assert result.status == PREFLIGHT_PASS
    assert result.selected_view_names == (
        "v_high_oblique",
        "v_high_recovery",
    )
    low = _assessment_of(result, "v_high_oblique")
    recovery = _assessment_of(result, "v_high_recovery")
    assert low.status == PREFLIGHT_VISIBLE
    assert low.critical_occluded_ratio == pytest.approx(0.015625, abs=1e-6)
    assert recovery.status == PREFLIGHT_VISIBLE
    assert recovery.critical_occluded_ratio == pytest.approx(0.025, abs=1e-6)

    # Preflight only selects views to try. It is not an occupancy verdict.
    assert result.occupancy_verdict is None
    assert result.claims_occupancy is False
    metadata = result.to_metadata()
    assert metadata["occupancy_verdict"] is None
    assert metadata["claims_occupancy"] is False
    assert metadata["authority"].startswith("geometric observation-eligibility")


def test_critical_occlusion_26_percent_is_excluded():
    result = _preflight(W6_EGO, candidates=(_candidate("v_high"),))
    assessment = result.assessments[0]
    assert assessment.critical_occluded_ratio == pytest.approx(
        0.260417, abs=1e-6
    )
    assert assessment.status == PREFLIGHT_OCCLUDED
    assert result.status == PREFLIGHT_BLOCKED


def _candidate(name):
    spec = next(item for item in (*NORMAL_VIEWS, *RECOVERY_VIEWS) if item[0] == name)
    return CameraCandidate(spec[0], spec[1], spec[2], spec[3], spec[4])


def test_critical_occlusion_nine_percent_enters_validation_without_vacant():
    # A measured small cuboid produces 0.090625 critical occlusion. It is
    # below the unchanged production 0.10 gate, so the view may be attempted;
    # the preflight still has no occupancy verdict.
    small_box = OccluderBox.from_pose(
        actor_id=901,
        role_name="synthetic_partial_occluder",
        type_id="vehicle.test",
        center=(-9.4923 + 1.0, -16.14, FLOOR_Z + 0.7),
        yaw_deg=180.0,
        half_extents=(1.1, 0.7, 0.7),
        distance_m=5.0,
    )
    result = _preflight(
        W6_EGO,
        candidates=(_candidate("v_high"),),
        boxes=(small_box,),
    )
    assessment = result.assessments[0]
    assert assessment.critical_occluded_ratio == pytest.approx(
        0.090625, abs=1e-6
    )
    assert assessment.critical_occluded_ratio < (
        CRITICAL_OCCLUSION_EXCLUDE_RATIO
    )
    assert assessment.status == PREFLIGHT_VISIBLE
    assert result.status == PREFLIGHT_PASS
    assert result.occupancy_verdict is None
    assert result.claims_occupancy is False


def test_unknown_or_missing_occluder_geometry_is_fail_closed():
    unknown = _preflight(W6_EGO, occluder_unknown=True)
    assert unknown.status == PREFLIGHT_PENDING_EVIDENCE
    assert unknown.selected_view_names == ()
    assert REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN in unknown.reason_codes
    assert all(item.status == PREFLIGHT_UNKNOWN for item in unknown.assessments)

    stale = _preflight(W6_EGO, occluder_frame_id=101)
    assert stale.status == PREFLIGHT_PENDING_EVIDENCE
    assert stale.selected_view_names == ()
    assert REASON_PREFLIGHT_OCCLUDER_GEOMETRY_STALE in stale.reason_codes

    unverified = _preflight(W6_EGO, occluder_frame_id=None)
    assert unverified.status == PREFLIGHT_PENDING_EVIDENCE
    assert unverified.selected_view_names == ()
    assert REASON_PREFLIGHT_OCCLUDER_GEOMETRY_UNKNOWN in unverified.reason_codes


def test_target_identity_mismatch_is_rejected():
    ego, ego_z = W6_EGO
    result = preflight_binding_views(
        target_bay_id=TARGET_BAY,
        target_slot_node_id="bay11_slot",
        ego=ego,
        ego_z=ego_z,
        floor_z=FLOOR_Z,
        candidates=_candidates(),
        occluders=(_parked_bay11_box(),),
        width=WIDTH,
        height=HEIGHT,
        scene_frame_id=100,
        occluder_frame_id=100,
    )
    assert result.status == PREFLIGHT_BLOCKED
    assert result.selected_view_names == ()
    assert REASON_PREFLIGHT_TARGET_MISMATCH in result.reason_codes


def test_production_threshold_remains_ten_percent():
    assert CRITICAL_OCCLUSION_EXCLUDE_RATIO == 0.10
    result = _preflight(YAW90_EGO)
    assert result.critical_occlusion_limit == 0.10
    metadata = result.to_metadata()
    assert metadata["critical_occlusion_limit"] == 0.10


def test_preflight_runs_before_kernel_session_create():
    text = LIVE_SCRIPT.read_text(encoding="utf-8")
    preflight_at = text.find('span(\n                "binding.preflight"')
    session_create_at = text.find('span("session.create"')
    assert preflight_at != -1
    assert session_create_at != -1
    assert preflight_at < session_create_at
    # The refusal path raises before the bridge/host/session block.
    refusal_at = text.find("binding LOS preflight blocked before Kernel Session")
    assert refusal_at != -1
    assert refusal_at < session_create_at


# ---------------------------------------------------------------------------
# Evidence diagnostics propagation (no decision change)
# ---------------------------------------------------------------------------


def _sha(text: str) -> str:
    return hashlib.sha256(text.encode("utf-8")).hexdigest()


def _acceptance(
    *,
    identity_status=IDENTITY_CONFIRMED,
    critical: float | None = 0.0,
    quality=IMAGE_QUALITY_PASS,
):
    return assess_evidence_acceptance(
        occupancy="vacant",
        identity_status=identity_status,
        all_corners_in_frame=True,
        image_quality_status=quality,
        image_quality_reasons=(
            ("NEAR_BLACK",) if quality == IMAGE_QUALITY_FAIL else ()
        ),
        occluder_unknown=False,
        occlusion_verified=True,
        critical_occluded_ratio=critical,
        boundary_occluded_ratio=critical,
        surface_occluded_ratio=critical,
        upper_occluded_ratio=critical,
        occlusion_method="geometric_line_of_sight_v1",
    )


def _evidence(frame: int, viewpoint: str, acceptance):
    evidence_id = f"normal-{viewpoint}-{frame}"
    return TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame,
        timestamp="2026-12-06T00:00:00+00:00",
        parking_bay_id=TARGET_BAY,
        slot_node_id=TARGET_SLOT,
        label="A",
        viewpoint=viewpoint,
        camera_pose={
            "x": -4.2,
            "y": -12.0,
            "z": 7.5,
            "yaw": -105.0,
            "pitch": -20.0,
        },
        image_ref=f"/tmp/{evidence_id}.png",
        image_sha256=_sha(evidence_id),
        visibility=acceptance.target_visibility,
        occupancy="vacant",
        supporting_text="A: vacant",
        model_text="A: 空闲",
        quality_score=0.9,
        evidence_source=EVIDENCE_SOURCE_NORMAL,
        evidence_id=evidence_id,
        observed_at="2026-12-06T00:00:00+00:00",
        raw_model_output="A: 空闲",
        identity_status=acceptance.identity_status if hasattr(acceptance, "identity_status") else IDENTITY_CONFIRMED,
        image_quality_metrics={"mean_luma": 80.0, "valid_pixel_ratio": 0.98},
        image_quality_status=(
            IMAGE_QUALITY_FAIL
            if "NEAR_BLACK" in acceptance.exclusion_reasons
            else IMAGE_QUALITY_PASS
        ),
        target_visibility=acceptance.target_visibility,
        occupancy_observability=acceptance.occupancy_observability,
        acceptance_status=acceptance.acceptance_status,
        exclusion_reasons=acceptance.exclusion_reasons,
        occlusion_metrics={
            "verified": True,
            "critical_occluded_ratio": acceptance.critical_occluded_ratio,
        },
        raw_image_ref=f"/tmp/{evidence_id}_raw.png",
        raw_image_sha256=_sha(evidence_id),
    )


def _identity(item, status):
    return TargetIdentityObservation(
        parking_bay_id=item.parking_bay_id,
        slot_node_id=item.slot_node_id,
        label=item.label,
        frame_id=item.frame_id,
        image_sha256=item.image_sha256,
        viewpoint=item.viewpoint,
        identity_status=status,
        all_corners_in_frame=True,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
        side="LEFT",
        bearing_deg=-54.0,
        distance_m=11.0,
    )


def test_no_accepted_evidence_keeps_decision_code_and_multiple_reasons():
    occluded = _acceptance(critical=0.25)
    dark = _acceptance(quality=IMAGE_QUALITY_FAIL, critical=0.0)
    evidence = (
        _evidence(1, "occluded", occluded),
        _evidence(2, "dark", dark),
    )
    identities = tuple(
        _identity(item, IDENTITY_CONFIRMED) for item in evidence
    )
    assessment = assess_target_occupancy(
        evidence,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=identities,
        current_frame=2,
        min_views=2,
    )
    assert assessment.decision_code == "NO_ACCEPTED_EVIDENCE"
    assert assessment.occupancy == RECOVERY_UNKNOWN
    diagnostics = assessment_diagnostics(assessment)
    assert diagnostics["decision_code"] == assessment.decision_code
    assert diagnostics["occupancy"] == assessment.occupancy
    assert diagnostics["occupancy_unchanged"] is True
    assert "CRITICAL_REGION_PARTIALLY_OCCLUDED" in diagnostics["reason_codes"]
    assert "NEAR_BLACK" in diagnostics["reason_codes"]
    assert all(
        entry["reason_codes"] for entry in diagnostics["excluded"]
    )


def test_identity_unknown_is_not_converted_to_no_accepted_evidence():
    acceptance = _acceptance(identity_status=IDENTITY_UNKNOWN)
    evidence = (_evidence(1, "identity_unknown", acceptance),)
    identity = _identity(evidence[0], IDENTITY_UNKNOWN)
    assessment = assess_target_occupancy(
        evidence,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=(identity,),
        current_frame=1,
        min_views=2,
    )
    assert assessment.identity_status == IDENTITY_UNKNOWN
    assert assessment.decision_code == "IDENTITY_UNKNOWN"
    assert assessment.decision_code != "NO_ACCEPTED_EVIDENCE"
    assert assessment.occupancy == RECOVERY_UNKNOWN
    diagnostics = assessment_diagnostics(assessment)
    assert diagnostics["decision_code"] == "IDENTITY_UNKNOWN"
    assert diagnostics["identity_status"] == IDENTITY_UNKNOWN
    assert diagnostics["occupancy"] == RECOVERY_UNKNOWN


def test_diagnostics_never_change_decision_or_occupancy():
    acceptance = _acceptance(critical=0.25)
    evidence = (_evidence(1, "occluded", acceptance),)
    assessment = assess_target_occupancy(
        evidence,
        target_bay_id=TARGET_BAY,
        target_slot_node_id=TARGET_SLOT,
        identity_observations=(_identity(evidence[0], IDENTITY_CONFIRMED),),
        current_frame=1,
        min_views=2,
    )
    before = assessment.to_metadata()
    diagnostics = assessment_diagnostics(assessment)
    after = assessment.to_metadata()
    assert before == after
    assert diagnostics["decision_code"] == before["decision_code"]
    assert diagnostics["occupancy"] == before["occupancy"]
    assert diagnostics["accepted_count"] == before["accepted_count"]
    assert diagnostics["excluded_count"] == before["excluded_count"]