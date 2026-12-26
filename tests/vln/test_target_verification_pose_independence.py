"""CAP-12-03-05-03A-FIX-03: measured camera-pose independence.

The REAL-02 episode is replayed from its evidence without CARLA motion:

* the synthetic candidate pair that sat exactly on the 0.5 m boundary;
* the measured recovery_485 / coverage_227 cameras, which are 0.499983 m
  apart and must never be called independent;
* the bounded replacement selection and the captured-pose gate that runs
  before any Taichu call.

The production evidence rules themselves are only exercised, not relaxed.
"""

from __future__ import annotations

import dataclasses
import json
import math
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.occlusion_geometry import OccluderBox  # noqa: E402
from vln.carla.parking_entities import (  # noqa: E402
    CameraPose,
    EgoPose2D,
    bay_entity,
)
from vln.carla.target_view_selection import (  # noqa: E402
    CANDIDATE_INDEPENDENCE_MARGIN_M,
    CameraCandidate,
    CapturedView,
    _poses_are_candidate_independent,
    _poses_are_independent,
    camera_pose_from_ego,
    captured_view_is_independent,
    poses_are_independent,
    select_verification_views_from_ego,
)
from vln.parking.autonomous import (  # noqa: E402
    EVIDENCE_INVALID,
    EVIDENCE_UNKNOWN,
    EVIDENCE_VALID_VACANT,
    ApproachState,
    AutonomousParkingStage,
    VerificationObservation,
    _views_are_independent,
    observations_still_needed,
    verify_target,
)

VERIFICATION = (
    REPO_ROOT
    / "docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-02/target_verification"
)
RECOVERY_485 = VERIFICATION / "attempt_02/attempt02_01_recovery_485.json"
COVERAGE_227 = VERIFICATION / "attempt_02/attempt02_02_coverage_227.json"
INITIAL_RECORDS = (
    VERIFICATION / "attempt_01/attempt01_01_view_a.json",
    VERIFICATION / "attempt_01/attempt01_02_view_b.json",
)

pytestmark = pytest.mark.skipif(
    not RECOVERY_485.is_file(),
    reason="REAL-02 Gate A episode evidence is not present in this checkout",
)


class _Binding:
    status = "bound"
    bay_id = "bay11"
    slot_node_id = "bay11_slot"


def _record(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _ego(record: dict) -> EgoPose2D:
    ego = record["ego"]
    return EgoPose2D(ego["x"], ego["y"], ego["yaw"])


def _occluders(record: dict) -> tuple[OccluderBox, ...]:
    ego = record["ego"]
    boxes = []
    for item in record["occlusion"]["occluders"]:
        yaw = (
            180.0
            if item["role_name"].startswith("vln_cap07a_parked")
            else ego["yaw"]
        )
        boxes.append(
            OccluderBox.from_pose(
                actor_id=item["actor_id"],
                role_name=item["role_name"],
                type_id=item["type_id"],
                center=tuple(item["center"]),
                yaw_deg=yaw,
                half_extents=tuple(item["half_extents"]),
                distance_m=item["distance_m"],
            )
        )
    return tuple(boxes)


def _actual_camera(record: dict) -> CameraPose:
    camera = record["camera"]["world_transform"]
    return CameraPose(
        float(camera["x"]),
        float(camera["y"]),
        float(camera["z"]),
        float(camera["yaw"]),
        float(camera["pitch"]),
    )


def _candidate(record: dict) -> CameraCandidate:
    return CameraCandidate(
        record["view"],
        tuple(record["camera_offset"]),
        float(record["camera_pitch"]),
        float(record["camera_yaw"]),
        float(record["fov"]),
    )


def _camera_dict(pose: CameraPose) -> dict:
    return {
        "x": pose.x,
        "y": pose.y,
        "z": pose.z,
        "yaw": pose.yaw_deg,
        "pitch": pose.pitch_deg,
    }


def _observation(record: dict, **overrides) -> VerificationObservation:
    payload = record["verification"]
    names = {field.name for field in dataclasses.fields(VerificationObservation)}
    payload = {key: value for key, value in payload.items() if key in names}
    for key in (
        "reasons",
        "image_quality_reasons",
        "occlusion_notes",
        "intrusion_actor_ids",
        "edge_clip_px",
        "evidence_reasons",
    ):
        if key in payload and isinstance(payload[key], list):
            payload[key] = tuple(payload[key])
    payload.update(overrides)
    return VerificationObservation(**payload)


def _vacant(record: dict, **overrides) -> VerificationObservation:
    values = dict(
        occupancy="vacant",
        boundary_clear=True,
        occluded=False,
        evidence_sufficient=True,
        identity_verified=True,
        identity_mismatch=False,
        parse_ok=True,
        request_ok=True,
        request_attempted=True,
        model_called=True,
        request_status="SUCCESS",
        target_intrusion_ratio=0.0,
        visual_overlap_2d_ratio=0.0,
        intrusion_actor_ids=(),
    )
    values.update(overrides)
    return _observation(record, **values)


def _approach() -> ApproachState:
    return ApproachState(
        task_id="cap07b-02",
        target_id="bay11",
        bay_id="bay11",
        slot_node_id="bay11_slot",
        approach_node_id="bay11_turn",
        pose={"x": -5.138, "y": -12.125, "yaw": -91.031},
        speed_mps=0.0,
    )


@pytest.fixture(scope="module")
def real02_selection():
    record = _record(RECOVERY_485)
    ego = record["ego"]
    prior = tuple(_actual_camera(_record(path)) for path in INITIAL_RECORDS)
    selected, evaluations, coverage = select_verification_views_from_ego(
        ego=_ego(record),
        entity=bay_entity("bay11"),
        ego_z=float(ego["z"]),
        floor_z=float(record["occlusion"]["floor_z"]),
        width=1280,
        height=720,
        occluders=_occluders(record),
        ego_pitch=float(ego.get("pitch", 0.0)),
        ego_roll=float(ego.get("roll", 0.0)),
        prior_camera_poses=prior,
        max_views=4,
        edge_margin_px=2.0,
        critical_limit=0.10,
    )
    return selected, evaluations, coverage


# ---------------------------------------------------------------------------
# candidate-stage margin
# ---------------------------------------------------------------------------


def test_exact_half_metre_pair_is_rejected_at_candidate_stage() -> None:
    first = CameraPose(0.0, 0.0, 0.0, 0.0, 0.0)
    second = CameraPose(0.5, 0.0, 0.0, 0.0, 0.0)
    assert _poses_are_independent(first, second) is False
    assert _poses_are_candidate_independent(first, second) is False


def test_tiny_perturbation_above_half_metre_is_rejected_by_margin() -> None:
    first = CameraPose(0.0, 0.0, 0.0, 0.0, 0.0)
    second = CameraPose(0.5 + 1e-6, 0.0, 0.0, 0.0, 0.0)
    # The production rule is unchanged and accepts the marginal pair.
    assert _poses_are_independent(first, second) is True
    # Candidate selection keeps a 1 cm reserve and rejects it.
    assert _poses_are_candidate_independent(first, second) is False


def test_direction_difference_is_independent_with_and_without_margin() -> None:
    first = CameraPose(0.0, 0.0, 0.0, 0.0, 0.0)
    separated = (
        CameraPose(0.6, 0.0, 0.0, 0.0, 0.0),
        CameraPose(0.0, 0.0, 0.0, 20.0, 0.0),
        CameraPose(0.0, 0.0, 0.0, 0.0, 20.0),
    )
    for second in separated:
        assert _poses_are_independent(first, second) is True
        assert _poses_are_candidate_independent(first, second) is True


def test_candidate_margin_does_not_change_the_production_rule() -> None:
    first = CameraPose(0.0, 0.0, 0.0, 0.0, 0.0)
    boundary = CameraPose(0.5, 0.0, 0.0, 0.0, 0.0)
    above = CameraPose(0.5000001, 0.0, 0.0, 0.0, 0.0)
    assert poses_are_independent(first, boundary) is False
    assert _poses_are_independent(first, boundary) is False
    assert poses_are_independent(first, above) is True
    assert _poses_are_independent(first, above) is True


# ---------------------------------------------------------------------------
# REAL-02 replay
# ---------------------------------------------------------------------------


def test_final_judge_keeps_the_inclusive_half_metre_rule() -> None:
    base = _record(COVERAGE_227)
    boundary = _vacant(
        base,
        observation_id="final_boundary",
        image_path="final_boundary.png",
        image_sha256="7" * 64,
        raw_image_path="final_boundary.png",
        raw_image_sha256="7" * 64,
        frame_id=810001,
        view_signature="final-boundary-signature",
        model_request_id="final-boundary-request",
        camera=_camera_dict(CameraPose(0.0, 0.0, 0.0, 0.0, 0.0)),
    )
    exactly_half = _vacant(
        base,
        observation_id="final_half",
        image_path="final_half.png",
        image_sha256="8" * 64,
        raw_image_path="final_half.png",
        raw_image_sha256="8" * 64,
        frame_id=810002,
        view_signature="final-half-signature",
        model_request_id="final-half-request",
        camera=_camera_dict(CameraPose(0.5, 0.0, 0.0, 0.0, 0.0)),
    )
    above_half = _vacant(
        base,
        observation_id="final_above",
        image_path="final_above.png",
        image_sha256="9" * 64,
        raw_image_path="final_above.png",
        raw_image_sha256="9" * 64,
        frame_id=810003,
        view_signature="final-above-signature",
        model_request_id="final-above-request",
        camera=_camera_dict(CameraPose(0.5000001, 0.0, 0.0, 0.0, 0.0)),
    )
    assert _views_are_independent(boundary, exactly_half) is False
    assert _views_are_independent(boundary, above_half) is True


def test_real02_actual_pair_is_not_independent_under_production_rule() -> None:
    recovery = _actual_camera(_record(RECOVERY_485))
    coverage = _actual_camera(_record(COVERAGE_227))
    distance = math.dist(
        (recovery.x, recovery.y, recovery.z),
        (coverage.x, coverage.y, coverage.z),
    )
    assert 0.49 <= distance <= 0.5
    assert poses_are_independent(recovery, coverage) is False
    assert _poses_are_independent(recovery, coverage) is False
    assert (
        _views_are_independent(
            _observation(_record(RECOVERY_485)),
            _observation(_record(COVERAGE_227)),
        )
        is False
    )


def test_real02_measurement_drift_is_below_the_candidate_margin() -> None:
    record = _record(RECOVERY_485)
    actual = _actual_camera(record)
    synthetic = camera_pose_from_ego(
        _ego(record),
        _candidate(record),
        ego_z=float(record["ego"]["z"]),
        ego_pitch=float(record["ego"]["pitch"]),
        ego_roll=float(record["ego"]["roll"]),
    )
    assert math.dist(
        (actual.x, actual.y, actual.z),
        (synthetic.x, synthetic.y, synthetic.z),
    ) < CANDIDATE_INDEPENDENCE_MARGIN_M

    record = _record(COVERAGE_227)
    actual = _actual_camera(record)
    synthetic = camera_pose_from_ego(
        _ego(record),
        _candidate(record),
        ego_z=float(record["ego"]["z"]),
        ego_pitch=float(record["ego"]["pitch"]),
        ego_roll=float(record["ego"]["roll"]),
    )
    assert math.dist(
        (actual.x, actual.y, actual.z),
        (synthetic.x, synthetic.y, synthetic.z),
    ) < CANDIDATE_INDEPENDENCE_MARGIN_M


def test_real02_selection_replaces_the_boundary_candidate(
    real02_selection,
) -> None:
    selected, evaluations, coverage = real02_selection
    names = [item.candidate.name for item in selected]
    assert names[0] == "recovery_485"
    assert "coverage_227" not in names
    assert "coverage_194" in names
    assert coverage["used"] is True
    assert len(selected) >= 2


def test_real02_replacement_clears_the_candidate_margin(
    real02_selection,
) -> None:
    selected, _, _ = real02_selection
    for index, item in enumerate(selected):
        for earlier in selected[:index]:
            assert (
                _poses_are_candidate_independent(
                    item.camera_pose, earlier.camera_pose
                )
                is True
            )
    recovery = next(
        item for item in selected if item.candidate.name == "recovery_485"
    )
    replacement = next(
        item for item in selected if item.candidate.name == "coverage_194"
    )
    distance = math.dist(
        (
            recovery.camera_pose.x,
            recovery.camera_pose.y,
            recovery.camera_pose.z,
        ),
        (
            replacement.camera_pose.x,
            replacement.camera_pose.y,
            replacement.camera_pose.z,
        ),
    )
    assert distance > 0.5 + CANDIDATE_INDEPENDENCE_MARGIN_M


def test_real02_replacement_pose_is_independent_from_the_measured_pose(
    real02_selection,
) -> None:
    selected, _, _ = real02_selection
    recovery_actual = _actual_camera(_record(RECOVERY_485))
    replacement = next(
        item for item in selected if item.candidate.name == "coverage_194"
    )
    assert poses_are_independent(recovery_actual, replacement.camera_pose) is True


# ---------------------------------------------------------------------------
# captured-pose closure before the model call
# ---------------------------------------------------------------------------


def test_measured_boundary_capture_is_rejected_before_model_call() -> None:
    recovery_record = _record(RECOVERY_485)
    coverage_record = _record(COVERAGE_227)
    prior = CapturedView(
        frame_id=int(recovery_record["frame_id"]),
        image_sha256=recovery_record["overlay_image_sha256"],
        view_signature=recovery_record["view_signature"],
        camera=_actual_camera(recovery_record),
    )
    candidate = CapturedView(
        frame_id=int(coverage_record["frame_id"]),
        image_sha256=coverage_record["overlay_image_sha256"],
        view_signature=coverage_record["view_signature"],
        camera=_actual_camera(coverage_record),
    )
    independent, reasons = captured_view_is_independent(candidate, (prior,))
    assert independent is False
    assert reasons == ("no_independent_actual_view",)


def test_duplicate_frame_or_image_is_rejected_before_model_call() -> None:
    record = _record(RECOVERY_485)
    camera = _actual_camera(record)
    prior = CapturedView(
        frame_id=int(record["frame_id"]),
        image_sha256=record["overlay_image_sha256"],
        view_signature=record["view_signature"],
        camera=camera,
    )
    duplicate_frame = CapturedView(
        frame_id=prior.frame_id,
        image_sha256="a" * 64,
        view_signature="other-signature",
        camera=CameraPose(99.0, 99.0, 99.0, 0.0, 0.0),
    )
    duplicate_image = CapturedView(
        frame_id=prior.frame_id + 1,
        image_sha256=prior.image_sha256,
        view_signature="third-signature",
        camera=CameraPose(99.0, 99.0, 99.0, 0.0, 0.0),
    )
    assert captured_view_is_independent(duplicate_frame, (prior,))[0] is False
    assert captured_view_is_independent(duplicate_image, (prior,))[0] is False


def test_rejected_independence_capture_is_not_a_valid_observation() -> None:
    coverage = _record(COVERAGE_227)
    rejected = _observation(
        coverage,
        observation_id="rejected_independence",
        image_path="rejected_independence.png",
        image_sha256="f" * 64,
        raw_image_path="rejected_independence.png",
        raw_image_sha256="f" * 64,
        frame_id=730000,
        view_signature="rejected-independence-signature",
        model_request_id="rejected-independence-request",
        request_attempted=False,
        model_called=False,
        request_status="SKIPPED",
        skip_reason="no_independent_actual_view",
        occupancy="unknown",
    )
    assert rejected.evidence_status == EVIDENCE_UNKNOWN
    assert rejected.valid is False
    assert observations_still_needed([rejected]) == 2
    result = verify_target(
        _approach(), (rejected,), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "fewer_than_two_observations" in result.reasons


def test_bounded_pool_continues_after_a_rejected_actual_view(
    real02_selection,
) -> None:
    selected, _, _ = real02_selection
    recovery_record = _record(RECOVERY_485)
    coverage_record = _record(COVERAGE_227)
    next_candidate = next(
        item for item in selected if item.candidate.name == "coverage_228"
    )
    prior = CapturedView(
        frame_id=int(recovery_record["frame_id"]),
        image_sha256=recovery_record["overlay_image_sha256"],
        view_signature=recovery_record["view_signature"],
        camera=_actual_camera(recovery_record),
    )
    rejected = CapturedView(
        frame_id=int(coverage_record["frame_id"]),
        image_sha256=coverage_record["overlay_image_sha256"],
        view_signature=coverage_record["view_signature"],
        camera=_actual_camera(coverage_record),
    )
    accepted = CapturedView(
        frame_id=int(coverage_record["frame_id"]) + 1,
        image_sha256="b" * 64,
        view_signature="replacement-signature",
        camera=next_candidate.camera_pose,
    )
    assert captured_view_is_independent(rejected, (prior,))[0] is False
    assert (
        captured_view_is_independent(accepted, (prior, rejected))[0] is True
    )


def test_candidate_pool_exhaustion_fails_closed(real02_selection) -> None:
    selected, _, _ = real02_selection
    assert len(selected) <= 4
    recovery_record = _record(RECOVERY_485)
    coverage_record = _record(COVERAGE_227)
    prior = CapturedView(
        frame_id=int(recovery_record["frame_id"]),
        image_sha256=recovery_record["overlay_image_sha256"],
        view_signature=recovery_record["view_signature"],
        camera=_actual_camera(recovery_record),
    )
    # Both bounded candidates are dependent on the captured view.
    rejected = (
        CapturedView(
            frame_id=int(coverage_record["frame_id"]),
            image_sha256=coverage_record["overlay_image_sha256"],
            view_signature=coverage_record["view_signature"],
            camera=_actual_camera(coverage_record),
        ),
        CapturedView(
            frame_id=int(recovery_record["frame_id"]) + 1,
            image_sha256="c" * 64,
            view_signature="same-pose-signature",
            camera=_actual_camera(recovery_record),
        ),
    )
    for view in rejected:
        assert captured_view_is_independent(view, (prior,))[0] is False
    result = verify_target(
        _approach(), (), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "fewer_than_two_observations" in result.reasons


# ---------------------------------------------------------------------------
# evidence safety
# ---------------------------------------------------------------------------


def test_real02_invalid_occupied_is_not_vacant_evidence() -> None:
    observation = _observation(_record(RECOVERY_485))
    assert observation.occupancy == "occupied"
    assert observation.evidence_status == EVIDENCE_INVALID
    assert observation.evidence_status != EVIDENCE_VALID_VACANT


def test_two_non_independent_valid_vacant_observations_stay_unverified() -> None:
    recovery_record = _record(RECOVERY_485)
    coverage_record = _record(COVERAGE_227)
    first = _vacant(
        recovery_record,
        observation_id="vacant_recovery",
        image_path="vacant_recovery.png",
        image_sha256="d" * 64,
        raw_image_path="vacant_recovery.png",
        raw_image_sha256="d" * 64,
        frame_id=int(recovery_record["frame_id"]),
        view_signature="vacant-recovery-signature",
        model_request_id="vacant-recovery-request",
    )
    second = _vacant(
        coverage_record,
        observation_id="vacant_coverage",
        image_path="vacant_coverage.png",
        image_sha256="e" * 64,
        raw_image_path="vacant_coverage.png",
        raw_image_sha256="e" * 64,
        frame_id=int(coverage_record["frame_id"]),
        view_signature="vacant-coverage-signature",
        model_request_id="vacant-coverage-request",
    )
    assert first.evidence_status == EVIDENCE_VALID_VACANT
    assert second.evidence_status == EVIDENCE_VALID_VACANT
    result = verify_target(
        _approach(), (first, second), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "no_independent_view_difference" in result.reasons


def test_two_independent_valid_vacant_observations_can_confirm(
    real02_selection,
) -> None:
    selected, _, _ = real02_selection
    recovery_record = _record(RECOVERY_485)
    coverage_record = _record(COVERAGE_227)
    replacement = next(
        item for item in selected if item.candidate.name == "coverage_194"
    )
    first = _vacant(
        recovery_record,
        observation_id="independent_recovery",
        image_path="independent_recovery.png",
        image_sha256="1" * 64,
        raw_image_path="independent_recovery.png",
        raw_image_sha256="1" * 64,
        frame_id=int(recovery_record["frame_id"]),
        view_signature="independent-recovery-signature",
        model_request_id="independent-recovery-request",
    )
    second = _vacant(
        coverage_record,
        observation_id="independent_replacement",
        image_path="independent_replacement.png",
        image_sha256="2" * 64,
        raw_image_path="independent_replacement.png",
        raw_image_sha256="2" * 64,
        frame_id=int(coverage_record["frame_id"]) + 1,
        view_signature="independent-replacement-signature",
        model_request_id="independent-replacement-request",
        camera=_camera_dict(replacement.camera_pose),
    )
    assert first.evidence_status == EVIDENCE_VALID_VACANT
    assert second.evidence_status == EVIDENCE_VALID_VACANT
    result = verify_target(
        _approach(), (first, second), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.TARGET_CONFIRMED
    assert result.target_confirmed is True
