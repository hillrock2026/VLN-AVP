"""CAP-12-03-05-03A-FIX-02: verification observation coverage and recovery.

These tests replay the real Gate A episode evidence without CARLA motion:

* the two fixed verification views that were skipped at the bay11 staging pose;
* the geometry-only recovery sweep and its wide-angle coverage escalation;
* the two-observation rule and its treatment of skipped/INVALID evidence.

The occluder cuboids, ego pose and observation records are taken from
``docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-01``.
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
    EgoPose2D,
    bay_entity,
)
from vln.carla.target_view_selection import (  # noqa: E402
    CameraCandidate,
    evaluate_candidate,
    select_verification_views_from_ego,
)
from vln.parking.autonomous import (  # noqa: E402
    EVIDENCE_INVALID,
    EVIDENCE_UNKNOWN,
    EVIDENCE_VALID_OCCUPIED,
    EVIDENCE_VALID_VACANT,
    ApproachState,
    AutonomousParkingStage,
    VerificationObservation,
    observations_still_needed,
    verify_target,
)

VERIFICATION_EVIDENCE = (
    REPO_ROOT
    / "docs/evidence/vln-avp-cap-12-03-05-03a-gate-a-real-01/target_verification"
)
RECOVERY_RECORD = (
    VERIFICATION_EVIDENCE / "attempt_02/attempt02_01_recovery_485.json"
)
INITIAL_RECORDS = (
    VERIFICATION_EVIDENCE / "attempt_01/attempt01_01_view_a.json",
    VERIFICATION_EVIDENCE / "attempt_01/attempt01_02_view_b.json",
)

pytestmark = pytest.mark.skipif(
    not RECOVERY_RECORD.is_file(),
    reason="Gate A episode evidence is not present in this checkout",
)


class _Binding:
    status = "bound"
    bay_id = "bay11"
    slot_node_id = "bay11_slot"


def _record(path: Path = RECOVERY_RECORD) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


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


def _selection_kwargs(record: dict) -> dict:
    ego = record["ego"]
    return {
        "ego": _ego(record),
        "entity": bay_entity(record["verification"]["entity_bay_id"]),
        "ego_z": float(ego["z"]),
        "floor_z": float(record["occlusion"]["floor_z"]),
        "width": 1280,
        "height": 720,
        "occluders": _occluders(record),
        "ego_pitch": float(ego.get("pitch", 0.0)),
        "ego_roll": float(ego.get("roll", 0.0)),
        "edge_margin_px": 2.0,
        "critical_limit": 0.10,
    }


def _observation(**overrides) -> VerificationObservation:
    record = _record()["verification"]
    names = {field.name for field in dataclasses.fields(VerificationObservation)}
    payload = {key: value for key, value in record.items() if key in names}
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


def _vacant(index: int, **overrides) -> VerificationObservation:
    token = f"{index:064x}"
    defaults = {
        "observation_id": f"vacant_{index}",
        "image_path": f"vacant_{index}.png",
        "image_sha256": token,
        "raw_image_path": f"vacant_{index}.png",
        "raw_image_sha256": token,
        "frame_id": 100 + index,
        "view_signature": f"vacant-signature-{index}",
        "model_request_id": f"vacant-request-{index}",
        "camera": {
            "x": -8.1 - 0.5 * index,
            "y": -11.5 - 0.5 * index,
            "z": 7.5,
            "yaw": -97.0 - 3.0 * index,
            "pitch": -21.0 - 2.0 * index,
        },
        "occupancy": "vacant",
        "target_intrusion_ratio": 0.0,
    }
    defaults.update(overrides)
    return _observation(**defaults)


def _occupied(index: int) -> VerificationObservation:
    token = f"{index:064x}"
    return _observation(
        observation_id=f"occupied_{index}",
        image_path=f"occupied_{index}.png",
        image_sha256=token,
        raw_image_path=f"occupied_{index}.png",
        raw_image_sha256=token,
        frame_id=300 + index,
        view_signature=f"occupied-signature-{index}",
        model_request_id=f"occupied-request-{index}",
        camera={
            "x": -9.0,
            "y": -12.4,
            "z": 7.6,
            "yaw": -92.0,
            "pitch": -24.0,
        },
        occupancy="occupied",
        target_intrusion_ratio=0.2,
    )


# 1
def test_both_initial_verification_views_are_ineligible_at_the_real_pose():
    record = _record()
    kwargs = _selection_kwargs(record)
    recorded = {
        path: _record(path) for path in INITIAL_RECORDS
    }
    for path, view_record in recorded.items():
        candidate = CameraCandidate(
            view_record["view"],
            tuple(view_record["camera_offset"]),
            float(view_record["camera_pitch"]),
            float(view_record["camera_yaw"]),
            float(view_record["fov"]),
        )
        evaluation = evaluate_candidate(candidate, **kwargs)
        assert evaluation.eligible is False
        assert evaluation.reasons
        if view_record["skip_reason"] == "target_region_occluded":
            assert "critical_region_occluded" in evaluation.reasons
        else:
            assert "target_not_fully_visible" in evaluation.reasons
    assert recorded[INITIAL_RECORDS[0]]["skip_reason"] == "target_region_occluded"
    assert recorded[INITIAL_RECORDS[1]]["skip_reason"] == "target_not_fully_visible"


# 2
def test_recovery_escalation_finds_two_independent_views_at_the_real_pose():
    record = _record()
    selected, evaluations, coverage = select_verification_views_from_ego(
        max_views=2, **_selection_kwargs(record)
    )
    assert coverage["used"] is True
    assert coverage["reason"] == "standard_sweep_supplied_1_of_2_views"
    assert coverage["candidate_count"] > 0
    assert len(selected) == 2
    assert [item.candidate.name for item in selected][0] == "recovery_485"
    for item in selected:
        assert item.eligible is True
        assert item.reasons == ()
        assert item.projected.all_in_frame is True
        assert item.projected.in_frame_ratio >= 0.999
        assert item.critical_occluded_ratio < 0.10
        assert item.candidate.fov in (110.0, 120.0)
    first, second = selected
    distance = math.sqrt(
        (first.camera_pose.x - second.camera_pose.x) ** 2
        + (first.camera_pose.y - second.camera_pose.y) ** 2
        + (first.camera_pose.z - second.camera_pose.z) ** 2
    )
    yaw_delta = abs(
        (first.camera_pose.yaw_deg - second.camera_pose.yaw_deg + 180.0)
        % 360.0
        - 180.0
    )
    pitch_delta = abs(
        first.camera_pose.pitch_deg - second.camera_pose.pitch_deg
    )
    assert not (distance <= 0.5 and yaw_delta <= 8.0 and pitch_delta <= 8.0)
    assert sum(item.eligible for item in evaluations) >= 2


# 3
def test_observations_still_needed_counts_only_valid_evidence():
    assert observations_still_needed(()) == 2
    skipped = _observation(
        observation_id="skipped_1",
        image_path="skipped_1.png",
        image_sha256="c" * 64,
        raw_image_path="skipped_1.png",
        raw_image_sha256="c" * 64,
        frame_id=900,
        view_signature="skipped-signature",
        model_request_id="skipped-request",
        request_attempted=False,
        model_called=False,
        request_status="SKIPPED",
        skip_reason="target_region_occluded",
        occupancy="unknown",
    )
    invalid = _observation()  # the real occupied_without_spatial_intrusion record
    assert skipped.evidence_status == EVIDENCE_UNKNOWN
    assert invalid.evidence_status == EVIDENCE_INVALID
    assert observations_still_needed([skipped]) == 2
    assert observations_still_needed([invalid]) == 2
    assert observations_still_needed([_vacant(1)]) == 1
    assert observations_still_needed([_vacant(1), _vacant(2)]) == 0


# 4
def test_skipped_view_is_not_a_valid_observation():
    skipped = _observation(
        observation_id="skipped_2",
        image_path="skipped_2.png",
        image_sha256="d" * 64,
        raw_image_path="skipped_2.png",
        raw_image_sha256="d" * 64,
        frame_id=901,
        view_signature="skipped-signature-2",
        model_request_id="skipped-request-2",
        request_attempted=False,
        model_called=False,
        request_status="SKIPPED",
        skip_reason="target_not_fully_visible",
        occupancy="unknown",
    )
    assert skipped.valid is False
    assert skipped.evidence_status == EVIDENCE_UNKNOWN
    result = verify_target(
        _approach(),
        (skipped,),
        binding=_Binding(),
        stopped=True,
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "fewer_than_two_observations" in result.reasons


# 5
def test_invalid_occupied_evidence_does_not_count_as_an_observation():
    invalid = _observation()
    assert invalid.occupancy == "occupied"
    assert invalid.evidence_status == EVIDENCE_INVALID
    assert invalid.evidence_reasons == ("occupied_without_spatial_intrusion",)
    assert invalid.valid is False
    assert observations_still_needed([invalid]) == 2
    result = verify_target(
        _approach(), (invalid,), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert result.occupancy_verified is False


# 6
def test_two_independent_valid_observations_are_required():
    one_valid = _vacant(1)
    assert one_valid.evidence_status == EVIDENCE_VALID_VACANT
    result = verify_target(
        _approach(),
        (one_valid, _observation()),  # one valid + one INVALID occupied
        binding=_Binding(),
        stopped=True,
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert result.target_confirmed is False

    second = _vacant(2)
    assert second.evidence_status == EVIDENCE_VALID_VACANT
    confirmed = verify_target(
        _approach(),
        (one_valid, second),
        binding=_Binding(),
        stopped=True,
    )
    assert confirmed.stage == AutonomousParkingStage.TARGET_CONFIRMED
    assert confirmed.occupancy_verified is True
    assert confirmed.evidence_sufficient is True


def test_duplicate_image_cannot_fake_a_second_observation():
    first = _vacant(1)
    duplicate = _vacant(
        2,
        image_sha256=first.image_sha256,
        raw_image_sha256=first.raw_image_sha256,
    )
    result = verify_target(
        _approach(), (first, duplicate), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "duplicate_observation_image" in result.reasons


# 7
def test_valid_occupied_and_vacant_conflict_is_not_forced_to_pass():
    occupied = _occupied(1)
    assert occupied.evidence_status == EVIDENCE_VALID_OCCUPIED
    result = verify_target(
        _approach(),
        (occupied, _vacant(1)),
        binding=_Binding(),
        stopped=True,
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert result.conflict is True
    assert any(
        reason.startswith("occupancy_conflict:") for reason in result.reasons
    )
    assert result.target_confirmed is False


# 8
def test_no_feasible_view_stays_unverified():
    record = _record()
    entity = bay_entity("bay11")
    # A cuboid covering the whole bay makes every projected view critically
    # occluded, so neither sweep can produce an eligible view.
    blocking = OccluderBox.from_pose(
        actor_id=999,
        role_name="blocking_cuboid",
        type_id="vehicle.blocker",
        center=(entity.center[0], entity.center[1], 6.5),
        yaw_deg=0.0,
        half_extents=(3.0, 3.0, 1.5),
        distance_m=0.0,
    )
    kwargs = _selection_kwargs(record)
    kwargs["occluders"] = (*kwargs["occluders"], blocking)
    selected, evaluations, coverage = select_verification_views_from_ego(
        max_views=2, **kwargs
    )
    assert selected == ()
    assert evaluations
    assert coverage["used"] is True
    result = verify_target(
        _approach(), (), binding=_Binding(), stopped=True
    )
    assert result.stage == AutonomousParkingStage.UNVERIFIED
    assert "fewer_than_two_observations" in result.reasons
    assert result.target_confirmed is False


# 9
def test_recovery_view_selection_cannot_move_the_vehicle():
    source = (
        REPO_ROOT / "src/vln/carla/target_view_selection.py"
    ).read_text(encoding="utf-8")
    for forbidden in (
        "import carla",
        "apply_control",
        "parking.move",
        "host_client",
        "VehicleControl",
    ):
        assert forbidden not in source
    # The selected pose is an attached-camera transform only.
    record = _record()
    selected, _, _ = select_verification_views_from_ego(
        max_views=2, **_selection_kwargs(record)
    )
    for item in selected:
        assert item.candidate.offset[0] <= 0.0
        assert abs(item.candidate.offset[1]) <= 6.0


# 10
def test_bay03_recovery_keeps_the_existing_two_view_selection():
    bay03 = bay_entity("bay03")
    ego = EgoPose2D(-3.9847, -17.1479, -91.2341)
    ego_z = 5.7908
    floor_z = 5.801
    ego_box = OccluderBox.from_pose(
        actor_id=1,
        role_name="ego",
        type_id="vehicle.ego",
        center=(-3.9847, -17.1479, floor_z + 0.7),
        yaw_deg=-91.2341,
        half_extents=(2.503, 0.94, 0.7),
        distance_m=5.5,
    )
    bay11_box = OccluderBox.from_pose(
        actor_id=2,
        role_name="parked_bay11",
        type_id="vehicle.parked",
        center=(-9.5013, -16.14, floor_z + 0.7),
        yaw_deg=179.9999,
        half_extents=(2.503, 0.94, 0.7),
        distance_m=5.5,
    )
    selected, evaluations, coverage = select_verification_views_from_ego(
        ego=ego,
        entity=bay03,
        ego_z=ego_z,
        floor_z=floor_z,
        width=1280,
        height=720,
        occluders=(ego_box, bay11_box),
        ego_pitch=0.2515,
        ego_roll=-0.0071,
        max_views=2,
    )
    assert coverage["used"] is False
    assert coverage["candidate_count"] == 0
    assert len(selected) == 2
    assert len(evaluations) == 486
    assert [item.candidate.name for item in selected] == [
        "recovery_485",
        "recovery_323",
    ]
    assert all(item.candidate.name.startswith("recovery_") for item in selected)
    assert all(item.eligible for item in selected)
