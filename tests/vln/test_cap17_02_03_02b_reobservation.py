"""CAP-17.02-03-02B tests: request consumption, planning, association, result.

Consumer/result tests use the real persisted 02A report from the accepted run.
Planner tests use the production ``target_view_selection`` geometry and real
``OccluderBox``/``BayEntity`` records; visibility/occlusion tests pin a single
forward camera candidate so the status branch is deterministic. The capture
failure test is the only fake CARLA world and is explicitly marked
``MOCK_CARLA``.
"""

from __future__ import annotations

import copy
import json
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.occlusion_geometry import OccluderBox
from vln.carla.reobservation_capture import (
    ObservationPlanStatus,
    execute_reobservation,
    plan_reobservation,
)
from vln.carla.scene_adaptive_planning import EgoObservation
from vln.carla.target_view_selection import CameraCandidate
from vln.skills.evidence_gap import (
    EvidenceGap,
    EvidenceGapReport,
    GapType,
    ObservationFeasibility,
    ReobservationRequest,
    RequestStatus,
)
from vln.skills.reobservation import (
    AssociationStatus,
    ObservationResult,
    ObservationStatus,
    ReobservationRequestConsumer,
    associate_capture,
    build_observation_result,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
REPORT_DIR = (
    REPO_ROOT / "docs/evidence/cap-17-02-03-02a/run-01/trial-A"
)
FLOOR_Z = 5.82
CAM_W, CAM_H = 960, 540
OCC_POLYGON = ((-14.0, -37.0), (5.0, -37.0), (5.0, -25.0), (-14.0, -25.0))


def _archived_report() -> EvidenceGapReport:
    assert (REPORT_DIR / "evidence_gap_report.json").exists()
    return EvidenceGapReport.load(
        REPORT_DIR / "evidence_gap_report.json",
        requests_path=REPORT_DIR / "reobservation_requests.json",
    )


def _ego() -> EgoObservation:
    payload = json.loads(
        (REPORT_DIR / "ego_state.json").read_text(encoding="utf-8")
    )
    pose = payload["pose"]
    return EgoObservation(
        actor_id=int(payload["actor_id"]),
        type_id=str(payload["type_id"]),
        role_name=str(payload["role_name"]),
        map_name=str(payload["map_name"]),
        x=float(pose["x"]),
        y=float(pose["y"]),
        z=float(pose["z"]),
        yaw_deg=float(pose["yaw_deg"]),
        pitch_deg=float(pose["pitch_deg"]),
        roll_deg=float(pose["roll_deg"]),
        linear_velocity_mps=dict(payload["linear_velocity_mps"]),
        angular_velocity_deg_s=dict(payload["angular_velocity_deg_s"]),
        acceleration_mps2=dict(payload["acceleration_mps2"]),
        speed_mps=0.0,
        bounding_box=dict(payload["bounding_box"]),
        frame=int(payload["frame"]),
        captured_at_utc=str(payload["captured_at_utc"]),
    )


@pytest.fixture(scope="module")
def archived_case():
    report = _archived_report()
    request = report.reobservation_requests[0]
    target_id = str(request.target_entity["target_id"])
    consumer = ReobservationRequestConsumer(
        expected_candidate_id=report.candidate_id,
        expected_scene_id=report.scene_id,
        expected_scene_revision=report.scene_revision,
        expected_target_id=target_id,
    )
    consumption = consumer.consume(report)
    consumed = next(
        item
        for item in consumption.consumed
        if item.request_type == "VERIFY_TARGET_BOUNDARY"
    )
    return {
        "report": report,
        "report_dir": REPORT_DIR,
        "consumption": consumption,
        "consumed": consumed,
        "ego": _ego(),
        "consumer": consumer,
    }


def _consumed_occupancy(archived_case) -> object:
    report = archived_case["report"]
    request = archived_case["consumed"]
    gap = EvidenceGap(
        gap_id="gap-route-occupancy",
        gap_type=GapType.OCCUPANCY_UNKNOWN,
        severity="ERROR",
        status="OPEN",
        reason_codes=("UNKNOWN_CELLS_ON_CANDIDATE_ROUTE",),
        description="route-related unknown",
        affected_target_ids=(request.target_id,),
        affected_node_ids=("plan_approach",),
        affected_candidate_ids=(request.candidate_id,),
        affected_regions=(
            {
                "coordinate_frame": request.coordinate_frame,
                "region_status": "CANDIDATE_ROUTE_CORRIDOR",
                "kind": "occupancy_cells",
                "bbox_xy_m": [-5.962828, 0.020172, -30.5, -30.5],
                "cell_count": 109,
            },
        ),
        source_issue_codes=("PLANNER:UNKNOWN",),
        source_evidence_ids=(),
        source_evidence_hashes=(),
        required_evidence=("OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE",),
        observation_feasibility=ObservationFeasibility.OBSERVABLE,
        provenance={},
    )
    occupancy_request = ReobservationRequest(
        request_id="req-route-occupancy",
        gap_ids=(gap.gap_id,),
        request_type="OBSERVE_OCCUPANCY_REGION",
        target_entity=dict(request.target_entity),
        target_region=dict(gap.affected_regions[0]),
        required_sensor_modalities=("occupancy_grid",),
        observation_goal="observe the route-related unknown cells",
        observation_constraints=(),
        required_provenance=dict(request.required_provenance),
        completion_criteria={
            "required_evidence_type": (
                "OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE"
            ),
            "requires_new_observation_after": {
                "ego_frame": (
                    request.prior_frame_ids[0]
                    if request.prior_frame_ids
                    else request.source_frame
                ),
                "occupancy_frame_after": request.source_frame,
            },
        },
        priority="HIGH",
        blocking_nodes=("plan_approach",),
        candidate_id=request.candidate_id,
        scene_revision=request.scene_revision,
        ego_frame_reference=(
            request.prior_frame_ids[0]
            if request.prior_frame_ids
            else request.source_frame
        ),
        status=RequestStatus.READY_FOR_OBSERVATION,
        provenance={},
    )
    enriched = replace(
        report,
        gaps=(gap,),
        unresolvable_gaps=(),
        reobservation_requests=(occupancy_request,),
    )
    consumption = archived_case["consumer"].consume(enriched)
    assert consumption.consumed, consumption.rejected
    return consumption.consumed[0]


def _consumed_conflict(archived_case) -> object:
    report = archived_case["report"]
    boundary = archived_case["consumed"]
    gap = EvidenceGap(
        gap_id="gap-conflict-proof",
        gap_type=GapType.EVIDENCE_CONFLICT,
        severity="ERROR",
        status="OPEN",
        reason_codes=("SWEPT_CELL_EVIDENCE_CONFLICT",),
        description="conflicting occupancy sources",
        affected_target_ids=(boundary.target_id,),
        affected_node_ids=("plan_approach",),
        affected_candidate_ids=(boundary.candidate_id,),
        affected_regions=(
            {
                "coordinate_frame": boundary.coordinate_frame,
                "region_status": "CONFLICTING_SWEPT_CELLS",
                "kind": "occupancy_cells",
                "conflict_cell_ids": ["x1_y1", "x2_y1"],
            },
        ),
        source_issue_codes=("SWEPT_CELL_EVIDENCE_CONFLICT",),
        source_evidence_ids=("occupancy_run:source",),
        source_evidence_hashes=(),
        required_evidence=("RESOLVED_EVIDENCE_CONFLICT",),
        observation_feasibility=(
            ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION
        ),
        provenance={},
    )
    conflict_request = ReobservationRequest(
        request_id="req-conflict-proof",
        gap_ids=(gap.gap_id,),
        request_type="INVESTIGATE_EVIDENCE_CONFLICT",
        target_entity=dict(boundary.target_entity),
        target_region=dict(gap.affected_regions[0]),
        required_sensor_modalities=(),
        observation_goal="investigate conflict sources",
        observation_constraints=(),
        required_provenance=dict(boundary.required_provenance),
        completion_criteria={
            "required_evidence_type": "RESOLVED_EVIDENCE_CONFLICT",
            "requires_new_observation_after": {
                "ego_frame": (
                    boundary.prior_frame_ids[0]
                    if boundary.prior_frame_ids
                    else boundary.source_frame
                ),
            },
        },
        priority="HIGH",
        blocking_nodes=("plan_approach",),
        candidate_id=boundary.candidate_id,
        scene_revision=boundary.scene_revision,
        ego_frame_reference=(
            boundary.prior_frame_ids[0]
            if boundary.prior_frame_ids
            else boundary.source_frame
        ),
        status=RequestStatus.READY_FOR_OBSERVATION,
        provenance={},
    )
    enriched = replace(
        report,
        gaps=(gap,),
        unresolvable_gaps=(),
        reobservation_requests=(conflict_request,),
    )
    consumption = archived_case["consumer"].consume(enriched)
    assert consumption.consumed, consumption.rejected
    return consumption.consumed[0]


def _occluder(
    center: tuple[float, float, float],
    half: tuple[float, float, float] = (3.0, 5.0, 2.0),
) -> OccluderBox:
    return OccluderBox.from_pose(
        actor_id=77,
        role_name="test_occluder",
        type_id="vehicle.test",
        center=center,
        yaw_deg=0.0,
        half_extents=half,
        distance_m=1.0,
    )


def _forward_candidate() -> tuple[CameraCandidate, ...]:
    return (
        CameraCandidate(
            name="forward_only",
            offset=(1.0, 0.0, 1.5),
            pitch=-5.0,
            yaw=0.0,
            fov=100.0,
        ),
    )


def _captured_frame(sim_frame: int, sha: str = "a" * 64) -> dict:
    return {
        "view": "front",
        "frame_id": max(0, sim_frame - 2),
        "sim_frame": sim_frame,
        "timestamp_s": 1000.0 + sim_frame,
        "sha256": sha,
        "file_sha256": sha,
    }


def _associate(consumed, **overrides):
    kwargs = {
        "expected_ego_actor_id": 500,
        "captured_ego_actor_id": 500,
        "source_ego_actor_id": 101,
        "source_scene_id": consumed.scene_id,
        "captured_scene_id": consumed.scene_id,
        "source_scene_revision": consumed.scene_revision,
        "captured_scene_revision": "cap17-02b:capture:1",
        "coordinate_frame": consumed.coordinate_frame,
        "observed_modalities": consumed.required_sensor_modalities,
        "captured_frames": (
            _captured_frame((consumed.source_frame or 0) + 100),
        ),
        "prior_evidence_sha256": (),
        "file_sha256_check": {"frame.png": True},
        "captured_target_id": consumed.target_id,
        "captured_candidate_id": consumed.candidate_id,
    }
    kwargs.update(overrides)
    return associate_capture(consumed, **kwargs)


# ---------------------------------------------------------------------------
# Request consumer
# ---------------------------------------------------------------------------


def test_consumer_recovers_complete_gap(archived_case) -> None:
    consumption = archived_case["consumption"]
    assert consumption.summary["consumed_count"] == 1
    assert consumption.rejected == ()
    consumed = archived_case["consumed"]
    assert consumed.gap_ids
    assert len(consumed.gaps) == len(consumed.gap_ids)
    assert consumed.gaps[0].gap_type == GapType.TARGET_BOUNDARY_UNVERIFIED
    assert consumed.target_id == "east11"
    assert consumed.candidate_id
    assert consumed.source_frame is not None
    assert consumed.capture_allowed is True


def test_consumer_rejects_missing_gap(archived_case) -> None:
    payload = copy.deepcopy(archived_case["report"].to_metadata())
    payload["reobservation_requests"][0]["gap_ids"] = ["gap-missing"]
    consumption = archived_case["consumer"].consume(payload)
    assert consumption.consumed == ()
    assert "gap-missing" in consumption.missing_gap_ids
    assert any(
        reason.startswith("GAP_NOT_FOUND:")
        for item in consumption.rejected
        for reason in item.reasons
    )


def test_consumer_rejects_candidate_mismatch(archived_case) -> None:
    payload = copy.deepcopy(archived_case["report"].to_metadata())
    payload["reobservation_requests"][0]["candidate_id"] = "different-candidate"
    consumption = archived_case["consumer"].consume(payload)
    assert consumption.consumed == ()
    assert any(
        "CANDIDATE_ID_MISMATCH" in reason
        for item in consumption.rejected
        for reason in item.reasons
    )


def test_conflict_request_preserves_full_gap(archived_case) -> None:
    consumed = _consumed_conflict(archived_case)
    assert consumed.conflict_gap_ids
    assert consumed.capture_allowed is False
    gap = consumed.gaps[0]
    assert gap.gap_type == GapType.EVIDENCE_CONFLICT
    assert gap.affected_regions[0]["conflict_cell_ids"] == [
        "x1_y1",
        "x2_y1",
    ]
    plan = plan_reobservation(
        consumed,
        ego=archived_case["ego"],
        sensor_modalities=["rgb", "occupancy_grid"],
        floor_z_m=FLOOR_Z,
    )
    assert plan.status == ObservationPlanStatus.UNOBSERVABLE
    assert "EVIDENCE_CONFLICT_REQUIRES_RESOLUTION" in plan.reason_codes


def test_duplicate_request_id_is_not_double_consumed(archived_case) -> None:
    payload = copy.deepcopy(archived_case["report"].to_metadata())
    payload["reobservation_requests"].append(
        copy.deepcopy(payload["reobservation_requests"][0])
    )
    consumption = archived_case["consumer"].consume(payload)
    assert len(consumption.consumed) == 1
    assert consumption.duplicate_request_ids


# ---------------------------------------------------------------------------
# Observation planner
# ---------------------------------------------------------------------------


def test_sensor_modality_unavailable(archived_case) -> None:
    plan = plan_reobservation(
        archived_case["consumed"],
        ego=archived_case["ego"],
        sensor_modalities=[],
        floor_z_m=FLOOR_Z,
    )
    assert plan.status == ObservationPlanStatus.UNOBSERVABLE
    assert any(
        reason.startswith("SENSOR_MODALITY_UNAVAILABLE")
        for reason in plan.reason_codes
    )


def test_target_not_visible_requires_viewpoint_change(
    archived_case, monkeypatch
) -> None:
    import vln.carla.reobservation_capture as module

    monkeypatch.setattr(
        module, "build_observation_candidates", lambda ego, entity: _forward_candidate()
    )
    region = {
        **dict(archived_case["consumed"].target_region),
        "polygon_m": [
            [-21.0, -31.0],
            [-19.0, -31.0],
            [-19.0, -29.0],
            [-21.0, -29.0],
        ],
        "bbox_xy_m": [-21.0, -19.0, -31.0, -29.0],
    }
    consumed = replace(
        archived_case["consumed"],
        target_region=region,
        observation_region=region,
    )
    plan = plan_reobservation(
        consumed,
        ego=archived_case["ego"],
        sensor_modalities=["rgb"],
        floor_z_m=FLOOR_Z,
    )
    assert plan.status == ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE
    assert "TARGET_NOT_VISIBLE_FROM_CURRENT_EGO" in plan.reason_codes
    assert plan.requires_vehicle_motion is False


def test_occlusion_requires_viewpoint_change(
    archived_case, monkeypatch
) -> None:
    import vln.carla.reobservation_capture as module

    monkeypatch.setattr(
        module, "build_observation_candidates", lambda ego, entity: _forward_candidate()
    )
    plan = plan_reobservation(
        archived_case["consumed"],
        ego=archived_case["ego"],
        sensor_modalities=["rgb"],
        floor_z_m=FLOOR_Z,
        occluders=(_occluder((-6.0, -30.5, 7.0)),),
    )
    assert plan.status == ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE
    assert any(
        "OCCLUDED" in reason for reason in plan.reason_codes
    )
    assert plan.requires_vehicle_motion is False


def test_partial_observation_with_unknown_occlusion(
    archived_case, monkeypatch
) -> None:
    import vln.carla.reobservation_capture as module

    monkeypatch.setattr(
        module, "build_observation_candidates", lambda ego, entity: _forward_candidate()
    )
    plan = plan_reobservation(
        archived_case["consumed"],
        ego=archived_case["ego"],
        sensor_modalities=["rgb"],
        floor_z_m=FLOOR_Z,
        occluder_unknown=True,
    )
    assert plan.status == ObservationPlanStatus.PARTIAL_OBSERVATION_FEASIBLE
    assert "OCCLUSION_UNVERIFIED" in plan.reason_codes
    assert plan.requires_vehicle_motion is False


def test_occupancy_region_recovered_from_full_gap(archived_case) -> None:
    base = _consumed_occupancy(archived_case)
    request = ReobservationRequest(
        request_id="req-recovered",
        gap_ids=("gap-recovered",),
        request_type="OBSERVE_OCCUPANCY_REGION",
        target_entity=dict(base.target_entity),
        target_region={
            "coordinate_frame": base.coordinate_frame,
            "region_status": "CANDIDATE_ROUTE_CORRIDOR",
            "kind": "occupancy_cells",
            "bbox_xy_m": None,
            "cell_count": 0,
            "clearance_unknown_cell_ids": ["x14_y14", "x20_y19"],
        },
        required_sensor_modalities=("occupancy_grid",),
        observation_goal="recover from full gap",
        observation_constraints=(),
        required_provenance=dict(base.required_provenance),
        completion_criteria={
            "required_evidence_type": (
                "OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE"
            ),
            "requires_new_observation_after": {
                "ego_frame": base.source_frame,
            },
        },
        priority="HIGH",
        blocking_nodes=("plan_approach",),
        candidate_id=base.candidate_id,
        scene_revision=base.scene_revision,
        ego_frame_reference=base.source_frame,
        status=RequestStatus.READY_FOR_OBSERVATION,
        provenance={},
    )
    gap = EvidenceGap(
        gap_id="gap-recovered",
        gap_type=GapType.OCCUPANCY_UNKNOWN,
        severity="ERROR",
        status="OPEN",
        reason_codes=("CONNECTOR_UNKNOWN_POSE_COUNT",),
        description="planning-derived unknown",
        affected_target_ids=(base.target_id,),
        affected_node_ids=("plan_approach",),
        affected_candidate_ids=(base.candidate_id,),
        affected_regions=(
            {
                "coordinate_frame": base.coordinate_frame,
                "region_status": "CANDIDATE_ROUTE_CORRIDOR",
                "kind": "occupancy_cells",
                "bbox_xy_m": None,
                "clearance_unknown_cell_count": 2,
                "clearance_unknown_cell_ids": ["x14_y14", "x20_y19"],
            },
        ),
        source_issue_codes=("PLANNER:UNKNOWN",),
        source_evidence_ids=(),
        source_evidence_hashes=(),
        required_evidence=("OCCUPANCY_CLEARANCE_FOR_CANDIDATE_ROUTE",),
        observation_feasibility=ObservationFeasibility.OBSERVABLE,
        provenance={},
    )
    enriched = replace(
        archived_case["report"],
        gaps=(gap,),
        unresolvable_gaps=(),
        reobservation_requests=(request,),
    )
    consumption = archived_case["consumer"].consume(
        enriched,
        source_occupancy_grid={
            "origin_xy_m": [-14.2, -37.2],
            "step_m": 0.4,
        },
    )
    assert consumption.consumed
    consumed = consumption.consumed[0]
    assert consumed.region_recovery["status"] == "RECOVERED_FROM_FULL_GAP"
    assert consumed.observation_region["bbox_xy_m"] == [
        -8.6,
        -6.2,
        -31.6,
        -29.6,
    ]
    plan = plan_reobservation(
        consumed,
        ego=archived_case["ego"],
        sensor_modalities=["occupancy_grid"],
        floor_z_m=FLOOR_Z,
        occupancy_capture_polygon=OCC_POLYGON,
    )
    assert plan.status == ObservationPlanStatus.OBSERVATION_FEASIBLE
    assert plan.occupancy_capture_bbox is not None


def test_route_unknown_occupancy_plan(archived_case) -> None:
    consumed = _consumed_occupancy(archived_case)
    plan = plan_reobservation(
        consumed,
        ego=archived_case["ego"],
        sensor_modalities=["occupancy_grid"],
        floor_z_m=FLOOR_Z,
        occupancy_capture_polygon=OCC_POLYGON,
    )
    assert plan.status == ObservationPlanStatus.OBSERVATION_FEASIBLE
    assert plan.occupancy_capture_bbox is not None
    assert plan.selected_views == ()
    assert plan.requires_vehicle_motion is False


def test_occupancy_region_outside_capture_requires_viewpoint(
    archived_case,
) -> None:
    consumed = _consume_occupancy_outside(archived_case)
    plan = plan_reobservation(
        consumed,
        ego=archived_case["ego"],
        sensor_modalities=["occupancy_grid"],
        floor_z_m=FLOOR_Z,
        occupancy_capture_polygon=OCC_POLYGON,
    )
    assert plan.status == ObservationPlanStatus.REQUIRES_VIEWPOINT_CHANGE
    assert "REQUEST_REGION_OUTSIDE_OCCUPANCY_CAPTURE" in plan.reason_codes


def _consume_occupancy_outside(archived_case) -> object:
    base = _consumed_occupancy(archived_case)
    region = {
        **dict(base.target_region),
        "bbox_xy_m": [20.0, 22.0, 20.0, 22.0],
    }
    return replace(
        base,
        target_region=region,
        observation_region=region,
    )


# ---------------------------------------------------------------------------
# Association
# ---------------------------------------------------------------------------


def test_association_success(archived_case) -> None:
    report = _associate(archived_case["consumed"])
    assert report.status == AssociationStatus.ASSOCIATED
    assert report.failures == ()
    assert report.source_frame == archived_case["consumed"].source_frame


def test_frame_must_be_newer(archived_case) -> None:
    consumed = archived_case["consumed"]
    report = _associate(
        consumed,
        captured_frames=(_captured_frame(consumed.source_frame or 0),),
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert any(reason.startswith("FRAME_NOT_NEWER") for reason in report.failures)


def test_source_frame_unknown(archived_case) -> None:
    consumed = replace(archived_case["consumed"], source_frame=None)
    report = _associate(consumed)
    assert report.status == AssociationStatus.UNASSOCIATED
    assert "SOURCE_FRAME_UNKNOWN" in report.failures


def test_ego_actor_mismatch(archived_case) -> None:
    report = _associate(
        archived_case["consumed"], expected_ego_actor_id=999
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert any(
        reason.startswith("EGO_ACTOR_MISMATCH") for reason in report.failures
    )


def test_scene_id_mismatch(archived_case) -> None:
    report = _associate(
        archived_case["consumed"], captured_scene_id="other-scene"
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert any(
        reason.startswith("SCENE_ID_MISMATCH") for reason in report.failures
    )


def test_source_revision_cannot_be_reused(archived_case) -> None:
    consumed = archived_case["consumed"]
    report = _associate(
        consumed, captured_scene_revision=consumed.scene_revision
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert "SOURCE_SCENE_REVISION_REUSED" in report.failures


def test_coordinate_frame_mismatch(archived_case) -> None:
    report = _associate(
        archived_case["consumed"], coordinate_frame="lane_frame"
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert any(
        reason.startswith("COORDINATE_FRAME_MISMATCH")
        for reason in report.failures
    )


def test_missing_or_invalid_sha256(archived_case) -> None:
    consumed = archived_case["consumed"]
    report = _associate(
        consumed,
        captured_frames=(
            _captured_frame((consumed.source_frame or 0) + 100, sha=""),
        ),
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert "EVIDENCE_SHA256_MISSING_OR_INVALID" in report.failures


def test_file_sha256_mismatch(archived_case) -> None:
    report = _associate(
        archived_case["consumed"],
        file_sha256_check={"frame.png": False},
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert "SHA256_MISMATCH" in report.failures


def test_duplicate_prior_evidence(archived_case) -> None:
    consumed = archived_case["consumed"]
    sha = "b" * 64
    report = _associate(
        consumed,
        captured_frames=(_captured_frame((consumed.source_frame or 0) + 100, sha),),
        prior_evidence_sha256=(sha,),
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert "DUPLICATE_EVIDENCE" in report.failures


def test_target_and_candidate_mismatch(archived_case) -> None:
    report = _associate(
        archived_case["consumed"],
        captured_target_id="other-target",
        captured_candidate_id="other-candidate",
    )
    assert report.status == AssociationStatus.UNASSOCIATED
    assert any(
        reason.startswith("CAPTURED_TARGET_MISMATCH")
        for reason in report.failures
    )
    assert any(
        reason.startswith("CAPTURED_CANDIDATE_MISMATCH")
        for reason in report.failures
    )


def test_conflict_association_is_conflict(archived_case) -> None:
    consumed = _consumed_conflict(archived_case)
    report = _associate(
        consumed,
        observed_modalities=(),
        captured_frames=(_captured_frame((consumed.source_frame or 0) + 100),),
    )
    assert report.status == AssociationStatus.CONFLICT
    assert "EVIDENCE_CONFLICT_UNRESOLVED" in report.failures


# ---------------------------------------------------------------------------
# ObservationResult and persistence
# ---------------------------------------------------------------------------


def _build_result(archived_case, *, association=None):
    consumed = archived_case["consumed"]
    association = association or _associate(consumed)
    capture = {
        "failed": False,
        "partial": False,
        "evidence_refs": [
            {
                "kind": "rgb",
                "path": "/fake/frame.png",
                "sha256": "a" * 64,
                "file_sha256": "a" * 64,
            }
        ],
        "captured_frames": [_captured_frame((consumed.source_frame or 0) + 100)],
        "observed_modalities": ["rgb"],
        "missing_modalities": [],
        "failures": [],
        "sensor_provenance": [{"sensor_id": 1, "modality": "rgb"}],
        "provenance": {"vehicle_motion": "NONE"},
    }
    return build_observation_result(
        consumed,
        plan_metadata={"status": "OBSERVATION_FEASIBLE"},
        plan_status=ObservationPlanStatus.OBSERVATION_FEASIBLE,
        capture=capture,
        association=association,
        ego_pose_before={"x": 1.0, "y": 2.0},
        ego_pose_after={"x": 1.0, "y": 2.0},
        scene_id=association.scene_id or consumed.scene_id or "",
        scene_revision=association.scene_revision,
        source_scene_revision=consumed.scene_revision,
        ego_actor_id=500,
        source_ego_actor_id=101,
    )


def test_observation_result_persists(archived_case, tmp_path) -> None:
    result = _build_result(archived_case)
    assert result.status == ObservationStatus.OBSERVED
    assert result.association_status == AssociationStatus.ASSOCIATED
    path = result.save(tmp_path / "observation_result.json")
    loaded = ObservationResult.load(path)
    assert loaded.to_metadata() == result.to_metadata()
    assert loaded.request_id == archived_case["consumed"].request_id


def test_unassociated_result_is_partial(archived_case) -> None:
    association = _associate(
        archived_case["consumed"], expected_ego_actor_id=999
    )
    result = _build_result(archived_case, association=association)
    assert result.status == ObservationStatus.PARTIAL
    assert result.association_status == AssociationStatus.UNASSOCIATED


def test_no_mutation_of_original_report(archived_case) -> None:
    report = archived_case["report"]
    before = report.to_metadata()
    consumer = ReobservationRequestConsumer(
        expected_candidate_id=report.candidate_id,
        expected_scene_id=report.scene_id,
        expected_scene_revision=report.scene_revision,
        expected_target_id="east11",
    )
    consumption = consumer.consume(report)
    _associate(consumption.consumed[0])
    _build_result(archived_case)
    assert report.to_metadata() == before


# ---------------------------------------------------------------------------
# Fail-closed capture (MOCK_CARLA)
# ---------------------------------------------------------------------------


class _Vec:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self.x = x
        self.y = y
        self.z = z


class _Rot:
    def __init__(self, pitch=0.0, yaw=0.0, roll=0.0):
        self.pitch = pitch
        self.yaw = yaw
        self.roll = roll


class _Transform:
    def __init__(self):
        self.location = _Vec(-9.501655, -30.500017, 5.806543)
        self.rotation = _Rot(-0.26392, -1.4e-05, 0.003002)


class _Box:
    extent = _Vec(2.5, 0.94, 0.75)
    location = _Vec(0.0, 0.0, 0.0)
    rotation = _Rot()


class _FakeEgoActor:
    id = 500
    type_id = "vehicle.test"
    attributes = {"role_name": "vln_02b_ego"}
    bounding_box = _Box()

    def get_transform(self):
        return _Transform()

    def get_velocity(self):
        return _Vec()

    def get_angular_velocity(self):
        return _Vec()

    def get_acceleration(self):
        return _Vec()


class _Snapshot:
    frame = 5000
    timestamp = SimpleNamespace(elapsed_seconds=100.0)


class _FakeMap:
    name = "Carla/Maps/UndergroundCarPark"


class _FakeWorld:
    """MOCK_CARLA: only exercises the fail-closed capture path."""

    def get_map(self):
        return _FakeMap()

    def get_snapshot(self):
        return _Snapshot()

    def get_actors(self):
        return []

    def get_blueprint_library(self):
        raise RuntimeError("mock sensor creation failure")


def test_capture_failure_fails_closed(archived_case, tmp_path) -> None:
    result, plan, association, capture = execute_reobservation(
        archived_case["consumed"],
        world=_FakeWorld(),
        carla_module=SimpleNamespace(),
        ego_actor=_FakeEgoActor(),
        target_footprint=SimpleNamespace(),
        target_polygon=tuple(
            (float(point[0]), float(point[1]))
            for point in archived_case["consumed"].target_region["polygon_m"]
        ),
        ground_top_m=FLOOR_Z,
        body_bottom_m=5.90,
        body_top_m=7.40,
        out_dir=tmp_path,
        run_id="mock-fail",
        occupancy_capture_polygon=OCC_POLYGON,
    )
    assert result.status == ObservationStatus.FAILED
    assert result.association_status == AssociationStatus.UNASSOCIATED
    assert capture["failures"]
    assert (tmp_path / "observation_result.json").exists()
    assert (tmp_path / "observation_plan.json").exists()
    assert (tmp_path / "association.json").exists()