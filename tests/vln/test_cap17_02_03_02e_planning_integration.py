"""CAP-17.02-03-02E tests: evidence-driven production planning integration.

The bay03 fixture builds the real production plan/graph/validator chain. The
real 02C Fusion A/B artifacts are the regression inputs for the candidate
decision and for the production integration helper. No CARLA, Kernel session,
permit or motion is used.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import evidence_planning as evidence_planning_module
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import generate_approach_endpoints
from vln.carla.evidence_fusion import (
    BoundaryEdgeFusion,
    BoundaryEdgeStatus,
    BoundaryStatus,
    FusionResult,
    FusionStatus,
    TargetBoundaryFusion,
)
from vln.carla.evidence_planning import (
    BundleBuildStatus,
    EvidenceTaskInput,
    EvidenceTaskStatus,
    build_evidence_revalidation_bundle,
    build_evidence_round_gate,
    plan_evidence_driven_regeneration,
    run_evidence_parking_task,
)
from vln.carla.evidence_revalidation import (
    EdgeRevalidation,
    EvidenceAssociation,
    EvidenceRevalidationBundle,
    GraphRevalidationResult,
    NormalizedFusionEvidence,
    RevalidationStatus,
    SceneRevisionCompatibility,
    decide_candidate_evidence,
    revalidate_graph_with_fusion,
)
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.rejection_regeneration import (
    CLASS_BLOCKED_EVIDENCE,
    CLASS_EVIDENCE_CONFLICT,
    CLASS_SCENE_REVISION_INCOMPATIBLE,
    TERMINATION_EVIDENCE_CONFLICT,
    TERMINATION_EVIDENCE_INCOMPATIBLE,
    TERMINATION_PENDING_EVIDENCE,
    CandidateRejection,
    plan_rejection_driven_regeneration,
)
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    OccupancyEvidence,
    integrate_pose_conditioned_skills,
    revalidate_integration_graph,
)
from vln.carla.scene_understanding import (
    ImageEvidence,
    SceneEvidenceBundle,
    parse_scene_understanding,
)
from vln.skills.builtin import build_default_registry
from vln.skills.evidence_gap import (
    EvidenceGap,
    EvidenceGapReport,
    GapStatus,
    GapType,
    ReobservationRequest,
    RequestStatus,
    _completion_criteria,
)
from vln.skills.graph import SkillGraph
from vln.skills.reobservation import (
    AssociationReport,
    AssociationStatus,
    ObservationResult,
    build_observation_result,
)
from vln.skills.validator import ValidationResult

REPO_ROOT = Path(__file__).resolve().parents[2]
A_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-A-boundary"
B_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-B-route-unknown"
A_FUSION = REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-A-boundary"
B_FUSION = REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-B-occupancy"
TS = "2026-12-05T00:00:00+00:00"
ANSWER = """SceneSummary: Verified production bay with a measured Entry arc.
EgoGrounding: AVAILABLE
TargetBayId: bay03
TargetGrounding: GROUNDED
Occupancy: UNKNOWN
NavigableSpace: CLEAR
ParkingTask: REQUEST_OBSERVATION
Requirements: APPROACH;ALIGNMENT;ENTRY;POSE_REFINEMENT
Confidence: 0.8
Uncertainties: Occupancy unknown
MissingEvidence: Occupancy
Conflicts: NONE
Replan: NONE"""


def _json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _registry():
    return build_default_registry()


def _ego() -> EgoObservation:
    return EgoObservation(
        actor_id=9001,
        type_id="vehicle.test",
        role_name="vln_test_ego",
        map_name="Carla/Maps/UndergroundCarPark",
        x=-4.0,
        y=-15.0,
        z=5.785,
        yaw_deg=-90.0,
        pitch_deg=0.0,
        roll_deg=0.0,
        linear_velocity_mps={"x": 0.0, "y": 0.0, "z": 0.0},
        angular_velocity_deg_s={"x": 0.0, "y": 0.0, "z": 0.0},
        acceleration_mps2={"x": 0.0, "y": 0.0, "z": 0.0},
        speed_mps=0.0,
        bounding_box={"extent_m": {"x": 2.5, "y": 0.94, "z": 0.75}},
        frame=100,
        captured_at_utc=TS,
    )


def _occupancy() -> OccupancyEvidence:
    grid = CellGrid(
        -13.0,
        -25.0,
        0.2,
        65,
        75,
        tuple(["KNOWN_CLEAR_AT_TESTED_QUERY"] * (65 * 75)),
    )
    view = ObservationView(
        observation_id="occ",
        source="test_fixture",
        timestamp_utc=TS,
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=(-4.0, -15.0),
        viewpoint_yaw_deg=-90.0,
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id="bay03-test",
        captured_at_utc=TS,
        source_run_id="bay03-run",
        frame_before=100,
        frame_after=100,
        source="test_fixture",
        views=(view,),
        evidence_refs=("occupancy:bay03",),
    )


def _bundle(ego: EgoObservation) -> SceneEvidenceBundle:
    image = ImageEvidence(
        image_id="front",
        path="/fake/front.png",
        sha256="a" * 64,
        width=960,
        height=540,
        frame_id=99,
        sim_frame=100,
        timestamp_s=100.0,
        camera_transform={"world": {"location_m": {"x": -4.0, "y": -15.0}}},
        role="ego_front",
    )
    return SceneEvidenceBundle(
        scene_id="bay03-test",
        captured_at_utc=TS,
        map_name="Carla/Maps/UndergroundCarPark",
        carla_endpoint="127.0.0.1:2000",
        snapshot_id="snapshot-bay03",
        snapshot_frame=100,
        snapshot_frame_end=100,
        snapshot_status="COMPLETE",
        images=(image,),
        ego={
            "status": "AVAILABLE",
            "pose": {
                "x": round(ego.x, 6),
                "y": round(ego.y, 6),
                "z": round(ego.z, 6),
                "yaw_deg": round(ego.yaw_deg, 6),
            },
        },
        scene_geometry={},
        target={
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "approach_node_id": "park_entry",
        },
        obstacles={"static_count": 0},
        occupancy={
            "status": "UNKNOWN",
            "grid_available": True,
            "unknown_cell_count": 0,
        },
        limitations=(),
    )


@pytest.fixture(scope="module")
def bay03_case() -> dict:
    target = bay03_alignment_target(task_id="cap17-02-03-02e-test")
    endpoints = generate_approach_endpoints(target)
    bad = tuple(e for e in endpoints if abs(e.lateral_m) > 0.14)
    ego = _ego()
    occupancy = _occupancy()
    result = plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=len(bad),
        max_candidates=24,
        round1_endpoints=bad,
    )
    plan = result.final_plan
    bundle = _bundle(ego)
    understanding = parse_scene_understanding(ANSWER)
    integration = integrate_pose_conditioned_skills(
        plan,
        bundle,
        understanding,
        instruction="请停到 B03 车位",
    )
    return {
        "target": target,
        "ego": ego,
        "occupancy": occupancy,
        "bad": bad,
        "result": result,
        "plan": plan,
        "bundle": bundle,
        "understanding": understanding,
        "integration": integration,
    }


# ----------------------------------------------------------------------
# A. Automatic production revalidation
# ----------------------------------------------------------------------


def _matching_bundle(
    *, bay03_case: dict, tmp_path: Path
) -> EvidenceRevalidationBundle:
    plan = bay03_case["plan"]
    integration = bay03_case["integration"]
    contract = integration.candidate_contract
    graph = integration.scene_graph_result.composition.graph
    validation = integration.graph_validation
    assert contract is not None and graph is not None and validation is not None

    frame_path = tmp_path / "frame.png"
    frame_path.write_bytes(b"e2e-frame")
    frame_sha = hashlib.sha256(frame_path.read_bytes()).hexdigest()
    scene_id = plan.scene_id
    revision = f"{scene_id}:rev1"
    polygon = tuple(
        (round(float(x), 6), round(float(y), 6))
        for x, y in plan.target.alignment_target.bay_polygon
    )
    region = {
        "kind": "target_boundary_polygon",
        "region_status": "ESTIMATED_UNVERIFIED",
        "target_id": plan.target.bay_id,
        "polygon_m": [[x, y] for x, y in polygon],
        "bbox_xy_m": [
            min(x for x, _ in polygon),
            max(x for x, _ in polygon),
            min(y for _, y in polygon),
            max(y for _, y in polygon),
        ],
    }
    gap_id = "gap-e2e-boundary"
    request_id = "req-e2e-boundary"
    observation_id = "obs-e2e-boundary"
    fusion_id = "fusion-e2e-boundary"
    gap = EvidenceGap(
        gap_id=gap_id,
        gap_type=GapType.TARGET_BOUNDARY_UNVERIFIED,
        severity="ERROR",
        status=GapStatus.OPEN,
        reason_codes=("PENDING_BOUNDARY_VERIFICATION",),
        description="test boundary gap",
        affected_target_ids=(plan.target.bay_id,),
        affected_node_ids=("plan_approach",),
        affected_candidate_ids=(contract.candidate_id,),
        affected_regions=(region,),
        source_issue_codes=(),
        source_evidence_ids=(),
        source_evidence_hashes=(),
        required_evidence=("VERIFIED_TARGET_BOUNDARY",),
        observation_feasibility="OBSERVABLE",
        provenance={"source": "test"},
    )
    request = ReobservationRequest(
        request_id=request_id,
        gap_ids=(gap_id,),
        request_type="VERIFY_TARGET_BOUNDARY",
        target_entity={"target_id": plan.target.bay_id},
        target_region=region,
        required_sensor_modalities=("rgb",),
        observation_goal="verify the target boundary",
        observation_constraints=(),
        required_provenance={},
        completion_criteria={
            "required_evidence_type": "VERIFIED_TARGET_BOUNDARY",
            "requires_scene_revision_match": True,
            "requires_geometry_consistency": True,
            "must_not_promote_unknown": True,
            "must_not_promote_estimated_geometry": True,
        },
        priority="HIGH",
        blocking_nodes=("plan_approach",),
        candidate_id=contract.candidate_id,
        scene_revision=revision,
        ego_frame_reference=100,
        status=RequestStatus.READY_FOR_OBSERVATION,
        provenance={"source": "test"},
    )
    observation = ObservationResult(
        observation_id=observation_id,
        request_id=request_id,
        gap_ids=(gap_id,),
        gap_metadata=(),
        target_id=plan.target.bay_id,
        candidate_id=contract.candidate_id,
        scene_id=scene_id,
        scene_revision=revision,
        source_scene_revision=revision,
        status="OBSERVED",
        observed_modalities=("rgb",),
        missing_modalities=(),
        source_frame=200,
        captured_frames=(
            {
                "view": "test",
                "frame_id": 201,
                "sim_frame": 201,
                "timestamp_s": 201.0,
                "sha256": frame_sha,
                "file_sha256": frame_sha,
                "path": str(frame_path),
                "sensor_id": 1,
            },
        ),
        ego_actor_id=9001,
        source_ego_actor_id=9001,
        ego_pose_before={"frame": 200},
        ego_pose_after={"frame": 202},
        sensor_provenance=({"sensor_id": 1, "modality": "rgb"},),
        evidence_refs=(
            {"kind": "rgb", "path": str(frame_path), "sha256": frame_sha},
        ),
        association_status=AssociationStatus.ASSOCIATED,
        association_checks={
            "scene_id_matches": True,
            "coordinate_frame_matches": True,
            "ego_actor_matches": True,
            "target_id_matches": True,
            "candidate_id_matches": True,
            "captured_frames_present": True,
            "new_frame_after_source": True,
            "prior_evidence_not_reused": True,
            "evidence_sha256_present": True,
            "required_modalities_observed": True,
        },
        failure_reasons=(),
        observation_plan={},
        capture_provenance={"vehicle_motion": "NONE"},
    )
    edges = tuple(
        BoundaryEdgeFusion(
            edge_index=index,
            start=polygon[index],
            end=polygon[(index + 1) % len(polygon)],
            status=BoundaryEdgeStatus.VERIFIED,
            supports=(),
            source_visible_frame_ids=(),
            new_verified_frame_ids=(201,),
            visible=True,
            occlusion_verified=True,
            reasons=(),
            evidence_ids=(frame_sha,),
        )
        for index in range(len(polygon))
    )
    boundary = TargetBoundaryFusion(
        target_id=plan.target.bay_id,
        polygon=polygon,
        requested=True,
        status=BoundaryStatus.VERIFIED,
        source_verified_boundary=True,
        source_geometry_status="test_measured_boundary",
        source_unresolved=(),
        edges=edges,
        verified_edge_indices=tuple(range(len(edges))),
        partial_edge_indices=(),
        unverified_edge_indices=(),
        conflict_edge_indices=(),
        evidence_ids=(frame_sha,),
        reasons=("ALL_EDGES_MEASURED_AND_OBSERVED",),
        provenance={},
    )
    fusion = FusionResult(
        schema="vln.carla.evidence_fusion.v1",
        fusion_id=fusion_id,
        status=FusionStatus.COMPLETE,
        target_id=plan.target.bay_id,
        candidate_id=contract.candidate_id,
        scene_id=scene_id,
        scene_revisions=(revision,),
        input_observation_ids=(observation_id,),
        input_request_ids=(request_id,),
        input_gap_ids=(gap_id,),
        source_report_fingerprint=graph.fingerprint(),
        boundary=boundary,
        occupancy=None,
        conflicts=(),
        unresolved=(),
        input_errors=(),
        summary={
            "boundary_status": "VERIFIED",
            "conflict_count": 0,
            "unresolved_count": 0,
        },
        provenance={
            "boundary_frame_sha256": [frame_sha],
            "report_scene_id": scene_id,
            "report_scene_revision": revision,
            "report_candidate_id": contract.candidate_id,
            "inputs": {},
        },
    )
    report = EvidenceGapReport(
        analysis_status="COMPLETE",
        scene_id=scene_id,
        scene_revision=revision,
        ego_actor_id=plan.ego.actor_id,
        ego_frame=plan.ego.frame,
        graph_id=graph.graph_id,
        graph_fingerprint=graph.fingerprint(),
        candidate_id=contract.candidate_id,
        contract_id=contract.contract_id,
        validator_ok=validation.ok,
        validator_execution_ready=validation.execution_ready,
        validator_issue_codes=tuple(
            issue.code for issue in validation.errors
        ),
        validator_warnings=tuple(
            issue.to_dict() for issue in validation.warnings
        ),
        validator_node_statuses=dict(validation.node_statuses),
        validator_checks=dict(validation.checks),
        graph_readiness="PENDING_EVIDENCE",
        gaps=(gap,),
        unresolvable_gaps=(),
        unassociated_evidence=(),
        reobservation_requests=(request,),
        generated_at_utc=TS,
        provenance={"source": "test"},
    )
    return EvidenceRevalidationBundle(
        report=report,
        fusion=fusion,
        observations=(observation,),
        requests=(request,),
        repo_root=tmp_path,
        verify_files=True,
    )


def test_integrate_without_evidence_is_backward_compatible(bay03_case) -> None:
    integration = bay03_case["integration"]
    assert integration.graph_revalidation is None
    assert integration.candidate_evidence_decision is None


def test_integration_automatically_calls_production_revalidation(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    integration = integrate_pose_conditioned_skills(
        bay03_case["plan"],
        bay03_case["bundle"],
        bay03_case["understanding"],
        instruction="请停到 B03 车位",
        evidence_revalidation=evidence,
    )
    assert isinstance(integration.graph_revalidation, GraphRevalidationResult)
    assert integration.graph_revalidation.association.chain_valid is True
    assert integration.candidate_evidence_decision is not None
    requirement = next(
        item
        for item in integration.graph_revalidation.normalization.requirements
        if item.requirement_id == "VERIFIED_TARGET_BOUNDARY"
    )
    assert requirement.status == "SATISFIED"
    assert integration.status in ("EVIDENCE_PENDING", "INTEGRATED")
    assert integration.to_metadata()["graph_revalidation"] is not None
    assert integration.to_metadata()["candidate_evidence_decision"] is not None


def test_revalidation_failure_never_passes_a_candidate(
    bay03_case, tmp_path, monkeypatch
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)

    def explode(**kwargs):
        raise RuntimeError("forced revalidation failure")

    monkeypatch.setattr(
        "vln.carla.scene_adaptive_planning.revalidate_graph_with_fusion",
        explode,
    )
    integration = integrate_pose_conditioned_skills(
        bay03_case["plan"],
        bay03_case["bundle"],
        bay03_case["understanding"],
        instruction="请停到 B03 车位",
        evidence_revalidation=evidence,
    )
    assert integration.graph_revalidation is None
    assert integration.candidate_evidence_decision is None
    assert integration.status != "INTEGRATED"
    assert any(
        reason.startswith("REVALIDATION_FAILED")
        for reason in integration.reasons
    )


# ----------------------------------------------------------------------
# B. Real 02C candidate decisions
# ----------------------------------------------------------------------


def _real_case(kind: str) -> dict:
    base = A_DIR if kind == "A" else B_DIR
    fusion_dir = A_FUSION if kind == "A" else B_FUSION
    graph = SkillGraph.from_dict(_json(base / "source_02a/skill_graph.json"))
    report = EvidenceGapReport.load(
        base / "source_02a/evidence_gap_report.json",
        requests_path=base / "source_02a/reobservation_requests.json",
    )
    observation = ObservationResult.load(base / "observation_result.json")
    fusion = FusionResult.from_metadata(_json(fusion_dir / "fusion_result.json"))
    validation = ValidationResult.from_dict(
        _json(base / "source_02a/validator_result.json")
    )
    return {
        "graph": graph,
        "report": report,
        "observation": observation,
        "fusion": fusion,
        "validation": validation,
    }


def test_real_02c_a_cannot_accept_the_candidate() -> None:
    case = _real_case("A")
    bundle = EvidenceRevalidationBundle(
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
    )
    revalidation, decision, reasons = revalidate_integration_graph(
        graph=case["graph"],
        validation=case["validation"],
        evidence_revalidation=bundle,
        registry=_registry(),
        facts=dict(case["graph"].metadata.get("facts") or {}),
        candidate_id=case["report"].candidate_id or "",
    )
    assert revalidation is not None and decision is not None
    assert revalidation.status == "REJECTED"
    assert decision.accepted is False
    assert decision.executable is False
    assert "SCENE_REVISION_INCOMPATIBLE" in decision.rejection_codes
    assert "PENDING_BOUNDARY" in decision.rejection_codes
    assert "EVIDENCE_CONFLICT" in decision.rejection_codes
    assert decision.final_validation_id == case["validation"].validation_id
    assert reasons


def test_real_02c_b_cannot_accept_the_candidate() -> None:
    case = _real_case("B")
    bundle = EvidenceRevalidationBundle(
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
    )
    revalidation, decision, _ = revalidate_integration_graph(
        graph=case["graph"],
        validation=case["validation"],
        evidence_revalidation=bundle,
        registry=_registry(),
        facts=dict(case["graph"].metadata.get("facts") or {}),
        candidate_id=case["report"].candidate_id or "",
    )
    assert revalidation is not None and decision is not None
    assert revalidation.status == "REJECTED"
    assert decision.accepted is False
    assert "UNKNOWN_CLEARANCE" in decision.rejection_codes
    assert "SCENE_REVISION_INCOMPATIBLE" in decision.rejection_codes
    assert "EVIDENCE_CONFLICT" in decision.rejection_codes
    assert "new_occupancy_observation" in decision.required_evidence
    assert decision.final_validation_id == case["validation"].validation_id


def test_explicit_forward_revision_proof_closes_normal_reobservation() -> None:
    case = _real_case("A")
    request = case["report"].reobservation_requests[0]
    request = replace(
        request,
        completion_criteria={
            **request.completion_criteria,
            "requires_scene_revision_match": False,
        },
    )
    report = replace(
        case["report"], reobservation_requests=(request,)
    )
    observation = case["observation"]
    proof = SceneRevisionCompatibility(
        scene_id=report.scene_id,
        source_revision=report.scene_revision,
        observed_revision=observation.scene_revision,
        proof="observer_association_same_scene_new_frame",
        trusted=True,
        scope=("boundary", "occupancy"),
    )
    revalidation = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=_registry(),
        report=report,
        fusion=case["fusion"],
        observations=(observation,),
        previous_validation=case["validation"],
        revision_proofs=(proof,),
    )
    assert revalidation.association.scene_revision_compatible is True
    assert revalidation.applied is True
    assert revalidation.status == RevalidationStatus.CONFLICT
    decision = decide_candidate_evidence(
        revalidation, candidate_id=report.candidate_id or ""
    )
    assert "SCENE_REVISION_INCOMPATIBLE" not in decision.rejection_codes
    assert "EVIDENCE_CONFLICT" in decision.rejection_codes
    assert decision.accepted is False


def _synthetic_revalidation(*, ready: bool) -> GraphRevalidationResult:
    final = ValidationResult(
        graph_id="g",
        ok=ready,
        execution_ready=ready,
        issues=(),
        node_statuses={"n": "READY"},
        checks={},
        context_types_checked=True,
        graph_fingerprint="fp",
    )
    previous = replace(final, ok=False, execution_ready=False)
    association = EvidenceAssociation.from_metadata(
        {
            "graph_id": "g",
            "graph_fingerprint": "fp",
            "graph_candidate_id": "candidate",
            "chain_valid": True,
            "scene_revision_compatible": True,
            "fusion_status": "COMPLETE",
            "affected_node_ids": ["n"],
            "affected_edge_ids": [],
        }
    )
    normalization = NormalizedFusionEvidence(
        fusion_id="f",
        target_id="t",
        applied=True,
        requirements=(),
        boundary={},
        occupancy={},
        conflicts=(),
        fallback={},
        geometry={"consistent": True, "reasons": []},
        scene_revision={"compatible": True},
        unresolved=(),
        reasons=(),
    )
    return GraphRevalidationResult(
        schema="vln.skills.graph_revalidation.v1",
        revalidation_id="reval-synthetic",
        status=RevalidationStatus.APPLIED,
        graph_id="g",
        scene_id="s",
        scene_revision="rev",
        scene_revisions=("rev",),
        previous_validation_id=previous.validation_id,
        previous_validation=previous,
        final_validation=final,
        fusion_ids=("f",),
        gap_ids=(),
        request_ids=(),
        observation_ids=(),
        sensor_frames=(),
        source_sha256={},
        affected_node_ids=("n",),
        affected_edge_ids=(),
        association=association,
        normalization=normalization,
        node_revalidations=(),
        edge_revalidations=(),
        validator_version="v",
        applied=True,
        reasons=(),
        created_at_utc=TS,
    )


def _rejected_previous_ready() -> GraphRevalidationResult:
    base = _synthetic_revalidation(ready=True)
    return replace(
        base,
        status=RevalidationStatus.REJECTED,
        previous_validation=base.final_validation,
        previous_validation_id=base.final_validation.validation_id,
        final_validation=base.final_validation,
        applied=False,
    )


def test_rejected_never_accepts_even_with_previous_ready() -> None:
    decision = decide_candidate_evidence(
        _rejected_previous_ready(), candidate_id="candidate"
    )
    assert decision.execution_ready is True
    assert decision.evidence_applied is False
    assert decision.accepted is False
    assert decision.executable is False
    assert decision.validation_status == "REJECTED"
    assert "EVIDENCE_REJECTED" in decision.rejection_codes


def test_rejected_with_empty_requirement_list_still_has_rejection_codes() -> None:
    rejected = _rejected_previous_ready()
    assert rejected.normalization.requirements == ()
    decision = decide_candidate_evidence(rejected, candidate_id="candidate")
    assert decision.accepted is False
    assert decision.rejection_codes
    assert "EVIDENCE_REJECTED" in decision.rejection_codes


def test_rejected_with_compatible_revision_still_rejects() -> None:
    rejected = _rejected_previous_ready()
    assert rejected.association.scene_revision_compatible is True
    decision = decide_candidate_evidence(rejected, candidate_id="candidate")
    assert decision.accepted is False
    assert decision.scene_revision_incompatible is False
    assert "EVIDENCE_REJECTED" in decision.rejection_codes


def test_rejected_with_nonempty_codes_preserves_them() -> None:
    case = _real_case("A")
    revalidation = revalidate_integration_graph(
        graph=case["graph"],
        validation=case["validation"],
        evidence_revalidation=EvidenceRevalidationBundle(
            report=case["report"],
            fusion=case["fusion"],
            observations=(case["observation"],),
        ),
        registry=_registry(),
        facts=dict(case["graph"].metadata.get("facts") or {}),
        candidate_id=case["report"].candidate_id or "",
    )[0]
    decision = decide_candidate_evidence(
        revalidation, candidate_id=case["report"].candidate_id or ""
    )
    assert decision.accepted is False
    assert "EVIDENCE_CONFLICT" in decision.rejection_codes
    assert "SCENE_REVISION_INCOMPATIBLE" in decision.rejection_codes


def test_candidate_revalidation_identity_mismatch_rejects() -> None:
    decision = decide_candidate_evidence(
        _synthetic_revalidation(ready=True), candidate_id="another-candidate"
    )
    assert decision.accepted is False
    assert decision.identity_matched is False
    assert "CANDIDATE_REVALIDATION_IDENTITY_MISMATCH" in decision.rejection_codes
    assert decision.validation_status == "REJECTED"


def test_ready_production_validation_can_accept_the_candidate() -> None:
    decision = decide_candidate_evidence(
        _synthetic_revalidation(ready=True), candidate_id="candidate"
    )
    assert decision.accepted is True
    assert decision.executable is True
    assert decision.validation_status == "READY"
    assert decision.rejection_codes == ()


def test_edge_adapter_never_substitutes_for_the_validator() -> None:
    # The production validator alone says READY, but the derived Entry edge
    # still lacks swept-path evidence: it must not be promoted to executable.
    blocked = replace(
        _synthetic_revalidation(ready=True),
        edge_revalidations=(
            EdgeRevalidation(
                edge_id="a->b",
                source_node_id="a",
                target_node_id="b",
                kind="dependency",
                ports=(),
                status="BLOCKED_SAFETY",
                requirement_ids=(),
                reasons=("SWEPT_PATH_CLEARANCE_NOT_EVIDENCED",),
            ),
        ),
    )
    decision = decide_candidate_evidence(blocked, candidate_id="candidate")
    assert decision.execution_ready is True
    assert decision.accepted is False
    assert decision.executable is False
    assert decision.validation_status == "BLOCKED_SAFETY"
    assert decision.swept_path_required is True
    assert "SWEPT_PATH_REQUIRED" in decision.rejection_codes
    assert "a->b" in decision.blocking_edge_ids


def test_node_ready_alone_does_not_accept_the_candidate() -> None:
    case = _real_case("A")
    decision = decide_candidate_evidence(
        revalidate_integration_graph(
            graph=case["graph"],
            validation=case["validation"],
            evidence_revalidation=EvidenceRevalidationBundle(
                report=case["report"],
                fusion=case["fusion"],
                observations=(case["observation"],),
            ),
            registry=_registry(),
            facts=dict(case["graph"].metadata.get("facts") or {}),
            candidate_id=case["report"].candidate_id or "",
        )[0],
        candidate_id=case["report"].candidate_id or "",
    )
    # The archived graph has a READY plan_approach node but is not ready.
    assert decision.accepted is False
    assert decision.execution_ready is False


# ----------------------------------------------------------------------
# C. Evidence round gate and bounded regeneration
# ----------------------------------------------------------------------


def _gate_rejection(
    plan, round_index: int, classes: tuple[str, ...]
) -> CandidateRejection:
    candidate = plan.selected or plan.focus
    assert candidate is not None
    return CandidateRejection(
        rejection_id=f"E{round_index}:{candidate.candidate_id}:" + "+".join(classes),
        candidate_id=candidate.candidate_id,
        generation_round=round_index,
        production_classification="EVIDENCE_REJECTED",
        classes=classes,
        rejection_reasons=("test evidence rejection",),
        evidence={"source": "test"},
        candidate_geometry={
            "candidate_id": candidate.candidate_id,
            "staging_endpoint_id": candidate.staging_pose.get("endpoint_id"),
            "staging_x": candidate.staging_pose.get("x"),
            "staging_y": candidate.staging_pose.get("y"),
            "entry_status": (candidate.entry or {}).get("status"),
        },
        source="EVIDENCE_REVALIDATION",
    )


def test_evidence_conflict_gate_stops_regeneration(bay03_case) -> None:
    result = plan_rejection_driven_regeneration(
        bay03_case["target"],
        bay03_case["ego"],
        bay03_case["occupancy"],
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
        round_gate=lambda plan, round_index: _gate_rejection(
            plan, round_index, (CLASS_EVIDENCE_CONFLICT,)
        ),
    )
    assert result.termination == TERMINATION_EVIDENCE_CONFLICT
    assert len(result.rounds) == 1
    assert result.rounds[0].evidence_rejected is True
    assert result.selected is None


def test_scene_revision_gate_stops_regeneration(bay03_case) -> None:
    result = plan_rejection_driven_regeneration(
        bay03_case["target"],
        bay03_case["ego"],
        bay03_case["occupancy"],
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
        round_gate=lambda plan, round_index: _gate_rejection(
            plan, round_index, (CLASS_SCENE_REVISION_INCOMPATIBLE,)
        ),
    )
    assert result.termination == TERMINATION_EVIDENCE_INCOMPATIBLE
    assert result.selected is None


def test_pending_evidence_gate_is_bounded(bay03_case) -> None:
    result = plan_rejection_driven_regeneration(
        bay03_case["target"],
        bay03_case["ego"],
        bay03_case["occupancy"],
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
        round_gate=lambda plan, round_index: _gate_rejection(
            plan, round_index, (CLASS_BLOCKED_EVIDENCE,)
        ),
    )
    assert result.termination == TERMINATION_PENDING_EVIDENCE
    assert 1 <= len(result.rounds) <= 2
    assert result.selected is None
    assert "unresolved_evidence_requirements" in result.required_evidence
    assert all(round_.evidence_rejected for round_ in result.rounds)


def test_gate_revalidates_each_regenerated_candidate_independently(
    bay03_case,
) -> None:
    seen: list[tuple[int, str, int]] = []

    def gate(plan, round_index):
        candidate = plan.selected or plan.focus
        assert candidate is not None
        seen.append((round_index, candidate.candidate_id, id(plan)))
        return _gate_rejection(
            plan, round_index, (CLASS_BLOCKED_EVIDENCE,)
        )

    result = plan_rejection_driven_regeneration(
        bay03_case["target"],
        bay03_case["ego"],
        bay03_case["occupancy"],
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
        round_gate=gate,
    )
    assert seen
    assert len(seen) == len(result.rounds)
    assert len({entry[2] for entry in seen}) == len(seen)
    assert result.selected is None
    for round_, (round_index, candidate_id, _) in zip(result.rounds, seen):
        assert round_.round_index == round_index
        evidence = [
            rejection
            for rejection in round_.rejections
            if rejection.source == "EVIDENCE_REVALIDATION"
        ]
        assert evidence
        assert evidence[0].candidate_id == candidate_id


def test_production_revalidation_gate_maps_codes_to_existing_vocabulary(
    bay03_case, monkeypatch
) -> None:
    case = _real_case("A")
    revalidation, decision, _ = revalidate_integration_graph(
        graph=case["graph"],
        validation=case["validation"],
        evidence_revalidation=EvidenceRevalidationBundle(
            report=case["report"],
            fusion=case["fusion"],
            observations=(case["observation"],),
        ),
        registry=_registry(),
        facts=dict(case["graph"].metadata.get("facts") or {}),
        candidate_id=case["report"].candidate_id or "",
    )
    monkeypatch.setattr(
        evidence_planning_module,
        "integrate_pose_conditioned_skills",
        lambda *args, **kwargs: SimpleNamespace(
            status="EVIDENCE_PENDING",
            reasons=("INTEGRATION_EVIDENCE_PENDING",),
            candidate_evidence_decision=decision,
        ),
    )
    gate = build_evidence_round_gate(
        bundle=None,
        understanding=None,
        evidence_revalidation=SimpleNamespace(),
        instruction="test",
    )
    assert gate is not None
    rejection = gate(bay03_case["plan"], 1)
    assert rejection is not None
    assert rejection.source == "EVIDENCE_REVALIDATION"
    assert CLASS_EVIDENCE_CONFLICT in rejection.classes
    assert "PENDING_BOUNDARY" in rejection.classes


def test_gate_is_absent_without_evidence_bundle() -> None:
    assert (
        build_evidence_round_gate(
            bundle=None,
            understanding=None,
            evidence_revalidation=None,
            instruction="test",
        )
        is None
    )


# ----------------------------------------------------------------------
# D. Revision closure
# ----------------------------------------------------------------------


def test_new_observation_emits_explicit_revision_compatibility_proof() -> None:
    association = AssociationReport(
        status=AssociationStatus.ASSOCIATED,
        checks={
            "scene_id_matches": True,
            "new_frame_after_source": True,
            "evidence_sha256_present": True,
        },
        failures=(),
        source_frame=100,
        captured_frames=({"sim_frame": 200},),
        evidence_sha256=("a" * 64,),
        scene_id="scene",
        scene_revision="rev2",
        coordinate_frame="world",
        observed_modalities=("rgb",),
        missing_modalities=(),
        ego_actor_id=500,
        source_ego_actor_id=101,
        conflict_gap_ids=(),
    )
    consumed = SimpleNamespace(
        request_id="req",
        gap_ids=("gap",),
        gaps=(),
        target_id="target",
        candidate_id="candidate",
    )
    capture = {
        "failed": False,
        "partial": False,
        "evidence_refs": [],
        "captured_frames": [{"sim_frame": 200}],
        "observed_modalities": ["rgb"],
        "missing_modalities": [],
        "failures": [],
        "sensor_provenance": [],
        "provenance": {
            "scene_id": "scene",
            "scene_revision": "rev2",
            "source_scene_revision": "rev1",
            "vehicle_motion": "NONE",
            "control_applied": False,
            "set_transform_called": False,
        },
    }
    result = build_observation_result(
        consumed,
        plan_metadata={},
        plan_status="OBSERVATION_FEASIBLE",
        capture=capture,
        association=association,
        ego_pose_before={},
        ego_pose_after={},
        scene_id="scene",
        scene_revision="rev2",
        source_scene_revision="rev1",
        ego_actor_id=500,
        source_ego_actor_id=101,
    )
    record = result.capture_provenance.get("scene_revision_compatibility")
    assert record is not None
    assert record["trusted"] is True
    assert record["source_revision"] == "rev1"
    assert record["observed_revision"] == "rev2"
    assert "boundary" in record["scope"]
    moved_capture = {
        **capture,
        "provenance": {
            **capture["provenance"],
            "vehicle_motion": "MOVED",
        },
    }
    moved = build_observation_result(
        consumed,
        plan_metadata={},
        plan_status="OBSERVATION_FEASIBLE",
        capture=moved_capture,
        association=association,
        ego_pose_before={},
        ego_pose_after={},
        scene_id="scene",
        scene_revision="rev2",
        source_scene_revision="rev1",
        ego_actor_id=500,
        source_ego_actor_id=101,
    )
    assert "scene_revision_compatibility" not in moved.capture_provenance
    report = EvidenceGapReport(
        analysis_status="COMPLETE",
        scene_id="scene",
        scene_revision="rev1",
        ego_actor_id=101,
        ego_frame=100,
        graph_id="sg",
        graph_fingerprint="f" * 64,
        candidate_id="candidate",
        contract_id="cc",
        validator_ok=False,
        validator_execution_ready=False,
        validator_issue_codes=(),
        validator_warnings=(),
        validator_node_statuses={},
        validator_checks={},
        graph_readiness="PENDING_EVIDENCE",
        reobservation_requests=(),
    )
    from vln.carla.evidence_revalidation import (
        build_revision_proofs_from_observations,
    )

    proofs = build_revision_proofs_from_observations(report, (result,))
    assert len(proofs) == 1
    assert proofs[0].source_revision == "rev1"
    assert proofs[0].observed_revision == "rev2"


def test_historical_observation_without_proof_stays_rejected() -> None:
    from vln.carla.evidence_revalidation import (
        build_revision_proofs_from_observations,
    )

    case = _real_case("A")
    assert (
        build_revision_proofs_from_observations(
            case["report"], (case["observation"],)
        )
        == ()
    )


def test_reobservation_criteria_require_source_revision_not_equal_revision() -> None:
    scene = SimpleNamespace(ego_frame=100, occupancy_frame_after=200)
    criteria = _completion_criteria(
        "VERIFY_TARGET_BOUNDARY", "VERIFIED_TARGET_BOUNDARY", scene
    )
    assert criteria["requires_scene_revision_match"] is False
    assert criteria["requires_source_scene_revision_match"] is True
    assert criteria["requires_scene_revision_compatibility_proof"] is True


def test_plan_evidence_driven_regeneration_uses_real_revalidation_and_fails_closed(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    result = plan_evidence_driven_regeneration(
        bay03_case["target"],
        bay03_case["ego"],
        bay03_case["occupancy"],
        bundle=bay03_case["bundle"],
        understanding=bay03_case["understanding"],
        evidence_revalidation=evidence,
        instruction="请停到 B03 车位",
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
    )
    assert result.selected is None
    assert result.termination in {
        TERMINATION_PENDING_EVIDENCE,
        TERMINATION_EVIDENCE_CONFLICT,
        TERMINATION_EVIDENCE_INCOMPATIBLE,
    }
    evidence_rejections = [
        rejection
        for round_ in result.rounds
        for rejection in round_.rejections
        if rejection.source == "EVIDENCE_REVALIDATION"
    ]
    assert evidence_rejections
    assert any(
        "candidate_evidence_decision" in rejection.evidence
        for rejection in evidence_rejections
    )


def test_plan_evidence_driven_regeneration_is_bounded_without_evidence(
    bay03_case,
) -> None:
    # No evidence bundle: the production wrapper delegates to the existing
    # regeneration path and does not invent evidence.
    result = plan_evidence_driven_regeneration(
        bay03_case["target"],
        bay03_case["ego"],
        bay03_case["occupancy"],
        bundle=bay03_case["bundle"],
        understanding=bay03_case["understanding"],
        evidence_revalidation=None,
        instruction="请停到 B03 车位",
        scene_id="bay03-test",
        task_id="CAP-17.02-03-02E",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
    )
    assert len(result.rounds) <= 2
    assert isinstance(result.termination, str) and result.termination

# ----------------------------------------------------------------------
# E. Top-level Bundle Builder and task orchestration
# ----------------------------------------------------------------------


def test_bundle_builder_accepts_valid_production_evidence(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    build = build_evidence_revalidation_bundle(
        task_id="CAP-17.02-03-02F",
        instruction="请停到 B03 车位",
        report=evidence.report,
        fusion=evidence.fusion,
        observations=evidence.observations,
        requests=evidence.requests,
        scene_revision=evidence.report.scene_revision,
        repo_root=tmp_path,
        verify_files=True,
    )
    assert build.status == BundleBuildStatus.BUILT
    assert build.bundle is not None
    assert build.candidate_id == evidence.fusion.candidate_id
    assert build.observation_ids == evidence.fusion.input_observation_ids
    assert build.source_sha256 == {}


def test_bundle_builder_rejects_fusion_candidate_mismatch(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    build = build_evidence_revalidation_bundle(
        task_id="CAP-17.02-03-02F",
        instruction="请停到 B03 车位",
        report=evidence.report,
        fusion=replace(evidence.fusion, candidate_id="another-candidate"),
        observations=evidence.observations,
        requests=evidence.requests,
        repo_root=tmp_path,
        verify_files=True,
    )
    assert build.status == BundleBuildStatus.REJECTED
    assert any("FUSION_CANDIDATE_MISMATCH" in item for item in build.reasons)


def test_bundle_builder_rejects_historical_cross_revision_evidence() -> None:
    case = _real_case("A")
    build = build_evidence_revalidation_bundle(
        task_id="CAP-17.02-03-02F",
        instruction="请停到 east11",
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        verify_files=False,
    )
    assert build.status == BundleBuildStatus.REJECTED
    assert any(
        "SCENE_REVISION_COMPATIBILITY_PROOF_MISSING" in item
        for item in build.reasons
    )


def test_run_evidence_parking_task_uses_bundle_and_production_validator(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    task = EvidenceTaskInput(
        task_id=bay03_case["plan"].task_id,
        instruction="请停到 B03 车位",
        target=bay03_case["target"],
        ego=bay03_case["ego"],
        occupancy=bay03_case["occupancy"],
        scene_bundle=bay03_case["bundle"],
        understanding=bay03_case["understanding"],
        report=evidence.report,
        fusion=evidence.fusion,
        observations=evidence.observations,
        requests=evidence.requests,
        repo_root=tmp_path,
        verify_files=True,
    )
    result = run_evidence_parking_task(
        task,
        execution_class="OFFLINE_PLANNING_ONLY",
        round1_max_endpoints=len(bay03_case["bad"]),
        round1_endpoints=bay03_case["bad"],
        max_candidates=24,
    )
    assert result.bundle_build.status == BundleBuildStatus.BUILT
    assert result.revalidation is not None
    assert result.revalidation.association.chain_valid is True
    assert result.decision is not None
    assert result.parking_completed is False
    assert result.motion == "NONE"
    assert result.kernel_session_id is None
    metadata = result.to_metadata()
    assert metadata["episode_id"] == result.episode_id
    assert metadata["bundle_build"]["status"] == BundleBuildStatus.BUILT
    assert metadata["revalidation"]["revalidation_id"] == result.revalidation.revalidation_id
    assert metadata["candidate_evidence_decision"]["accepted"] in (True, False)
    path = result.save(tmp_path / "episode.json")
    loaded = json.loads(path.read_text(encoding="utf-8"))
    assert loaded["episode_id"] == result.episode_id
    assert loaded["safety"]["parking_completed"] is False


def test_run_evidence_parking_task_propagates_safe_stop(
    bay03_case, tmp_path
) -> None:
    safe_answer = """SceneSummary: Unsafe scene.
EgoGrounding: AVAILABLE
TargetBayId: bay03
TargetGrounding: GROUNDED
Occupancy: UNKNOWN
NavigableSpace: CLEAR
ParkingTask: SAFE_STOP
Requirements: APPROACH;ALIGNMENT;ENTRY;POSE_REFINEMENT
Confidence: 0.9
Uncertainties: safety
MissingEvidence: NONE
Conflicts: NONE
Replan: NONE"""
    task = EvidenceTaskInput(
        task_id="CAP-17.02-03-02F",
        instruction="请停到 B03 车位",
        target=bay03_case["target"],
        ego=bay03_case["ego"],
        occupancy=bay03_case["occupancy"],
        scene_bundle=bay03_case["bundle"],
        understanding=parse_scene_understanding(safe_answer),
        repo_root=tmp_path,
        verify_files=False,
    )
    result = run_evidence_parking_task(
        task, execution_class="OFFLINE_PLANNING_ONLY"
    )
    assert result.status == EvidenceTaskStatus.SAFE_STOP
    assert result.revalidation is None
    assert result.decision is None
    assert result.parking_completed is False
    assert result.motion == "NONE"


def test_run_evidence_parking_task_reports_no_evidence(bay03_case) -> None:
    task = EvidenceTaskInput(
        task_id="CAP-17.02-03-02F",
        instruction="请停到 B03 车位",
        target=bay03_case["target"],
        ego=bay03_case["ego"],
        occupancy=bay03_case["occupancy"],
        scene_bundle=bay03_case["bundle"],
        understanding=bay03_case["understanding"],
    )
    result = run_evidence_parking_task(
        task,
        execution_class="OFFLINE_PLANNING_ONLY",
        round1_max_endpoints=len(bay03_case["bad"]),
        round1_endpoints=bay03_case["bad"],
        max_candidates=24,
    )
    assert result.status == EvidenceTaskStatus.NO_EVIDENCE
    assert result.bundle_build.status == BundleBuildStatus.NO_EVIDENCE
    assert result.decision is None
    assert result.parking_completed is False


def test_bundle_builder_rejects_graph_contract_mismatch(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    graph = bay03_case["integration"].scene_graph_result.composition.graph
    contract = bay03_case["integration"].candidate_contract
    assert graph is not None and contract is not None
    wrong_contract = SimpleNamespace(
        contract_id="cc-wrong", candidate_id=contract.candidate_id
    )
    build = build_evidence_revalidation_bundle(
        task_id=bay03_case["plan"].task_id,
        instruction="请停到 B03 车位",
        report=evidence.report,
        fusion=evidence.fusion,
        observations=evidence.observations,
        requests=evidence.requests,
        graph=graph,
        contract=wrong_contract,
        repo_root=tmp_path,
        verify_files=True,
    )
    assert build.status == BundleBuildStatus.REJECTED
    assert any(
        "CANDIDATE_CONTRACT_ID_MISMATCH" in item or "GRAPH_CONTRACT_MISMATCH" in item
        for item in build.reasons
    )


def test_incomplete_boundary_requests_targeted_reobservation(
    bay03_case, tmp_path
) -> None:
    evidence = _matching_bundle(bay03_case=bay03_case, tmp_path=tmp_path)
    boundary = evidence.fusion.boundary
    assert boundary is not None
    edges = tuple(
        replace(
            edge,
            status=(
                BoundaryEdgeStatus.VERIFIED
                if edge.edge_index == 0
                else BoundaryEdgeStatus.UNVERIFIED
            ),
            new_verified_frame_ids=(
                edge.new_verified_frame_ids if edge.edge_index == 0 else ()
            ),
            occlusion_verified=edge.edge_index == 0,
        )
        for edge in boundary.edges
    )
    boundary = replace(
        boundary,
        status=BoundaryStatus.PARTIAL,
        edges=edges,
        verified_edge_indices=(0,),
        partial_edge_indices=(),
        unverified_edge_indices=tuple(
            edge.edge_index for edge in edges if edge.edge_index != 0
        ),
        conflict_edge_indices=(),
        source_verified_boundary=False,
    )
    fusion = replace(
        evidence.fusion,
        status=FusionStatus.PARTIAL,
        boundary=boundary,
        conflicts=(),
        unresolved=("BOUNDARY:PARTIAL",),
    )
    task = EvidenceTaskInput(
        task_id=bay03_case["plan"].task_id,
        instruction="请停到 B03 车位",
        target=bay03_case["target"],
        ego=bay03_case["ego"],
        occupancy=bay03_case["occupancy"],
        scene_bundle=bay03_case["bundle"],
        understanding=bay03_case["understanding"],
        report=evidence.report,
        fusion=fusion,
        observations=evidence.observations,
        requests=evidence.requests,
        repo_root=tmp_path,
        verify_files=True,
    )
    result = run_evidence_parking_task(
        task,
        execution_class="OFFLINE_PLANNING_ONLY",
        round1_max_endpoints=len(bay03_case["bad"]),
        round1_endpoints=bay03_case["bad"],
        max_candidates=24,
    )
    assert result.bundle_build.status == BundleBuildStatus.BUILT
    assert result.status == EvidenceTaskStatus.REOBSERVATION_REQUIRED
    assert "target_boundary_verification" in result.required_evidence
    assert result.reobservation_requests
    assert result.decision is not None
    assert "PENDING_BOUNDARY" in result.decision.rejection_codes
    assert result.parking_completed is False
