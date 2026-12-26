"""CAP-17.02-03-02A tests: production evidence-gap analysis.

The positive fixture runs the real production chain (bay03 joint plan ->
CandidateContract -> SkillComposer -> SkillGraphValidator) and then the real
analyzer. Scenario tests mutate only the *scene evidence view* or inject
structured production evidence; they never fabricate a fake validator result.

No CARLA, Taichu or Kernel call is made.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import generate_approach_endpoints
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.rejection_regeneration import plan_rejection_driven_regeneration
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    OccupancyEvidence,
    integrate_pose_conditioned_skills,
)
from vln.carla.scene_understanding import (
    ImageEvidence,
    SceneEvidenceBundle,
    parse_scene_understanding,
)
from vln.skills.evidence_gap import (
    AnalysisStatus,
    EvidenceGapAnalyzer,
    GapType,
    GraphReadiness,
    ObservationFeasibility,
    RequestStatus,
    SceneEvidenceContext,
    SensorCapabilities,
    validate_evidence_gap_report,
)
from vln.skills.planning import PlanningEvidence
from vln.skills.production_stages import build_production_registry
from vln.skills.validator import SkillGraphValidator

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
    ox, oy, step, nx, ny = -13.0, -25.0, 0.2, 65, 75
    grid = CellGrid(
        ox, oy, step, nx, ny,
        tuple(["KNOWN_CLEAR_AT_TESTED_QUERY"] * (nx * ny)),
    )
    view = ObservationView(
        observation_id="contract-test",
        source="test_fixture",
        timestamp_utc=TS,
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=(-4.0, -15.0),
        viewpoint_yaw_deg=-90.0,
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id="contract-test",
        captured_at_utc=TS,
        source_run_id="contract-run",
        frame_before=100,
        frame_after=100,
        source="test_fixture",
        views=(view,),
        evidence_refs=("occupancy:contract",),
    )


def _bundle() -> SceneEvidenceBundle:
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
        scene_id="contract-test",
        captured_at_utc=TS,
        map_name="Carla/Maps/UndergroundCarPark",
        carla_endpoint="127.0.0.1:2000",
        snapshot_id="snapshot-contract",
        snapshot_frame=100,
        snapshot_frame_end=100,
        snapshot_status="COMPLETE",
        images=(image,),
        ego={
            "status": "AVAILABLE",
            "pose": {"x": -4.0, "y": -15.0, "z": 5.785, "yaw_deg": -90.0},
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
def production_case():
    target = bay03_alignment_target(task_id="cap17-02-03-02a-test")
    endpoints = generate_approach_endpoints(target)
    bad = tuple(e for e in endpoints if abs(e.lateral_m) > 0.14)
    result = plan_rejection_driven_regeneration(
        target,
        _ego(),
        _occupancy(),
        scene_id="contract-test",
        task_id="CAP-17.02-03-02A",
        max_rounds=2,
        round1_max_endpoints=len(bad),
        max_candidates=24,
        round1_endpoints=bad,
    )
    plan = result.final_plan
    bundle = _bundle()
    integration = integrate_pose_conditioned_skills(
        plan,
        bundle,
        parse_scene_understanding(ANSWER),
        instruction="请停到 B03 车位",
    )
    composition = integration.scene_graph_result.composition
    return {
        "target": target,
        "result": result,
        "plan": plan,
        "bundle": bundle,
        "integration": integration,
        "planning": integration.planning_evidence,
        "contract": integration.candidate_contract,
        "graph": composition.graph,
        "validation": integration.graph_validation,
        "composition": composition,
        "context": SceneEvidenceContext.from_plan(plan, bundle=bundle),
    }


def _clean_context(case) -> SceneEvidenceContext:
    context = case["context"]
    contract = case["contract"]
    scene_id = contract.provenance.scene_id
    return replace(
        context,
        scene_id=scene_id,
        occupancy_scene_id=scene_id,
        bundle_scene_id=scene_id,
        scene_revision=context.occupancy_run_id or scene_id,
        occupancy_digest=contract.provenance.occupancy_status_digest,
        unknown_cells=(),
        clearance_status="CLEAR",
        clearance_identity_status="MATCH",
        clearance_revision_status="MATCH",
        clearance_coverage_status="COMPLETE",
        clearance_unknown_cell_count=0,
        clearance_unknown_cell_ids=(),
        clearance_blocked_cell_count=0,
        clearance_conflict_cell_count=0,
        clearance_conflict_cell_ids=(),
        connector_unknown_pose_count=0,
        connector_known_obstacle_pose_count=0,
        connector_outside_coverage_pose_count=0,
        ego_status="AVAILABLE",
    )


def _planning_with_boundary(case, verified: bool) -> PlanningEvidence:
    contract = replace(
        case["contract"],
        provenance=replace(
            case["contract"].provenance,
            target_verified_boundary=verified,
        ),
    )
    return replace(case["planning"], candidate_contract=contract)


def _analyze(
    case,
    scene: SceneEvidenceContext,
    *,
    planning: PlanningEvidence | None = None,
    composition=None,
    capabilities=SensorCapabilities.from_bundle(_bundle()),
    registry=None,
    graph=None,
    validation=None,
):
    analyzer = EvidenceGapAnalyzer(
        planning=planning or case["planning"],
        composition=composition or case["composition"],
        scene=scene,
        sensor_capabilities=capabilities,
        registry=registry or build_production_registry(),
    )
    return analyzer.analyze(
        graph or case["graph"], validation or case["validation"]
    )


def _gaps_of(report, gap_type):
    return [
        gap
        for gap in (*report.gaps, *report.unresolvable_gaps)
        if gap.gap_type == gap_type
    ]


def _requests_of(report, request_type):
    return [
        request
        for request in report.reobservation_requests
        if request.request_type == request_type
    ]


def _tampered_nodes(graph, node_ids, mutate):
    nodes = []
    for node in graph.nodes:
        if node.node_id in node_ids:
            metadata = dict(node.metadata)
            mutate(metadata)
            nodes.append(replace(node, metadata=metadata))
        else:
            nodes.append(node)
    return replace(graph, nodes=tuple(nodes))


# ---------------------------------------------------------------------------
# A. Basic gap analysis
# ---------------------------------------------------------------------------


def test_boundary_unverified_gap(production_case) -> None:
    case = production_case
    scene = replace(_clean_context(case), target_boundary_verified=False)
    report = _analyze(
        case,
        scene,
        planning=_planning_with_boundary(case, False),
    )
    gaps = _gaps_of(report, GapType.TARGET_BOUNDARY_UNVERIFIED)
    assert len(gaps) == 1
    gap = gaps[0]
    assert gap.status == "OPEN"
    assert gap.observation_feasibility == ObservationFeasibility.OBSERVABLE
    assert "VERIFIED_TARGET_BOUNDARY" in gap.required_evidence
    assert gap.affected_regions
    assert gap.affected_regions[0]["region_status"] == "ESTIMATED_UNVERIFIED"
    assert "plan_approach" in gap.affected_node_ids
    # The gap is tied to the real validator result, not inferred from prose.
    assert gap.provenance["validator_issue_codes"] is not None
    requests = _requests_of(report, "VERIFY_TARGET_BOUNDARY")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.READY_FOR_OBSERVATION
    assert requests[0].target_region["region_status"] == "ESTIMATED_UNVERIFIED"


def test_route_associated_unknown_occupancy_generates_request(
    production_case,
) -> None:
    case = production_case
    scene = _clean_context(case)
    point = scene.route_points[len(scene.route_points) // 2]
    unknown = (
        (0, 0, point[0], point[1]),
        (1, 0, point[0] + 0.2, point[1]),
    )
    scene = replace(scene, unknown_cells=unknown)
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.OCCUPANCY_UNKNOWN)
    assert len(gaps) == 1
    gap = gaps[0]
    assert gap.affected_regions[0]["association"] == "CANDIDATE_ROUTE_CORRIDOR"
    assert gap.affected_regions[0]["cell_count"] == 2
    requests = _requests_of(report, "OBSERVE_OCCUPANCY_REGION")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.READY_FOR_OBSERVATION
    assert "occupancy_grid" in requests[0].required_sensor_modalities


def test_unrelated_unknown_cells_do_not_block_candidate(production_case) -> None:
    case = production_case
    scene = _clean_context(case)
    point = scene.route_points[0]
    far = ((0, 0, point[0] + 100.0, point[1] + 100.0),)
    report = _analyze(case, replace(scene, unknown_cells=far))
    assert _gaps_of(report, GapType.OCCUPANCY_UNKNOWN) == []
    assert _requests_of(report, "OBSERVE_OCCUPANCY_REGION") == []
    assert report.unassociated_evidence
    entry = report.unassociated_evidence[0]
    assert entry["reason"] == "NOT_SPATIALLY_ASSOCIATED_WITH_CANDIDATE_ROUTE"
    assert entry["cell_count"] == 1


def test_ego_frame_mismatch_is_stale_unassociated(production_case) -> None:
    case = production_case
    scene = replace(_clean_context(case), ego_frame=500)
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED)
    assert len(gaps) == 1
    assert "EGO_FRAME_OUTSIDE_OCCUPANCY_WINDOW" in gaps[0].reason_codes
    requests = _requests_of(report, "REFRESH_EGO_EVIDENCE")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.READY_FOR_OBSERVATION


def test_missing_target_pose_evidence(production_case) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        target_entry_xy=None,
        target_reference_xy=None,
        target_reference_heading_deg=None,
    )
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.TARGET_POSE_UNCERTAIN)
    assert len(gaps) == 1
    assert "TARGET_ENTRY_POSE_UNAVAILABLE" in gaps[0].reason_codes
    requests = _requests_of(report, "VERIFY_TARGET_POSE")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.PENDING


def test_occlusion_gap_from_incomplete_coverage(production_case) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        clearance_coverage_status="INCOMPLETE",
        clearance_unknown_cell_count=3,
        clearance_unknown_cell_ids=("x1_y1", "x2_y1", "x3_y1"),
    )
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.OBSTACLE_OCCLUSION)
    assert len(gaps) == 1
    assert "SWEPT_PATH_OUTSIDE_MEASURED_COVERAGE" in gaps[0].reason_codes
    requests = _requests_of(report, "RESOLVE_OCCLUSION")
    assert len(requests) == 1
    assert set(requests[0].required_sensor_modalities) == {
        "rgb",
        "occupancy_grid",
    }


# ---------------------------------------------------------------------------
# B. Non-observable classification
# ---------------------------------------------------------------------------


def test_kernel_capability_missing_is_not_a_sensor_request(
    production_case,
) -> None:
    case = production_case
    graph = _tampered_nodes(
        case["graph"], {"plan_approach"}, lambda md: md.clear()
    )
    nodes = tuple(
        replace(node, skill_id="vln.kernel.missing")
        if node.node_id == "plan_approach"
        else node
        for node in graph.nodes
    )
    graph = replace(graph, nodes=nodes)
    validation = SkillGraphValidator(
        build_production_registry(),
        context_types=case["composition"].context_types,
        facts=case["composition"].facts,
        planning=case["planning"],
        require_executable=True,
    ).validate(graph)
    report = _analyze(
        case,
        _clean_context(case),
        graph=graph,
        validation=validation,
    )
    gaps = _gaps_of(report, GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP)
    assert any("UNKNOWN_SKILL" in gap.reason_codes for gap in gaps)
    assert report.reobservation_requests == ()


def test_candidate_infeasible_is_not_observable(production_case) -> None:
    case = production_case
    source = case["planning"].candidate_source
    assert source is not None
    infeasible = replace(
        source,
        feasible=False,
        rejection_reasons=("INFEASIBLE_KNOWN_OBSTACLE",),
        connector={**dict(source.connector), "known_obstacle_pose_count": 2},
    )
    planning = replace(case["planning"], candidate_source=infeasible, joint=None)
    validation = SkillGraphValidator(
        build_production_registry(),
        context_types=case["composition"].context_types,
        facts=case["composition"].facts,
        planning=planning,
        require_executable=True,
    ).validate(case["graph"])
    report = _analyze(
        case,
        _clean_context(case),
        planning=planning,
        validation=validation,
    )
    gaps = _gaps_of(report, GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP)
    assert any(
        "INFEASIBLE_KNOWN_OBSTACLE" in gap.reason_codes
        or "KNOWN_OBSTACLE_PRESENT" in gap.reason_codes
        for gap in gaps
    )
    assert report.reobservation_requests == ()


def test_skill_dependency_missing_is_not_sensor_evidence(
    production_case,
) -> None:
    case = production_case
    # The real production validation already contains an INPUT_MISSING error
    # for a structurally unbound verification node.
    assert "INPUT_MISSING" in case["validation"].error_codes()
    report = _analyze(case, _clean_context(case))
    gaps = _gaps_of(report, GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP)
    assert any("INPUT_MISSING" in gap.reason_codes for gap in gaps)
    assert report.reobservation_requests == ()


def test_unknown_sensor_capability_cannot_support_observation(
    production_case,
) -> None:
    case = production_case
    scene = replace(_clean_context(case), target_boundary_verified=False)
    report = _analyze(
        case,
        scene,
        planning=_planning_with_boundary(case, False),
        capabilities=None,
    )
    gaps = _gaps_of(report, GapType.TARGET_BOUNDARY_UNVERIFIED)
    assert len(gaps) == 1
    assert gaps[0].observation_feasibility == ObservationFeasibility.UNOBSERVABLE
    assert "SENSOR_CAPABILITY_UNKNOWN" in gaps[0].reason_codes
    assert report.reobservation_requests == ()
    assert gaps[0].gap_id in {gap.gap_id for gap in report.unresolvable_gaps}


def test_unspatially_associated_unknown_is_preserved(
    production_case,
) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        route_points=(),
        unknown_cells=((0, 0, 1.0, 2.0), (1, 0, 1.2, 2.0)),
    )
    contract = replace(
        case["contract"],
        entry=replace(case["contract"].entry, geometry=None),
    )
    planning = replace(case["planning"], candidate_contract=contract)
    report = _analyze(case, scene, planning=planning)
    gaps = _gaps_of(report, GapType.OCCUPANCY_UNKNOWN)
    assert len(gaps) == 1
    assert (
        gaps[0].observation_feasibility
        == ObservationFeasibility.REQUIRES_SPATIAL_ASSOCIATION
    )
    assert gaps[0].status == "REQUIRES_SPATIAL_ASSOCIATION"
    requests = _requests_of(report, "OBSERVE_OCCUPANCY_REGION")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.PENDING


# ---------------------------------------------------------------------------
# C. Conflict and provenance
# ---------------------------------------------------------------------------


def test_conflicting_evidence_generates_conflict_request(
    production_case,
) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        clearance_conflict_cell_count=2,
        clearance_conflict_cell_ids=("x1_y1", "x2_y1"),
    )
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.EVIDENCE_CONFLICT)
    assert len(gaps) == 1
    assert gaps[0].observation_feasibility == (
        ObservationFeasibility.REQUIRES_CONFLICT_RESOLUTION
    )
    requests = _requests_of(report, "INVESTIGATE_EVIDENCE_CONFLICT")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.PENDING
    assert requests[0].status != RequestStatus.COMPLETED


def test_missing_frame_cannot_be_completed_evidence(production_case) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        ego_frame=None,
        ego_captured_at_utc=None,
    )
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.EGO_EVIDENCE_STALE_OR_UNASSOCIATED)
    assert len(gaps) == 1
    assert "EGO_FRAME_MISSING" in gaps[0].reason_codes
    assert all(
        request.status != RequestStatus.COMPLETED
        for request in report.reobservation_requests
    )
    for request in report.reobservation_requests:
        assert request.completion_criteria[
            "completion_requires_external_verification"
        ] is True


def test_scene_revision_mismatch_is_not_mixed(production_case) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        occupancy_scene_id="other-scene",
        bundle_scene_id="third-scene",
    )
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.EVIDENCE_CONFLICT)
    assert gaps
    assert any(
        gap.observation_feasibility == ObservationFeasibility.UNOBSERVABLE
        for gap in gaps
    )
    assert any(
        "SCENE_IDENTITY_MISMATCH" in gap.reason_codes
        or "BUNDLE_PLAN_SCENE_IDENTITY_MISMATCH" in gap.reason_codes
        for gap in gaps
    )
    assert report.reobservation_requests == ()


def test_provenance_digest_mismatch_is_detected(production_case) -> None:
    case = production_case
    scene = replace(_clean_context(case), occupancy_digest="deadbeef")
    report = _analyze(case, scene)
    gaps = _gaps_of(report, GapType.EVIDENCE_CONFLICT)
    assert any("OCCUPANCY_EVIDENCE_CONFLICT" in gap.reason_codes for gap in gaps)
    requests = _requests_of(report, "INVESTIGATE_EVIDENCE_CONFLICT")
    assert len(requests) == 1
    assert requests[0].status == RequestStatus.PENDING


# ---------------------------------------------------------------------------
# D. Deduplication and stability
# ---------------------------------------------------------------------------


def test_same_gap_from_multiple_nodes_is_deduplicated(
    production_case,
) -> None:
    case = production_case
    graph = _tampered_nodes(
        case["graph"],
        {"plan_approach", "verify_target_occupancy"},
        lambda md: md.__setitem__("candidate_contract_id", "cc-wrong"),
    )
    validation = SkillGraphValidator(
        build_production_registry(),
        context_types=case["composition"].context_types,
        facts=case["composition"].facts,
        planning=case["planning"],
        require_executable=True,
    ).validate(graph)
    assert "CANDIDATE_PROVENANCE_MISSING" in validation.error_codes()
    report = _analyze(
        case,
        _clean_context(case),
        graph=graph,
        validation=validation,
    )
    gaps = [
        gap
        for gap in _gaps_of(
            report, GapType.NON_OBSERVABLE_OR_NON_SENSOR_GAP
        )
        if "CANDIDATE_PROVENANCE_MISSING" in gap.reason_codes
    ]
    assert len(gaps) == 1
    assert {"plan_approach", "verify_target_occupancy"} <= set(
        gaps[0].affected_node_ids
    )


def test_merged_request_keeps_all_gap_ids_and_nodes(
    production_case,
) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        target_boundary_verified=False,
        occupancy_digest="deadbeef",
        clearance_conflict_cell_count=1,
        clearance_conflict_cell_ids=("x1_y1",),
    )
    # Keep the contract provenance coherent for the boundary so the only
    # conflicts are the two independent provenance disagreements.
    planning = _planning_with_boundary(case, False)
    report = _analyze(case, scene, planning=planning)
    conflict_gaps = _gaps_of(report, GapType.EVIDENCE_CONFLICT)
    assert len(conflict_gaps) >= 2
    requests = _requests_of(report, "INVESTIGATE_EVIDENCE_CONFLICT")
    assert len(requests) == 1
    request = requests[0]
    assert set(request.gap_ids) == {gap.gap_id for gap in conflict_gaps}
    assert request.blocking_nodes


def test_different_targets_are_not_merged(production_case) -> None:
    case = production_case
    scene = replace(_clean_context(case), target_boundary_verified=False)
    planning = _planning_with_boundary(case, False)
    first = _analyze(case, replace(scene, target_id="target-A"), planning=planning)
    second = _analyze(case, replace(scene, target_id="target-B"), planning=planning)
    first_ids = {
        gap.gap_id
        for gap in _gaps_of(first, GapType.TARGET_BOUNDARY_UNVERIFIED)
    }
    second_ids = {
        gap.gap_id
        for gap in _gaps_of(second, GapType.TARGET_BOUNDARY_UNVERIFIED)
    }
    assert first_ids and second_ids
    assert first_ids.isdisjoint(second_ids)


def test_different_candidates_are_not_merged(production_case) -> None:
    case = production_case
    scene = replace(_clean_context(case), target_boundary_verified=False)
    planning = _planning_with_boundary(case, False)
    first = _analyze(case, replace(scene, candidate_id="candidate-A"), planning=planning)
    second = _analyze(case, replace(scene, candidate_id="candidate-B"), planning=planning)
    first_ids = {
        gap.gap_id
        for gap in _gaps_of(first, GapType.TARGET_BOUNDARY_UNVERIFIED)
    }
    second_ids = {
        gap.gap_id
        for gap in _gaps_of(second, GapType.TARGET_BOUNDARY_UNVERIFIED)
    }
    assert first_ids and second_ids
    assert first_ids.isdisjoint(second_ids)


def test_ids_and_ordering_are_deterministic(production_case) -> None:
    case = production_case
    scene = replace(
        _clean_context(case),
        target_boundary_verified=False,
        clearance_conflict_cell_count=1,
        clearance_conflict_cell_ids=("x1_y1",),
    )
    first = _analyze(case, scene, planning=_planning_with_boundary(case, False))
    second = _analyze(case, scene, planning=_planning_with_boundary(case, False))
    first_gaps = [gap.to_dict() for gap in first.gaps]
    second_gaps = [gap.to_dict() for gap in second.gaps]
    assert first_gaps == second_gaps
    assert [
        (request.request_id, request.gap_ids)
        for request in first.reobservation_requests
    ] == [
        (request.request_id, request.gap_ids)
        for request in second.reobservation_requests
    ]
    assert first.summary == second.summary


# ---------------------------------------------------------------------------
# E. Production integration
# ---------------------------------------------------------------------------


def test_integration_exposes_evidence_gap_report(production_case) -> None:
    case = production_case
    integration = case["integration"]
    assert integration.evidence_gap_report is not None
    assert integration.evidence_gap_analysis_status == AnalysisStatus.COMPLETE
    assert isinstance(integration.reobservation_requests, tuple)


def test_integration_metadata_contains_full_report(production_case) -> None:
    case = production_case
    metadata = case["integration"].to_metadata()
    assert metadata["evidence_gap_report"]["analysis_status"] == "COMPLETE"
    assert "gaps" in metadata["evidence_gap_report"]
    assert "unresolvable_gaps" in metadata["evidence_gap_report"]
    assert metadata["evidence_gap_report"]["summary"]["total_gaps"] >= 1
    assert isinstance(metadata["reobservation_requests"], list)


def test_analyzer_does_not_change_validator_result(production_case) -> None:
    case = production_case
    validation = SkillGraphValidator(
        build_production_registry(),
        context_types=case["composition"].context_types,
        facts=case["composition"].facts,
        planning=case["planning"],
        require_executable=True,
    ).validate(case["graph"])
    before = validation.to_dict()
    _analyze(case, _clean_context(case), validation=validation)
    after = validation.to_dict()
    assert before == after


def test_analyzer_failure_fails_closed(
    production_case, monkeypatch
) -> None:
    case = production_case
    import vln.carla.scene_adaptive_planning as planning_module

    class _Boom:
        def __init__(self, *args, **kwargs) -> None:
            pass

        def analyze(self, graph, validation):
            raise RuntimeError("forced analyzer failure")

    monkeypatch.setattr(planning_module, "EvidenceGapAnalyzer", _Boom)
    integration = integrate_pose_conditioned_skills(
        case["plan"],
        case["bundle"],
        parse_scene_understanding(ANSWER),
        instruction="请停到 B03 车位",
    )
    assert integration.evidence_gap_analysis_status == AnalysisStatus.FAILED
    assert integration.reobservation_requests == ()
    report = integration.evidence_gap_report
    assert report is not None
    assert report.analysis_status == AnalysisStatus.FAILED
    assert report.error["type"] == "ANALYSIS_FAILED"
    # The validator's safety outcome is unchanged.
    assert integration.graph_validation is not None
    assert report.validator_ok == integration.graph_validation.ok
    assert (
        report.validator_execution_ready
        == integration.graph_validation.execution_ready
    )
    assert integration.status == case["integration"].status


def test_requests_do_not_make_graph_ready(production_case) -> None:
    case = production_case
    integration = case["integration"]
    report = integration.evidence_gap_report
    assert report.graph_readiness != GraphReadiness.READY
    assert report.validator_execution_ready is False
    assert integration.status != "INTEGRATED"
    assert integration.graph_validation.execution_ready is False


def test_complete_evidence_scene_has_no_requests(production_case) -> None:
    case = production_case
    report = _analyze(case, _clean_context(case))
    assert report.gaps == ()
    assert report.reobservation_requests == ()
    assert report.summary["observable_gaps"] == 0
    # Non-sensor validator findings are still preserved as unresolvable.
    assert report.unresolvable_gaps


def test_report_validation_artifact(production_case) -> None:
    case = production_case
    report = case["integration"].evidence_gap_report
    validation = validate_evidence_gap_report(
        report,
        case["graph"],
        case["validation"],
        case["composition"],
    )
    assert validation["ok"] is True, validation["checks"]
    assert validation["checks"]["validator_ok_unchanged"] is True
    assert validation["checks"]["graph_readiness_not_promoted"] is True
    assert validation["checks"]["no_request_completed"] is True