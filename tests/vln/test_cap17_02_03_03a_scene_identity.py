"""CAP-17.02-03-03A: canonical scene identity in live evidence production.

The production identity producer is exercised directly, and the real
production functions that consume an identity (regeneration plan -> scene
evidence context, observation association -> ObservationResult, 02C fusion,
02D revalidation, 02F Bundle Builder) are called rather than mocked. Only the
explicit negative fault paths (different scene / different revision / missing
identity) inject a mutated field, matching how the production checks fail.

No CARLA, Taichu or Kernel call is made.
"""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import generate_approach_endpoints
from vln.carla.evidence_fusion import (
    FusionResult,
    FusionStatus,
    fuse_evidence,
)
from vln.carla.evidence_planning import (
    BundleBuildStatus,
    build_evidence_revalidation_bundle,
)
from vln.carla.evidence_revalidation import (
    RevalidationStatus,
    revalidate_graph_with_fusion,
)
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.rejection_regeneration import (
    plan_rejection_driven_regeneration,
)
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    OccupancyEvidence,
)
from vln.carla.scene_identity import (
    SceneIdentityError,
    build_canonical_scene_identity,
)
from vln.carla.scene_understanding import (
    ImageEvidence,
    SceneEvidenceBundle,
)
from vln.skills.builtin import build_default_registry
from vln.skills.evidence_gap import (
    EvidenceGap,
    EvidenceGapReport,
    GapType,
    ObservationFeasibility,
    SceneEvidenceContext,
)
from vln.skills.graph import SkillGraph
from vln.skills.reobservation import (
    AssociationStatus,
    ConsumedReobservationRequest,
    ObservationResult,
    associate_capture,
    build_observation_result,
)
from vln.skills.validator import ValidationResult

REPO_ROOT = Path(__file__).resolve().parents[2]
A_DIR = REPO_ROOT / "docs/evidence/cap-17-02-03-02b/experiment-A-boundary"
A_FUSION = REPO_ROOT / "docs/evidence/cap-17-02-03-02c/fusion-A-boundary"

MAP = "Carla/Maps/UndergroundCarPark"
TS = "2026-12-06T00:00:00+00:00"
COORDINATE_FRAME = "CARLA world frame"


def _json(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# Identity producer
# ---------------------------------------------------------------------------


def test_identity_producer_is_stable_and_map_actor_bound() -> None:
    first = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9001, run_token="trial-A"
    )
    again = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9001, run_token="trial-A"
    )
    other_map = build_canonical_scene_identity(
        map_name="Carla/Maps/Town01", ego_actor_id=9001, run_token="trial-A"
    )
    other_actor = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9002, run_token="trial-A"
    )
    other_run = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9001, run_token="trial-B"
    )
    assert first.scene_id == again.scene_id
    # A different CARLA map can never receive the same identity.
    assert first.scene_id != other_map.scene_id
    assert first.scene_id != other_actor.scene_id
    assert first.scene_id != other_run.scene_id
    assert MAP in first.to_metadata()["map_name"]


@pytest.mark.parametrize(
    "kwargs",
    (
        {"map_name": "", "ego_actor_id": 1, "run_token": "x"},
        {"map_name": "   ", "ego_actor_id": 1, "run_token": "x"},
        {"map_name": MAP, "ego_actor_id": -1, "run_token": "x"},
        {"map_name": MAP, "ego_actor_id": 1, "run_token": "  "},
    ),
)
def test_identity_producer_fails_closed_on_missing_inputs(kwargs) -> None:
    with pytest.raises(SceneIdentityError):
        build_canonical_scene_identity(**kwargs)


# ---------------------------------------------------------------------------
# Same live observation: bundle + occupancy + plan share one identity
# ---------------------------------------------------------------------------


def _ego(x: float, y: float, yaw_deg: float, actor_id: int) -> EgoObservation:
    return EgoObservation(
        actor_id=actor_id,
        type_id="vehicle.test",
        role_name="vln_test_ego",
        map_name=MAP,
        x=x,
        y=y,
        z=5.785,
        yaw_deg=yaw_deg,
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


def _occupancy(grid: CellGrid, *, scene_id: str, run_id: str) -> OccupancyEvidence:
    view = ObservationView(
        observation_id=f"{run_id}:occupancy",
        source="test_fixture",
        timestamp_utc=TS,
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=(-4.0, -15.0),
        viewpoint_yaw_deg=-90.0,
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id=scene_id,
        captured_at_utc=TS,
        source_run_id=run_id,
        frame_before=100,
        frame_after=100,
        source="test_fixture",
        views=(view,),
        evidence_refs=(f"occupancy:{run_id}",),
    )


def _clear_grid() -> CellGrid:
    ox, oy, step, nx, ny = -13.0, -25.0, 0.2, 65, 75
    return CellGrid(
        ox,
        oy,
        step,
        nx,
        ny,
        tuple(["KNOWN_CLEAR_AT_TESTED_QUERY"] * (nx * ny)),
    )


def _bundle(scene_id: str, ego: EgoObservation) -> SceneEvidenceBundle:
    image = ImageEvidence(
        image_id="front",
        path="/fake/front.png",
        sha256="a" * 64,
        width=960,
        height=540,
        frame_id=99,
        sim_frame=100,
        timestamp_s=100.0,
        camera_transform={"world": {"location_m": {"x": ego.x, "y": ego.y}}},
        role="ego_front",
    )
    return SceneEvidenceBundle(
        scene_id=scene_id,
        captured_at_utc=TS,
        map_name=MAP,
        carla_endpoint="127.0.0.1:2000",
        snapshot_id="snapshot-identity",
        snapshot_frame=100,
        snapshot_frame_end=100,
        snapshot_status="COMPLETE",
        images=(image,),
        ego={
            "status": "AVAILABLE",
            "pose": {
                "x": ego.x,
                "y": ego.y,
                "z": ego.z,
                "yaw_deg": ego.yaw_deg,
            },
        },
        scene_geometry={},
        target={"bay_id": "bay03", "slot_node_id": "park_slot"},
        obstacles={"static_count": 0},
        occupancy={"status": "UNKNOWN", "grid_available": True},
        limitations=(),
    )


@pytest.fixture(scope="module")
def canonical_plan_case():
    identity = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9001, run_token="identity-fix"
    )
    target = bay03_alignment_target(task_id="cap17-02-03-03a-test")
    endpoints = generate_approach_endpoints(target)
    good = tuple(e for e in endpoints if abs(e.lateral_m) <= 0.08)
    grid = _clear_grid()
    occupancy = _occupancy(
        grid,
        scene_id=identity.scene_id,
        run_id=f"{identity.scene_id}:100",
    )
    ego = _ego(-4.0, -15.0, -90.0, actor_id=9001)
    kwargs = {}
    if good:
        kwargs = {"round1_endpoints": good, "round1_max_endpoints": len(good)}
    result = plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id=identity.scene_id,
        task_id="CAP-17.02-03-03A",
        max_rounds=1,
        max_candidates=8,
        **kwargs,
    )
    return {
        "identity": identity,
        "plan": result.final_plan,
        "occupancy": occupancy,
        "bundle": _bundle(identity.scene_id, ego),
    }


def test_same_observation_bundle_occupancy_plan_share_identity(
    canonical_plan_case,
) -> None:
    case = canonical_plan_case
    canonical = case["identity"].scene_id
    plan = case["plan"]
    context = SceneEvidenceContext.from_plan(plan, bundle=case["bundle"])

    # The plan (and therefore clearance/report/graph provenance) keeps the
    # canonical identity; a regeneration round never mutates it.
    assert plan.scene_id == canonical
    assert plan.generation_round in (1, 2)
    assert plan.occupancy.scene_id == canonical

    # All three producers of the same live observation agree on the identity.
    assert context.scene_id == canonical
    assert context.occupancy_scene_id == canonical
    assert context.bundle_scene_id == canonical

    # The revision stays frame-scoped and separate from the identity.
    assert context.scene_revision == plan.occupancy.source_run_id
    assert context.scene_revision != canonical


# ---------------------------------------------------------------------------
# ObservationResult reuses the canonical identity
# ---------------------------------------------------------------------------


def _consumed(scene_id: str, revision: str) -> ConsumedReobservationRequest:
    gap = EvidenceGap(
        gap_id="gap-boundary-1",
        gap_type=GapType.TARGET_BOUNDARY_UNVERIFIED,
        severity="ERROR",
        status="OPEN",
        reason_codes=("TARGET_BOUNDARY_UNVERIFIED",),
        description="boundary unverified",
        affected_target_ids=("east11",),
        affected_node_ids=("plan_approach",),
        affected_candidate_ids=("cand-1",),
        affected_regions=(),
        source_issue_codes=(),
        source_evidence_ids=(),
        source_evidence_hashes=(),
        required_evidence=(),
        observation_feasibility=ObservationFeasibility.OBSERVABLE,
        provenance={},
    )
    return ConsumedReobservationRequest(
        request_id="req-1",
        request_type="VERIFY_TARGET_BOUNDARY",
        gap_ids=(gap.gap_id,),
        gaps=(gap,),
        target_id="east11",
        target_entity={"target_id": "east11"},
        target_region={},
        candidate_id="cand-1",
        scene_revision=revision,
        scene_id=scene_id,
        coordinate_frame=COORDINATE_FRAME,
        blocking_nodes=("plan_approach",),
        required_sensor_modalities=("rgb",),
        required_provenance={"ego_actor_id": 9001},
        completion_criteria={},
        priority="HIGH",
        original_status="OPEN",
        source_frame=100,
        source_frame_known=True,
        conflict_gap_ids=(),
        capture_allowed=True,
        prior_frame_ids=(99,),
        observation_region={},
        region_recovery={},
        provenance={},
    )


def test_observation_result_reuses_canonical_identity() -> None:
    canonical = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9001, run_token="observe"
    ).scene_id
    source_revision = f"{canonical}:100"
    new_revision = f"{canonical}:200"
    consumed = _consumed(canonical, source_revision)
    frames = (
        {
            "sim_frame": 200,
            "frame_id": 200,
            "sha256": "b" * 64,
            "timestamp_s": 12.5,
        },
    )
    association = associate_capture(
        consumed,
        expected_ego_actor_id=9001,
        captured_ego_actor_id=9001,
        source_ego_actor_id=9001,
        source_scene_id=canonical,
        captured_scene_id=canonical,
        source_scene_revision=source_revision,
        captured_scene_revision=new_revision,
        coordinate_frame=COORDINATE_FRAME,
        observed_modalities=("rgb",),
        captured_frames=frames,
        prior_evidence_sha256=(),
        file_sha256_check={},
        captured_target_id="east11",
        captured_candidate_id="cand-1",
    )
    assert association.status == AssociationStatus.ASSOCIATED
    assert association.checks["scene_id_matches"] is True

    capture = {
        "failed": False,
        "partial": False,
        "evidence_refs": [dict(frames[0])],
        "captured_frames": [dict(frames[0])],
        "observed_modalities": ["rgb"],
        "missing_modalities": [],
        "failures": [],
        "provenance": {
            "scene_id": canonical,
            "scene_revision": new_revision,
            "source_scene_revision": source_revision,
            "vehicle_motion": "NONE",
            "control_applied": False,
            "set_transform_called": False,
        },
    }
    observation = build_observation_result(
        consumed,
        plan_metadata={},
        plan_status="OBSERVATION_FEASIBLE",
        capture=capture,
        association=association,
        ego_pose_before={},
        ego_pose_after={},
        scene_id=canonical,
        scene_revision=new_revision,
        source_scene_revision=source_revision,
        ego_actor_id=9001,
        source_ego_actor_id=9001,
    )
    assert observation.scene_id == canonical
    assert observation.scene_revision == new_revision
    assert observation.source_scene_revision == source_revision
    proof = observation.capture_provenance["scene_revision_compatibility"]
    assert proof["scene_id"] == canonical
    assert proof["source_revision"] == source_revision
    assert proof["observed_revision"] == new_revision


def test_different_scenes_are_not_merged() -> None:
    scene_a = build_canonical_scene_identity(
        map_name=MAP, ego_actor_id=9001, run_token="a"
    ).scene_id
    scene_b = build_canonical_scene_identity(
        map_name="Carla/Maps/Town01", ego_actor_id=9001, run_token="a"
    ).scene_id
    frames = (
        {
            "sim_frame": 200,
            "frame_id": 200,
            "sha256": "c" * 64,
            "timestamp_s": 12.5,
        },
    )
    association = associate_capture(
        _consumed(scene_a, f"{scene_a}:100"),
        expected_ego_actor_id=9001,
        captured_ego_actor_id=9001,
        source_ego_actor_id=9001,
        source_scene_id=scene_a,
        captured_scene_id=scene_b,
        source_scene_revision=f"{scene_a}:100",
        captured_scene_revision=f"{scene_b}:200",
        coordinate_frame=COORDINATE_FRAME,
        observed_modalities=("rgb",),
        captured_frames=frames,
        prior_evidence_sha256=(),
        file_sha256_check={},
        captured_target_id="east11",
        captured_candidate_id="cand-1",
    )
    assert association.checks["scene_id_matches"] is False
    assert association.status == AssociationStatus.UNASSOCIATED


# ---------------------------------------------------------------------------
# Real archived evidence: 02C/02D/02F keep their rejection ability
# ---------------------------------------------------------------------------


def _archived_a() -> dict:
    if not (A_DIR / "source_02a/evidence_gap_report.json").is_file():
        pytest.skip("archived CAP-17.02-03-02B experiment A evidence is absent")
    report = EvidenceGapReport.load(
        A_DIR / "source_02a/evidence_gap_report.json",
        requests_path=A_DIR / "source_02a/reobservation_requests.json",
    )
    observation = ObservationResult.load(A_DIR / "observation_result.json")
    fusion = FusionResult.from_metadata(_json(A_FUSION / "fusion_result.json"))
    graph = SkillGraph.from_dict(_json(A_DIR / "source_02a/skill_graph.json"))
    previous = ValidationResult.from_dict(
        _json(A_DIR / "source_02a/validator_result.json")
    )
    return {
        "report": report,
        "observation": observation,
        "fusion": fusion,
        "graph": graph,
        "previous": previous,
    }


def test_inconsistent_identity_still_fails_closed_in_fusion() -> None:
    case = _archived_a()
    mismatched = replace(
        case["observation"], scene_id="cap17:different-scene:9001:x"
    )
    result = fuse_evidence(
        report=case["report"],
        observations=(mismatched,),
        boundary_requested=False,
    )
    assert result.status == FusionStatus.FAILED
    assert any(
        item.startswith("SCENE_ID_MISMATCH") for item in result.input_errors
    )


def test_02c_fusion_preserves_real_identity_conflict() -> None:
    case = _archived_a()
    result = fuse_evidence(
        report=case["report"],
        observations=(case["observation"],),
        boundary_requested=False,
        target_polygon=((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)),
    )
    conflicts = [
        item
        for item in result.conflicts
        if item.kind == "SOURCE_EVIDENCE_CONFLICT"
    ]
    assert conflicts
    metadata = json.dumps([item.to_metadata() for item in conflicts])
    assert "EVIDENCE_IDENTITIES_DISAGREE" in metadata
    assert "CLEARANCE_SCENE_IDENTITY_MISMATCH" in metadata


def test_02d_revalidation_still_rejects_real_conflict() -> None:
    case = _archived_a()
    result = revalidate_graph_with_fusion(
        graph=case["graph"],
        registry=build_default_registry(),
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        previous_validation=case["previous"],
        verify_files=False,
    )
    assert result.status == RevalidationStatus.REJECTED
    assert result.applied is False
    assert result.association.scene_revision_compatible is False


def test_02f_bundle_builder_still_rejects_cross_revision() -> None:
    case = _archived_a()
    build = build_evidence_revalidation_bundle(
        task_id="CAP-17.02-03-03A",
        instruction="请将车停到东侧 11 号车位（目标标识 east11，入口朝西）。",
        report=case["report"],
        fusion=case["fusion"],
        observations=(case["observation"],),
        scene_revision=case["report"].scene_revision,
        verify_files=False,
    )
    assert build.status == BundleBuildStatus.REJECTED
    assert "SCENE_REVISION_COMPATIBILITY_PROOF_MISSING" in build.reasons