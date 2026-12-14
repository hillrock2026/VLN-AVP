"""CAP-17.02-02 offline tests: rejection-driven regeneration.

The bay03 tests use the fully verified production profile with a synthetic
all-clear occupancy fixture; the east11 tests replay the archived real
CAP-17.02-01 occupancy/Ego observation. No CARLA, network or Kernel call is
made. Mocked occupancy proves the bounded integration logic, never a real
scene.
"""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import generate_approach_endpoints
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    VehicleStartPose,
)
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.rejection_regeneration import (
    CLASS_BAY_BOUNDARY_PREDICTION,
    CLASS_EVIDENCE_CONFLICT,
    CLASS_KNOWN_OBSTACLE,
    CLASS_PENDING_BOUNDARY,
    CLASS_STEERING_LIMIT,
    CLASS_TURN_RADIUS_LIMIT,
    CLASS_UNKNOWN_CLEARANCE,
    TERMINATION_EVIDENCE_CONFLICT,
    TERMINATION_FEASIBLE_FOUND,
    TERMINATION_PENDING_EVIDENCE,
    RegenerationTarget,
    classify_candidate_rejection,
    plan_rejection_driven_regeneration,
    select_regeneration_strategy,
)
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_adaptive_planning import (
    EgoObservation,
    OccupancyEvidence,
    integrate_pose_conditioned_skills,
    load_measured_target_from_evidence,
    plan_pose_conditioned_target,
)
from vln.carla.scene_understanding import (
    ImageEvidence,
    SceneEvidenceBundle,
    parse_scene_understanding,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
EAST11_RUN = REPO_ROOT / "docs/evidence/cap-17-02-01/run-02/trial-A"
EAST11_EVIDENCE = (
    REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2"
)
TS = "2026-12-05T00:00:00+00:00"

BAY03_ANSWER = """SceneSummary: Verified production bay with a measured Entry arc.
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


def _ego(x: float, y: float, yaw_deg: float, actor_id: int = 9001) -> EgoObservation:
    return EgoObservation(
        actor_id=actor_id,
        type_id="vehicle.test",
        role_name="vln_test_ego",
        map_name="Carla/Maps/UndergroundCarPark",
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


@pytest.fixture(scope="module")
def bay03_case():
    target = bay03_alignment_target(task_id="cap17-02-02-test")
    endpoints = generate_approach_endpoints(target)
    bad = tuple(e for e in endpoints if abs(e.lateral_m) > 0.14)
    good = tuple(e for e in endpoints if abs(e.lateral_m) <= 0.08)
    grid = _clear_grid()
    occupancy = _occupancy(grid, scene_id="bay03-test", run_id="bay03-run")
    ego = _ego(-4.0, -15.0, -90.0)
    result = plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id="bay03-test",
        task_id="CAP-17.02-02",
        max_rounds=2,
        round1_max_endpoints=len(bad),
        max_candidates=24,
        round1_endpoints=bad,
    )
    return {
        "target": target,
        "endpoints": endpoints,
        "bad": bad,
        "good": good,
        "occupancy": occupancy,
        "ego": ego,
        "result": result,
    }


@pytest.fixture(scope="module")
def east11_case():
    if not (EAST11_RUN / "occupancy.json").is_file():
        pytest.skip("CAP-17.02-01 archived east11 evidence is absent")
    occupancy_payload = json.loads(
        (EAST11_RUN / "occupancy.json").read_text(encoding="utf-8")
    )
    nx, ny = occupancy_payload["nx"], occupancy_payload["ny"]
    step = occupancy_payload["step_m"]
    ox, oy = occupancy_payload["origin_xy_m"]
    statuses = ["UNKNOWN"] * (nx * ny)
    for cell in occupancy_payload["clear_cells"]:
        statuses[cell["iy"] * nx + cell["ix"]] = "KNOWN_CLEAR_AT_TESTED_QUERY"
    for cell in occupancy_payload["occupied_cells"]:
        statuses[cell["iy"] * nx + cell["ix"]] = "KNOWN_OBSTACLE"
    grid = CellGrid(ox, oy, step, nx, ny, tuple(statuses))
    view = ObservationView(
        observation_id="archived-east11",
        source="archived_real_cap17_02_01",
        timestamp_utc=occupancy_payload["captured_at_utc"],
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(statuses),
        viewpoint_xy_m=(-9.5, -30.5),
        viewpoint_yaw_deg=0.0,
    )
    occupancy = OccupancyEvidence.from_cell_grid(
        grid,
        scene_id="east11-test",
        captured_at_utc=occupancy_payload["captured_at_utc"],
        source_run_id=occupancy_payload["source_run_id"],
        frame_before=occupancy_payload["frame_before"],
        frame_after=occupancy_payload["frame_after"],
        source=occupancy_payload["source"],
        views=(view,),
        evidence_refs=tuple(occupancy_payload["evidence_refs"]),
    )
    ego_payload = json.loads(
        (EAST11_RUN / "ego_state.json").read_text(encoding="utf-8")
    )
    pose = ego_payload["pose"]
    ego = EgoObservation(
        actor_id=ego_payload["actor_id"],
        type_id=ego_payload["type_id"],
        role_name=ego_payload["role_name"],
        map_name=ego_payload["map_name"],
        x=pose["x"],
        y=pose["y"],
        z=pose["z"],
        yaw_deg=pose["yaw_deg"],
        pitch_deg=pose["pitch_deg"],
        roll_deg=pose["roll_deg"],
        linear_velocity_mps=ego_payload["linear_velocity_mps"],
        angular_velocity_deg_s=ego_payload["angular_velocity_deg_s"],
        acceleration_mps2=ego_payload["acceleration_mps2"],
        speed_mps=ego_payload["speed_mps"],
        bounding_box=ego_payload["bounding_box"],
        frame=ego_payload["frame"],
        captured_at_utc=ego_payload["captured_at_utc"],
    )
    target = load_measured_target_from_evidence(
        EAST11_EVIDENCE / "bay_geometry.json",
        EAST11_EVIDENCE / "entry_plan.json",
        registration_id="east11:east11_slot",
        measured_at_utc="2026-11-29T00:00:00+00:00",
        candidate_id="east11_approach_entry",
    )
    result = plan_rejection_driven_regeneration(
        target,
        ego,
        occupancy,
        scene_id="east11-test",
        task_id="CAP-17.02-02",
        max_rounds=2,
        round1_max_endpoints=3,
        max_candidates=24,
    )
    return {
        "target": target,
        "occupancy": occupancy,
        "ego": ego,
        "result": result,
    }


def _all_classes(round_) -> set[str]:
    return {item for rejection in round_.rejections for item in rejection.classes}


# ---------------------------------------------------------------------------
# A/B/G: steering, turn-radius and successful regeneration on the verified bay
# ---------------------------------------------------------------------------


def test_steering_limit_regeneration(bay03_case) -> None:
    result = bay03_case["result"]
    assert result.termination == TERMINATION_FEASIBLE_FOUND
    assert result.final_round == 2
    assert result.selected is not None
    classes = _all_classes(result.rounds[0])
    assert CLASS_STEERING_LIMIT in classes
    selected = result.selected
    metrics = selected.entry.get("metrics") or {}
    steer = metrics.get("entry_required_steer_deg")
    limit = metrics.get("max_steer_deg")
    assert steer is not None and limit is not None
    assert steer <= limit + 1e-6
    assert steer <= 45.0 + 1e-6


def test_turn_radius_regeneration(bay03_case) -> None:
    result = bay03_case["result"]
    assert CLASS_TURN_RADIUS_LIMIT in _all_classes(result.rounds[0])
    assert result.rounds[1].classification_counts().get("FEASIBLE", 0) > 0
    # Round 2 selected a genuinely different staging geometry.
    assert result.selected is not None
    selected_endpoint = result.selected.staging_pose.get("endpoint_id")
    assert selected_endpoint
    changed = [
        item
        for item in result.geometry_changes
        if item["candidate_id"] == result.selected.candidate_id
    ]
    assert changed
    assert changed[0]["real_geometry_change"] is True


def test_successful_regeneration_geometry_and_independent_evaluation(
    bay03_case,
) -> None:
    result = bay03_case["result"]
    assert result.termination == TERMINATION_FEASIBLE_FOUND
    assert result.final_plan.selected is not None
    assert result.final_plan.selected.candidate_id == result.selected.candidate_id
    assert result.rounds[1].classification_counts().get("FEASIBLE", 0) > 0
    changed = [item for item in result.geometry_changes if item["changed_fields"]]
    assert changed
    for item in changed:
        evaluation = item["evaluation_result"]
        assert evaluation["independent_round"] == 2
        assert evaluation["reused_round1_verdict"] is False
    # Round 1 had no feasible candidate; round 2 geometry is not a metadata edit.
    assert result.rounds[0].classification_counts().get("FEASIBLE", 0) == 0
    assert any(
        "staging_endpoint_id" in item["changed_fields"]
        or "family_id" in item["changed_fields"]
        or "path_length_m" in item["changed_fields"]
        for item in changed
    )


# ---------------------------------------------------------------------------
# C/D/E/H: real east11 known-obstacle, UNKNOWN, pending boundary, all rejected
# ---------------------------------------------------------------------------


def test_known_obstacle_regeneration(east11_case) -> None:
    result = east11_case["result"]
    assert CLASS_KNOWN_OBSTACLE in _all_classes(result.rounds[0])
    assert result.strategy is not None
    assert result.strategy.include_short_dubins is False
    assert result.rounds[1].rejections
    assert all(
        item["real_geometry_change"] for item in result.geometry_changes
    )
    # The obstacle evidence is not ignored: round 2 still reports it.
    assert CLASS_KNOWN_OBSTACLE in _all_classes(result.rounds[1])
    assert result.selected is None
    assert all(
        item["evaluation_result"]["reused_round1_verdict"] is False
        for item in result.geometry_changes
    )


def test_unknown_clearance_is_not_promoted(east11_case) -> None:
    result = east11_case["result"]
    assert CLASS_UNKNOWN_CLEARANCE in _all_classes(result.rounds[0])
    assert CLASS_UNKNOWN_CLEARANCE in _all_classes(result.rounds[1])
    assert "new_occupancy_observation" in result.required_evidence
    assert result.selected is None
    assert result.final_plan.selected is None
    for round_ in result.rounds:
        for candidate in round_.joint_plan.candidates:
            if candidate.feasible:
                # No feasible candidate may hide an UNKNOWN connector pose.
                assert int(candidate.connector.get("unknown_pose_count") or 0) == 0


def test_pending_boundary_stays_pending(east11_case) -> None:
    result = east11_case["result"]
    assert east11_case["target"].verified_boundary is False
    assert CLASS_PENDING_BOUNDARY in _all_classes(result.rounds[0])
    assert CLASS_PENDING_BOUNDARY in _all_classes(result.rounds[1])
    assert "target_boundary_verification" in result.required_evidence
    assert result.metadata["target_boundary_status"]["verified_boundary"] is False
    assert result.termination == TERMINATION_PENDING_EVIDENCE
    assert result.selected is None
    assert result.final_plan.selected is None


def test_all_rejected_preserves_evidence(east11_case) -> None:
    result = east11_case["result"]
    assert result.selected is None
    assert result.final_plan.selected is None
    assert result.termination == TERMINATION_PENDING_EVIDENCE
    assert len(result.rounds) == 2
    for round_ in result.rounds:
        assert round_.rejections
        for rejection in round_.rejections:
            assert rejection.classes
            assert rejection.production_classification
            assert rejection.rejection_id
            assert rejection.candidate_geometry["candidate_id"]


# ---------------------------------------------------------------------------
# F/I/J: conflict stop, regeneration limit, provenance
# ---------------------------------------------------------------------------


def test_evidence_conflict_stops_regeneration(bay03_case) -> None:
    target = RegenerationTarget.from_alignment_target(
        bay03_case["target"], all_endpoints=bay03_case["endpoints"]
    )
    candidate = JointParkingCandidate(
        candidate_id="CONFLICT_C1",
        connector_planner="vln.connector.analytic",
        start_pose={"x": -4.0, "y": -15.0},
        connector={
            "family_id": "DUBINS_LSL_r4.50",
            "path_length_m": 3.0,
            "unknown_pose_count": 0,
            "outside_coverage_pose_count": 0,
            "hard_failures": [],
        },
        staging_pose={"endpoint_id": "staging_s0.550_l+0.000", "x": -4.0},
        approach={},
        alignment={},
        entry={
            "status": "ENTRY_AUDIT_FAILED",
            "reasons": ["conflict between occupancy evidence sources"],
        },
        feasible=False,
        classification="INFEASIBLE_KNOWN_OBSTACLE",
        rejection_reasons=("EVIDENCE_CONFLICT", "conflict in occupancy"),
    )
    plan = JointParkingPlan(
        status="INFEASIBLE",
        scene_id="conflict-test",
        target_id="bay03",
        start_pose=VehicleStartPose(
            -4.0, -15.0, 5.785, math.radians(-90.0), 0.0,
            "test", TS,
        ),
        selected=None,
        candidates=(candidate,),
    )
    rejection = classify_candidate_rejection(
        candidate, generation_round=1, target=target, scene_id="conflict-test"
    )
    assert CLASS_EVIDENCE_CONFLICT in rejection.classes
    strategy, termination, required = select_regeneration_strategy(
        plan, (rejection,), all_endpoints=bay03_case["endpoints"]
    )
    assert strategy is None
    assert termination == TERMINATION_EVIDENCE_CONFLICT
    assert rejection.to_metadata()["classes"]


def test_regeneration_is_bounded_to_two_rounds(bay03_case, east11_case) -> None:
    assert len(bay03_case["result"].rounds) == 2
    assert len(east11_case["result"].rounds) == 2
    with pytest.raises(ValueError, match="max_rounds"):
        plan_rejection_driven_regeneration(
            bay03_case["target"],
            bay03_case["ego"],
            bay03_case["occupancy"],
            scene_id="limit-test",
            task_id="CAP-17.02-02",
            max_rounds=3,
            round1_max_endpoints=len(bay03_case["bad"]),
            max_candidates=8,
            round1_endpoints=bay03_case["bad"],
        )


def test_regeneration_provenance(bay03_case) -> None:
    result = bay03_case["result"]
    round1_ids = {
        candidate.candidate_id for candidate in result.rounds[0].joint_plan.candidates
    }
    round1_rejection_ids = {
        rejection.rejection_id for rejection in result.rounds[0].rejections
    }
    round2_ids = {
        candidate.candidate_id for candidate in result.rounds[1].joint_plan.candidates
    }
    assert result.geometry_changes
    for change in result.geometry_changes:
        assert change["candidate_id"] in round2_ids
        assert change["parent_candidate_ids"]
        assert set(change["parent_candidate_ids"]) <= round1_ids
        assert change["source_rejection_ids"]
        assert set(change["source_rejection_ids"]) <= round1_rejection_ids
        assert change["regeneration_strategy"]
        assert change["geometry_before"]
        assert change["geometry_after"]
        assert isinstance(change["changed_fields"], list)
        assert change["evaluation_result"]["independent_round"] == 2
        assert change["evaluation_result"]["reused_round1_verdict"] is False
    assert any(change["real_geometry_change"] for change in result.geometry_changes)


# ---------------------------------------------------------------------------
# K/L: production SkillGraph integration and CAP-17.02-01 regression
# ---------------------------------------------------------------------------


def _bundle_for_bay03(bay03_case) -> SceneEvidenceBundle:
    ego = bay03_case["ego"]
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


def test_final_candidate_reaches_production_skill_graph(bay03_case) -> None:
    result = bay03_case["result"]
    plan = result.final_plan
    assert plan.selected is not None
    bundle = _bundle_for_bay03(bay03_case)
    understanding = parse_scene_understanding(BAY03_ANSWER)
    integration = integrate_pose_conditioned_skills(
        plan,
        bundle,
        understanding,
        instruction="请停到 B03 车位",
    )
    assert integration.scene_graph_result is not None
    graph = integration.scene_graph_result.composition.graph
    assert graph is not None
    assert plan.selected.candidate_id in {
        candidate.candidate_id for candidate in plan.joint_plan.candidates
    }
    assert integration.planning_evidence.joint is not None
    assert integration.planning_evidence.joint.feasible is True
    assert graph.metadata.get("joint_candidate_id") == plan.selected.candidate_id
    assert integration.graph_validation is not None
    assert integration.graph_validation.execution_ready is False
    assert integration.graph_validation.to_dict()["checks"]["no_authorization_claim"] is True
    # Rejected round-1 candidates are not the selected identity.
    assert plan.selected.candidate_id not in {
        rejection.candidate_id for rejection in result.rounds[0].rejections
    }


def test_cap17_02_01_one_round_path_regression(east11_case) -> None:
    plan = plan_pose_conditioned_target(
        east11_case["target"],
        east11_case["ego"],
        east11_case["occupancy"],
        scene_id="one-round-regression",
        task_id="CAP-17.02-01",
        max_endpoints=3,
        max_candidates=24,
    )
    assert len(plan.joint_plan.candidates) == 24
    assert plan.selected is None
    assert plan.focus is not None
    assert plan.regeneration == {}
    assert plan.joint_plan.status == "INFEASIBLE"