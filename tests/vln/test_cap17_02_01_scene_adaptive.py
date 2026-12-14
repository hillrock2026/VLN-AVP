"""CAP-17.02-01 offline tests: real-ego schema, occupancy, pose adaptation.

No CARLA, network or Kernel call is made. The measured target records are read
from the archived CAP-15-AUTO-SKILL-DEMO-01B evidence; the occupancy grid and
the two Ego observations used to exercise the planner are explicit test
fixtures, not real CARLA observations. Mocked fixtures prove the integration
wiring, never the real scene.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.approach_feasibility import plan_approach_endpoint
from vln.carla.entry_maneuvers import ENTRY_PREVIEW_WALL_LIMIT_M
from vln.carla.north_w6_connector_search import CellGrid
from vln.parking.entry import EntryTolerances
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
)
from vln.carla.runtime_occupancy import ObservationView
from vln.carla.scene_adaptive_planning import (
    CELL_CLEAR,
    CELL_OCCUPIED,
    CELL_UNKNOWN,
    EGO_OBSERVATION_SCHEMA,
    INTEGRATION_NO_CANDIDATE,
    EgoEvidenceError,
    EgoObservation,
    OccupancyEvidence,
    OccupancyEvidenceError,
    associate_ego_images,
    compare_pose_conditioned_plans,
    integrate_pose_conditioned_skills,
    load_measured_target_from_evidence,
    plan_pose_conditioned_target,
)
from vln.carla.scene_understanding import (
    ImageEvidence,
    SceneEvidenceBundle,
    parse_scene_understanding,
)
from vln.carla.terminal_approach import (
    TERMINAL_FINE_HEADING_TOLERANCE_DEG,
    TERMINAL_FINE_POSITION_TOLERANCE_M,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = (
    REPO_ROOT
    / "docs/evidence/cap-15-auto-skill-demo-01b/feasibility-east11-r2"
)
TS = "2026-12-05T00:00:00+00:00"

ANSWER = """SceneSummary: Underground aisle with a measured east stall ahead.
EgoGrounding: AVAILABLE
TargetBayId: east11
TargetGrounding: GROUNDED
Occupancy: UNKNOWN
NavigableSpace: LIMITED
ParkingTask: REQUEST_OBSERVATION
Requirements: APPROACH;ALIGNMENT;ENTRY;POSE_REFINEMENT
Confidence: 0.7
Uncertainties: Occupancy partial
MissingEvidence: Occupancy grid
Conflicts: NONE
Replan: NONE"""


def _target():
    if not (EVIDENCE / "bay_geometry.json").is_file():
        pytest.skip("measured east11 evidence is absent")
    return load_measured_target_from_evidence(
        EVIDENCE / "bay_geometry.json",
        EVIDENCE / "entry_plan.json",
        registration_id="east11:east11_slot",
        measured_at_utc="2026-11-29T00:00:00+00:00",
        candidate_id="east11_approach_entry",
        instruction_terms=("east11", "东侧11号"),
    )


def _ego(x: float, y: float, yaw_deg: float, actor_id: int) -> EgoObservation:
    return EgoObservation(
        actor_id=actor_id,
        type_id="vehicle.test",
        role_name="vln_test_ego",
        map_name="Carla/Maps/UndergroundCarPark",
        x=x,
        y=y,
        z=5.787,
        yaw_deg=yaw_deg,
        pitch_deg=0.0,
        roll_deg=0.0,
        linear_velocity_mps={"x": 0.0, "y": 0.0, "z": 0.0},
        angular_velocity_deg_s={"x": 0.0, "y": 0.0, "z": 0.0},
        acceleration_mps2={"x": 0.0, "y": 0.0, "z": 0.0},
        speed_mps=0.0,
        bounding_box={"extent_m": {"x": 2.5, "y": 0.94, "z": 0.75}},
        frame=1000,
        captured_at_utc=TS,
    )


def _image(image_id: str, sim_frame: int = 1000) -> ImageEvidence:
    return ImageEvidence(
        image_id=image_id,
        path=f"/fake/{image_id}.png",
        sha256="a" * 64,
        width=960,
        height=540,
        frame_id=sim_frame - 1,
        sim_frame=sim_frame,
        timestamp_s=float(sim_frame),
        camera_transform={"world": {"location_m": {"x": -9.5, "y": -30.5, "z": 7.0}}},
        role="ego_front",
    )


def _grid(
    *,
    ox: float = -22.0,
    oy: float = -42.0,
    step: float = 0.4,
    nx: int = 76,
    ny: int = 52,
    unknown_every: int = 0,
) -> CellGrid:
    statuses = [CELL_CLEAR] * (nx * ny)
    if unknown_every:
        for index in range(0, nx * ny, unknown_every):
            statuses[index] = CELL_UNKNOWN
    return CellGrid(ox, oy, step, nx, ny, tuple(statuses))


def _occupancy(grid: CellGrid, run_id: str = "run-A") -> OccupancyEvidence:
    view = ObservationView(
        observation_id=f"{run_id}:occupancy",
        source="test_fixture",
        timestamp_utc=TS,
        coverage_bounds_m=tuple(grid.coverage_bounds),
        cell_count=len(grid.statuses),
        viewpoint_xy_m=(-9.5, -30.5),
        viewpoint_yaw_deg=0.0,
    )
    return OccupancyEvidence.from_cell_grid(
        grid,
        scene_id="cap17-02-test",
        captured_at_utc=TS,
        source_run_id=run_id,
        frame_before=1000,
        frame_after=1000,
        source="test_fixture",
        views=(view,),
        evidence_refs=(f"occupancy:{run_id}",),
    )


@pytest.fixture(scope="module")
def target():
    return _target()


@pytest.fixture(scope="module")
def plans(target):
    grid = _grid(unknown_every=997)
    plan_a = plan_pose_conditioned_target(
        target,
        _ego(-9.5, -30.5, 0.0, 9001),
        _occupancy(grid, "run-A"),
        scene_id="cap17-02-test:run-A",
        task_id="CAP-17.02-01",
        max_endpoints=3,
        max_candidates=24,
    )
    plan_b = plan_pose_conditioned_target(
        target,
        _ego(-9.5, -31.7, 0.0, 9002),
        _occupancy(grid, "run-B"),
        scene_id="cap17-02-test:run-B",
        task_id="CAP-17.02-01",
        max_endpoints=3,
        max_candidates=24,
    )
    return plan_a, plan_b


@pytest.fixture(scope="module")
def bundle(target):
    return SceneEvidenceBundle(
        scene_id="cap17-02-test",
        captured_at_utc=TS,
        map_name="Carla/Maps/UndergroundCarPark",
        carla_endpoint="127.0.0.1:2000",
        snapshot_id="snapshot-test",
        snapshot_frame=1000,
        snapshot_frame_end=1000,
        snapshot_status="COMPLETE",
        images=(_image("front"), _image("high")),
        ego={
            "status": "AVAILABLE",
            "pose": {"x": -9.5, "y": -30.5, "z": 5.787, "yaw_deg": 0.0},
        },
        scene_geometry={},
        target={
            "bay_id": "east11",
            "slot_node_id": "east11_slot",
            "approach_node_id": target.alignment_target.approach_node_id,
        },
        obstacles={"static_count": 10},
        occupancy={
            "status": "UNKNOWN",
            "grid_available": True,
            "unknown_cell_count": 10,
        },
        limitations=("target boundary measured but unverified",),
    )


# ---------------------------------------------------------------------------
# 1-5: ego evidence, occupancy provenance, UNKNOWN and coordinate frame
# ---------------------------------------------------------------------------


def test_ego_observation_schema_and_validation() -> None:
    ego = _ego(-9.5, -30.5, 0.0, 9001)
    payload = ego.to_metadata()
    assert payload["schema"] == EGO_OBSERVATION_SCHEMA
    assert payload["actor_id"] == 9001
    assert payload["pose"]["x"] == pytest.approx(-9.5)
    assert payload["speed_mps"] == 0.0
    assert payload["stopped"] is True
    assert "CARLA world frame" in payload["coordinate_frame"]
    with pytest.raises(EgoEvidenceError, match="actor_id"):
        _ego(0.0, 0.0, 0.0, 0)
    with pytest.raises(EgoEvidenceError, match="speed_mps"):
        EgoObservation(
            **{**_ego(0, 0, 0, 1).__dict__, "speed_mps": -1.0}
        )


def test_ego_image_frame_association_and_stale_rejection() -> None:
    ego = _ego(-9.5, -30.5, 0.0, 9001)
    association = associate_ego_images(
        ego, (_image("front", 1004), _image("high", 1007))
    )
    deltas = {item["image_id"]: item["frame_delta"] for item in association["images"]}
    assert deltas == {"front": 4, "high": 7}
    assert association["ego_actor_id"] == 9001
    with pytest.raises(EgoEvidenceError, match="frames from ego"):
        associate_ego_images(ego, (_image("stale", 1400),))


def test_occupancy_provenance_and_counts() -> None:
    grid = _grid(unknown_every=100)
    occupancy = _occupancy(grid)
    counts = occupancy.counts()
    assert counts[CELL_CLEAR] + counts[CELL_OCCUPIED] + counts[CELL_UNKNOWN] == len(
        grid.statuses
    )
    assert counts[CELL_UNKNOWN] > 0
    metadata = occupancy.to_metadata(include_cells=False)
    assert metadata["origin_xy_m"] == [pytest.approx(-22.0), pytest.approx(-42.0)]
    assert metadata["step_m"] == pytest.approx(0.4)
    assert metadata["coverage_xy_m"][0] < metadata["coverage_xy_m"][1]
    assert metadata["coverage_xy_m"][2] < metadata["coverage_xy_m"][3]
    assert metadata["frame_before"] == 1000
    assert metadata["source_run_id"] == "run-A"
    assert len(metadata["status_digest_sha256"]) == 64


def test_unknown_cells_are_preserved() -> None:
    grid = _grid(unknown_every=7)
    occupancy = _occupancy(grid)
    assert occupancy.unknown_cell_count > 0
    metadata = occupancy.to_metadata()
    unknown_cells = metadata["unknown_cells"]
    assert unknown_cells
    for cell in unknown_cells[:5]:
        assert occupancy.status_at(cell["x"], cell["y"]) == CELL_UNKNOWN
    snapshot = occupancy.to_runtime_snapshot()
    assert snapshot.cells.statuses == grid.statuses
    assert snapshot.counts()[CELL_UNKNOWN] > 0


def test_occupancy_coordinate_frame_and_shape_validation() -> None:
    with pytest.raises(OccupancyEvidenceError, match="coordinate frame"):
        OccupancyEvidence.from_cell_grid(
            _grid(),
            scene_id="scene",
            captured_at_utc=TS,
            source_run_id="run",
            frame_before=1,
            frame_after=1,
            source="test",
            views=(
                ObservationView(
                    observation_id="view",
                    source="test",
                    timestamp_utc=TS,
                    coverage_bounds_m=(0.0, 1.0, 0.0, 1.0),
                    cell_count=4,
                ),
            ),
            coordinate_frame="fabricated_frame",
        )
    with pytest.raises(OccupancyEvidenceError, match="nx\\*ny"):
        OccupancyEvidence(
            scene_id="scene",
            origin_xy=(0.0, 0.0),
            step_m=0.5,
            nx=2,
            ny=2,
            statuses=(CELL_CLEAR,),
            captured_at_utc=TS,
            source_run_id="run",
            frame_before=1,
            frame_after=1,
            source="test",
            views=(
                ObservationView(
                    observation_id="view",
                    source="test",
                    timestamp_utc=TS,
                    coverage_bounds_m=(0.0, 1.0, 0.0, 1.0),
                    cell_count=4,
                ),
            ),
        )
    with pytest.raises(OccupancyEvidenceError, match="unknown cell status"):
        OccupancyEvidence(
            scene_id="scene",
            origin_xy=(0.0, 0.0),
            step_m=0.5,
            nx=2,
            ny=1,
            statuses=(CELL_CLEAR, "VACANT"),
            captured_at_utc=TS,
            source_run_id="run",
            frame_before=1,
            frame_after=1,
            source="test",
            views=(
                ObservationView(
                    observation_id="view",
                    source="test",
                    timestamp_utc=TS,
                    coverage_bounds_m=(0.0, 0.5, 0.0, 0.5),
                    cell_count=2,
                ),
            ),
        )


# ---------------------------------------------------------------------------
# 6-8: same target, two poses, pose-conditioned candidates and provenance
# ---------------------------------------------------------------------------


def test_same_target_two_poses(target, plans) -> None:
    plan_a, plan_b = plans
    assert plan_a.target.bay_id == plan_b.target.bay_id == "east11"
    assert plan_a.target.registration_id == plan_b.target.registration_id
    assert target.bay_id not in ("bay03", "bay11")
    assert plan_a.ego.actor_id != plan_b.ego.actor_id
    assert (plan_a.ego.x, plan_a.ego.y) != (plan_b.ego.x, plan_b.ego.y)
    assert plan_a.start.source.startswith("real_carla_actor:9001")
    assert plan_b.start.source.startswith("real_carla_actor:9002")
    polygon = target.bay.slot_polygon
    assert len(polygon) == 4
    assert target.entry_candidate.geometry_status


def test_pose_conditioned_candidate_generation(plans) -> None:
    plan_a, plan_b = plans
    assert plan_a.joint_plan.candidates
    assert plan_b.joint_plan.candidates
    comparison = compare_pose_conditioned_plans(plan_a, plan_b)
    assert comparison["target_identity"]["bay_id"] == "east11"
    assert comparison["differences"]
    assert comparison["meaningful_pose_conditioned_difference"] is True
    fields = {item["field"] for item in comparison["differences"]}
    assert fields & {
        "classification_counts",
        "connector_family_counts",
        "staging_endpoint_counts",
        "connector_path_lengths_m",
        "focus_connector_path_length_m",
    }


def test_candidate_provenance_preserved(plans) -> None:
    plan_a, _ = plans
    payload = plan_a.to_metadata()
    assert payload["ego"]["actor_id"] == 9001
    assert payload["start_pose"]["source"].startswith("real_carla_actor")
    assert payload["target_identity"]["bay_id"] == "east11"
    assert "CARLA world frame" in payload["occupancy"]["coordinate_frame"]
    assert payload["candidates"]
    assert payload["focus_candidate_id"]
    for candidate in payload["candidates"]:
        assert candidate["candidate_id"]
        assert "classification" in candidate
        if not candidate["feasible"]:
            assert candidate["rejection_reasons"]


# ---------------------------------------------------------------------------
# 9-13: candidate -> graph -> validator, rejection, thresholds, no session
# ---------------------------------------------------------------------------


def test_candidate_reaches_skill_graph_and_validator(plans, bundle) -> None:
    plan_a, _ = plans
    understanding = parse_scene_understanding(
        ANSWER, registered_bay_ids=("east11",)
    )
    integration = integrate_pose_conditioned_skills(
        plan_a,
        bundle,
        understanding,
        instruction="请停到东侧11号车位",
    )
    assert integration.status == INTEGRATION_NO_CANDIDATE
    assert integration.scene_graph_result is not None
    assert integration.scene_graph_result.composition.graph is not None
    assert integration.graph_validation is not None
    assert integration.graph_validation.execution_ready is False
    assert integration.graph_validation.ok is False
    assert integration.planning_evidence.connectors
    verdict = next(iter(integration.planning_evidence.connectors.values()))
    assert verdict.feasible is False
    assert verdict.selected_id
    assert verdict.blocking_reasons
    # The candidate is carried as a scene fact, not discarded.
    facts = integration.scene_graph_result.bundle.facts.facts
    assert facts["pose_conditioned_candidate_feasible"] == "UNSATISFIED"


def test_infeasible_candidates_keep_rejection_reasons(plans) -> None:
    plan_a, _ = plans
    assert plan_a.selected is None
    assert plan_a.focus is not None
    assert plan_a.focus.feasible is False
    assert plan_a.focus.rejection_reasons
    for candidate in plan_a.joint_plan.candidates:
        if not candidate.feasible:
            assert candidate.rejection_reasons
    # The best pending candidate is the focus, not a promoted candidate.
    assert plan_a.focus.classification != "FEASIBLE"


def test_no_session_planner_capability_handling(plans, bundle) -> None:
    plan_a, _ = plans
    understanding = parse_scene_understanding(
        ANSWER, registered_bay_ids=("east11",)
    )
    integration = integrate_pose_conditioned_skills(
        plan_a, bundle, understanding, instruction="请停到东侧11号车位"
    )
    composition = integration.scene_graph_result.composition
    assert composition.status in ("PENDING_EVIDENCE", "INFEASIBLE")
    selected_skills = set(composition.selected_skills.values())
    assert not any(skill.startswith("vln.motion.") for skill in selected_skills)
    # No connector node is claimed without the live-session capability.
    assert "plan_connector" not in composition.selected_skills
    assert integration.graph_validation.execution_ready is False


def test_safety_threshold_regression() -> None:
    assert math.degrees(MAX_STEER_EFF) == pytest.approx(45.0)
    assert WHEELBASE == pytest.approx(3.0)
    assert STEER_COMMAND_LIMIT == pytest.approx(0.900)
    assert EntryTolerances().route_deviation_m == pytest.approx(0.50)
    assert ENTRY_PREVIEW_WALL_LIMIT_M == pytest.approx(0.75)
    assert TERMINAL_FINE_POSITION_TOLERANCE_M == pytest.approx(0.10)
    assert TERMINAL_FINE_HEADING_TOLERANCE_DEG == pytest.approx(1.5)


# ---------------------------------------------------------------------------
# 14: CAP-17.01-01 regression and target identity
# ---------------------------------------------------------------------------


def test_cap17_01_01_bay_parsing_regression() -> None:
    answer = ANSWER.replace("east11", "bay03")
    understanding = parse_scene_understanding(answer)
    assert understanding.target_bay_id == "bay03"
    with pytest.raises(Exception, match="not a registered bay"):
        parse_scene_understanding(answer.replace("bay03", "bay99"))
    east11 = parse_scene_understanding(
        ANSWER, registered_bay_ids=("east11",)
    )
    assert east11.target_bay_id == "east11"
    with pytest.raises(Exception, match="not a registered bay"):
        parse_scene_understanding(ANSWER)  # east11 is not a global bay


def test_cap17_01_01_registered_planner_still_works() -> None:
    from vln.carla.alignment_scene import bay03_alignment_target

    plan = plan_approach_endpoint(
        task_id="cap17-regression",
        target=bay03_alignment_target(task_id="cap17-regression"),
    )
    assert plan.evaluations
    assert plan.status in ("selected", "no_feasible_endpoint")