"""CAP-18.03-08-45: EntryCandidate -> SkillGraph -> Tracker integration.

Offline only: no CARLA server, Agent-Kernel Session/Permit/HMAC, or real
motion. Real planning inputs are the CAP-44 geometry probe and latest
Alignment staging poses; the tracker tests use the existing fake CARLA tick
harness only.
"""

from __future__ import annotations

import copy
import importlib.util
import json
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.entry_control import entry_segment_command
from vln.carla.entry_route import build_segments, route_geometry_audit
from vln.carla.entry_scene import select_profile_entry_route
from vln.carla.parking_verdict import (
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_ID,
    BAY11_SLOT_NODE_ID,
    PARKING_FOOTPRINT,
    PARKING_SLOT_NODE_ID,
)
from vln.carla.route_control import cumulative_lengths
from vln.carla.target_profiles import PARKING_TARGET_PROFILES
from vln.parking.entry import EntryRoute, EntryTolerances, entry_route_hash
from vln.skills import (
    CompositionRequest,
    EntryCandidateBinding,
    ParkingTaskSpec,
    PlanningEvidence,
    SceneFacts,
    SkillComposer,
    SkillGraphValidator,
    TaskConstraints,
)
from vln.skills.entry_candidate_binding import (
    build_entry_candidate_binding,
    validate_entry_candidate_binding_runtime,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.lifecycle_evidence import (
    build_after_entry_bundle,
    validate_after_entry_bundle,
)
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.validator import IssueCode

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
ENTRY_SCRIPT = REPO_ROOT / "scripts" / "carla_cap07b04_entry.py"

BAY11_REAL_POSE = (-4.2837, -10.9454, -1.423939)
BAY03_REAL_POSE = (-4.0002, -17.1467, -1.55236)

pytestmark = pytest.mark.skipif(
    not PROBE.is_file(),
    reason="real geometry probe evidence is absent",
)


@pytest.fixture(scope="module")
def obstacles() -> tuple[tuple[float, float], ...]:
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )


@pytest.fixture(scope="module")
def real_bindings(obstacles):
    bindings = {}
    for key, profile_key, pose, task in (
        (
            "bay11",
            (BAY11_ID, BAY11_SLOT_NODE_ID),
            BAY11_REAL_POSE,
            "cap45-bay11",
        ),
        (
            "bay03",
            (BAY03_ID, PARKING_SLOT_NODE_ID),
            BAY03_REAL_POSE,
            "cap45-bay03",
        ),
    ):
        route, audit = select_profile_entry_route(
            PARKING_TARGET_PROFILES[profile_key],
            task_id=task,
            actual_pose=pose,
            obstacle_points=obstacles,
            planning_only=True,
        )
        raw = audit["entry_candidate_binding"]
        bindings[key] = {
            "route": route,
            "audit": audit,
            "binding": EntryCandidateBinding.from_metadata(raw),
            "metadata": raw,
        }
    return bindings


def test_real_bay11_and_bay03_entry_candidates_map_to_production_bindings(
    real_bindings,
):
    for key in ("bay11", "bay03"):
        entry = real_bindings[key]
        route = entry["route"]
        binding = entry["binding"]
        assert binding.family in ("ARC_ADAPTIVE",)
        assert binding.candidate_id
        assert binding.staging_pose == pytest.approx(route.start_pose)
        assert binding.path_start_pose[:2] == pytest.approx(route.points[0])
        assert binding.path_start_offset_m <= 0.05 + 1e-9
        assert binding.path_start_heading_error_deg <= 5.0 + 1e-9
        assert binding.target_pose == pytest.approx(route.target_pose)
        assert binding.target_heading_rad == pytest.approx(
            route.target_heading_rad
        )
        assert binding.terminal_pose[:2] == pytest.approx(route.target_pose)
        assert binding.terminal_pose[2] == pytest.approx(
            route.target_heading_rad
        )
        assert binding.terminal_tolerances == route.tolerances.to_metadata()
        assert binding.stop_conditions["speed_cap_mps"] > 0.0
        assert binding.stop_conditions["route_deviation_m"] == pytest.approx(
            0.50
        )
        assert binding.stop_conditions["position_m"] == pytest.approx(0.25)
        assert binding.stop_conditions["heading_deg"] == pytest.approx(5.0)
        assert binding.directions == ("FORWARD",)
        assert binding.execution_supported is True
        assert binding.feasibility_state == "PLANNING_ONLY"
        assert binding.execution_ready is False
        assert binding.production_feasible is False
        assert binding.geometry_issues() == ()
        assert binding.required_steer_deg is not None
        assert binding.required_steer_deg <= 45.0
        assert binding.required_command is not None
        assert binding.required_command <= 0.9
        assert binding.min_obstacle_clearance_m is not None
        assert binding.terminal_footprint_inside_bay is True
        assert binding.route_hash == route.route_hash
        assert binding.route_length_m == pytest.approx(route.length_m)
        # Metadata round-trip keeps identity and constraints.
        parsed = EntryCandidateBinding.from_metadata(binding.to_metadata())
        assert parsed.binding_id == binding.binding_id
        assert parsed.to_metadata()["stop_conditions"] == binding.to_metadata()[
            "stop_conditions"
        ]
        assert parsed.geometry_issues() == ()
        # Same pose/route is structurally valid but still NOT executable.
        structural = binding.validate_runtime(
            current_pose=binding.staging_pose,
            current_route=route,
            current_tolerances=route.tolerances.to_metadata(),
            require_execution_ready=False,
        )
        assert structural["ok"] is True
        assert structural["feasibility_state"] == "PLANNING_ONLY"
        assert structural["execution_ready"] is False
        executable = binding.validate_runtime(
            current_pose=binding.staging_pose,
            current_route=route,
            current_tolerances=route.tolerances.to_metadata(),
            require_execution_ready=True,
        )
        assert executable["ok"] is False
        assert "entry_candidate_not_production_feasible:PLANNING_ONLY" in (
            executable["reasons"]
        )


def test_entry_binding_rejects_pose_target_route_tolerance_and_revision_drift(
    real_bindings,
):
    entry = real_bindings["bay11"]
    binding = entry["binding"]
    route = entry["route"]

    moved = binding.validate_runtime(
        current_pose=(
            binding.staging_pose[0] + 0.08,
            binding.staging_pose[1],
            binding.staging_pose[2],
        ),
        current_route=route,
        require_execution_ready=False,
    )
    assert moved["ok"] is False
    assert any(
        reason.startswith("stale_staging_pose_distance:")
        for reason in moved["reasons"]
    )
    turned = binding.validate_runtime(
        current_pose=(
            binding.staging_pose[0],
            binding.staging_pose[1],
            binding.staging_pose[2] + math.radians(8.0),
        ),
        current_route=route,
        require_execution_ready=False,
    )
    assert any(
        reason.startswith("stale_staging_pose_heading:")
        for reason in turned["reasons"]
    )
    stale_rev = validate_entry_candidate_binding_runtime(
        binding,
        current_pose=binding.staging_pose,
        observation_revision=(
            None
            if binding.observation_revision is None
            else binding.observation_revision + 1
        ),
        require_execution_ready=False,
    )
    if binding.observation_revision is not None:
        assert any(
            reason.startswith("stale_observation_revision:")
            for reason in stale_rev["reasons"]
        )
    revision_mismatch = binding.validate_runtime(
        current_pose=binding.staging_pose,
        observation_revision=7,
        require_execution_ready=False,
    )
    assert any(
        reason.startswith("stale_observation_revision:")
        for reason in revision_mismatch["reasons"]
    )
    target_moved = binding.validate_runtime(
        current_pose=binding.staging_pose,
        current_target_pose=(
            binding.target_pose[0] + 0.2,
            binding.target_pose[1],
        ),
        require_execution_ready=False,
    )
    assert "target_pose_mismatch" in target_moved["reasons"]
    tolerances = dict(binding.terminal_tolerances)
    tolerances["position_m"] = 0.5
    tolerance_changed = binding.validate_runtime(
        current_pose=binding.staging_pose,
        current_tolerances=tolerances,
        require_execution_ready=False,
    )
    assert "terminal_tolerance_mismatch:position_m" in tolerance_changed[
        "reasons"
    ]
    wrong_route = SimpleNamespace(
        route_hash="0" * 64,
        start_pose=binding.staging_pose,
        target_pose=binding.target_pose,
        target_heading_rad=binding.target_heading_rad,
        tolerances=None,
    )
    route_mismatch = binding.validate_runtime(
        current_pose=binding.staging_pose,
        current_route=wrong_route,
        require_execution_ready=False,
    )
    assert "route_hash_mismatch" in route_mismatch["reasons"]


def test_entry_binding_rejects_tampered_geometry_and_unsupported_direction(
    real_bindings,
):
    entry = real_bindings["bay03"]
    metadata = copy.deepcopy(entry["metadata"])
    metadata["staging_pose"] = [
        metadata["staging_pose"][0] + 1.0,
        metadata["staging_pose"][1],
        metadata["staging_pose"][2] + 0.5,
    ]
    tampered = EntryCandidateBinding.from_metadata(metadata)
    assert "STAGING_PATH_START_POSITION_MISMATCH" in tampered.geometry_issues()
    assert "STAGING_PATH_START_HEADING_MISMATCH" in tampered.geometry_issues()

    # A reverse-only candidate must never be execution-ready.
    route = entry["route"]
    audit = dict(route_geometry_audit(route))
    reach = {
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
        "execution_ready": True,
        "required_command": 0.7,
        "required_steer_deg": 30.0,
    }
    audit["reachability"] = reach
    audit["execution_ready"] = True
    selected = {
        "candidate_id": "reverse-candidate",
        "family": "REVERSE_DUBINS",
        "directions": ["REVERSE"],
        "execution_supported": False,
        "planning_state": "PLANNING_ONLY",
        "gear_transitions": 0,
        "required_steer_deg": 30.0,
        "min_radius_m": 4.0,
        "min_obstacle_clearance_m": 0.5,
        "terminal_footprint_inside_bay": True,
        "terminal_boundary_clearance_m": 0.2,
        "reachability": reach,
    }
    binding = build_entry_candidate_binding(
        route,
        audit,
        task_id="cap45-reverse",
        selected_metadata=selected,
    )
    assert binding.execution_ready is False
    assert binding.production_feasible is False
    assert "EXECUTION_DIRECTION_UNSUPPORTED" in binding.geometry_issues()


def _ready_binding(real_bindings):
    entry = real_bindings["bay11"]
    route = entry["route"]
    audit = dict(route_geometry_audit(route))
    reach = {
        "overall_reachability": "FEASIBLE_CLOSED_LOOP",
        "execution_ready": True,
        "required_command": 0.7,
        "required_steer_deg": 30.0,
        "geometric_status": "FEASIBLE",
        "physical_steering_status": "FEASIBLE",
        "command_mapping_status": "FEASIBLE",
    }
    audit["reachability"] = reach
    audit["execution_ready"] = True
    selected = {
        "candidate_id": entry["binding"].candidate_id,
        "family": "ARC_ADAPTIVE",
        "directions": ["FORWARD"],
        "execution_supported": True,
        "planning_state": "PRODUCTION_FEASIBLE",
        "gear_transitions": 0,
        "required_steer_deg": 30.0,
        "min_radius_m": 4.0,
        "min_obstacle_clearance_m": 0.5,
        "terminal_footprint_inside_bay": True,
        "terminal_boundary_clearance_m": 0.2,
        "reachability": reach,
    }
    return build_entry_candidate_binding(
        route,
        audit,
        task_id="cap45-ready-fixture",
        selected_metadata=selected,
    )


def _compose_graph(binding, real_bindings):
    registry = build_production_registry()
    link = KernelSessionLink(
        SimpleNamespace(send=lambda request: None),
        session_id="cap45-test-session",
    )
    delegates = {
        skill_id: KernelMotionDelegate(
            link, lambda inputs: {"outcome": "OK"}, stage_name=skill_id
        )
        for skill_id in (
            "vln.motion.approach",
            "vln.motion.alignment",
            "vln.motion.entry",
            "vln.motion.refinement",
        )
    }
    delegates["vln.scene.reobserve"] = lambda inputs: {"observation": {}}
    attach_stage_executors(registry, delegates)
    task = ParkingTaskSpec(
        task_id="cap45-graph",
        target_id="bay11",
        slot_node_id="bay11_slot",
    )
    scene = SceneFacts(
        scene_id="cap45-graph-scene",
        occupancy_grid_available=True,
        alignment_target_available=True,
        measured_bay_geometry_available=True,
        geometry_complete=True,
        geometry_production_ready=True,
        direct_entry_approach=True,
        requires_connector=False,
        facts={
            "carla_session": "SATISFIED",
            "vehicle_stopped": "SATISFIED",
            "occupancy_grid_available": "SATISFIED",
        },
    )
    planning = PlanningEvidence(entry_candidate_binding=binding)
    composition = SkillComposer().compose(
        CompositionRequest(
            task=task,
            scene=scene,
            constraints=TaskConstraints(require_refinement=True),
            planning=planning,
        ),
        registry,
    )
    return registry, composition, planning


def test_skill_graph_carries_entry_binding_and_validator_detects_mismatch(
    real_bindings,
):
    ready = _ready_binding(real_bindings)
    assert ready.feasibility_state == "PRODUCTION_FEASIBLE"
    assert ready.execution_ready is True
    assert ready.production_feasible is True
    assert ready.geometry_issues() == ()
    registry, composition, planning = _compose_graph(ready, real_bindings)
    assert composition.graph is not None
    assert {"enter_bay", "verify_entry", "refine_pose"} <= set(
        composition.graph.node_ids
    )
    for node_id in ("enter_bay", "verify_entry", "refine_pose"):
        node = composition.graph.node(node_id)
        payload = node.metadata.get("entry_candidate_binding")
        assert isinstance(payload, dict)
        parsed = EntryCandidateBinding.from_metadata(payload)
        assert parsed.binding_id == ready.binding_id
        assert parsed.candidate_id == ready.candidate_id
        assert parsed.staging_pose == pytest.approx(ready.staging_pose)
        assert parsed.target_pose == pytest.approx(ready.target_pose)
        assert parsed.terminal_tolerances == ready.terminal_tolerances
        assert parsed.stop_conditions == ready.stop_conditions
        assert parsed.directions == ("FORWARD",)
        assert node.metadata.get("entry_candidate_binding_id") == (
            ready.binding_id
        )
    assert composition.graph.metadata.get("entry_candidate_binding_id") == (
        ready.binding_id
    )
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(composition.graph)
    assert validation.checks.get("entry_candidate_binding") is True
    assert not [
        issue
        for issue in validation.errors
        if issue.code.startswith("ENTRY_CANDIDATE_BINDING")
    ]

    # Tampering with the Entry node geometry must be rejected by the validator.
    tampered_nodes = []
    for node in composition.graph.nodes:
        if node.node_id == "enter_bay":
            payload = copy.deepcopy(node.metadata["entry_candidate_binding"])
            payload["staging_pose"][0] += 0.5
            node = replace(
                node,
                metadata={
                    **dict(node.metadata),
                    "entry_candidate_binding": payload,
                },
            )
        tampered_nodes.append(node)
    tampered = replace(composition.graph, nodes=tuple(tampered_nodes))
    tampered_validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning,
    ).validate(tampered)
    assert IssueCode.ENTRY_CANDIDATE_BINDING_MISMATCH in (
        tampered_validation.error_codes()
    )

    # A PLANNING_ONLY binding can be carried for diagnostics, never executed.
    planning_only = real_bindings["bay11"]["binding"]
    registry2, composition2, planning2 = _compose_graph(
        planning_only, real_bindings
    )
    validation2 = SkillGraphValidator(
        registry2,
        context_types=composition2.context_types,
        facts=composition2.facts,
        planning=planning2,
    ).validate(composition2.graph)
    assert validation2.execution_ready is False
    assert IssueCode.ENTRY_CANDIDATE_NOT_EXECUTION_READY in (
        validation2.error_codes()
    )


# --------------------------------------------------------------------------- #
# Production Entry tracker / real feedback tests (fake CARLA only)
# --------------------------------------------------------------------------- #


def _load_fake_carla_module():
    path = (
        REPO_ROOT
        / "tests/vln/test_cap16_02_03_02a02_steering_telemetry.py"
    )
    spec = importlib.util.spec_from_file_location(
        "cap45_fake_carla_fixture", path
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


A02 = _load_fake_carla_module()


def _tracker_route(
    length_m: float = 3.0, max_segment_distance_m: float = 1.0
) -> EntryRoute:
    points = ((0.0, 0.0), (length_m, 0.0))
    cumulative = tuple(cumulative_lengths(points))
    heading = 0.0
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=max_segment_distance_m,
        target_heading_rad=heading,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=(length_m, 0.0),
        target_heading_rad=heading,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap45-tracker",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=(0.0, 0.0, heading),
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=(length_m, 0.0),
        target_heading_rad=heading,
        bay_polygon=((-2.0, -4.0), (8.0, -4.0), (8.0, 4.0), (-2.0, 4.0)),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id="cap45-tracker-route",
        source="cap45 tracker unit route",
    )


def test_entry_segment_command_exposes_tracking_and_saturation_metrics():
    from vln.carla.entry_scene import build_bay03_entry_route

    route, _audit = build_bay03_entry_route(
        task_id="cap45-command",
        actual_pose=(-4.0, -17.11, -math.pi / 2.0),
        obstacle_points=(),
    )
    segment = route.segments[0]
    s = min(2.0, route.length_m - 0.1)
    x, y = route.point_at_s(s)
    tangent = route.tangent_at_s(s)
    low_speed = entry_segment_command(
        route,
        segment,
        x=x,
        y=y,
        yaw_rad=tangent,
        speed_mps=0.10,
        s=s,
        cross_track_m=0.0,
        speed_cap_mps=0.35,
    )
    high_speed = entry_segment_command(
        route,
        segment,
        x=x,
        y=y,
        yaw_rad=tangent,
        speed_mps=0.35,
        s=s,
        cross_track_m=0.0,
        speed_cap_mps=0.35,
    )
    assert low_speed.path_curvature_1pm == pytest.approx(
        high_speed.path_curvature_1pm
    )
    assert low_speed.curvature_steer == pytest.approx(
        high_speed.curvature_steer
    )
    assert abs(low_speed.heading_error_deg) <= 1e-6
    metadata = low_speed.to_metadata()
    for key in (
        "heading_error_deg",
        "path_curvature_1pm",
        "curvature_steer",
        "steer_saturated",
        "steer_saturation_limit",
    ):
        assert key in metadata
    # A large heading error saturates the same 0.900 command clamp.
    saturated = entry_segment_command(
        route,
        segment,
        x=x,
        y=y,
        yaw_rad=tangent + math.radians(80.0),
        speed_mps=0.20,
        s=s,
        cross_track_m=0.0,
        speed_cap_mps=0.35,
    )
    assert abs(saturated.command.steer) <= 0.9 + 1e-9
    assert saturated.steer_saturated is True


def test_entry_driver_records_real_feedback_and_fails_closed():
    with A02._load_script("cap45_entry_driver", ENTRY_SCRIPT) as entry04:
        route = _tracker_route()
        ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0, dx=0.02, dy=0.0)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        result = entry04._drive_entry_segment(
            session,
            ego,
            route,
            route.segments[0],
            start_s=0.0,
            budget=entry04.EntryBudget(),
            baseline_collisions=0,
            collision_events=[],
        )
    assert result["records"]
    tracking = next(
        record["tracking"]
        for record in result["records"]
        if "tracking" in record and record["tracking"]["progress_m"] > 0.0
    )
    assert tracking["feedback_valid"] is True
    assert tracking["feedback_source"] == (
        "carla_ego_transform_and_velocity"
    )
    assert tracking["progress_m"] > 0.0
    assert tracking["lateral_error_m"] == pytest.approx(0.0, abs=1e-6)
    assert tracking["heading_error_deg"] == pytest.approx(0.0, abs=1e-6)
    assert tracking["speed_post_mps"] == pytest.approx(0.4)
    assert tracking["actual_yaw_rate_rad_s"] == pytest.approx(0.0)
    assert tracking["steer_saturation_limit"] == pytest.approx(0.9)
    assert tracking["steer_saturated"] is False
    assert result["stop_reason"] in ("segment_end", "slot_reached")

    # Missing/corrupt real feedback must stop with the brake applied.
    with A02._load_script(
        "cap45_entry_driver_feedback", ENTRY_SCRIPT
    ) as entry04:
        route = _tracker_route()
        ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0, dx=0.02)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        original_state = entry04._state
        calls = {"count": 0}

        def corrupting_state(session_arg, ego_arg):
            calls["count"] += 1
            if calls["count"] == 1:
                return original_state(session_arg, ego_arg)
            return {
                "x": float("nan"),
                "y": 0.0,
                "yaw_rad": 0.0,
                "speed": 0.2,
                "sim_time": 10.05,
                "frame": 1001,
            }

        entry04._state = corrupting_state
        try:
            result = entry04._drive_entry_segment(
                session,
                ego,
                route,
                route.segments[0],
                start_s=0.0,
                budget=entry04.EntryBudget(),
                baseline_collisions=0,
                collision_events=[],
            )
        finally:
            entry04._state = original_state
    assert result["stop_reason"] == "feedback_invalid"
    assert result["safety_stop"] is True
    assert result["phase_success"] is False
    assert result["records"][0]["feedback_invalid"]
    assert ego.controls[-1].brake == 1.0

    # Route progress regression beyond the existing progress tolerance stops.
    with A02._load_script(
        "cap45_entry_driver_progress", ENTRY_SCRIPT
    ) as entry04:
        route = _tracker_route(
            length_m=6.0, max_segment_distance_m=4.2
        )
        ego = A02._TickEgo(None, x=2.0, y=0.0, yaw_deg=0.0, dx=-0.02)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        result = entry04._drive_entry_segment(
            session,
            ego,
            route,
            route.segments[0],
            start_s=2.0,
            budget=entry04.EntryBudget(),
            baseline_collisions=0,
            collision_events=[],
        )
    assert result["stop_reason"] == "route_progress_regression"
    assert result["safety_stop"] is True
    assert result["phase_success"] is False

def test_entry_driver_footprint_route_deviation_is_fail_closed():
    with A02._load_script(
        "cap45_entry_driver_deviation", ENTRY_SCRIPT
    ) as entry04:
        route = _tracker_route()
        ego = A02._TickEgo(None, x=0.0, y=0.8, yaw_deg=0.0, dx=0.01, dy=0.0)
        world = A02._TickWorld(ego)
        ego.world = world
        session = A02._TickSession(ego)
        result = entry04._drive_entry_segment(
            session,
            ego,
            route,
            route.segments[0],
            start_s=0.0,
            budget=entry04.EntryBudget(),
            baseline_collisions=0,
            collision_events=[],
        )
    assert result["stop_reason"] == "route_deviation"
    assert result["safety_stop"] is True
    assert result["phase_success"] is False
    assert ego.controls[-1].brake == 1.0
    assert ego.controls[-1].throttle == 0.0

def test_after_entry_bundle_carries_binding_and_real_terminal_state():
    binding_metadata = {
        "binding_id": "ecb-test",
        "candidate_id": "ARC_ADAPTIVE_TEST",
        "route_hash": "r" * 64,
        "feasibility_state": "PRODUCTION_FEASIBLE",
        "execution_ready": True,
        "staging_pose": [0.0, 0.0, 0.0],
        "target_pose": [1.0, 0.0],
        "target_heading_rad": 0.0,
        "stop_conditions": {"speed_cap_mps": 0.35},
    }
    bundle = build_after_entry_bundle(
        task_id="cap45-bundle",
        target_identity={"bay_id": "bay11", "slot_node_id": "bay11_slot"},
        scene_id="cap45-scene",
        session_id="cap45-session",
        final_state={"x": 1.0, "y": 0.0, "yaw_rad": 0.0, "frame": 120},
        final_measurement={"position_error_m": 0.02},
        final_verification={"stage": "ENTRY_COMPLETED", "completed": True},
        round_records=[{"kernel": {"request_id": "req-1"}}],
        occupancy={"status": "CLEAR"},
        geometry_probe="probe.json",
        entry_candidate_binding=binding_metadata,
    )
    valid, reasons = validate_after_entry_bundle(
        bundle,
        target_identity={"bay_id": "bay11", "slot_node_id": "bay11_slot"},
        scene_id="cap45-scene",
    )
    assert valid is True, reasons
    assert bundle["entry_candidate_binding"]["binding_id"] == "ecb-test"
    assert bundle["entry_candidate_binding"]["route_hash"] == "r" * 64
    assert bundle["entry_candidate_binding"]["staging_pose"] == [0.0, 0.0, 0.0]
    assert bundle["final_state"]["frame"] == 120
    assert bundle.get("parking_completed") is not True
    assert bundle["provenance"]["not_a_plan_endpoint"] is True
