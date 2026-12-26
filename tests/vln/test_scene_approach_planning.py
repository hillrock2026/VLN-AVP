"""Focused tests for CAP-12-03-07-03-03-03I-01 scene-driven planning.

Offline only: the F merged evidence grid and the production bay03 Alignment/Entry
audit are read; no CARLA connection, motion or model call is involved.
"""

from __future__ import annotations

import hashlib
import json
import math
import types
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs, build_w6_endpoints
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    CellGrid,
    SearchConfig,
    SearchInputs,
    load_search_inputs,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.scene_approach_planning import (
    CLASS_FEASIBLE,
    CLASS_KNOWN_OBSTACLE,
    CLASS_OUTSIDE_GRID,
    CLASS_PENDING_DOWNSTREAM,
    CLASS_UNKNOWN,
    HANDOFF_IN_BAY_ALIGNMENT,
    HANDOFF_STAGING_ENTRY,
    MAX_CANDIDATES,
    ApproachScene,
    audit_staging_endpoints,
    build_connector_candidates,
    default_connector_families,
    derive_approach_endpoints,
    evaluate_connector,
    plan_scene_approach,
    scene_from_alignment_target,
    scene_from_search_inputs,
    select_search_endpoints,
)
from vln.parking.alignment import AlignmentTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
C03 = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
H_DIR = C03 / "03h-eastward-sweep-01"
MODULE = REPO_ROOT / "src/vln/carla/scene_approach_planning.py"

H_REFERENCE_ID = "ALT_C_RL_d-35_r14.50_r23.00_l0.00_offline_l-0.080_t-0.150"
H_REFERENCE_SHA256 = {
    "03h-eastward-sweep-01/candidate_results.json": (
        "936d49e815776fb23b74c47a0069a782608c24853ab985cb888b46d8061da2ab"
    ),
    "03h-eastward-sweep-01/failure_summary.json": (
        "bf8209fb3ec10454d45ace89403068b8d00a2828ad8b7dc28cd4875c205cd31d"
    ),
    "03h-eastward-sweep-01/README.md": (
        "fb83d9b74edb20ff2564368c4709422ab44d8cedc9e99f6568bf32e5d385a83f"
    ),
}


@pytest.fixture(scope="module")
def inputs():
    return load_search_inputs(corridor_evidence_dir=str(F_MERGED))


@pytest.fixture(scope="module")
def scene(inputs):
    return scene_from_search_inputs(inputs, scene_id="north_strip_w6")


@pytest.fixture(scope="module")
def endpoints(scene):
    return derive_approach_endpoints(scene)


@pytest.fixture(scope="module")
def small_plan(scene):
    return plan_scene_approach(
        scene, max_endpoints=1, max_candidates=6, store_poses=True
    )


def _synthetic_inputs(known_cells=()):
    nx = ny = 300
    statuses = [STATUS_CLEAR] * (nx * ny)
    for ix, iy in known_cells:
        statuses[iy * nx + ix] = STATUS_KNOWN
    grid = CellGrid(
        origin_x=-30.0,
        origin_y=-30.0,
        step_m=0.2,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )
    start = types.SimpleNamespace(
        x=-5.1,
        y=-9.9,
        yaw_rad=math.radians(-75.0),
        to_metadata=lambda: {
            "x": -5.1,
            "y": -9.9,
            "yaw_rad": math.radians(-75.0),
            "start_id": "synthetic",
        },
    )
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=start,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=types.SimpleNamespace(min_x=-20.0, max_x=-3.0, min_y=-20.0, max_y=-10.0),
        target_center_xy=(-8.97, -13.025),
        target_heading_rad=math.pi,
        edge_y_m=-11.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary("west_wall", "TEST", (-25.0, -25.0), (-25.0, -5.0), 0.2, True),
        south_line=Boundary("south", "TEST", (-30.0, -29.0), (-5.0, -29.0), 0.0, False),
        east_visual_boundary=Boundary("east", "TEST", (-3.0, -20.0), (-3.0, -10.0), 0.0, False),
        wheel_stop_polygon=(
            (-25.0, -25.0),
            (-25.0, -24.8),
            (-24.8, -24.8),
            (-24.8, -25.0),
        ),
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic test scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def test_endpoint_derivation_is_deterministic(scene):
    first = derive_approach_endpoints(scene)
    second = derive_approach_endpoints(scene)
    assert [item.to_metadata() for item in first] == [
        item.to_metadata() for item in second
    ]
    assert len(first) == 15
    assert scene.mode == HANDOFF_IN_BAY_ALIGNMENT


def test_derived_endpoints_match_production_builder(inputs, scene, endpoints):
    production = build_w6_endpoints(
        inputs.w6.target_center_xy,
        inputs.w6.target_heading_rad,
        inputs.w6.tolerances,
        inputs.w6.envelope,
    )
    assert len(production) == len(endpoints)
    by_id = {item.endpoint_id: item for item in production}
    for endpoint in endpoints:
        reference = by_id[endpoint.endpoint_id]
        assert endpoint.x == pytest.approx(reference.x, abs=1e-9)
        assert endpoint.y == pytest.approx(reference.y, abs=1e-9)
        assert endpoint.yaw_rad == pytest.approx(reference.yaw_rad, abs=1e-12)
        assert endpoint.standoff_m == pytest.approx(reference.standoff_m, abs=1e-9)


def test_scene_geometry_changes_endpoints(scene):
    other = ApproachScene(
        scene_id="other_bay",
        inputs=None,
        bay_center_xy=(4.0, 7.0),
        bay_heading_rad=math.pi / 2.0,
        footprint=scene.footprint,
        tolerances=AlignmentTolerances(lateral_m=0.30, longitudinal_m=0.20),
        wheelbase_m=scene.wheelbase_m,
        max_steer_rad=scene.max_steer_rad,
        mode=HANDOFF_IN_BAY_ALIGNMENT,
        source="synthetic",
        entry_reference_xy=(4.0, 4.0),
        entry_reference_source="synthetic entry boundary",
    )
    here = derive_approach_endpoints(scene)
    there = derive_approach_endpoints(other)
    assert len(here) == len(there) == 15
    assert {item.endpoint_id for item in here} != {
        item.endpoint_id for item in there
    }
    assert [round(item.x, 6) for item in here] != [round(item.x, 6) for item in there]
    # The lateral extent follows the declared tolerance, not a fixed constant.
    assert max(abs(item.lateral_m) for item in there) == pytest.approx(0.30)
    assert max(abs(item.lateral_m) for item in here) == pytest.approx(0.15)
    # standoff_m is the distance from the scene Entry boundary: the other bay
    # enters from the south (y=4) and the W6 bay from the east (x=-3.0).
    assert sorted({round(item.standoff_m, 3) for item in there}) == [2.8, 3.0, 3.2]
    assert min(item.standoff_m for item in here) > 5.0
    # Heading 90 deg rotates the acceptance envelope.
    assert all(item.yaw_rad == pytest.approx(math.pi / 2.0) for item in there)


def test_module_contains_no_scene_specific_constants():
    text = MODULE.read_text(encoding="utf-8")
    for literal in (
        "-8.97",
        "-13.025",
        "-15.6",
        "-21.4",
        "x43_",
        "x81_",
        "bay03",
        "bay11",
        "north_strip",
    ):
        assert literal not in text, literal


def test_search_endpoint_selection_covers_envelope(scene, endpoints):
    selected = select_search_endpoints(scene, endpoints)
    assert len(selected) == 5
    assert {item.endpoint_id for item in selected} <= {
        item.endpoint_id for item in endpoints
    }
    along = [
        (item.x - scene.bay_center_xy[0]) * scene.forward[0]
        + (item.y - scene.bay_center_xy[1]) * scene.forward[1]
        for item in selected
    ]
    assert min(along) < 0.0 < max(along)
    lateral = [
        (item.x - scene.bay_center_xy[0]) * scene.left[0]
        + (item.y - scene.bay_center_xy[1]) * scene.left[1]
        for item in selected
    ]
    assert min(lateral) == pytest.approx(-0.15)
    assert max(lateral) == pytest.approx(0.15)


def test_family_grid_is_derived_from_kinematics(scene, endpoints):
    families = default_connector_families(scene, endpoints[0])
    assert len(families) == 11
    radii = {
        float(family.parameters["radius_m"])
        for family in families
        if "radius_m" in family.parameters
    }
    assert radii == {
        scene.min_radius_m,
        1.5 * scene.min_radius_m,
        2.0 * scene.min_radius_m,
    }
    lalal = [family for family in families if family.kind == "LALAL_RL"]
    assert len(lalal) == 2
    delta1 = math.degrees(lalal[0].parameters["delta1_rad"])
    assert delta1 == pytest.approx(
        math.degrees(
            math.remainder(
                endpoints[0].yaw_rad - scene.inputs.w6.start.yaw_rad, 2 * math.pi
            )
            / 3.0
        ),
        abs=1e-6,
    )


def test_full_footprint_audit_matches_evaluator(scene, small_plan):
    assert small_plan.evaluations
    for record in small_plan.evaluations:
        poses = record["pose_checks"]
        assert poses is not None
        assert len(poses) == record["sample_count"]
        known = set()
        for pose in poses:
            known.update(pose["known_cells"])
            if pose["cell_status"] == CLASS_OUTSIDE_GRID:
                assert pose["cells_intersected"] == 0
            else:
                assert pose["cells_intersected"] == (
                    pose["cells_known"]
                    + pose["cells_unknown"]
                    + pose["cells_clear"]
                )
        assert len(known) == record["known_obstacle_cell_count"]
        assert record["known_obstacle_pose_count"] == sum(
            1 for pose in poses if pose["cells_known"] > 0
        )
        assert record["outside_coverage_pose_count"] == sum(
            1 for pose in poses if pose["cell_status"] == CLASS_OUTSIDE_GRID
        )


def test_known_and_unknown_are_fail_closed(scene, small_plan):
    for record in small_plan.evaluations:
        assert record["classification"] != CLASS_FEASIBLE
        if record["known_obstacle_cell_count"]:
            assert record["classification"] == CLASS_KNOWN_OBSTACLE
        elif record["outside_coverage_pose_count"]:
            assert record["classification"] == CLASS_OUTSIDE_GRID
        elif record["unknown_cell_count"]:
            assert record["classification"] == CLASS_UNKNOWN
        assert record["blocking_reasons"]


def test_approach_connector_and_alignment_continuity(scene, small_plan):
    start = scene.inputs.w6.start
    tolerance = scene.tolerances
    for record in small_plan.evaluations:
        primitives = record["primitive_sequence"]
        assert primitives
        assert primitives[0]["start"]["x_m"] == pytest.approx(start.x, abs=1e-6)
        assert primitives[0]["start"]["y_m"] == pytest.approx(start.y, abs=1e-6)
        for previous, current in zip(primitives, primitives[1:]):
            assert current["start"]["x_m"] == pytest.approx(
                previous["end"]["x_m"], abs=1e-6
            )
            assert current["start"]["y_m"] == pytest.approx(
                previous["end"]["y_m"], abs=1e-6
            )
            assert current["start"]["yaw_deg"] == pytest.approx(
                previous["end"]["yaw_deg"], abs=1e-6
            )
        alignment = record["downstream"]["connector_to_alignment"]
        assert abs(alignment["lateral_error_m"]) <= tolerance.lateral_m + 1e-9
        assert abs(alignment["longitudinal_error_m"]) <= (
            tolerance.longitudinal_m + 1e-9
        )
        assert alignment["heading_error_deg"] <= tolerance.heading_deg + 1e-9
        assert alignment["final_pose_matches_endpoint"] is True
        assert alignment["final_heading_matches_target"] is True
        assert record["forward_only"]["status"] == "FORWARD_ONLY_VALID"


def test_north_strip_entry_is_pending_not_pass(small_plan):
    for record in small_plan.evaluations:
        handoff = record["downstream"]["alignment_to_entry"]
        assert handoff["status"] == "PENDING_ENTRY_GEOMETRY_UNDEFINED"
        assert handoff["ok"] is None
        assert (
            record["downstream"]["status"]
            == "CONNECTOR_TO_ALIGNMENT_OK_ENTRY_PENDING"
        )


def test_production_bay03_audit_runs_offline():
    target = bay03_alignment_target(task_id="i01-test")
    scene = scene_from_alignment_target(
        target,
        scene_id="bay03_production",
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    assert scene.mode == HANDOFF_STAGING_ENTRY
    assert scene.handoff is not None
    assert scene.handoff.production_route_defined is True
    endpoints = derive_approach_endpoints(scene)
    assert len(endpoints) == 15
    assert all(item.source == "scene_entry_handoff" for item in endpoints)
    records = audit_staging_endpoints(scene, task_id="i01-test")
    assert len(records) == 15
    assert sum(1 for item in records if item["audit_ok"]) > 0
    for item in records:
        assert item["connector_stage"] == "PENDING_NO_OCCUPANCY_GRID"
        assert item["audit_ok"] == (not item["reasons"])


def test_failure_reasons_are_preserved(scene):
    endpoint = next(
        item
        for item in derive_approach_endpoints(scene)
        if item.endpoint_id == "offline_l+0.000_t+0.000"
    )
    families = [
        family
        for family in default_connector_families(scene, endpoint)
        if family.kind == "LALAL_RL" and family.parameters["leading_straight_m"] == 0.0
    ]
    candidates, _ = build_connector_candidates(scene, endpoint, families)
    assert len(candidates) == 1
    record = evaluate_connector(
        scene, candidates[0], endpoint, SearchConfig(), store_poses=False
    )
    assert record["known_obstacle_cell_count"] > 0
    assert record["unknown_cell_count"] > 0
    assert record["classification"] == CLASS_KNOWN_OBSTACLE
    assert CLASS_KNOWN_OBSTACLE in record["blocking_reasons"]
    assert CLASS_UNKNOWN in record["blocking_reasons"]
    assert record["evaluator_hard_failures"]


def test_candidate_cap_is_enforced(scene):
    plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=2, store_poses=False
    )
    assert len(plan.evaluations) == 2
    assert plan.truncated is True
    with pytest.raises(ValueError):
        plan_scene_approach(scene, max_candidates=MAX_CANDIDATES + 1)


def test_clean_scene_is_pending_not_feasible():
    inputs = _synthetic_inputs()
    scene = scene_from_search_inputs(inputs, scene_id="synthetic_clear")
    plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=1, store_poses=True
    )
    assert len(plan.evaluations) == 1
    record = plan.evaluations[0]
    assert record["known_obstacle_cell_count"] == 0
    assert record["unknown_cell_count"] == 0
    assert record["outside_coverage_pose_count"] == 0
    assert record["classification"] == CLASS_PENDING_DOWNSTREAM
    assert plan.feasible_candidate_ids == ()


def test_occupancy_changes_the_verdict():
    clear_inputs = _synthetic_inputs()
    clear_scene = scene_from_search_inputs(clear_inputs, scene_id="synthetic_clear")
    plan = plan_scene_approach(
        clear_scene, max_endpoints=1, max_candidates=1, store_poses=True
    )
    record = plan.evaluations[0]
    poses = record["pose_checks"]
    assert poses
    # Take a mid-path pose and mark every footprint cell it touches as KNOWN.
    mid = poses[len(poses) // 2]
    cells = []
    half_x = (mid["footprint_x_m"][1] - mid["footprint_x_m"][0]) / 2.0
    center_x = 0.5 * (mid["footprint_x_m"][0] + mid["footprint_x_m"][1])
    center_y = 0.5 * (mid["footprint_y_m"][0] + mid["footprint_y_m"][1])
    for ix in range(
        int((center_x - half_x + 30.0) / 0.2),
        int((center_x + half_x + 30.0) / 0.2) + 1,
    ):
        for iy in range(
            int((center_y - 1.0 + 30.0) / 0.2),
            int((center_y + 1.0 + 30.0) / 0.2) + 1,
        ):
            cells.append((ix, iy))
    blocked_inputs = _synthetic_inputs(known_cells=cells)
    blocked_scene = scene_from_search_inputs(
        blocked_inputs, scene_id="synthetic_blocked"
    )
    blocked_plan = plan_scene_approach(
        blocked_scene, max_endpoints=1, max_candidates=1, store_poses=False
    )
    blocked = blocked_plan.evaluations[0]
    assert blocked["known_obstacle_cell_count"] > 0
    assert blocked["classification"] == CLASS_KNOWN_OBSTACLE


def test_reproduces_03h_reference_candidate(scene, endpoints):
    endpoint = next(
        item
        for item in endpoints
        if item.endpoint_id == "offline_l-0.080_t-0.150"
    )
    families = [
        family
        for family in default_connector_families(scene, endpoint)
        if family.kind == "LALAL_RL" and family.parameters["leading_straight_m"] == 0.0
    ]
    candidates, _ = build_connector_candidates(scene, endpoint, families)
    assert len(candidates) == 1
    record = evaluate_connector(
        scene, candidates[0], endpoint, SearchConfig(), store_poses=False
    )
    payload = json.loads(
        (C03 / "03g-obstacle-aware-route-search-01/candidate_results.json").read_text(
            encoding="utf-8"
        )
    )
    reference = next(
        item
        for item in payload["candidates"]
        if item["candidate_id"] == H_REFERENCE_ID
    )
    assert record["known_obstacle_cell_count"] == reference["known_obstacle_cell_count"]
    assert record["unknown_cell_count"] == reference["unknown_cell_count"]
    assert record["outside_coverage_pose_count"] == reference[
        "outside_coverage_pose_count"
    ]
    assert record["path_length_m"] == pytest.approx(reference["path_length_m"], abs=1e-6)


def test_historical_evidence_is_unmodified():
    for name, expected in H_REFERENCE_SHA256.items():
        digest = hashlib.sha256((C03 / name).read_bytes()).hexdigest()
        assert digest == expected, name
    manifest = json.loads(
        (C03 / "03g-obstacle-aware-route-search-01/03g_execution_manifest.json").read_text(
            encoding="utf-8"
        )
    )
    for path, expected in manifest["inputs_sha256"].items():
        if "03f-targeted-capture-01/merged_evidence" in path:
            digest = hashlib.sha256((REPO_ROOT / path).read_bytes()).hexdigest()
            assert digest == expected, path


def test_straight_connector_family_is_generic(scene) -> None:
    start = scene.inputs.w6.start
    forward = ApproachEndpoint(
        endpoint_id="test_straight_forward",
        x=start.x + 4.0 * math.cos(start.yaw_rad),
        y=start.y + 4.0 * math.sin(start.yaw_rad),
        yaw_rad=start.yaw_rad,
        standoff_m=4.0,
        lateral_m=0.0,
        source="test",
    )
    families = default_connector_families(scene, forward)
    assert any(item.kind == "STRAIGHT" for item in families)
    assert any(item.family_id.startswith("DUBINS_") for item in families)
    candidates, _ = build_connector_candidates(scene, forward, families)
    straight = [
        item for item in candidates if item.family_id.startswith("STRAIGHT")
    ]
    assert straight
    primitive = straight[0].primitives[0]
    assert primitive.kind == "LINE"
    assert primitive.gear == "FORWARD"

    reverse = ApproachEndpoint(
        endpoint_id="test_straight_reverse",
        x=start.x - 4.0 * math.cos(start.yaw_rad),
        y=start.y - 4.0 * math.sin(start.yaw_rad),
        yaw_rad=start.yaw_rad,
        standoff_m=4.0,
        lateral_m=0.0,
        source="test",
    )
    reverse_families = default_connector_families(scene, reverse)
    assert any(
        item.kind == "STRAIGHT" and item.word == "REVERSE"
        for item in reverse_families
    )

    lateral = ApproachEndpoint(
        endpoint_id="test_straight_lateral",
        x=start.x + 4.0 * math.cos(start.yaw_rad),
        y=start.y + 4.0 * math.sin(start.yaw_rad) + 0.2,
        yaw_rad=start.yaw_rad,
        standoff_m=4.0,
        lateral_m=0.2,
        source="test",
    )
    assert not any(
        item.kind == "STRAIGHT" for item in default_connector_families(scene, lateral)
    )

    heading = ApproachEndpoint(
        endpoint_id="test_straight_heading",
        x=start.x + 4.0 * math.cos(start.yaw_rad),
        y=start.y + 4.0 * math.sin(start.yaw_rad),
        yaw_rad=start.yaw_rad + 0.2,
        standoff_m=4.0,
        lateral_m=0.0,
        source="test",
    )
    assert not any(
        item.kind == "STRAIGHT" for item in default_connector_families(scene, heading)
    )
