"""Focused tests for CAP-12-03-07-03-03-03I-02 generic Entry geometry planning.

Offline only: the production Alignment measurement and Entry route audit are
exercised on the F merged grid and on synthetic scenes. No CARLA connection.
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import types
from pathlib import Path

import pytest

from vln.carla.north_strip_entry_geometry import (
    derive_north_strip_entry_plan,
    entry_geometry_handoff,
    evaluate_north_strip_staging_pose,
    load_north_strip_bay_geometry,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchConfig,
    SearchInputs,
    load_search_inputs,
)
from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import (
    CLASS_FEASIBLE,
    CLASS_KNOWN_OBSTACLE,
    CLASS_PENDING_BOUNDARY,
    build_connector_candidates,
    default_connector_families,
    derive_approach_endpoints,
    plan_scene_approach,
    rank_feasible_candidates,
    scene_from_search_inputs,
    validate_scene_consistency,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    BayGeometry,
    BoundarySpec,
    WheelStopSpec,
    derive_entry_plan,
    geometry_requires_verification,
)
from vln.parking.alignment import AlignmentTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
C03 = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
GENERIC_MODULE = REPO_ROOT / "src/vln/carla/target_entry_geometry.py"
I01_DIR = C03 / "03i-01-scene-approach-planning-01"


@pytest.fixture(scope="module")
def inputs():
    return load_search_inputs(corridor_evidence_dir=str(F_MERGED))


@pytest.fixture(scope="module")
def w6_bay(inputs):
    return load_north_strip_bay_geometry(inputs, task_id="i02-test")


@pytest.fixture(scope="module")
def w6_plan(inputs):
    return derive_north_strip_entry_plan(inputs, task_id="i02-test")


def _synthetic_inputs(
    *,
    start_xy=(-5.1, -9.9),
    start_yaw_deg=-75.0,
    known_cells=(),
    unknown_cells=(),
    nx=400,
    ny=400,
    origin=(-40.0, -40.0),
):
    statuses = [STATUS_CLEAR] * (nx * ny)
    for ix, iy in known_cells:
        statuses[iy * nx + ix] = STATUS_KNOWN
    for ix, iy in unknown_cells:
        statuses[iy * nx + ix] = STATUS_UNKNOWN
    grid = CellGrid(
        origin_x=origin[0],
        origin_y=origin[1],
        step_m=0.2,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )
    start = types.SimpleNamespace(
        x=start_xy[0],
        y=start_xy[1],
        yaw_rad=math.radians(start_yaw_deg),
        to_metadata=lambda: {
            "x": start_xy[0],
            "y": start_xy[1],
            "yaw_rad": math.radians(start_yaw_deg),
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
        west_wall=Boundary("west_wall", "TEST", (-35.0, -35.0), (-35.0, -5.0), 0.2, True),
        south_line=Boundary("south", "TEST", (-40.0, -39.0), (-5.0, -39.0), 0.0, False),
        east_visual_boundary=Boundary("east", "TEST", (-3.0, -20.0), (-3.0, -10.0), 0.0, False),
        wheel_stop_polygon=(
            (-35.0, -35.0),
            (-35.0, -34.8),
            (-34.8, -34.8),
            (-34.8, -35.0),
        ),
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic test scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _rect_bay(
    center=(0.0, 0.0),
    heading_deg=180.0,
    length_m=11.94,
    width_m=4.05,
    *,
    mouth_kind=BOUNDARY_VISUAL_UNVERIFIED,
    wall_kind=BOUNDARY_COLLISION,
    with_wheel_stop=True,
    verified=False,
    bay_id="synthetic_bay",
):
    heading = math.radians(heading_deg)
    forward = (math.cos(heading), math.sin(heading))
    lateral = (-math.sin(heading), math.cos(heading))
    half_len, half_wid = 0.5 * length_m, 0.5 * width_m

    def at(along: float, across: float) -> tuple[float, float]:
        return (
            center[0] + forward[0] * along + lateral[0] * across,
            center[1] + forward[1] * along + lateral[1] * across,
        )

    corners = [at(-half_len, -half_wid), at(-half_len, half_wid), at(half_len, half_wid), at(half_len, -half_wid)]
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    envelope = (min(xs), max(xs), min(ys), max(ys))
    mouth_edge = (at(-half_len, -half_wid), at(-half_len, half_wid))
    wall_edge = (at(half_len, -half_wid), at(half_len, half_wid))
    side_a = (at(-half_len, -half_wid), at(half_len, -half_wid))
    side_b = (at(-half_len, half_wid), at(half_len, half_wid))
    boundaries = (
        BoundarySpec("mouth", mouth_edge[0], mouth_edge[1], mouth_kind, "TEST_MOUTH"),
        BoundarySpec("wall", wall_edge[0], wall_edge[1], wall_kind, "TEST_WALL"),
        BoundarySpec("side_a", side_a[0], side_a[1], BOUNDARY_PAINTED, "TEST_SIDE"),
        BoundarySpec("side_b", side_b[0], side_b[1], BOUNDARY_PAINTED, "TEST_SIDE"),
    )
    wheel_stops = (
        (WheelStopSpec(center=at(half_len - 0.5, 0.0), start=at(half_len - 0.5, -0.9), end=at(half_len - 0.5, 0.9)),)
        if with_wheel_stop
        else ()
    )
    polygon = tuple(corners)
    return BayGeometry(
        bay_id=bay_id,
        slot_node_id=f"{bay_id}_slot",
        center_xy=center,
        heading_rad=heading,
        envelope=envelope,
        boundary_segments=boundaries,
        wheel_stops=wheel_stops,
        usable_region=envelope,
        slot_polygon=polygon,
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        sources=("synthetic_test_geometry",),
        unresolved=(),
        verified_boundary=verified,
        target_pose=(center[0], center[1], heading),
    )


def test_w6_bay_geometry_is_measured_and_ordered(w6_bay, inputs):
    assert w6_bay.bay_id == "bay_w7_north_strip"
    assert w6_bay.center_xy == pytest.approx((-8.97, -13.025))
    assert w6_bay.heading_rad == pytest.approx(math.pi)
    assert w6_bay.verified_boundary is False
    assert w6_bay.footprint is inputs.w6.footprint
    assert w6_bay.tolerances is inputs.w6.tolerances
    assert w6_bay.target_pose == pytest.approx((-8.97, -13.025, math.pi))
    kinds = {item.edge_id: item.kind for item in w6_bay.boundary_segments}
    assert kinds["west"] == BOUNDARY_COLLISION
    assert kinds["east"] == BOUNDARY_VISUAL_UNVERIFIED
    assert all(geometry_requires_verification(item) for item in w6_bay.boundary_segments if item.kind == BOUNDARY_VISUAL_UNVERIFIED)


def test_w6_entry_directions_are_derived_from_geometry(w6_plan):
    assert w6_plan.status == "OK"
    legal = [item for item in w6_plan.directions if item.legal]
    assert len(legal) == 1
    direction = legal[0]
    assert direction.mouth_xy == pytest.approx((-3.0, -13.025))
    assert direction.entry_heading_rad == pytest.approx(math.pi)
    assert direction.unverified is True
    far = [item for item in w6_plan.directions if not item.legal]
    assert len(far) == 1
    assert "collision_boundary_closes_this_end" in far[0].reasons
    assert "entry_heading_incompatible_with_target_heading" in far[0].reasons
    assert "measured_wheel_stop_closes_this_end" in far[0].reasons


def test_w6_entry_candidate_derives_measured_clear_staging(w6_plan):
    assert len(w6_plan.candidates) == 1
    candidate = w6_plan.candidates[0]
    assert candidate.standoff_m > 0.0
    assert len(candidate.staging_endpoints) == 15
    assert candidate.standoffs_m == pytest.approx(
        sorted({item.standoff_m for item in candidate.staging_endpoints})
    )
    for endpoint in candidate.staging_endpoints:
        assert endpoint.standoff_m > 0.0
        assert endpoint.yaw_rad == pytest.approx(math.pi)
        assert endpoint.source == "measured_clear_staging_envelope"
    assert candidate.fully_outside_pose_clear is False
    assert candidate.fully_outside_standoff_m > candidate.standoff_m
    assert candidate.alignment_region[0] < candidate.alignment_region[1]
    assert candidate.alignment_region[2] < candidate.alignment_region[3]
    assert candidate.geometry_status.endswith("estimated_boundary")


def test_w6_entry_route_uses_production_audit(w6_plan, inputs):
    candidate = w6_plan.candidates[0]
    record = evaluate_north_strip_staging_pose(
        w6_plan.bay, candidate, inputs, candidate.staging_endpoints[0]
    )
    entry = record["entry_route"]
    assert entry["audit"]["ok"] is True
    assert entry["audit"]["terminal_footprint_inside_bay"] is True
    assert entry["audit"]["terminal_boundary_clearance_m"] >= 0.05
    assert entry["audit"]["turn"]["kinematically_feasible"] is True
    assert entry["cell_audit"]["known_obstacle_cell_count"] == 0
    assert entry["cell_audit"]["unknown_cell_count"] == 0
    assert entry["cell_audit"]["outside_coverage_pose_count"] == 0
    assert entry["route_length_m"] > 0.0
    target_x, target_y = entry["target_pose"]
    assert (target_x, target_y) == pytest.approx(candidate.target_pose[:2])


def test_w6_alignment_measurement_matches_production_tolerances(w6_plan, inputs):
    candidate = w6_plan.candidates[0]
    endpoint = candidate.staging_endpoints[0]
    record = evaluate_north_strip_staging_pose(
        w6_plan.bay, candidate, inputs, endpoint
    )
    measurement = record["alignment"]["measurement"]
    tolerance = inputs.w6.tolerances
    assert abs(measurement["lateral_error_m"]) <= tolerance.lateral_m + 1e-9
    assert abs(measurement["longitudinal_error_m"]) <= (
        tolerance.longitudinal_m + 1e-9
    )
    assert abs(measurement["heading_error_deg"]) <= tolerance.heading_deg + 1e-9
    # The boundary check is unresolved (estimated polygon edge is the mouth),
    # never reported as a pass.
    assert record["alignment"]["boundary_check"]["status"] == (
        "UNRESOLVED_ESTIMATED_BOUNDARY"
    )
    assert record["status"] == "ALIGNMENT_BOUNDARY_UNRESOLVED"
    assert record["ok"] is None


def test_generic_module_has_no_scene_constants():
    text = GENERIC_MODULE.read_text(encoding="utf-8")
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
        "offline_l",
    ):
        assert literal not in text, literal


def test_bay_translation_changes_target_geometry():
    inputs = _synthetic_inputs()
    base = _rect_bay(center=(0.0, 0.0))
    shifted = _rect_bay(center=(5.0, 3.0), bay_id="shifted")
    base_plan = derive_entry_plan(base, inputs)
    shifted_plan = derive_entry_plan(shifted, inputs)
    assert base_plan.status == shifted_plan.status == "OK"
    base_candidate = base_plan.candidates[0]
    shifted_candidate = shifted_plan.candidates[0]
    assert shifted_candidate.direction.mouth_xy[0] == pytest.approx(
        base_candidate.direction.mouth_xy[0] + 5.0
    )
    assert shifted_candidate.direction.mouth_xy[1] == pytest.approx(
        base_candidate.direction.mouth_xy[1] + 3.0
    )
    assert shifted_candidate.reference_xy[0] == pytest.approx(
        base_candidate.reference_xy[0] + 5.0
    )
    assert shifted_candidate.target_pose[0] == pytest.approx(5.0)
    assert base_candidate.target_pose[0] == pytest.approx(0.0)


def test_bay_rotation_changes_entry_direction():
    inputs = _synthetic_inputs()
    west = _rect_bay(center=(0.0, 0.0), heading_deg=180.0)
    south = _rect_bay(center=(0.0, 0.0), heading_deg=-90.0, bay_id="south_bay")
    west_plan = derive_entry_plan(west, inputs)
    south_plan = derive_entry_plan(south, inputs)
    assert west_plan.status == south_plan.status == "OK"
    west_mouth = west_plan.candidates[0].direction.mouth_xy
    south_mouth = south_plan.candidates[0].direction.mouth_xy
    assert west_mouth[0] > 0.0 and west_mouth[1] == pytest.approx(0.0)
    assert south_mouth[1] > 0.0 and south_mouth[0] == pytest.approx(0.0)
    assert south_plan.candidates[0].direction.entry_heading_rad == pytest.approx(
        -math.pi / 2.0
    )
    assert west_plan.candidates[0].direction.entry_heading_rad == pytest.approx(
        math.pi
    )


def test_bay_size_changes_mouth():
    inputs = _synthetic_inputs()
    small = _rect_bay(length_m=9.0)
    large = _rect_bay(length_m=14.0, bay_id="large_bay")
    small_plan = derive_entry_plan(small, inputs)
    large_plan = derive_entry_plan(large, inputs)
    assert small_plan.status == large_plan.status == "OK"
    assert large_plan.candidates[0].direction.mouth_xy[0] > (
        small_plan.candidates[0].direction.mouth_xy[0] + 2.0
    )


def test_opening_side_change_is_fail_closed():
    inputs = _synthetic_inputs()
    # A solid wall at the approach end and an open far end: nose-in entry along
    # the parked heading is impossible, so the plan must be UNRESOLVED.
    blocked = _rect_bay(mouth_kind=BOUNDARY_COLLISION, wall_kind=BOUNDARY_VISUAL_UNVERIFIED)
    plan = derive_entry_plan(blocked, inputs)
    assert plan.status != "OK"
    assert plan.candidates == ()
    assert any("collision_boundary_closes_this_end" in reason for reason in plan.reasons)
    # Flipping the parked heading makes the open end the approach end again.
    flipped = _rect_bay(
        heading_deg=0.0,
        mouth_kind=BOUNDARY_VISUAL_UNVERIFIED,
        wall_kind=BOUNDARY_COLLISION,
        bay_id="flipped_bay",
    )
    flipped_plan = derive_entry_plan(flipped, inputs)
    assert flipped_plan.status == "OK"
    assert flipped_plan.candidates[0].direction.entry_heading_rad == pytest.approx(0.0)


def test_obstacle_on_staging_envelope_is_rejected():
    bay = _rect_bay(center=(0.0, 0.0))
    # The mouth is at x=+5.97 (heading 180), so the staging envelope is at
    # x in [5.97, 9.0]. Block it with KNOWN cells.
    known = []
    for ix in range(int((5.0 + 40.0) / 0.2), int((10.0 + 40.0) / 0.2) + 1):
        for iy in range(int((-3.0 + 40.0) / 0.2), int((3.0 + 40.0) / 0.2) + 1):
            known.append((ix, iy))
    inputs = _synthetic_inputs(known_cells=known)
    plan = derive_entry_plan(bay, inputs)
    assert plan.status != "OK"
    assert plan.candidates == ()
    assert plan.reasons


def test_unknown_on_staging_envelope_is_rejected():
    bay = _rect_bay(center=(0.0, 0.0))
    unknown = []
    for ix in range(int((5.0 + 40.0) / 0.2), int((10.0 + 40.0) / 0.2) + 1):
        for iy in range(int((-3.0 + 40.0) / 0.2), int((3.0 + 40.0) / 0.2) + 1):
            unknown.append((ix, iy))
    inputs = _synthetic_inputs(unknown_cells=unknown)
    plan = derive_entry_plan(bay, inputs)
    assert plan.status != "OK"
    assert plan.candidates == ()


def test_start_pose_changes_connector_geometry():
    bay = _rect_bay(center=(0.0, 0.0))
    plan = derive_entry_plan(bay, _synthetic_inputs())
    assert plan.status == "OK"
    endpoint = plan.candidates[0].staging_endpoints[0]

    first_inputs = _synthetic_inputs(start_xy=(-5.1, -9.9), start_yaw_deg=-75.0)
    second_inputs = _synthetic_inputs(start_xy=(-9.2, -9.9), start_yaw_deg=-75.0)
    first_scene = scene_from_search_inputs(first_inputs, scene_id="start_a")
    second_scene = scene_from_search_inputs(second_inputs, scene_id="start_b")
    families = default_connector_families(first_scene, endpoint)
    first_candidates, _ = build_connector_candidates(first_scene, endpoint, families)
    second_candidates, _ = build_connector_candidates(second_scene, endpoint, families)
    assert first_candidates and second_candidates
    first_path = first_candidates[0].primitives
    second_path = second_candidates[0].primitives
    assert [round(p.length_m, 6) for p in first_path] != [
        round(p.length_m, 6) for p in second_path
    ]


def test_entry_target_changes_connector_endpoint(inputs, w6_plan):
    candidate = w6_plan.candidates[0]
    staging_endpoint = candidate.staging_endpoints[0]
    in_bay_scene = scene_from_search_inputs(inputs, scene_id="in_bay")
    in_bay_endpoint = derive_approach_endpoints(in_bay_scene)[0]
    assert staging_endpoint.y != pytest.approx(in_bay_endpoint.y) or (
        staging_endpoint.x != pytest.approx(in_bay_endpoint.x)
    )
    assert staging_endpoint.standoff_m < in_bay_endpoint.standoff_m
    staging_handoff = entry_geometry_handoff(w6_plan.bay, candidate, inputs)
    staging_scene = scene_from_search_inputs(
        inputs, scene_id="staging", handoff=staging_handoff
    )
    staging_endpoints = derive_approach_endpoints(staging_scene)
    assert len(staging_endpoints) == 15
    assert sorted({round(item.standoff_m, 6) for item in staging_endpoints}) == pytest.approx(
        sorted(candidate.standoffs_m)
    )
    assert validate_scene_consistency(staging_scene)["checked"] is True


def test_incomplete_geometry_fails_closed():
    with pytest.raises(ValueError):
        BayGeometry(
            bay_id="bad",
            slot_node_id="bad_slot",
            center_xy=(float("nan"), 0.0),
            heading_rad=math.pi,
            envelope=(0.0, 1.0, 0.0, 1.0),
            boundary_segments=(),
            wheel_stops=(),
            usable_region=(0.0, 1.0, 0.0, 1.0),
            slot_polygon=((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)),
            footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
            tolerances=AlignmentTolerances(),
            sources=("test",),
            unresolved=(),
            verified_boundary=False,
            target_pose=(0.0, 0.0, math.pi),
        )
    # A bay with no measured boundary segment cannot claim a legal direction.
    bay = dataclasses.replace(_rect_bay(), boundary_segments=())
    plan = derive_entry_plan(bay, _synthetic_inputs())
    assert plan.status != "OK"
    assert plan.candidates == ()


def test_ranking_only_among_hard_feasible():
    base = {
        "family_id": "f",
        "endpoint_id": "e",
        "path_length_m": 10.0,
        "steering_limit_deg": 45.0,
        "min_obstacle_clearance_m": 1.0,
        "min_boundary_clearance_m": 1.0,
        "forward_only": {"max_required_steer_deg": 20.0},
    }
    feasible = {**base, "candidate_id": "a", "classification": CLASS_FEASIBLE}
    blocked = {
        **base,
        "candidate_id": "b",
        "classification": CLASS_KNOWN_OBSTACLE,
        "path_length_m": 1.0,
    }
    better = {
        **base,
        "candidate_id": "c",
        "classification": CLASS_FEASIBLE,
        "path_length_m": 9.0,
        "min_obstacle_clearance_m": 2.0,
    }
    ranked = rank_feasible_candidates([blocked, feasible, better])
    assert [item["candidate_id"] for item in ranked] == ["c", "a"]
    assert ranked[0]["rank"] == 1


def test_full_chain_staging_run_is_consistent(inputs, w6_plan):
    candidate = w6_plan.candidates[0]
    handoff = entry_geometry_handoff(w6_plan.bay, candidate, inputs)
    scene = scene_from_search_inputs(inputs, scene_id="staging", handoff=handoff)
    plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=2, store_poses=False
    )
    assert len(plan.evaluations) == 2
    for record in plan.evaluations:
        assert record["classification"] != CLASS_FEASIBLE
        assert record["downstream"]["alignment_to_entry"]["status"] in (
            "ALIGNMENT_BOUNDARY_UNRESOLVED",
            "ENTRY_ROUTE_OK",
        )
        assert record["blocking_reasons"]
        if record["known_obstacle_cell_count"]:
            assert record["classification"] == CLASS_KNOWN_OBSTACLE


def test_i01_in_bay_candidates_are_reproduced(inputs):
    scene = scene_from_search_inputs(inputs, scene_id="in_bay")
    plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=6, store_poses=False
    )
    payload = json.loads(
        (I01_DIR / "candidate_results.json").read_text(encoding="utf-8")
    )
    reference = {item["candidate_id"]: item for item in payload["records"]}
    for record in plan.evaluations:
        previous = reference.get(record["candidate_id"])
        if previous is None:
            continue
        assert record["known_obstacle_cell_count"] == previous[
            "known_obstacle_cell_count"
        ]
        assert record["unknown_cell_count"] == previous["unknown_cell_count"]
        assert record["outside_coverage_pose_count"] == previous[
            "outside_coverage_pose_count"
        ]
        assert record["classification"] == previous["classification"]


def test_historical_evidence_is_unmodified():
    manifest = json.loads(
        (C03 / "03g-obstacle-aware-route-search-01/03g_execution_manifest.json").read_text(
            encoding="utf-8"
        )
    )
    for path, expected in manifest["inputs_sha256"].items():
        if "03f-targeted-capture-01/merged_evidence" in path:
            digest = hashlib.sha256((REPO_ROOT / path).read_bytes()).hexdigest()
            assert digest == expected, path
    i01_sums = I01_DIR / "SHA256SUMS"
    if i01_sums.is_file():
        for line in i01_sums.read_text(encoding="utf-8").splitlines():
            digest, name = line.split("  ", 1)
            assert hashlib.sha256((I01_DIR / name).read_bytes()).hexdigest() == digest
