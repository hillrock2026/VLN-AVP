"""CAP-15-02-03: measured scene geometry drives the existing Joint Planner.

Two data classes are kept apart on purpose:

* **real** - the CAP-14-01 live scene model and the north-strip measured
  record + merged occupancy grid that CAP-15-02-01/02 already use. These
  drive the integration tests, including the real-grid outcome;
* **controlled fixture on measured north-strip dimensions** - used only to
  isolate one geometry change at a time (entry length, entry direction,
  obstacle, aisle width, start pose). It is never reported as a real success.

The synthetic *all-clear* occupancy copy of the real grid extent follows the
CAP-15-02-01 precedent and is labelled as such wherever it is used.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timezone
from pathlib import Path

import pytest

from vln.carla.directional_usability import assess_directional_usable_region
from vln.carla.joint_parking import VehicleStartPose
from vln.carla.live_bay_geometry import (
    LiveBayGeometryResult,
    build_live_bay_geometry,
    derive_live_bay_geometry,
)
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.north_strip_entry_geometry import load_north_strip_bay_geometry
from vln.carla.north_strip_w6_reassessment import Obstacle, W6Inputs
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs, load_search_inputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_derived_planning import (
    INPUT_BLOCKED,
    INPUT_READY,
    STATUS_BLOCKED,
    STATUS_CANDIDATES_ONLY,
    STATUS_EVIDENCE_PENDING,
    build_scene_derived_planning_input,
    plan_scene_derived_parking,
    vehicle_start_from_scene_inputs,
)
from vln.carla.scene_geometry import SceneGeometryModel
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_DERIVED,
    SLOT_GEOMETRY_UNVERIFIED,
    derive_slot_from_bay_geometry,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    GEOMETRY_STATUS_PRODUCTION,
    BayGeometry,
    BoundarySpec,
    WheelStopSpec,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

ROOT = Path(__file__).resolve().parents[2]
NORTH_CORRIDOR = (
    ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/"
    "03f-targeted-capture-01/merged_evidence"
)
NORTH_INVENTORY = ROOT / "docs/evidence/cap-12-03-07-03-03-01/run-01"
NORTH_REASSESSMENT = ROOT / "docs/evidence/cap-12-03-07-03-03-02/run-01"
LIVE_MODEL = (
    ROOT / "docs/evidence/cap-14-01/live-01/graph/live_scene_geometry_model.json"
)
FOUR_SIDED_CANDIDATE = "cand:L5.785:102:-1650:h0:l601x268"

CENTER_Y = -13.025
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
OBSTACLE = "KNOWN_OBSTACLE"
UNKNOWN = "UNKNOWN"


def _require(paths: tuple[Path, ...]) -> None:
    for path in paths:
        if not path.is_file():
            pytest.skip(f"missing measured fixture {path}")


@pytest.fixture(scope="module")
def north_inputs() -> SearchInputs:
    _require(
        (
            NORTH_CORRIDOR / "path_corridor_classification.json",
            NORTH_INVENTORY / "object_geometry.json",
            NORTH_REASSESSMENT / "obstacle_input.json",
        )
    )
    return load_search_inputs(NORTH_CORRIDOR, NORTH_INVENTORY, NORTH_REASSESSMENT)


def _live_result(bay, inputs: SearchInputs) -> LiveBayGeometryResult:
    face_plan = derive_measured_entry_faces(bay)
    directions = face_plan.to_directions()
    regions = tuple(
        assess_directional_usable_region(bay, direction, inputs=inputs)
        for direction in directions
    )
    slot = derive_slot_from_bay_geometry(
        bay,
        inputs,
        slot_id=f"{bay.bay_id}:slot",
        entry_directions=directions,
        directional_regions={region.direction_id: region for region in regions},
    )
    return LiveBayGeometryResult(
        bay=bay,
        slot=slot,
        inventory=None,
        boundaries=(),
        wheel_stops=(),
        entry_faces=directions,
        directional_regions=regions,
        provenance={
            "source": "CAP-15-02-01/02 measured records",
            "bay_id": bay.bay_id,
        },
        unresolved=tuple(bay.unresolved),
        production_eligible=False,
    )


@pytest.fixture(scope="module")
def north_geometry(north_inputs) -> LiveBayGeometryResult:
    bay = load_north_strip_bay_geometry(north_inputs, task_id="cap15-02-03")
    return _live_result(bay, north_inputs)


def _start(x: float, y: float, yaw_deg: float, name: str = "test") -> VehicleStartPose:
    return VehicleStartPose(
        x=x,
        y=y,
        z=0.0,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=0.0,
        source=f"CAP-15-02-03 {name}",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _grid_copy(cells: CellGrid, status: str = CLEAR) -> CellGrid:
    return CellGrid(
        origin_x=cells.origin_x,
        origin_y=cells.origin_y,
        step_m=cells.step_m,
        nx=cells.nx,
        ny=cells.ny,
        statuses=(status,) * (cells.nx * cells.ny),
    )


def _grid(
    *,
    x_min: float = -25.0,
    x_max: float = 25.0,
    y_min: float = -30.0,
    y_max: float = 0.0,
    step_m: float = 0.4,
    status: str = CLEAR,
) -> CellGrid:
    nx = int(round((x_max - x_min) / step_m)) + 1
    ny = int(round((y_max - y_min) / step_m)) + 1
    return CellGrid(x_min, y_min, step_m, nx, ny, (status,) * (nx * ny))


def _fixture_bay(
    *,
    mouth_x: float = -2.0,
    heading_deg: float = 180.0,
    depth_m: float = 6.0,
    width_m: float = 3.8,
    mouth_kind: str = BOUNDARY_PAINTED,
) -> BayGeometry:
    """Controlled fixture on the measured north-strip dimensions.

    ``mouth_x`` is the axis intersection with the mouth face. The bay extends
    ``depth_m`` along ``heading_deg`` from that face. It is a fixture; the
    measured integration tests use the real records instead.
    """

    heading = math.radians(heading_deg)
    forward = (math.cos(heading), math.sin(heading))
    lateral = (-math.sin(heading), math.cos(heading))
    half_width = 0.5 * width_m
    mouth = (mouth_x, CENTER_Y)
    back = (
        mouth[0] + forward[0] * depth_m,
        mouth[1] + forward[1] * depth_m,
    )
    mouth_a = (mouth[0] + lateral[0] * half_width, mouth[1] + lateral[1] * half_width)
    mouth_b = (mouth[0] - lateral[0] * half_width, mouth[1] - lateral[1] * half_width)
    back_a = (back[0] + lateral[0] * half_width, back[1] + lateral[1] * half_width)
    back_b = (back[0] - lateral[0] * half_width, back[1] - lateral[1] * half_width)
    corners = (mouth_a, back_a, back_b, mouth_b)
    center = (0.5 * (mouth[0] + back[0]), 0.5 * (mouth[1] + back[1]))
    stop_center = (
        back[0] - forward[0] * 0.6,
        back[1] - forward[1] * 0.6,
    )
    stop = WheelStopSpec(
        center=stop_center,
        start=(
            stop_center[0] + lateral[0] * 0.9,
            stop_center[1] + lateral[1] * 0.9,
        ),
        end=(
            stop_center[0] - lateral[0] * 0.9,
            stop_center[1] - lateral[1] * 0.9,
        ),
    )
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    return BayGeometry(
        bay_id="fixture_bay",
        slot_node_id="fixture_slot",
        center_xy=center,
        heading_rad=heading,
        envelope=(min(xs), max(xs), min(ys), max(ys)),
        boundary_segments=(
            BoundarySpec("fixture_mouth", mouth_a, mouth_b, mouth_kind, "fixture:mouth"),
            BoundarySpec(
                "fixture_back", back_a, back_b, BOUNDARY_COLLISION, "fixture:back"
            ),
            BoundarySpec(
                "fixture_side_a", mouth_a, back_a, BOUNDARY_PAINTED, "fixture:side_a"
            ),
            BoundarySpec(
                "fixture_side_b", mouth_b, back_b, BOUNDARY_PAINTED, "fixture:side_b"
            ),
        ),
        wheel_stops=(stop,),
        usable_region=(min(xs) + 0.1, max(xs) - 0.1, min(ys) + 0.1, max(ys) - 0.1),
        slot_polygon=corners,
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("CAP-15-02-03 controlled fixture on measured north-strip dimensions",),
        unresolved=(),
        verified_boundary=mouth_kind != BOUNDARY_VISUAL_UNVERIFIED,
        target_pose=(center[0], center[1], heading),
    )


def _search_inputs(bay: BayGeometry, cells: CellGrid) -> SearchInputs:
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.slot_polygon[0][1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=bay.footprint,
        tolerances=bay.tolerances,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="CAP-15-02-03 fixture",
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _fixture_geometry(bay: BayGeometry, cells: CellGrid) -> LiveBayGeometryResult:
    return _live_result(bay, _search_inputs(bay, cells))


def _plan(
    geometry: LiveBayGeometryResult,
    start: VehicleStartPose,
    cells: CellGrid,
    *,
    known_obstacles=(),
    unknown_obstacles=(),
    scene_id: str = "cap15-02-03",
    max_candidates: int = 16,
):
    planning_input = build_scene_derived_planning_input(
        geometry,
        start,
        cells,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
        evidence_dir=str(ROOT),
        scene_id=scene_id,
    )
    return plan_scene_derived_parking(
        planning_input, max_candidates=max_candidates
    )


def _first_entry_route_length(plan) -> float:
    for candidate in plan.joint_plan.candidates:
        details = candidate.entry.get("details") or {}
        route = details.get("entry_route") or {}
        if route.get("route_length_m") is not None:
            return float(route["route_length_m"])
    raise AssertionError("no candidate carried an Entry route length")


# ---------------------------------------------------------------------------
# Real measured integration (CAP-15-02-01/02 data)
# ---------------------------------------------------------------------------


def test_measured_input_preserves_state_and_consumes_scene_geometry(
    north_inputs, north_geometry
) -> None:
    start = vehicle_start_from_scene_inputs(north_inputs)
    planning_input = build_scene_derived_planning_input(
        north_geometry,
        start,
        north_inputs.cells,
        known_obstacles=north_inputs.w6.known_obstacles,
        unknown_obstacles=north_inputs.w6.unknown_obstacles,
        evidence_dir=str(ROOT),
        scene_id="north-strip-real",
    )

    assert planning_input.status == INPUT_READY
    assert planning_input.production_ready is False
    blockers = set(planning_input.production_blockers)
    assert "bay_boundary_not_verified" in blockers
    assert "entry_face_unverified" in blockers
    assert "directional_region_not_production_ready" in blockers
    assert any(
        item.startswith("slot_geometry_status:") for item in blockers
    )
    assert planning_input.slot.geometry_status == SLOT_GEOMETRY_UNVERIFIED
    assert planning_input.slot.entry_status == SLOT_ENTRY_DERIVED
    assert (
        planning_input.entry_candidate.geometry_status
        != GEOMETRY_STATUS_PRODUCTION
    )

    # The start is the recorded corridor start, not a spawn default.
    assert planning_input.start.x == pytest.approx(north_inputs.w6.start.x)
    assert planning_input.start.y == pytest.approx(north_inputs.w6.start.y)
    # Target and staging come from the measured Entry candidate.
    candidate = planning_input.entry_candidate
    assert planning_input.inputs.w6.target_center_xy == candidate.reference_xy
    assert planning_input.inputs.w6.target_heading_rad == pytest.approx(
        candidate.direction.entry_heading_rad
    )
    # The measured back wall and wheel stop are consumed as hard constraints.
    constraints = planning_input.constraints
    assert constraints["back_boundary"]["source"] == "STRUCTURAL_WALL"
    assert constraints["wheel_stop_polygon"]
    assert any(
        item["kind"] == BOUNDARY_VISUAL_UNVERIFIED
        for item in constraints["painted_or_visual_boundaries"]
    )
    # The measured occupancy grid is the planner's grid, unchanged.
    assert planning_input.inputs.cells.coverage_bounds == north_inputs.cells.coverage_bounds
    assert len(planning_input.inputs.cells.statuses) == len(
        north_inputs.cells.statuses
    )


def test_real_north_strip_plan_keeps_the_safe_outcome(north_inputs, north_geometry) -> None:
    result = _plan(
        north_geometry,
        vehicle_start_from_scene_inputs(north_inputs),
        north_inputs.cells,
        known_obstacles=north_inputs.w6.known_obstacles,
        unknown_obstacles=north_inputs.w6.unknown_obstacles,
        scene_id="north-strip-real-grid",
    )

    assert result.status == STATUS_CANDIDATES_ONLY
    assert result.stage_status["production_executable"] is False
    assert result.stage_status["production_ready_input"] is False
    assert result.joint_plan is not None
    assert result.joint_plan.status != "FEASIBLE"
    assert result.joint_plan.selected is None
    assert result.joint_plan.candidates
    # The real grid/obstacles reject the connector; nothing becomes feasible.
    assert result.stage_status["connector_geometry_feasible_count"] == 0
    assert result.stage_status["feasible_count"] == 0


def test_real_geometry_with_documented_clear_occupancy_drives_the_chain(
    north_inputs, north_geometry
) -> None:
    clear_cells = _grid_copy(north_inputs.cells)
    result = _plan(
        north_geometry,
        vehicle_start_from_scene_inputs(north_inputs),
        clear_cells,
        scene_id="north-strip-clear-occupancy",
    )

    stage = result.stage_status
    assert stage["candidates_generated"] is True
    assert stage["connector_geometry_feasible_count"] >= 1
    assert stage["alignment_confirmed_count"] >= 1
    assert stage["production_executable"] is False
    assert result.status == STATUS_EVIDENCE_PENDING
    assert result.joint_plan.status != "FEASIBLE"
    assert result.joint_plan.selected is None
    assert set(result.planning_input.production_blockers) >= {
        "bay_boundary_not_verified",
        "entry_face_unverified",
        "directional_region_not_production_ready",
    }

    geometric = [
        item
        for item in result.joint_plan.candidates
        if item.stage_evidence["connector_geometry_ok"]
        and item.stage_evidence["alignment_continuity_ok"]
    ]
    assert geometric
    # The generated staging pose is the measured Entry reference, not a
    # profile constant.
    measured_staging = {
        (round(endpoint.x, 6), round(endpoint.y, 6), round(endpoint.yaw_rad, 9))
        for endpoint in result.planning_input.entry_candidate.staging_endpoints
    }
    for item in geometric:
        pose = item.staging_pose
        assert (
            round(pose["x"], 6),
            round(pose["y"], 6),
            round(pose["yaw_rad"], 9),
        ) in measured_staging
    # Alignment is confirmed, Entry evidence is pending (unverified boundary).
    assert any(
        item.stage_evidence["entry_ok"] is None for item in geometric
    )


def test_live_model_without_entry_direction_is_blocked() -> None:
    if not LIVE_MODEL.is_file():
        pytest.skip(f"missing live scene fixture {LIVE_MODEL}")
    model = SceneGeometryModel.from_metadata(
        json.loads(LIVE_MODEL.read_text(encoding="utf-8"))
    )
    candidate = next(
        item for item in model.candidates if item.candidate_id == FOUR_SIDED_CANDIDATE
    )
    clear_cells = _grid()
    bay, _evidence, _unresolved = build_live_bay_geometry(
        model,
        candidate,
        bay_id=f"live:{candidate.candidate_id}",
        slot_node_id=f"live:{candidate.candidate_id}:slot",
    )
    assert bay is not None
    inputs = _search_inputs(bay, clear_cells)
    geometry = derive_live_bay_geometry(
        model,
        candidate,
        bay_id=f"live:{candidate.candidate_id}",
        slot_node_id=f"live:{candidate.candidate_id}:slot",
        inputs=inputs,
    )
    planning_input = build_scene_derived_planning_input(
        geometry,
        _start(2.0, -16.0, 90.0, "live-four-sided"),
        clear_cells,
        scene_id="live-four-sided",
    )
    assert planning_input.status == INPUT_BLOCKED
    assert "entry_candidate_unavailable" in planning_input.production_blockers
    result = plan_scene_derived_parking(planning_input)
    assert result.status == STATUS_BLOCKED
    assert result.joint_plan is None
    assert result.stage_status["production_executable"] is False


# ---------------------------------------------------------------------------
# Controlled sensitivity on measured dimensions
# ---------------------------------------------------------------------------


def test_entry_length_changes_the_entry_route_and_can_block_the_entry() -> None:
    cells = _grid()
    start = _start(9.0, CENTER_Y, 180.0, "entry-length")

    base_bay = _fixture_bay(depth_m=6.0)
    long_bay = _fixture_bay(depth_m=8.0)
    short_bay = _fixture_bay(depth_m=4.0)

    base = _plan(_fixture_geometry(base_bay, cells), start, cells, scene_id="depth-6")
    longer = _plan(_fixture_geometry(long_bay, cells), start, cells, scene_id="depth-8")
    too_short = _plan(
        _fixture_geometry(short_bay, cells), start, cells, scene_id="depth-4"
    )

    assert base.status == STATUS_EVIDENCE_PENDING
    assert longer.status == STATUS_EVIDENCE_PENDING
    assert _first_entry_route_length(base) != pytest.approx(
        _first_entry_route_length(longer)
    )
    assert (
        base.planning_input.alignment_target.bay_center
        != longer.planning_input.alignment_target.bay_center
    )

    # A bay shorter than the footprint leaves no legal Entry candidate: the
    # measured geometry is refused, never replaced by a default route.
    assert too_short.status == STATUS_BLOCKED
    assert too_short.stage_status["candidates_generated"] is False
    assert too_short.planning_input.status == INPUT_BLOCKED
    assert "entry_candidate_unavailable" in too_short.planning_input.production_blockers


def test_entry_direction_changes_the_staging_side_and_heading() -> None:
    cells = _grid()
    east_mouth = _fixture_bay(mouth_x=-2.0, heading_deg=180.0)
    west_mouth = _fixture_bay(mouth_x=-8.0, heading_deg=0.0)

    east = _plan(
        _fixture_geometry(east_mouth, cells),
        _start(9.0, CENTER_Y, 180.0, "east-mouth"),
        cells,
        scene_id="east-mouth",
    )
    west = _plan(
        _fixture_geometry(west_mouth, cells),
        _start(-19.0, CENTER_Y, 0.0, "west-mouth"),
        cells,
        scene_id="west-mouth",
    )

    assert east.status == STATUS_EVIDENCE_PENDING
    assert west.status == STATUS_EVIDENCE_PENDING
    east_heading = east.planning_input.entry_candidate.direction.entry_heading_rad
    west_heading = west.planning_input.entry_candidate.direction.entry_heading_rad
    assert math.degrees(east_heading) == pytest.approx(180.0)
    assert math.degrees(west_heading) == pytest.approx(0.0)
    assert (
        east.planning_input.entry_candidate.reference_xy
        != west.planning_input.entry_candidate.reference_xy
    )
    east_poses = {
        (
            round(item.staging_pose["x"], 6),
            round(item.staging_pose["y"], 6),
            round(math.degrees(item.staging_pose["yaw_rad"]), 6),
        )
        for item in east.joint_plan.candidates
        if item.stage_evidence["connector_geometry_ok"]
    }
    west_poses = {
        (
            round(item.staging_pose["x"], 6),
            round(item.staging_pose["y"], 6),
            round(math.degrees(item.staging_pose["yaw_rad"]), 6),
        )
        for item in west.joint_plan.candidates
        if item.stage_evidence["connector_geometry_ok"]
    }
    assert east_poses and west_poses
    assert not (east_poses & west_poses)


def test_added_obstacle_rejects_a_previously_geometric_connector() -> None:
    cells = _grid()
    start = _start(9.0, CENTER_Y, 180.0, "obstacle")
    bay = _fixture_bay()
    geometry = _fixture_geometry(bay, cells)

    base = _plan(geometry, start, cells, scene_id="no-obstacle")
    base_ok = {
        item.candidate_id
        for item in base.joint_plan.candidates
        if item.stage_evidence["connector_geometry_ok"]
    }
    assert len(base_ok) >= 5

    obstacle = Obstacle(
        object_id="cap15-injected",
        name="injected corridor obstacle",
        status=OBSTACLE,
        x_span_m=(4.0, 5.0),
        y_span_m=(-13.525, -12.525),
        z_span_m=(5.8, 6.5),
        source_path="tests/vln/test_cap15_02_03_scene_derived_planning.py",
        source_pointer="/injected",
        ray_confirmed=True,
        note="plan-view obstacle injected on the measured path for sensitivity",
    )
    blocked = _plan(geometry, start, cells, known_obstacles=(obstacle,), scene_id="obstacle")
    assert blocked.status == STATUS_CANDIDATES_ONLY
    assert blocked.stage_status["connector_geometry_feasible_count"] == 0

    flipped = [
        item
        for item in blocked.joint_plan.candidates
        if item.candidate_id in base_ok
    ]
    assert flipped
    assert all(item.classification != "FEASIBLE" for item in flipped)
    assert any(
        "obstacle_clearance_below_required:cap15-injected"
        in item.stage_evidence["connector_hard_failures"]
        for item in flipped
    )


def test_narrowed_aisle_changes_connector_feasibility() -> None:
    base_cells = _grid()
    start = _start(9.0, CENTER_Y, 180.0, "aisle")
    bay = _fixture_bay()
    geometry = _fixture_geometry(bay, base_cells)

    base = _plan(geometry, start, base_cells, scene_id="wide-aisle")
    assert base.stage_status["connector_geometry_feasible_count"] >= 5

    statuses = list(base_cells.statuses)
    for iy in range(base_cells.ny):
        for ix in range(base_cells.nx):
            x, y = base_cells.center(ix, iy)
            if 4.4 <= x <= 5.4 and -15.0 <= y <= -13.0:
                statuses[iy * base_cells.nx + ix] = OBSTACLE
    narrow = CellGrid(
        origin_x=base_cells.origin_x,
        origin_y=base_cells.origin_y,
        step_m=base_cells.step_m,
        nx=base_cells.nx,
        ny=base_cells.ny,
        statuses=tuple(statuses),
    )
    narrowed = _plan(geometry, start, narrow, scene_id="narrow-aisle")

    assert narrowed.status == STATUS_CANDIDATES_ONLY
    assert narrowed.stage_status["connector_geometry_feasible_count"] == 0
    assert narrowed.stage_status["production_executable"] is False
    assert any(
        item.stage_evidence["connector_known_obstacle_pose_count"] > 0
        for item in narrowed.joint_plan.candidates
    )


def test_start_pose_changes_the_connector_search_result() -> None:
    cells = _grid()
    bay = _fixture_bay()
    geometry = _fixture_geometry(bay, cells)

    first = _plan(
        geometry, _start(9.0, CENTER_Y, 180.0, "start-a"), cells, scene_id="start-a"
    )
    second = _plan(
        geometry, _start(9.0, -15.0, 170.0, "start-b"), cells, scene_id="start-b"
    )

    first_traces = {
        (
            round(item.staging_pose["x"], 6),
            round(item.staging_pose["y"], 6),
            round(item.connector["path_length_m"], 6),
        )
        for item in first.joint_plan.candidates
    }
    second_traces = {
        (
            round(item.staging_pose["x"], 6),
            round(item.staging_pose["y"], 6),
            round(item.connector["path_length_m"], 6),
        )
        for item in second.joint_plan.candidates
    }
    assert first_traces
    assert second_traces
    assert first_traces != second_traces


def test_unknown_occupancy_is_never_feasible_or_executable() -> None:
    bay = _fixture_bay()

    # All-UNKNOWN: the measured Entry staging area itself has no clear pose, so
    # no Entry candidate is derived. The geometry is refused, not defaulted.
    unknown_cells = _grid(status=UNKNOWN)
    blocked = _plan(
        _fixture_geometry(bay, unknown_cells),
        _start(9.0, CENTER_Y, 180.0, "unknown-all"),
        unknown_cells,
        scene_id="unknown-all",
    )
    assert blocked.status == STATUS_BLOCKED
    assert blocked.planning_input.status == INPUT_BLOCKED
    assert blocked.joint_plan is None
    assert blocked.stage_status["production_executable"] is False

    # Clear bay and staging area with an UNKNOWN connector corridor: candidates
    # are generated, but none is feasible or executable.
    cells = _grid()
    statuses = list(cells.statuses)
    for iy in range(cells.ny):
        for ix in range(cells.nx):
            x, y = cells.center(ix, iy)
            if 5.0 <= x <= 8.0:
                statuses[iy * cells.nx + ix] = UNKNOWN
    corridor = CellGrid(
        origin_x=cells.origin_x,
        origin_y=cells.origin_y,
        step_m=cells.step_m,
        nx=cells.nx,
        ny=cells.ny,
        statuses=tuple(statuses),
    )
    result = _plan(
        _fixture_geometry(bay, corridor),
        _start(9.0, CENTER_Y, 180.0, "unknown-corridor"),
        corridor,
        scene_id="unknown-corridor",
    )
    assert result.planning_input.status == INPUT_READY
    assert result.joint_plan is not None
    assert result.stage_status["production_executable"] is False
    assert result.stage_status["connector_geometry_feasible_count"] == 0
    assert result.stage_status["feasible_count"] == 0
    assert result.joint_plan.selected is None
    assert all(not item.feasible for item in result.joint_plan.candidates)
    assert any(
        item.stage_evidence["connector_unknown_occupancy"]
        for item in result.joint_plan.candidates
    )


def test_unverified_measured_mouth_is_not_production_executable() -> None:
    cells = _grid()
    bay = _fixture_bay(mouth_kind=BOUNDARY_VISUAL_UNVERIFIED, depth_m=7.0)
    result = _plan(
        _fixture_geometry(bay, cells),
        _start(9.0, CENTER_Y, 180.0, "unverified-mouth"),
        cells,
        scene_id="unverified-mouth",
    )

    assert result.planning_input.status == INPUT_READY
    assert result.planning_input.production_ready is False
    blockers = set(result.planning_input.production_blockers)
    assert "bay_boundary_not_verified" in blockers
    assert "entry_face_unverified" in blockers
    assert "directional_region_not_production_ready" in blockers
    assert result.stage_status["production_executable"] is False
    assert result.joint_plan.selected is None

    faces = {
        face.direction_id: face for face in result.planning_input.entry_faces
    }
    approach = faces[result.planning_input.entry_candidate.direction.direction_id]
    assert approach.unverified is True
    regions = {
        region.direction_id: region
        for region in result.planning_input.directional_regions
    }
    region = regions[result.planning_input.entry_candidate.direction.direction_id]
    assert region.status != "FEASIBLE_CANDIDATE"
    assert region.production_ready is False