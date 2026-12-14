"""CAP-15-02-01: live measured geometry -> BayGeometry -> DerivedSlot.

The live model fixture is the real CARLA scene snapshot captured in
``docs/evidence/cap-14-01/live-01``. The north-strip fixtures are the real
measured record and merged occupancy grid used by the earlier AB/CAP work.
Only the occupancy variants used to prove grid sensitivity are synthetic
all-clear copies of that same real grid extent.
"""

from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import pytest

from vln.carla.live_bay_geometry import (
    build_live_bay_geometry,
    convert_live_boundaries,
    derive_live_bay_geometry,
    find_live_candidate,
)
from vln.carla.north_w6_connector_search import (
    CellGrid,
    SearchInputs,
    load_search_inputs,
)
from vln.carla.north_strip_entry_geometry import load_north_strip_bay_geometry
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_geometry import SceneGeometryModel
from vln.carla.scene_target_geometry import derive_slot_from_bay_geometry
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    evaluate_entry_pose,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

ROOT = Path(__file__).resolve().parents[2]
LIVE_MODEL = (
    ROOT
    / "docs/evidence/cap-14-01/live-01/graph/live_scene_geometry_model.json"
)
NORTH_CORRIDOR = (
    ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/"
    "03f-targeted-capture-01/merged_evidence"
)
NORTH_INVENTORY = (
    ROOT / "docs/evidence/cap-12-03-07-03-03-01/run-01"
)
NORTH_REASSESSMENT = (
    ROOT / "docs/evidence/cap-12-03-07-03-03-02/run-01"
)

BAY11_CANDIDATE = "cand:L5.785:-698:-1650:h0:l601x268"
FOUR_SIDED_CANDIDATE = "cand:L5.785:102:-1650:h0:l601x268"
NORTH_SOUTH_CANDIDATE = "cand:L5.785:1102:-2650:h90:l541x238"
NON_CARDINAL_CANDIDATE = "cand:L5.785:302:-1750:h135:l601x268"


@pytest.fixture(scope="module")
def live_model() -> SceneGeometryModel:
    if not LIVE_MODEL.is_file():
        pytest.skip(f"missing live scene fixture {LIVE_MODEL}")
    return SceneGeometryModel.from_metadata(
        json.loads(LIVE_MODEL.read_text(encoding="utf-8"))
    )


@pytest.fixture(scope="module")
def clear_grid() -> CellGrid:
    return CellGrid(
        origin_x=-24.0,
        origin_y=-32.0,
        step_m=0.4,
        nx=120,
        ny=80,
        statuses=("KNOWN_CLEAR_AT_TESTED_QUERY",) * (120 * 80),
    )


def _search_inputs(
    candidate, grid: CellGrid
) -> SearchInputs:
    xs = [point[0] for point in candidate.polygon_xy_m] or [
        candidate.center_world_m[0]
    ]
    ys = [point[1] for point in candidate.polygon_xy_m] or [
        candidate.center_world_m[1]
    ]
    envelope = ObservedEnvelope(
        min(xs) - 4.0, max(xs) + 4.0, min(ys) - 4.0, max(ys) + 4.0
    )
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=envelope,
        target_center_xy=(
            candidate.center_world_m[0],
            candidate.center_world_m[1],
        ),
        target_heading_rad=math.radians(candidate.heading_deg),
        edge_y_m=candidate.center_world_m[1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="CAP-15-02-01 test",
    )
    return SearchInputs(
        w6=w6, cells=grid, corridor_geometry={}, source_hashes={}
    )


def _live_result(live_model, candidate_id, grid):
    candidate = find_live_candidate(live_model, candidate_id)
    return derive_live_bay_geometry(
        live_model,
        candidate,
        bay_id=f"live:{candidate_id}",
        slot_node_id=f"live:{candidate_id}:slot",
        inputs=_search_inputs(candidate, grid),
    )


def _north_strip_inputs() -> SearchInputs:
    for path in (
        NORTH_CORRIDOR / "path_corridor_classification.json",
        NORTH_INVENTORY / "object_geometry.json",
        NORTH_REASSESSMENT / "obstacle_input.json",
    ):
        if not path.is_file():
            pytest.skip(f"missing north-strip fixture {path}")
    return load_search_inputs(
        NORTH_CORRIDOR, NORTH_INVENTORY, NORTH_REASSESSMENT
    )


def test_live_conversion_keeps_source_ids_and_painted_is_not_collision(
    live_model,
) -> None:
    candidate = find_live_candidate(live_model, BAY11_CANDIDATE)
    converted = convert_live_boundaries(live_model, candidate)

    assert converted.boundaries
    assert set(converted.source_object_ids) == set(
        candidate.boundary_object_ids
    )
    kinds = {item.kind for item in converted.boundaries}
    assert BOUNDARY_PAINTED in kinds
    assert BOUNDARY_COLLISION in kinds
    for item in converted.boundaries:
        assert item.source.startswith("live:")
        if "SURFACE_MARKING" in item.source:
            assert item.kind == BOUNDARY_PAINTED
        if "COLUMN" in item.source or "WALL" in item.source:
            assert item.kind == BOUNDARY_COLLISION
    assert converted.provenance["candidate_id"] == candidate.candidate_id
    assert converted.provenance["source_object_ids"]


def test_open_side_keeps_bay_unverified_and_not_executable(
    live_model, clear_grid
) -> None:
    result = _live_result(live_model, BAY11_CANDIDATE, clear_grid)

    assert result.bay is not None
    assert result.bay.verified_boundary is False
    assert result.slot is not None
    assert result.slot.geometry_status == "MEASURED_UNVERIFIED_BOUNDARY"
    assert result.slot.entry_candidate is None
    assert result.slot.entry_status == "ENTRY_UNRESOLVED"
    assert result.production_eligible is False
    assert any(
        "no_measured_boundary_support:back" in item
        for item in result.unresolved
    )


def test_incomplete_polygon_does_not_become_production(
    live_model, clear_grid
) -> None:
    candidate = dataclasses.replace(
        find_live_candidate(live_model, BAY11_CANDIDATE),
        polygon_xy_m=(),
    )
    result = derive_live_bay_geometry(
        live_model,
        candidate,
        bay_id="live:incomplete",
        slot_node_id="live:incomplete:slot",
        inputs=_search_inputs(candidate, clear_grid),
    )

    assert result.bay is None
    assert result.slot is None
    assert result.production_eligible is False
    assert any(
        "candidate_polygon_incomplete_or_non_convex" in item
        for item in result.unresolved
    )


def test_non_cardinal_heading_is_rejected(live_model, clear_grid) -> None:
    result = _live_result(live_model, NON_CARDINAL_CANDIDATE, clear_grid)

    assert result.bay is None
    assert result.slot is None
    assert result.production_eligible is False
    assert any("cardinal_heading_required" in item for item in result.unresolved)


def test_fully_bounded_live_candidate_grounds_measured_mouth_and_rejects_diagonal(
    live_model, clear_grid
) -> None:
    result = _live_result(live_model, FOUR_SIDED_CANDIDATE, clear_grid)

    assert result.bay is not None
    # The diagonal marking near the far side is not a valid support segment;
    # object-ID presence alone must not verify the boundary.
    assert result.bay.verified_boundary is False
    assert result.bay.heading_rad == pytest.approx(math.pi)
    assert result.slot is not None
    assert result.slot.geometry_status == "MEASURED_UNVERIFIED_BOUNDARY"
    assert result.slot.entry_status == "ENTRY_UNRESOLVED"
    assert result.production_eligible is False
    assert any(
        "usable_region_assessment_failed" in item
        for item in result.unresolved
    )
    assert any(
        "side_support_rejected:front" in item
        or "no_measured_boundary_support:front" in item
        for item in result.unresolved
    )

    # The approach face is measured on the actual open side (east). The
    # identity-scoped mouth is used without widening the generic 0.25 m rule.
    faces = {face.direction_id: face for face in result.entry_faces}
    approach = next(
        face for face in faces.values() if face.direction_id.endswith("approach_face_1")
    )
    assert approach.legal is True
    assert approach.mouth_xy[0] == pytest.approx(4.67781, abs=1e-3)
    assert approach.boundary is not None
    assert approach.boundary.kind == BOUNDARY_PAINTED
    far = next(
        face for face in faces.values() if face.direction_id.endswith("far_polygon_face")
    )
    assert far.legal is False
    # The approach directional region remains INFEASIBLE because the genuine
    # diagonal marking still over-constrains the sampled bay polygon.
    regions = {
        region.direction_id: region for region in result.directional_regions
    }
    approach_region = regions[approach.direction_id]
    assert approach_region.status == "INFEASIBLE"
    assert approach_region.production_ready is False


def test_different_geometry_generates_different_parameters(
    live_model, clear_grid
) -> None:
    first = _live_result(live_model, FOUR_SIDED_CANDIDATE, clear_grid)
    second = _live_result(live_model, NORTH_SOUTH_CANDIDATE, clear_grid)

    assert first.bay is not None and second.bay is not None
    assert first.bay.center_xy != second.bay.center_xy
    assert first.bay.heading_rad != second.bay.heading_rad
    assert first.bay.slot_polygon != second.bay.slot_polygon
    assert first.boundaries != second.boundaries


def test_real_grid_changes_derived_staging_parameters() -> None:
    inputs = _north_strip_inputs()
    bay = load_north_strip_bay_geometry(inputs, task_id="cap15-02-01")
    real_slot = derive_slot_from_bay_geometry(bay, inputs)
    clear_inputs = dataclasses.replace(
        inputs,
        cells=CellGrid(
            origin_x=inputs.cells.origin_x,
            origin_y=inputs.cells.origin_y,
            step_m=inputs.cells.step_m,
            nx=inputs.cells.nx,
            ny=inputs.cells.ny,
            statuses=("KNOWN_CLEAR_AT_TESTED_QUERY",)
            * (inputs.cells.nx * inputs.cells.ny),
        ),
    )
    clear_slot = derive_slot_from_bay_geometry(bay, clear_inputs)

    assert real_slot.entry_candidate is not None
    assert clear_slot.entry_candidate is not None
    assert (
        real_slot.entry_candidate.standoff_m
        != clear_slot.entry_candidate.standoff_m
    )
    assert (
        real_slot.entry_candidate.alignment_region
        != clear_slot.entry_candidate.alignment_region
    )
    assert real_slot.bay is bay and clear_slot.bay is bay


def test_trusted_boundary_and_wheel_stop_build_valid_bay_and_evaluator_consumes() -> (
    None
):
    inputs = _north_strip_inputs()
    bay = load_north_strip_bay_geometry(inputs, task_id="cap15-02-01")

    assert bay.boundary_segments
    assert bay.wheel_stops
    assert bay.verified_boundary is False
    slot = derive_slot_from_bay_geometry(bay, inputs)
    assert slot.geometry_status == "MEASURED_UNVERIFIED_BOUNDARY"
    assert slot.entry_status == "ENTRY_PLAN_DERIVED"
    assert slot.entry_candidate is not None
    assert slot.alignment_target is not None
    assert slot.approach_endpoints
    assert slot.wheel_stops == bay.wheel_stops

    evaluation = evaluate_entry_pose(
        bay, slot.entry_candidate, inputs, slot.approach_endpoints[0]
    )
    assert evaluation["status"] in (
        "ALIGNMENT_BOUNDARY_UNRESOLVED",
        "ENTRY_ROUTE_OK",
        "ENTRY_ROUTE_UNKNOWN",
        "ENTRY_ROUTE_REJECTED",
    )
    assert evaluation["entry_route"]["status"] in (
        "ENTRY_ROUTE_OK",
        "ENTRY_ROUTE_UNKNOWN",
        "ENTRY_ROUTE_REJECTED",
    )
    assert "measurement" in evaluation["alignment"]


def test_build_live_bay_geometry_rejects_bad_target_identity(
    live_model, clear_grid
) -> None:
    candidate = find_live_candidate(live_model, BAY11_CANDIDATE)
    with pytest.raises(ValueError):
        build_live_bay_geometry(
            live_model,
            candidate,
            bay_id="",
            slot_node_id="slot",
            evidence=convert_live_boundaries(live_model, candidate),
        )