"""CAP-15-02-02: measured entry faces and directional usable regions.

The offset-mouth fixture reuses the measured north-strip polygon and wheel-stop
dimensions, with one controlled painted mouth line 0.15 m outside the sampled
polygon face. It is clearly a fixture, not a CARLA record. The real-data checks
use the CAP-14-01 live scene model.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.directional_usability import (
    assess_directional_usable_region,
)
from vln.carla.live_bay_geometry import (
    build_live_bay_geometry,
    find_live_candidate,
)
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.parking_geometry import Footprint
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_geometry import SceneGeometryModel
from vln.carla.scene_target_geometry import derive_slot_from_bay_geometry
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    GEOMETRY_STATUS_PRODUCTION,
    BayGeometry,
    BoundarySpec,
    WheelStopSpec,
    build_alignment_target,
    derive_entry_plan,
    evaluate_entry_pose,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

ROOT = Path(__file__).resolve().parents[2]
LIVE_MODEL = (
    ROOT
    / "docs/evidence/cap-14-01/live-01/graph/live_scene_geometry_model.json"
)
REAL_OFFSET_MOUTH_CANDIDATE = "cand:L5.785:902:-50:h0:l601x268"

POLYGON = (
    (-14.94, -15.05),
    (-3.0, -15.05),
    (-3.0, -11.0),
    (-14.94, -11.0),
)
CENTER = (-8.97, -13.025)
HEADING = math.pi
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
UNKNOWN = "UNKNOWN"


def _fixture_bay(
    *,
    east_kind: str = BOUNDARY_PAINTED,
    east_x: float = -2.85,
    extra_boundaries: tuple[BoundarySpec, ...] = (),
    wheel_stops: tuple[WheelStopSpec, ...] = (),
) -> BayGeometry:
    boundaries = (
        BoundarySpec(
            "east_offset",
            (east_x, -14.5),
            (east_x, -11.5),
            east_kind,
            f"fixture:{east_kind.lower()}_east",
        ),
        BoundarySpec(
            "south",
            (-14.94, -15.05),
            (-3.0, -15.05),
            BOUNDARY_PAINTED,
            "fixture:painted_south",
        ),
        BoundarySpec(
            "north",
            (-14.94, -11.0),
            (-3.0, -11.0),
            BOUNDARY_COLLISION,
            "fixture:wall_north",
        ),
        BoundarySpec(
            "west",
            (-14.94, -15.05),
            (-14.94, -11.0),
            BOUNDARY_COLLISION,
            "fixture:wall_west",
        ),
        *extra_boundaries,
    )
    verified = all(
        item.kind in (BOUNDARY_PAINTED, BOUNDARY_COLLISION)
        for item in boundaries
    )
    return BayGeometry(
        bay_id="fixture_bay",
        slot_node_id="fixture_slot",
        center_xy=CENTER,
        heading_rad=HEADING,
        envelope=(-14.94, -3.0, -15.05, -11.0),
        boundary_segments=boundaries,
        wheel_stops=wheel_stops,
        usable_region=(-14.9, -3.1, -15.0, -11.1),
        slot_polygon=POLYGON,
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("CAP-15-02-02 controlled fixture on measured north-strip dimensions",),
        unresolved=(),
        verified_boundary=verified,
        target_pose=(CENTER[0], CENTER[1], HEADING),
    )


def _grid(
    status: str = CLEAR,
    *,
    x_min: float = -24.0,
    x_max: float = 24.0,
    y_min: float = -32.0,
    y_max: float = 0.0,
    step_m: float = 0.4,
) -> CellGrid:
    nx = int(round((x_max - x_min) / step_m)) + 1
    ny = int(round((y_max - y_min) / step_m)) + 1
    return CellGrid(
        origin_x=x_min,
        origin_y=y_min,
        step_m=step_m,
        nx=nx,
        ny=ny,
        statuses=(status,) * (nx * ny),
    )


def _inputs(
    grid: CellGrid,
    bay: BayGeometry,
    *,
    footprint: Footprint = PARKING_FOOTPRINT,
) -> SearchInputs:
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(-24.0, 24.0, -32.0, 0.0),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.slot_polygon[0][1],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=footprint,
        tolerances=bay.tolerances,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="CAP-15-02-02 test",
    )
    return SearchInputs(
        w6=w6, cells=grid, corridor_geometry={}, source_hashes={}
    )


def _directions_and_regions(
    bay: BayGeometry,
    inputs: SearchInputs,
    *,
    footprint: Footprint = PARKING_FOOTPRINT,
):
    plan = derive_measured_entry_faces(bay)
    directions = plan.to_directions()
    regions = {
        direction.direction_id: assess_directional_usable_region(
            bay,
            direction,
            inputs=inputs,
            footprint=footprint,
        )
        for direction in directions
    }
    return plan, directions, regions


def test_offset_mouth_within_tolerance_is_used_and_not_on_envelope_face() -> None:
    bay = _fixture_bay(east_x=-2.85)
    inputs = _inputs(_grid(), bay)
    face_plan, directions, regions = _directions_and_regions(bay, inputs)

    approach = next(
        item for item in directions if item.face_status == "MEASURED_PAINTED_FACE"
    )
    assert approach.legal is True
    assert approach.unverified is False
    assert approach.mouth_xy[0] == pytest.approx(-2.85, abs=1e-6)
    assert approach.mouth_segment is not None
    assert approach.boundary is not None
    assert approach.boundary.kind == BOUNDARY_PAINTED
    assert approach.source_object_ids == ()
    provenance = next(
        item
        for item in face_plan.faces
        if item.face_id == approach.direction_id
    ).provenance
    assert provenance["offset_from_polygon_face_m"] == pytest.approx(
        0.15, abs=1e-6
    )

    approach_region = regions[approach.direction_id]
    assert approach_region.status == "FEASIBLE_CANDIDATE"
    assert approach_region.center_aabb is not None
    assert approach_region.staging_aabb is not None
    assert approach_region.production_ready is False

    entry_plan = derive_entry_plan(
        bay,
        inputs,
        entry_directions=directions,
        directional_regions=regions,
    )
    assert entry_plan.status == "OK"
    assert len(entry_plan.candidates) == 1
    candidate = entry_plan.candidates[0]
    assert candidate.direction.mouth_xy[0] == pytest.approx(-2.85, abs=1e-6)
    assert candidate.geometry_status != GEOMETRY_STATUS_PRODUCTION
    assert any(
        "directional_region_not_production_ready" in item
        for item in candidate.unresolved
    )

    target = build_alignment_target(bay, candidate)
    assert target.entry_xy[0] == pytest.approx(-2.85, abs=1e-6)
    assert target.geometry_status != GEOMETRY_STATUS_PRODUCTION

    evaluation = evaluate_entry_pose(
        bay, candidate, inputs, candidate.staging_endpoints[0]
    )
    assert evaluation["status"] == "ENTRY_ROUTE_OK"
    assert evaluation["ok"] is True
    assert "measurement" in evaluation["alignment"]


def test_measured_face_and_region_flow_through_derived_slot() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    inputs = _inputs(_grid(), bay)
    _plan, directions, regions = _directions_and_regions(bay, inputs)
    slot = derive_slot_from_bay_geometry(
        bay,
        inputs,
        slot_id="fixture:slot",
        entry_directions=directions,
        directional_regions=regions,
    )

    assert slot.entry_status == "ENTRY_PLAN_DERIVED"
    assert slot.entry_candidate is not None
    assert slot.alignment_target is not None
    assert slot.alignment_target.geometry_status != GEOMETRY_STATUS_PRODUCTION
    assert slot.evidence["entry_direction_source"] == "measured_faces"
    assert (
        slot.evidence["directional_region_statuses"][
            slot.entry_candidate.direction.direction_id
        ]
        == "FEASIBLE_CANDIDATE"
    )


def test_real_offset_mouth_beyond_tolerance_is_not_promoted() -> None:
    model = SceneGeometryModel.from_metadata(
        json.loads(LIVE_MODEL.read_text(encoding="utf-8"))
    )
    candidate = find_live_candidate(model, REAL_OFFSET_MOUTH_CANDIDATE)
    bay, _evidence, _unresolved = build_live_bay_geometry(
        model,
        candidate,
        bay_id="live:real_offset",
        slot_node_id="live:real_offset:slot",
    )
    assert bay is not None
    face_plan = derive_measured_entry_faces(
        bay, supported_sides=candidate.supported_sides
    )
    approach = next(
        item for item in face_plan.faces if item.end_label == "approach"
    )
    assert approach.legal is False
    assert any(
        "mouth_offset_exceeds_match" in reason
        for reason in approach.reasons
    )
    assert approach.provenance["offset_from_polygon_face_m"] > 0.25


def test_painted_mouth_is_not_a_collision_boundary() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    inputs = _inputs(_grid(), bay)
    _plan, directions, regions = _directions_and_regions(bay, inputs)
    approach = next(
        item for item in directions if item.boundary is not None and item.legal
    )
    assert approach.boundary.kind == BOUNDARY_PAINTED
    checks = {
        item.constraint_id: item
        for item in regions[approach.direction_id].clearance_checks
    }
    assert checks["east_offset"].kind == BOUNDARY_PAINTED
    assert checks["east_offset"].required_m == pytest.approx(0.05)


def test_visual_unverified_face_stays_unverified() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_VISUAL_UNVERIFIED)
    inputs = _inputs(_grid(), bay)
    _plan, directions, regions = _directions_and_regions(bay, inputs)
    approach = next(
        item
        for item in directions
        if item.face_status == "MEASURED_VISUAL_FACE"
    )
    assert approach.legal is True
    assert approach.unverified is True
    assert regions[approach.direction_id].status == "UNRESOLVED"
    entry_plan = derive_entry_plan(
        bay,
        inputs,
        entry_directions=directions,
        directional_regions=regions,
    )
    assert entry_plan.status == "OK"
    assert entry_plan.candidates[0].geometry_status != GEOMETRY_STATUS_PRODUCTION


def test_different_entry_directions_get_different_regions() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    inputs = _inputs(_grid(), bay)
    _plan, directions, regions = _directions_and_regions(bay, inputs)
    approach = next(
        item for item in directions if item.face_status == "MEASURED_PAINTED_FACE"
    )
    far = next(
        item
        for item in directions
        if item.face_status == "MEASURED_COLLISION_FACE"
    )
    approach_region = regions[approach.direction_id]
    far_region = regions[far.direction_id]
    assert approach_region.status == "FEASIBLE_CANDIDATE"
    assert far_region.status == "INFEASIBLE"
    assert approach_region.staging_aabb != far_region.staging_aabb
    assert any(
        "collision_boundary_closes_this_end" in item
        for item in far_region.blockers
    )


def test_footprint_changes_directional_region() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    inputs = _inputs(_grid(), bay)
    _plan, directions, _regions = _directions_and_regions(bay, inputs)
    approach = next(
        item for item in directions if item.face_status == "MEASURED_PAINTED_FACE"
    )
    large = assess_directional_usable_region(
        bay, approach, inputs=None, footprint=PARKING_FOOTPRINT
    )
    small = assess_directional_usable_region(
        bay,
        approach,
        inputs=None,
        footprint=Footprint(half_length=2.0, half_width=0.8, front_margin=0.3),
    )
    assert large.center_aabb is not None and small.center_aabb is not None
    large_area = (large.center_aabb[1] - large.center_aabb[0]) * (
        large.center_aabb[3] - large.center_aabb[2]
    )
    small_area = (small.center_aabb[1] - small.center_aabb[0]) * (
        small.center_aabb[3] - small.center_aabb[2]
    )
    assert small_area > large_area
    assert large.center_aabb != small.center_aabb


def test_wheel_stop_changes_directional_region() -> None:
    stop = WheelStopSpec(
        center=(-6.0, -13.025),
        start=(-6.0, -14.0),
        end=(-6.0, -12.0),
    )
    without = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    with_stop = _fixture_bay(
        east_kind=BOUNDARY_PAINTED, wheel_stops=(stop,)
    )
    inputs = _inputs(_grid(), without)
    plan = derive_measured_entry_faces(without)
    approach = next(
        item
        for item in plan.to_directions()
        if item.face_status == "MEASURED_PAINTED_FACE"
    )
    region_without = assess_directional_usable_region(
        without, approach, inputs=inputs
    )
    region_with_stop = assess_directional_usable_region(
        with_stop, approach, inputs=inputs
    )
    assert region_without.center_aabb is not None
    assert region_with_stop.center_aabb is not None
    assert (
        region_with_stop.center_aabb[1] < region_without.center_aabb[1]
    )
    assert any(
        item.kind == "wheel_stop"
        for item in region_with_stop.clearance_checks
    )


def test_slanted_boundary_is_evaluated_without_axis_aligned_reduction() -> None:
    diagonal = BoundarySpec(
        "diagonal",
        (-6.0, -11.0),
        (-4.0, -13.0),
        BOUNDARY_PAINTED,
        "fixture:diagonal_marking",
    )
    bay = _fixture_bay(
        east_kind=BOUNDARY_PAINTED, extra_boundaries=(diagonal,)
    )
    inputs = _inputs(_grid(), bay)
    face_plan, directions, regions = _directions_and_regions(bay, inputs)
    approach = next(
        item for item in directions if item.face_status == "MEASURED_PAINTED_FACE"
    )
    region = regions[approach.direction_id]
    assert region.status in ("FEASIBLE_CANDIDATE", "UNRESOLVED")
    assert region.center_aabb is not None
    assert any(
        item.constraint_id == "diagonal" for item in region.clearance_checks
    )
    assert any(
        item.end_label == "approach" for item in face_plan.faces
    )


def test_unknown_or_outside_occupancy_never_creates_feasible_region() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    plan = derive_measured_entry_faces(bay)
    approach = next(
        item
        for item in plan.to_directions()
        if item.face_status == "MEASURED_PAINTED_FACE"
    )
    unknown_inputs = _inputs(_grid(UNKNOWN), bay)
    unknown_region = assess_directional_usable_region(
        bay, approach, inputs=unknown_inputs
    )
    assert unknown_region.status != "FEASIBLE_CANDIDATE"
    assert unknown_region.unknown_occupancy is True
    assert unknown_region.production_ready is False

    outside_inputs = _inputs(
        _grid(CLEAR, x_min=50.0, x_max=70.0, y_min=50.0, y_max=70.0), bay
    )
    outside_region = assess_directional_usable_region(
        bay, approach, inputs=outside_inputs
    )
    assert outside_region.status != "FEASIBLE_CANDIDATE"
    assert outside_region.outside_coverage is True


def test_legacy_cardinal_derivation_is_unchanged() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    inputs = _inputs(_grid(), bay)
    legacy = derive_entry_plan(bay, inputs)
    # The legacy envelope-face classifier cannot see the 0.15 m offset mouth;
    # that is exactly the gap the measured-face path fills.
    assert legacy.status == "UNRESOLVED"
    assert not any(item.legal for item in legacy.directions)

    measured_plan, directions, regions = _directions_and_regions(bay, inputs)
    measured = derive_entry_plan(
        bay,
        inputs,
        entry_directions=directions,
        directional_regions=regions,
    )
    assert measured_plan.faces
    assert measured.status == "OK"

def test_search_unknown_outside_selected_region_does_not_poison_it() -> None:
    bay = _fixture_bay(east_kind=BOUNDARY_PAINTED)
    plan = derive_measured_entry_faces(bay)
    approach = next(
        item
        for item in plan.to_directions()
        if item.face_status == "MEASURED_PAINTED_FACE"
    )
    cells = _grid()
    statuses = list(cells.statuses)
    # An UNKNOWN cell at the bay edge is a rejected search sample, not a pose
    # inside the selected centre/staging region.
    target_x, target_y = CENTER[0], bay.slot_polygon[1][1] + 0.2
    ix = int(round((target_x - cells.origin_x) / cells.step_m))
    iy = int(round((target_y - cells.origin_y) / cells.step_m))
    statuses[iy * cells.nx + ix] = UNKNOWN
    grid = CellGrid(
        origin_x=cells.origin_x,
        origin_y=cells.origin_y,
        step_m=cells.step_m,
        nx=cells.nx,
        ny=cells.ny,
        statuses=tuple(statuses),
    )
    region = assess_directional_usable_region(
        bay, approach, inputs=_inputs(grid, bay)
    )
    assert region.unknown_occupancy is True
    assert "occupancy_unknown_or_occupied_poses_rejected" in region.search_blockers
    assert region.selected_region_unknown is False
    assert region.status == "FEASIBLE_CANDIDATE"
    assert region.production_ready is False  # promotion is a separate gate
