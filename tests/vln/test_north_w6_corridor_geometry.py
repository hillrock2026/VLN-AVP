"""Tests for the w6 connector corridor static-geometry evidence.

All tests are offline. They read the CAP-12-03-07-03-03-01 / -03-02 evidence and
exercise the pure classification and coverage helpers. No CARLA connection is
made.
"""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from vln.carla.north_w6_corridor_geometry import (
    CAUSE_BODY_HEIGHT_RAY_HIT,
    CAUSE_BODY_HIT_UNATTRIBUTED,
    CAUSE_ENVELOPE_UNCONFIRMED,
    CAUSE_NO_HITS,
    CAUSE_NOT_TESTED,
    CAUSE_ORIGIN_INSIDE_GEOMETRY,
    CAUSE_POSE_OBSTACLE_CLEARANCE,
    CAUSE_QUERY_ERROR,
    CLASS_CLEAR_AT_TESTED_QUERY,
    CLASS_KNOWN_OBSTACLE,
    CLASS_UNKNOWN,
    CellEvidence,
    CorridorGeometry,
    CorridorPath,
    CorridorPose,
    Grid,
    HitRecord,
    ObstacleBox,
    PoseEvidence,
    Region,
    ScenarioObjectGeometry,
    build_corridor_geometry,
    classify_pose,
    classify_vertical_column,
    coverage_vs_old_envelope,
    finalize_cell_status,
    footprint_contains_point,
    grid_for_region,
    load_ground_and_body_band,
    load_obstacle_boxes,
    region_status_counts,
    summarize_path_evidence,
    tag_required_corridor,
    unknown_ranges,
)
from vln.carla.north_strip_w6_reassessment import load_evidence
from vln.carla.parking_verdict import PARKING_FOOTPRINT

REPO_ROOT = Path(__file__).resolve().parents[2]
INVENTORY_DIR = (
    REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-01" / "run-01"
)
REASSESSMENT_DIR = (
    REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-02" / "run-01"
)

BODY_TOP = 7.318822


@pytest.fixture(scope="module")
def geometry() -> CorridorGeometry:
    return build_corridor_geometry(load_evidence(INVENTORY_DIR))


@pytest.fixture(scope="module")
def obstacles():
    return load_obstacle_boxes(REASSESSMENT_DIR)


def _solid(object_id: str) -> ScenarioObjectGeometry:
    return ScenarioObjectGeometry(
        object_id=object_id,
        name=object_id,
        z_span_m=(5.8, 8.6),
        x_span_m=(-0.5, 0.5),
        y_span_m=(-0.5, 0.5),
    )


def _decal(object_id: str) -> ScenarioObjectGeometry:
    return ScenarioObjectGeometry(
        object_id=object_id,
        name=object_id,
        z_span_m=(5.816709, 5.816709),
        x_span_m=(-1.0, 1.0),
        y_span_m=(-1.0, 1.0),
    )


def _hit(z: float, object_id: str, attribution: str = "UNIQUE") -> HitRecord:
    return HitRecord(
        location=(0.0, 0.0, z),
        label=0,
        label_repr="NONE",
        at_query_origin=False,
        candidate_object_ids=() if object_id is None else (object_id,),
        attribution=attribution,
    )


def test_grid_for_region_is_aligned_and_covers_region():
    region = Region(-1.03, 2.27, -3.31, 0.02)
    grid = grid_for_region(region, 0.2)
    assert grid.x0 == pytest.approx(-1.0)
    assert grid.y0 == pytest.approx(-3.2)
    assert grid.x0 + (grid.nx - 1) * grid.step_m == pytest.approx(2.2)
    assert grid.y0 + (grid.ny - 1) * grid.step_m == pytest.approx(0.0)


def test_grid_indices_within_bounds():
    grid = Grid(x0=0.0, y0=0.0, step_m=1.0, nx=3, ny=2)
    # A superset of cells is returned; callers filter by cell-centre geometry.
    indices = list(grid.cell_indices_within(0.2, 1.8, 0.2, 1.8))
    assert indices == [(0, 0), (1, 0), (2, 0), (0, 1), (1, 1), (2, 1)]
    assert all(0 <= ix < 3 and 0 <= iy < 2 for ix, iy in indices)


def test_footprint_contains_point_respects_heading():
    # Along the heading the half-length is 2.503 m, across it 0.94 m.
    assert footprint_contains_point(2.4, 0.0, 0.0, 0.0, 0.0, 2.503, 0.94)
    assert footprint_contains_point(0.0, 0.9, 0.0, 0.0, 0.0, 2.503, 0.94)
    assert not footprint_contains_point(2.7, 0.0, 0.0, 0.0, 0.0, 2.503, 0.94)
    assert not footprint_contains_point(0.0, 1.2, 0.0, 0.0, 0.0, 2.503, 0.94)
    assert footprint_contains_point(
        0.0, 2.4, 0.0, 0.0, math.pi / 2.0, 2.503, 0.94
    )
    assert not footprint_contains_point(
        0.0, 2.7, 0.0, 0.0, math.pi / 2.0, 2.503, 0.94
    )


def test_obstacle_boxes_loaded(obstacles):
    known, unknown = obstacles
    assert len(known) == 27
    assert len(unknown) == 1
    assert unknown[0].object_id == "10663374726344061901"
    assert unknown[0].status == "UNKNOWN_OBSTACLE"


def test_ground_and_body_band_loaded():
    band = load_ground_and_body_band(INVENTORY_DIR)
    assert band["ground_surface_top_z_m"] == pytest.approx(5.801)
    assert band["body_bottom_z_m"] == pytest.approx(5.778508)
    assert band["body_top_z_m"] == pytest.approx(BODY_TOP)
    assert band["effective_body_lower_z_m"] == pytest.approx(5.806)


def test_corridor_geometry_reproduces_inherited_paths(geometry):
    assert len(geometry.paths) == 15
    assert len(geometry.poses) == 1236
    assert geometry.required_region.x_min == pytest.approx(-11.553, abs=1e-3)
    assert geometry.required_region.x_max == pytest.approx(-1.7195, abs=1e-3)
    assert geometry.required_region.y_min == pytest.approx(-15.836, abs=1e-3)
    assert geometry.required_region.y_max == pytest.approx(-7.239, abs=1e-3)
    assert geometry.scan_region.x_min == pytest.approx(-15.6)
    assert geometry.scan_region.contains(
        geometry.required_region.x_min, geometry.required_region.y_min
    )
    assert geometry.scan_region.contains(
        geometry.required_region.x_max, geometry.required_region.y_max
    )
    assert geometry.grid.step_m == pytest.approx(0.2)
    assert geometry.grid.count == 4680


def test_tag_required_corridor_covers_every_pose_footprint(geometry):
    tags, count = tag_required_corridor(geometry)
    assert count == 825
    assert sum(1 for value in tags.values() if value) == 825
    # Every footprint corner of every pose is inside the scan grid.
    for pose in geometry.poses:
        for px, py in geometry.footprint.corners(pose.x, pose.y, pose.yaw_rad):
            assert geometry.scan_region.contains(px, py, margin=0.2)


def test_vertical_column_ground_only_is_clear():
    objects = {"floor": _decal("floor")}
    hits = [_hit(5.800001, "floor"), _hit(5.801, "floor")]
    column = classify_vertical_column(
        hits,
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id=objects,
    )
    assert column.status == CLASS_CLEAR_AT_TESTED_QUERY
    assert column.body_hits == 0
    assert column.ground_hits == 2


def test_vertical_column_ignores_flat_decal_above_floor():
    objects = {"decal": _decal("decal")}
    hits = [_hit(5.816709, "decal"), _hit(9.0, "ceiling")]
    objects["ceiling"] = _solid("ceiling")
    column = classify_vertical_column(
        hits,
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id=objects,
    )
    assert column.status == CLASS_CLEAR_AT_TESTED_QUERY
    assert column.body_hits == 0
    assert column.ground_hits == 1
    assert column.above_hits == 1


def test_vertical_column_body_hit_on_solid_is_known_obstacle():
    objects = {"column": _solid("column")}
    hits = [_hit(5.8, "column"), _hit(6.55, "column"), _hit(9.0, "column")]
    column = classify_vertical_column(
        hits,
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id=objects,
    )
    assert column.status == CLASS_KNOWN_OBSTACLE
    assert column.cause == CAUSE_BODY_HEIGHT_RAY_HIT
    assert column.body_object_ids == ("column",)
    assert column.body_hits == 1
    assert column.above_hits == 1


def test_vertical_column_unattributed_body_hit_is_unknown():
    hits = [_hit(6.5, None, attribution="NONE")]
    column = classify_vertical_column(
        hits,
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id={},
    )
    assert column.status == CLASS_UNKNOWN
    assert column.cause == CAUSE_BODY_HIT_UNATTRIBUTED
    assert column.unattributed_body_hits == 1


def test_vertical_column_origin_inside_and_error_are_unknown():
    hits = [_hit(9.62, "beam")]
    column = classify_vertical_column(
        hits,
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id={"beam": _solid("beam")},
        origin_inside_geometry=True,
    )
    assert column.status == CLASS_UNKNOWN
    assert column.cause == CAUSE_ORIGIN_INSIDE_GEOMETRY
    error_column = classify_vertical_column(
        (),
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id={},
        error="RuntimeError: boom",
    )
    assert error_column.status == CLASS_UNKNOWN
    assert error_column.cause == CAUSE_QUERY_ERROR


def test_vertical_column_no_hits_is_unknown():
    column = classify_vertical_column(
        (),
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id={},
    )
    assert column.status == CLASS_UNKNOWN
    assert column.cause == CAUSE_NO_HITS


def test_finalize_cell_status_keeps_envelope_as_unknown(obstacles):
    known, unknown = obstacles
    column = classify_vertical_column(
        [_hit(5.8, None, attribution="NONE")],
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id={},
    )
    plinth = next(
        item for item in known if item.object_id == "7887934453519981326"
    )
    status, cause, envelope_ids = finalize_cell_status(
        column,
        x=plinth.x_span_m[0] + 0.05,
        y=plinth.y_span_m[0] + 0.05,
        lower_z_m=5.806,
        upper_z_m=BODY_TOP,
        known_obstacles=known,
        unknown_obstacles=unknown,
    )
    assert status == CLASS_UNKNOWN
    assert cause == CAUSE_ENVELOPE_UNCONFIRMED
    assert plinth.object_id in envelope_ids


def test_finalize_cell_status_keeps_known_obstacle():
    column = classify_vertical_column(
        [_hit(6.5, "column")],
        ground_top_m=5.801,
        body_top_m=BODY_TOP,
        objects_by_id={"column": _solid("column")},
    )
    status, cause, envelope_ids = finalize_cell_status(
        column,
        x=0.0,
        y=0.0,
        lower_z_m=5.806,
        upper_z_m=BODY_TOP,
        known_obstacles=(),
        unknown_obstacles=(),
    )
    assert status == CLASS_KNOWN_OBSTACLE
    assert cause == CAUSE_BODY_HEIGHT_RAY_HIT
    assert envelope_ids == ()


def _synthetic_geometry(grid: Grid, envelope: Region = None) -> CorridorGeometry:
    pose = CorridorPose(
        path_id="p", pose_index=0, x=0.0, y=0.0, yaw_rad=0.0, station_m=0.0
    )
    path = CorridorPath(
        path_id="p",
        endpoint_x=0.0,
        endpoint_y=0.0,
        endpoint_yaw_rad=0.0,
        points=((0.0, 0.0),),
        length_m=0.0,
        poses=(pose,),
    )
    return CorridorGeometry(
        paths=(path,),
        poses=(pose,),
        required_region=Region(-2.5, 2.5, -1.0, 1.0),
        scan_region=Region(-2.5, 2.5, -2.0, 2.0),
        grid=grid,
        old_envelope=envelope or Region(-10.0, 10.0, -10.0, 10.0),
        clearance_m=0.2,
        search_buffer_m=1.5,
        sample_step_m=0.1,
        footprint=PARKING_FOOTPRINT,
        west_scan_limit_m=-15.6,
    )


def _cells(
    grid: Grid,
    statuses: dict[int, str],
    required: dict[int, bool] | None = None,
) -> dict[int, CellEvidence]:
    result = {}
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            index = grid.index(ix, iy)
            x, y = grid.center(ix, iy)
            result[index] = CellEvidence(
                cell_index=index,
                ix=ix,
                iy=iy,
                x=x,
                y=y,
                status=statuses.get(index, CLASS_CLEAR_AT_TESTED_QUERY),
                cause=None,
                in_required_corridor=(
                    True if required is None else required[index]
                ),
                in_old_envelope=True,
                body_object_ids=(),
                envelope_object_ids=(),
                above_roof_min_z_m=None,
            )
    return result


def test_classify_pose_clear_and_unknown_cells():
    grid = Grid(x0=-2.0, y0=-2.0, step_m=1.0, nx=5, ny=5)
    geometry = _synthetic_geometry(grid)
    clear_cells = _cells(grid, {})
    pose = geometry.poses[0]
    clear = classify_pose(
        pose,
        cells=clear_cells,
        geometry=geometry,
        known_obstacles=(),
        unknown_obstacles=(),
    )
    assert clear.status == CLASS_CLEAR_AT_TESTED_QUERY
    assert clear.cells_inside_footprint > 0

    unknown_index = grid.index(2, 2)
    unknown_cells = _cells(grid, {unknown_index: CLASS_UNKNOWN})
    unknown = classify_pose(
        pose,
        cells=unknown_cells,
        geometry=geometry,
        known_obstacles=(),
        unknown_obstacles=(),
    )
    assert unknown.status == CLASS_UNKNOWN


def test_classify_pose_known_obstacle_clearance():
    grid = Grid(x0=-2.0, y0=-2.0, step_m=1.0, nx=5, ny=5)
    geometry = _synthetic_geometry(grid)
    cells = _cells(grid, {})
    blocker = ObstacleBox(
        object_id="blocker",
        name="blocker",
        x_span_m=(-0.2, 0.2),
        y_span_m=(-0.2, 0.2),
        z_span_m=(5.8, 6.8),
        status="KNOWN_OBSTACLE",
    )
    evidence = classify_pose(
        geometry.poses[0],
        cells=cells,
        geometry=geometry,
        known_obstacles=(blocker,),
        unknown_obstacles=(),
    )
    assert evidence.status == CLASS_KNOWN_OBSTACLE
    assert evidence.cause == CAUSE_POSE_OBSTACLE_CLEARANCE
    assert evidence.min_known_clearance_m == pytest.approx(0.0)


def test_classify_pose_outside_scan_is_not_tested():
    grid = Grid(x0=-2.0, y0=-2.0, step_m=1.0, nx=5, ny=5)
    geometry = _synthetic_geometry(grid)
    cells = _cells(grid, {})
    far_pose = CorridorPose(
        path_id="p", pose_index=1, x=50.0, y=50.0, yaw_rad=0.0, station_m=1.0
    )
    evidence = classify_pose(
        far_pose,
        cells=cells,
        geometry=geometry,
        known_obstacles=(),
        unknown_obstacles=(),
    )
    assert evidence.status == CLASS_UNKNOWN
    assert evidence.cause == CAUSE_NOT_TESTED


def test_region_status_counts_and_unknown_ranges():
    grid = Grid(x0=0.0, y0=0.0, step_m=1.0, nx=2, ny=2)
    geometry = _synthetic_geometry(grid)
    cells = _cells(
        grid,
        {
            grid.index(0, 0): CLASS_KNOWN_OBSTACLE,
            grid.index(1, 1): CLASS_UNKNOWN,
        },
    )
    counts = region_status_counts(geometry, cells)
    assert counts["cell_count"] == 4
    assert counts[CLASS_KNOWN_OBSTACLE] == 1
    assert counts[CLASS_UNKNOWN] == 1
    assert counts[CLASS_CLEAR_AT_TESTED_QUERY] == 2
    ranges = unknown_ranges(geometry, cells)
    assert len(ranges) == 1
    assert ranges[0]["cell_count"] == 1


def test_coverage_vs_observed_envelope_real_geometry(geometry):
    tags, _ = tag_required_corridor(geometry)
    cells = _cells(geometry.grid, {}, required=tags)
    coverage = coverage_vs_old_envelope(geometry, cells)
    assert coverage["pose_count"] == 1236
    assert coverage["pose_categories"]["FOOTPRINT_FULLY_INSIDE_OLD_ENVELOPE"] == 534
    assert (
        coverage["pose_categories"]["FOOTPRINT_PARTIALLY_OUTSIDE_OLD_ENVELOPE"]
        == 597
    )
    assert coverage["poses_outside_old_envelope_now_fully_inside_scan_region"] == 702
    assert coverage["poses_with_corners_still_outside_scan_region"] == 0
    assert (
        coverage["grid_cells_outside_old_envelope_inside_required_corridor"] == 256
    )
    assert (
        coverage["outside_old_envelope_required_cell_status_counts"][
            CLASS_CLEAR_AT_TESTED_QUERY
        ]
        == 256
    )


def test_summarize_path_evidence_reports_min_clearance_id(geometry):
    pose = geometry.poses[0]
    evidence = PoseEvidence(
        path_id=pose.path_id,
        pose_index=pose.pose_index,
        x=pose.x,
        y=pose.y,
        yaw_deg=pose.yaw_deg,
        status=CLASS_CLEAR_AT_TESTED_QUERY,
        cause=None,
        cells_inside_footprint=20,
        cells_known_obstacle=0,
        cells_unknown=0,
        cells_clear=20,
        min_known_clearance_m=0.527928,
        min_known_obstacle_id="7887934453519981326",
        min_unknown_clearance_m=None,
        min_unknown_obstacle_id=None,
        inside_old_envelope=True,
        crosses_east_visual_boundary=False,
        extended_north_of_edge=False,
    )
    path = geometry.path_by_id(pose.path_id)
    summary = summarize_path_evidence([evidence], [path])
    assert summary["paths"][0]["min_known_obstacle_clearance_m"] == pytest.approx(
        0.527928
    )
    assert summary["paths"][0]["min_known_obstacle_id"] == "7887934453519981326"
    assert summary["totals"]["measured_clear_poses"] == 1
