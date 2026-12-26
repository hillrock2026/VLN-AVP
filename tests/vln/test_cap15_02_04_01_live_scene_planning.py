"""CAP-15-02-04-01: CARLA-free checks for the live scene planning helpers.

The live CARLA run itself is recorded under
``docs/evidence/cap-15-02-04-01``; these tests cover the deterministic
conversion and corridor-audit logic with the real CAP-14-01 live scene model.
No simulator is required.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.live_scene_planning import (
    body_obstacles,
    boundary_traceability,
    cell_status,
    corridor_collision_audit,
    path_constraint_audit,
    sample_segment,
)
from vln.carla.north_strip_entry_geometry import load_north_strip_bay_geometry
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_geometry import SceneGeometryModel
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances

ROOT = Path(__file__).resolve().parents[2]
LIVE_MODEL = (
    ROOT / "docs/evidence/cap-14-01/live-01/graph/live_scene_geometry_model.json"
)
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
KNOWN = "KNOWN_OBSTACLE"
UNKNOWN = "UNKNOWN"


def _require_model() -> None:
    if not LIVE_MODEL.is_file():
        pytest.skip(f"missing live scene model {LIVE_MODEL}")


@pytest.fixture(scope="module")
def live_model() -> SceneGeometryModel:
    _require_model()
    return SceneGeometryModel.from_metadata(
        json.loads(LIVE_MODEL.read_text(encoding="utf-8"))
    )


def _north_bay():
    cells = CellGrid(-30.0, -30.0, 0.4, 1, 1, (CLEAR,))
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(-30.0, 30.0, -30.0, 30.0),
        target_center_xy=(-8.97, -13.025),
        target_heading_rad=math.pi,
        edge_y_m=-13.025,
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
        stripped_north_segment_note="CAP-15-02-04-01 test",
    )
    inputs = SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})
    return load_north_strip_bay_geometry(inputs, task_id="cap15-02-04-01")


def _grid(
    *,
    x_min: float,
    x_max: float,
    y_min: float,
    y_max: float,
    step_m: float = 0.4,
    status: str = CLEAR,
) -> CellGrid:
    nx = int(round((x_max - x_min) / step_m)) + 1
    ny = int(round((y_max - y_min) / step_m)) + 1
    return CellGrid(x_min, y_min, step_m, nx, ny, (status,) * (nx * ny))


def _set_known(grid: CellGrid, predicate) -> CellGrid:
    statuses = list(grid.statuses)
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            x, y = grid.center(ix, iy)
            if predicate(x, y):
                statuses[iy * grid.nx + ix] = KNOWN
    return CellGrid(
        origin_x=grid.origin_x,
        origin_y=grid.origin_y,
        step_m=grid.step_m,
        nx=grid.nx,
        ny=grid.ny,
        statuses=tuple(statuses),
    )


def test_body_obstacles_are_body_height_objects_only(live_model) -> None:
    from vln.carla.scene_geometry import CLASS_SURFACE_MARKING

    bounds = (-16.0, 4.0, -18.0, -8.0)
    obstacles = body_obstacles(
        live_model,
        bounds=bounds,
        source_path=str(LIVE_MODEL),
    )
    assert obstacles
    # The ego actor captured in the same snapshot is not an environment
    # obstacle and must never be passed to the planner as one.
    assert all(":ego:" not in item.object_id for item in obstacles)
    level_id = live_model.dominant_level_id
    objects = {item.geometry_id: item for item in live_model.objects}
    for obstacle in obstacles:
        obj = objects[obstacle.object_id]
        classification = obj.classification_for_level(level_id)
        assert classification is not None
        assert classification.blocks_vehicle_body is True
        z0, z1 = obstacle.z_span_m
        assert z1 > 5.90 and z0 < 7.40
        assert obstacle.status == "KNOWN_OBSTACLE"
        assert obstacle.ray_confirmed is False
        center_x = 0.5 * (obstacle.x_span_m[0] + obstacle.x_span_m[1])
        center_y = 0.5 * (obstacle.y_span_m[0] + obstacle.y_span_m[1])
        assert bounds[0] <= center_x <= bounds[1]
        assert bounds[2] <= center_y <= bounds[3]

    # A real surface marking near the North Strip wheel stop must not be
    # promoted to an obstacle.
    markings = [
        obj
        for obj in live_model.objects
        if obj.classification_for_level(level_id) is not None
        and obj.classification_for_level(level_id).geometry_class
        == CLASS_SURFACE_MARKING
        and obj.world_box is not None
        and abs(obj.world_box.center.x + 13.13) < 0.5
        and abs(obj.world_box.center.y + 12.9) < 0.5
    ]
    assert markings
    marking_ids = {item.geometry_id for item in markings}
    assert marking_ids.isdisjoint(item.object_id for item in obstacles)


def test_measured_boundaries_trace_to_live_objects_and_wheel_stop_conflict(
    live_model,
) -> None:
    bay = _north_bay()
    trace = boundary_traceability(bay, live_model)

    by_edge = {item["edge_id"]: item for item in trace["boundaries"]}
    assert set(by_edge) == {item.edge_id for item in bay.boundary_segments}
    for record in trace["boundaries"]:
        assert record["match_status"] in ("MATCHED", "PARTIAL", "NO_MATCH")
        assert record["sample_count"] >= 1
        if record["live_object_matches"]:
            assert 0.0 < record["live_object_matches"][0]["coverage_fraction"] <= 1.0
            assert record["live_object_matches"][0]["geometry_class"] in (
                record["expected_live_classes"] or ()
            )
    # The back wall is a continuous measured collision surface; the north
    # column/beam line is only partially covered by discrete columns, so it
    # must not be treated as a continuous wall.
    assert by_edge["west"]["match_status"] == "MATCHED"
    assert by_edge["north"]["match_status"] == "PARTIAL"
    assert by_edge["south"]["match_status"] == "PARTIAL"
    assert by_edge["east"]["match_status"] == "MATCHED"

    # The measured North Strip wheel stop is the live object the fresh model
    # classifies as a floor marking. The conflict is preserved, not promoted.
    assert trace["wheel_stops"]
    assert trace["wheel_stops"][0]["match_status"] == "CLASS_MISMATCH"
    nearest = trace["wheel_stops"][0]["live_object_matches"][0]
    assert nearest["center_distance_m"] <= 0.05
    assert nearest["geometry_class"] == "SURFACE_MARKING_CANDIDATE"
    assert nearest["blocks_vehicle_body"] is False


def test_corridor_audit_separates_measured_coverage_from_absence(live_model) -> None:
    bay = _north_bay()
    cells = _grid(x_min=-16.0, x_max=4.0, y_min=-18.0, y_max=-8.0)
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.center_xy[1],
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
        stripped_north_segment_note="corridor audit test",
    )
    inputs = SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})
    audit = corridor_collision_audit(
        bay,
        inputs,
        live_model,
        ego_xy=(-10.0, -9.9),
        staging_xy=(-5.0, -13.0),
        tolerance=bay.tolerances,
    )
    assert audit["measured_boundary_cell_coverage"]
    uncovered = audit["live_body_objects_in_corridor"][
        "not_covered_by_occupancy"
    ]
    assert uncovered
    assert all(item["extent_cells"] >= 1 for item in uncovered)
    assert all(item["known_cells"] == 0 for item in uncovered)

    # Marking the corridor cells KNOWN moves the same objects to "covered":
    # absence of KNOWN cells was the only reason they were reported uncovered.
    known_cells = _grid(
        x_min=-16.0, x_max=4.0, y_min=-18.0, y_max=-8.0, status=KNOWN
    )
    covered_audit = corridor_collision_audit(
        bay,
        SearchInputs(w6=w6, cells=known_cells, corridor_geometry={}, source_hashes={}),
        live_model,
        ego_xy=(-10.0, -9.9),
        staging_xy=(-5.0, -13.0),
        tolerance=bay.tolerances,
    )
    assert not covered_audit["live_body_objects_in_corridor"][
        "not_covered_by_occupancy"
    ]


def test_path_audit_flags_a_measured_surface_missed_by_occupancy() -> None:
    bay = _north_bay()
    cells = _grid(x_min=-17.0, x_max=-10.0, y_min=-16.0, y_max=-10.0)
    w6 = W6Inputs(
        evidence_dir=ROOT,
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.center_xy[1],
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
        stripped_north_segment_note="path audit test",
    )
    inputs = SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})
    plan = SimpleNamespace(
        joint_plan=SimpleNamespace(
            candidates=(
                SimpleNamespace(
                    candidate_id="test-candidate",
                    connector={"path": [[-13.5, -13.0, 0.0]]},
                ),
            )
        )
    )
    # The west measured collision wall is at x=-14.94; the pose at x=-13.5 puts
    # the 5.0 m footprint across it while every cell is CLEAR.
    missed = path_constraint_audit(bay, inputs, plan, tolerance=bay.tolerances)
    assert missed["checked"] is True
    assert missed["miss_count"] > 0
    worst = missed["candidates"][0]["worst_uncovered"]
    assert worst is not None
    assert worst["segment_kind"] == "collision"
    assert worst["clearance_m"] < bay.tolerances.obstacle_clearance_m

    known_cells = _set_known(cells, lambda x, y: True)
    captured = path_constraint_audit(
        bay,
        SearchInputs(w6=w6, cells=known_cells, corridor_geometry={}, source_hashes={}),
        plan,
        tolerance=bay.tolerances,
    )
    assert captured["miss_count"] == 0


def test_unknown_occupancy_is_not_treated_as_clear() -> None:
    grid = _grid(x_min=-2.0, x_max=2.0, y_min=-2.0, y_max=2.0, status=UNKNOWN)
    assert cell_status(grid, 0.0, 0.0) == UNKNOWN
    assert cell_status(grid, 99.0, 99.0) == "OUTSIDE"


def test_sample_segment_covers_both_ends() -> None:
    samples = sample_segment((0.0, 0.0), (1.0, 0.0), step_m=0.25)
    assert samples[0] == (0.0, 0.0)
    assert samples[-1] == (1.0, 0.0)
    assert len(samples) == 5

LIVE_EVIDENCE = (
    ROOT / "docs/evidence/cap-15-02-04-01/run-01/result.json"
)


def test_live_run_evidence_keeps_real_and_control_labels() -> None:
    if not LIVE_EVIDENCE.is_file():
        pytest.skip(f"missing live run evidence {LIVE_EVIDENCE}")
    record = json.loads(LIVE_EVIDENCE.read_text(encoding="utf-8"))

    assert record["read_only_capture"] is True
    assert record["vehicle_control_applied"] is False
    assert record["taichu_called"] is False
    assert record["kernel_session"] is False
    assert record["cleanup"]["leftover_vln_actors"] == 0
    assert record["cleanup"]["spawned_ego_destroyed"] is True
    assert record["world_settings_before"] == record["world_settings_after"]

    # The captured ego is not an environment obstacle.
    assert record["live_known_obstacles"]["ego_excluded"] is True
    assert all(
        ":ego:" not in item["object_id"]
        for item in record["live_known_obstacles"]["objects"]
    )

    # Live geometry without a measured Entry stays BLOCKED.
    for item in record["live_derived_candidates"]:
        assert item["data_class"] == "REAL_CARLA_LIVE_SCENE_SNAPSHOT"
        if "result" not in item:
            continue
        assert item["planning_input_status"] == "BLOCKED"
        assert item["result"]["stage_status"]["production_executable"] is False
        assert item["result"]["joint_plan"] is None

    # The real-grid measured target is honest: unresolved Entry -> BLOCKED.
    north = record["north_strip_live"]
    assert (
        north["data_class"]
        == "REAL_MEASURED_BAY_RECORD_PLUS_REAL_LIVE_OCCUPANCY"
    )
    assert north["result"]["stage_status"]["production_executable"] is False
    assert north["result"]["planning_input"]["status"] == "BLOCKED"

    # The all-clear control is clearly a control, never a real success.
    controls = record["north_strip_clear_control"]
    assert controls
    for entry in controls.values():
        assert entry["data_class"].startswith("CONTROL_")
        assert entry["synthetic_occupancy"] is True
        assert entry["result"]["stage_status"]["production_executable"] is False
    assert any(
        entry["result"]["stage_status"]["candidates_generated"]
        for entry in controls.values()
    )
    without_obstacles = controls["without_live_obstacles"]["result"]
    with_obstacles = controls["with_live_obstacles"]["result"]
    assert (
        without_obstacles["stage_status"]["connector_geometry_feasible_count"]
        > with_obstacles["stage_status"]["connector_geometry_feasible_count"]
    )

    # Traceability preserves the real object classes and the wheel-stop
    # conflict; the back wall is continuous, the beam line is not.
    trace = north["traceability"]
    statuses = {item["edge_id"]: item["match_status"] for item in trace["boundaries"]}
    assert statuses["west"] == "MATCHED"
    assert statuses["north"] == "PARTIAL"
    assert trace["wheel_stops"][0]["match_status"] == "CLASS_MISMATCH"
    assert (
        trace["wheel_stops"][0]["live_object_matches"][0]["geometry_class"]
        == "SURFACE_MARKING_CANDIDATE"
    )

    audit = record["corridor_collision_audit"]
    assert audit["p3_conclusion"]["planner_threshold_change_required"] is False
    assert (
        audit["p3_conclusion"]["live_body_objects_in_corridor_uncovered"] == 0
    )
    west = next(
        item
        for item in audit["measured_boundary_cell_coverage"]
        if item["edge_id"] == "west"
    )
    assert west["cell_status_counts"]["KNOWN_OBSTACLE"] == west["sample_count"]
