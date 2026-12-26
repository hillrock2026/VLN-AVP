"""Focused tests for CAP-13-02-02 scene-derived target geometry.

All scenes are synthetic and offline: measured boundary segments, wheel stops
and a measured occupancy grid. The production Entry planner and the connector
topology planner are exercised where a real verdict is required. No CARLA
connection, model call or vehicle motion is involved.
"""

from __future__ import annotations

import math
import types
from pathlib import Path

import pytest

from vln.carla.connector_topology_planning import (
    TOPOLOGY_DIRECT_ANALYTIC,
    TopologyConfig,
    plan_connector_topology,
)
from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchInputs,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import derive_approach_endpoints
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_CARDINAL_UNSUPPORTED,
    SLOT_ENTRY_NOT_EVALUATED,
    SLOT_ENTRY_DERIVED,
    SLOT_ENTRY_UNRESOLVED,
    SLOT_GEOMETRY_MEASURED,
    SLOT_GEOMETRY_OUTSIDE,
    SLOT_GEOMETRY_UNKNOWN,
    SLOT_GEOMETRY_UNVERIFIED,
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_OUTSIDE,
    SLOT_OCCUPANCY_UNKNOWN,
    SceneBoundary,
    SceneWheelStop,
    build_slot_approach_scene,
    derive_scene_targets,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
)
from vln.parking.alignment import AlignmentTolerances

REPO_ROOT = Path(__file__).resolve().parents[2]
MODULE = REPO_ROOT / "src/vln/carla/scene_target_geometry.py"

_ORIGIN = (-40.0, -40.0)
_STEP = 0.2
_DEFAULT_START = (-8.75, 5.0, -90.0)


def _cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - _ORIGIN[0]) / _STEP)),
        int(round((y - _ORIGIN[1]) / _STEP)),
    )


def _band(x0: float, x1: float, y0: float, y1: float) -> list[tuple[int, int]]:
    return [
        _cell(x0 + i * _STEP, y0 + j * _STEP)
        for i in range(int(round((x1 - x0) / _STEP)) + 1)
        for j in range(int(round((y1 - y0) / _STEP)) + 1)
    ]


def _inputs(
    *,
    known_cells=(),
    unknown_cells=(),
    nx: int = 400,
    ny: int = 400,
    start=_DEFAULT_START,
    target=(-8.75, -12.75),
    heading=-90.0,
):
    statuses = [STATUS_CLEAR] * (nx * ny)
    for ix, iy in known_cells:
        statuses[iy * nx + ix] = STATUS_KNOWN
    for ix, iy in unknown_cells:
        statuses[iy * nx + ix] = STATUS_UNKNOWN
    grid = CellGrid(
        origin_x=_ORIGIN[0],
        origin_y=_ORIGIN[1],
        step_m=_STEP,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )
    start_pose = types.SimpleNamespace(
        x=start[0],
        y=start[1],
        yaw_rad=math.radians(start[2]),
        to_metadata=lambda: {
            "x": start[0],
            "y": start[1],
            "yaw_rad": math.radians(start[2]),
            "start_id": "synthetic",
        },
    )
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=start_pose,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=types.SimpleNamespace(
            min_x=-30.0, max_x=30.0, min_y=-30.0, max_y=30.0
        ),
        target_center_xy=target,
        target_heading_rad=math.radians(heading),
        edge_y_m=-25.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            "west", "TEST", (-35.0, -35.0), (-35.0, 30.0), 0.2, True
        ),
        south_line=Boundary("south", "TEST", (-35.0, -35.0), (30.0, -35.0), 0.0, False),
        east_visual_boundary=Boundary(
            "east", "TEST", (30.0, -30.0), (30.0, 30.0), 0.0, False
        ),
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
        stripped_north_segment_note="synthetic target geometry scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _row_a(*, aisle=True, back=True, back_kind=BOUNDARY_PAINTED):
    """Two stalls south of a horizontal aisle (heading -90 deg)."""

    boundaries = []
    if aisle:
        boundaries.append(
            SceneBoundary("aisle", (-12.0, -10.0), (0.0, -10.0), BOUNDARY_PAINTED, "test")
        )
    if back:
        boundaries.append(
            SceneBoundary("back", (-12.0, -15.5), (0.0, -15.5), back_kind, "test")
        )
    boundaries.extend(
        [
            SceneBoundary("d1", (-10.0, -15.5), (-10.0, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d2", (-7.5, -15.5), (-7.5, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d3", (-5.0, -15.5), (-5.0, -10.0), BOUNDARY_PAINTED, "test"),
        ]
    )
    return boundaries


_WALL_A = _band(-12.0, 0.0, -16.6, -16.0)


def _row_b():
    """Two stalls west of a vertical aisle (heading 0 deg)."""

    return [
        SceneBoundary("aisle_b", (20.0, 0.0), (20.0, 10.0), BOUNDARY_PAINTED, "test"),
        SceneBoundary("back_b", (25.5, 0.0), (25.5, 10.0), BOUNDARY_PAINTED, "test"),
        SceneBoundary("db1", (20.0, 2.0), (25.5, 2.0), BOUNDARY_PAINTED, "test"),
        SceneBoundary("db2", (20.0, 4.5), (25.5, 4.5), BOUNDARY_PAINTED, "test"),
        SceneBoundary("db3", (20.0, 7.0), (25.5, 7.0), BOUNDARY_PAINTED, "test"),
    ]


_WALL_B = _band(26.0, 26.6, 0.0, 10.0)


def _row_c():
    """Two stalls south of a horizontal aisle but entered from the south (heading +90 deg)."""

    return [
        SceneBoundary("aisle_c", (-22.0, 15.0), (-13.0, 15.0), BOUNDARY_PAINTED, "test"),
        SceneBoundary("back_c", (-22.0, 20.5), (-13.0, 20.5), BOUNDARY_PAINTED, "test"),
        SceneBoundary("dc1", (-20.0, 15.0), (-20.0, 20.5), BOUNDARY_PAINTED, "test"),
        SceneBoundary("dc2", (-17.5, 15.0), (-17.5, 20.5), BOUNDARY_PAINTED, "test"),
        SceneBoundary("dc3", (-15.0, 15.0), (-15.0, 20.5), BOUNDARY_PAINTED, "test"),
    ]


_WALL_C = _band(-22.0, -13.0, 21.0, 21.6)


def test_detects_two_slots_from_one_row():
    inventory = derive_scene_targets(
        "row_a", _row_a(), [], _inputs(known_cells=_WALL_A)
    )
    assert inventory.detection["divider_count"] == 3
    assert inventory.detection["geometry_counts"] == {SLOT_GEOMETRY_MEASURED: 2}
    assert [item.slot_id for item in inventory.slots] == [
        "slot_d1__d2",
        "slot_d2__d3",
    ]
    first = inventory.slots[0]
    assert first.center_xy == pytest.approx((-8.75, -12.75))
    assert math.degrees(first.heading_rad) == pytest.approx(-90.0)
    assert first.width_m == pytest.approx(2.5)
    assert first.depth_m == pytest.approx(5.5)
    assert first.occupancy_status == SLOT_OCCUPANCY_CLEAR
    assert first.entry_status == SLOT_ENTRY_DERIVED
    assert first.alignment_target is not None
    assert len(first.approach_endpoints) == 15
    assert first.unresolved == ()
    assert first.evidence["back_boundary_id"] == "back"
    assert first.evidence["mouth_boundary_id"] == "aisle"


def test_row_position_and_orientation_generalise():
    row_b = derive_scene_targets(
        "row_b", _row_b(), [], _inputs(known_cells=_WALL_B)
    )
    row_c = derive_scene_targets(
        "row_c", _row_c(), [], _inputs(known_cells=_WALL_C)
    )
    assert len(row_b.slots) == len(row_c.slots) == 2
    assert math.degrees(row_b.slots[0].heading_rad) == pytest.approx(0.0)
    assert math.degrees(row_c.slots[0].heading_rad) == pytest.approx(90.0)
    assert row_b.slots[0].center_xy == pytest.approx((22.75, 3.25))
    assert row_c.slots[0].center_xy == pytest.approx((-18.75, 17.75))
    for slot in (*row_b.slots, *row_c.slots):
        assert slot.entry_status == SLOT_ENTRY_DERIVED
        assert slot.alignment_target is not None


def test_slot_occupancy_is_preserved_separately_from_geometry():
    occupied_cells = _band(-9.6, -7.9, -13.7, -11.8)
    inventory = derive_scene_targets(
        "occupied",
        _row_a(),
        [],
        _inputs(known_cells=_WALL_A + occupied_cells),
    )
    first = inventory.slot("slot_d1__d2")
    assert first.occupancy_status == SLOT_OCCUPANCY_OCCUPIED
    assert first.geometry_status == SLOT_GEOMETRY_MEASURED
    assert first.entry_status == SLOT_ENTRY_DERIVED
    assert first.clear is False
    assert [item.slot_id for item in inventory.clear_slots] == ["slot_d2__d3"]
    assert inventory.slot("slot_d2__d3").occupancy_status == SLOT_OCCUPANCY_CLEAR

    unknown_inventory = derive_scene_targets(
        "unknown",
        _row_a(),
        [],
        _inputs(known_cells=_WALL_A, unknown_cells=occupied_cells),
    )
    unknown = unknown_inventory.slot("slot_d1__d2")
    assert unknown.occupancy_status == SLOT_OCCUPANCY_UNKNOWN
    assert unknown.geometry_status == SLOT_GEOMETRY_MEASURED
    assert unknown_inventory.slot("slot_d1__d2") in unknown_inventory.unknown_slots
    assert unknown.clear is False


def test_ambiguous_entry_side_is_reported_not_filled_in():
    dividers_only = [
        item for item in _row_a(aisle=False, back=False) if item.edge_id.startswith("d")
    ]
    inventory = derive_scene_targets("ambiguous", dividers_only, [], _inputs())
    assert inventory.slots == ()
    reasons = {
        item["reason"] for item in inventory.detection["rejected_pairs"]
    }
    assert "entry_side_ambiguous" in reasons
    assert inventory.to_metadata()["detection"]["rejected_pair_counts"][
        "entry_side_ambiguous"
    ] >= 1


def test_missing_mouth_boundary_keeps_entry_unresolved():
    inventory = derive_scene_targets(
        "no_mouth", _row_a(aisle=False), [], _inputs(known_cells=_WALL_A)
    )
    first = inventory.slot("slot_d1__d2")
    assert first.geometry_status == SLOT_GEOMETRY_UNVERIFIED
    assert first.production_geometry is False
    assert first.entry_status == SLOT_ENTRY_UNRESOLVED
    assert first.alignment_target is None
    assert "no_measured_mouth_boundary" in first.unresolved
    with pytest.raises(ValueError):
        build_slot_approach_scene(inventory, "slot_d1__d2")


def test_missing_back_boundary_is_unknown_not_estimated():
    inventory = derive_scene_targets(
        "no_back", _row_a(back=False), [], _inputs(known_cells=_WALL_A)
    )
    first = inventory.slot("slot_d1__d2")
    assert first.geometry_status == SLOT_GEOMETRY_UNKNOWN
    assert first.occupancy_status == SLOT_OCCUPANCY_CLEAR
    assert first.entry_status == SLOT_ENTRY_NOT_EVALUATED
    assert first.bay is None
    assert first.alignment_target is None
    assert first.evidence["back_boundary_id"] is None
    assert first.evidence["back_side"]["known_pose_count"] > 0
    assert "no_measured_back_boundary" in first.unresolved


def test_unverified_boundary_is_never_production_geometry():
    inventory = derive_scene_targets(
        "unverified",
        _row_a(back_kind=BOUNDARY_VISUAL_UNVERIFIED),
        [],
        _inputs(known_cells=_WALL_A),
    )
    first = inventory.slot("slot_d1__d2")
    assert first.geometry_status == SLOT_GEOMETRY_UNVERIFIED
    assert first.production_geometry is False
    assert first.bay is not None and first.bay.verified_boundary is False
    assert first.entry_status == SLOT_ENTRY_DERIVED
    assert first.entry_candidate is not None
    assert first.entry_candidate.geometry_status != "production_route"


def test_outside_coverage_is_reported_as_outside():
    stops = [
        SceneWheelStop("ws1", (-8.75, -15.5), (-9.75, -15.5), (-7.75, -15.5)),
        SceneWheelStop("ws2", (-6.25, -15.5), (-7.25, -15.5), (-5.25, -15.5)),
    ]
    inventory = derive_scene_targets(
        "outside",
        _row_a(),
        stops,
        _inputs(known_cells=_WALL_A, nx=120),
    )
    first = inventory.slot("slot_d1__d2")
    assert first.geometry_status == SLOT_GEOMETRY_OUTSIDE
    assert first.occupancy_status == SLOT_OCCUPANCY_OUTSIDE
    assert first.entry_status == SLOT_ENTRY_NOT_EVALUATED
    assert first.bay is None
    assert first.alignment_target is None


def _rotate(
    point: tuple[float, float],
    center: tuple[float, float],
    degrees: float,
) -> tuple[float, float]:
    angle = math.radians(degrees)
    dx, dy = point[0] - center[0], point[1] - center[1]
    return (
        center[0] + dx * math.cos(angle) - dy * math.sin(angle),
        center[1] + dx * math.sin(angle) + dy * math.cos(angle),
    )


def test_non_cardinal_row_is_detected_but_entry_is_unsupported():
    center = (-8.75, -12.75)
    rotated = [
        SceneBoundary(
            item.edge_id,
            _rotate(item.start, center, 30.0),
            _rotate(item.end, center, 30.0),
            item.kind,
            item.source,
        )
        for item in _row_a()
    ]
    stop_center = _rotate((-8.75, -15.5), center, 30.0)
    stop_axis = _rotate((-8.75 + 1.0, -15.5), center, 30.0)
    stop = SceneWheelStop(
        "ws1",
        stop_center,
        stop_center,
        stop_axis,
    )
    inventory = derive_scene_targets(
        "rotated", rotated, [stop], _inputs()
    )
    first = inventory.slot("slot_d1__d2")
    assert first.geometry_status == SLOT_GEOMETRY_MEASURED
    assert first.width_m == pytest.approx(2.5, abs=1e-6)
    assert first.depth_m == pytest.approx(5.5, abs=1e-6)
    assert math.degrees(first.heading_rad) == pytest.approx(-60.0, abs=1e-6)
    assert first.entry_status == SLOT_ENTRY_CARDINAL_UNSUPPORTED
    assert first.alignment_target is None
    assert first.bay is None
    assert "non_cardinal_heading_entry_model_unsupported" in first.unresolved
    with pytest.raises(ValueError):
        build_slot_approach_scene(inventory, "slot_d1__d2")


def test_derived_slot_feeds_the_connector_topology_planner():
    inventory = derive_scene_targets(
        "feed", _row_a(), [], _inputs(known_cells=_WALL_A)
    )
    scene = build_slot_approach_scene(inventory, "slot_d1__d2")
    assert scene.mode == "staging_entry"
    assert len(derive_approach_endpoints(scene)) == 15
    assert scene.inputs.w6.target_center_xy == pytest.approx((-8.75, -7.1))
    assert math.degrees(scene.inputs.w6.target_heading_rad) == pytest.approx(-90.0)

    plan = plan_connector_topology(
        scene,
        config=TopologyConfig(
            max_candidates=6,
            max_candidates_per_endpoint=6,
            max_endpoints=1,
            topologies=(TOPOLOGY_DIRECT_ANALYTIC,),
        ),
    )
    assert plan.classification_counts == {"FEASIBLE": 6}
    assert len(plan.executable_candidate_ids) == 6
    assert plan.best_executable_candidate_id in plan.executable_candidate_ids
    for result in plan.candidates:
        assert result.geometry["status"] == "CLEAR"
        assert result.kinematics["status"] == "FORWARD_ONLY_VALID"
        assert result.evaluation is not None


def test_detection_is_deterministic():
    first = derive_scene_targets(
        "same", _row_a(), [], _inputs(known_cells=_WALL_A)
    )
    second = derive_scene_targets(
        "same", _row_a(), [], _inputs(known_cells=_WALL_A)
    )
    assert first.to_metadata() == second.to_metadata()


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