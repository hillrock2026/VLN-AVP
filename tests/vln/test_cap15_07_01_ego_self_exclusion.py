"""CAP-15-07-01: gated ego-self exclusion in the connector cell audit.

Offline only. These tests pin the exact semantics of
``SearchConfig.ego_self_exclusion``: UNKNOWN cells covered by the ego's own
current (start) footprint are the vehicle itself and may be dropped from the
connector's unknown set, while KNOWN obstacle cells are never dropped and cells
outside the ego's own body are never treated as clear.
"""

from __future__ import annotations

import math
import types
from pathlib import Path

from vln.carla.north_strip_w6_reassessment import Boundary, W6Inputs
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchConfig,
    SearchInputs,
    evaluate_candidate,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import (
    _cell_audit,
    build_connector_candidates,
    default_connector_families,
    derive_approach_endpoints,
    intersected_cells,
    plan_scene_approach,
    scene_from_search_inputs,
)
from vln.parking.alignment import AlignmentTolerances

START = (-5.1, -9.9, math.radians(-75.0))
FOOTPRINT = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
NX = NY = 300
ORIGIN = -30.0
STEP = 0.2


def _grid(statuses) -> CellGrid:
    return CellGrid(
        origin_x=ORIGIN,
        origin_y=ORIGIN,
        step_m=STEP,
        nx=NX,
        ny=NY,
        statuses=tuple(statuses),
    )


def _inputs(grid: CellGrid) -> SearchInputs:
    x, y, yaw = START
    start = types.SimpleNamespace(
        x=x,
        y=y,
        yaw_rad=yaw,
        to_metadata=lambda: {
            "x": x,
            "y": y,
            "yaw_rad": yaw,
            "start_id": "synthetic-ego",
        },
    )
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=start,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=types.SimpleNamespace(
            min_x=-20.0, max_x=-3.0, min_y=-20.0, max_y=-10.0
        ),
        target_center_xy=(-8.97, -13.025),
        target_heading_rad=math.pi,
        edge_y_m=-11.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            "west_wall", "TEST", (-25.0, -25.0), (-25.0, -5.0), 0.2, True
        ),
        south_line=Boundary(
            "south", "TEST", (-30.0, -29.0), (-5.0, -29.0), 0.0, False
        ),
        east_visual_boundary=Boundary(
            "east", "TEST", (-3.0, -20.0), (-3.0, -10.0), 0.0, False
        ),
        wheel_stop_polygon=(
            (-25.0, -25.0),
            (-25.0, -24.8),
            (-24.8, -24.8),
            (-24.8, -25.0),
        ),
        footprint=FOOTPRINT,
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic ego-self exclusion test",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _start_footprint_cells() -> tuple[set[tuple[int, int]], set[tuple[int, int]]]:
    """Split the cells the start footprint rect touches into inside/sliver."""

    clear_grid = _grid([STATUS_CLEAR] * (NX * NY))
    touched = intersected_cells(_inputs(clear_grid), *START)
    assert touched is not None
    x, y, yaw = START
    inside: set[tuple[int, int]] = set()
    sliver: set[tuple[int, int]] = set()
    for ix, iy, _status in touched:
        cx, cy = clear_grid.center(ix, iy)
        if FOOTPRINT.contains(x, y, yaw, cx, cy):
            inside.add((ix, iy))
        else:
            sliver.add((ix, iy))
    return inside, sliver


def _first_candidate(scene):
    endpoints = derive_approach_endpoints(scene)
    assert endpoints, "synthetic scene must derive at least one endpoint"
    families = default_connector_families(
        scene, endpoints[0], include_short_dubins=True
    )
    candidates, _failures = build_connector_candidates(
        scene, endpoints[0], families
    )
    assert candidates, "synthetic scene must build at least one connector"
    return candidates[0]


def _indices_to_cells(indices, nx: int) -> set[tuple[int, int]]:
    return {(index % nx, index // nx) for index in indices}


def test_ego_self_boundary_unknown_is_dropped_only_when_enabled():
    inside, sliver = _start_footprint_cells()
    assert sliver, "the start footprint must straddle at least one boundary cell"

    statuses = [STATUS_CLEAR] * (NX * NY)
    for ix, iy in sliver:
        statuses[iy * NX + ix] = STATUS_UNKNOWN
    scene = scene_from_search_inputs(
        _inputs(_grid(statuses)), scene_id="synthetic_ego_self"
    )
    candidate = _first_candidate(scene)

    baseline = _cell_audit(scene, candidate, SearchConfig())
    excluded = _cell_audit(scene, candidate, SearchConfig(ego_self_exclusion=True))

    # Baseline: the ego's own boundary cells are UNKNOWN and block the plan.
    assert baseline["ego_self_exclusion_enabled"] is False
    assert baseline["unknown_cell_count"] > 0
    baseline_unknown = _indices_to_cells(baseline["unknown_cell_indices"], NX)
    assert sliver <= baseline_unknown

    # Enabled: exactly the ego footprint cells are known self cells.
    assert excluded["ego_self_exclusion_enabled"] is True
    ego_self = {
        tuple(int(part[1:]) for part in name.split("_"))
        for name in excluded["ego_self_cells"]
    }
    assert sliver <= ego_self
    assert inside <= ego_self
    assert excluded["ego_self_cell_count"] == len(ego_self)
    assert excluded["ego_self_excluded_unknown_pose_count"] >= 1

    # The ego's own boundary UNKNOWN cells are gone; nothing else was touched.
    excluded_unknown = _indices_to_cells(excluded["unknown_cell_indices"], NX)
    assert excluded_unknown & sliver == set()
    assert excluded_unknown & ego_self == set()
    assert excluded["unknown_cell_count"] == 0
    assert baseline["known_obstacle_cell_count"] == 0
    assert excluded["known_obstacle_cell_count"] == 0

    # The evaluator (evaluate_candidate) must apply the same skip so the
    # production ``connector_geometry_ok`` gate flips together with the audit.
    path_candidate = candidate.to_path_candidate()
    eval_baseline = evaluate_candidate(
        scene.inputs, path_candidate, SearchConfig(), store_poses=True
    )
    eval_excluded = evaluate_candidate(
        scene.inputs,
        path_candidate,
        SearchConfig(ego_self_exclusion=True),
        store_poses=True,
    )
    assert eval_baseline.unknown_pose_count > 0
    assert eval_excluded.unknown_pose_count == 0


def test_known_obstacle_inside_start_footprint_is_never_dropped():
    _inside, sliver = _start_footprint_cells()
    assert sliver, "the start footprint must straddle at least one boundary cell"
    known_cell = next(iter(sorted(sliver)))

    statuses = [STATUS_CLEAR] * (NX * NY)
    for ix, iy in sliver:
        statuses[iy * NX + ix] = STATUS_UNKNOWN
    statuses[known_cell[1] * NX + known_cell[0]] = STATUS_KNOWN
    scene = scene_from_search_inputs(
        _inputs(_grid(statuses)), scene_id="synthetic_ego_self_known"
    )
    candidate = _first_candidate(scene)

    baseline = _cell_audit(scene, candidate, SearchConfig())
    excluded = _cell_audit(scene, candidate, SearchConfig(ego_self_exclusion=True))

    known_name = f"x{known_cell[0]}_y{known_cell[1]}"
    # KNOWN is preserved with and without the exclusion, even though the cell is
    # inside the ego's own start footprint.
    assert baseline["known_obstacle_cell_count"] == 1
    assert excluded["known_obstacle_cell_count"] == 1
    assert known_name in baseline["known_obstacle_cells"]
    assert known_name in excluded["known_obstacle_cells"]
    ego_self = set(excluded["ego_self_cells"])
    assert known_name in ego_self
    assert excluded["unknown_cell_count"] == 0


def test_plan_scene_approach_flag_preserves_clean_pending_verdict():
    # With the flag off (default) a clean synthetic scene stays PENDING_DOWNSTREAM
    # and reports no unknowns; enabling the flag must not invent a verdict.
    statuses = [STATUS_CLEAR] * (NX * NY)
    scene = scene_from_search_inputs(
        _inputs(_grid(statuses)), scene_id="synthetic_clean_ego_self"
    )
    plan = plan_scene_approach(
        scene, max_endpoints=1, max_candidates=1, store_poses=True
    )
    assert plan.evaluations
    record = plan.evaluations[0]
    assert record["unknown_cell_count"] == 0
    assert record["known_obstacle_cell_count"] == 0

    plan_flag = plan_scene_approach(
        scene,
        max_endpoints=1,
        max_candidates=1,
        store_poses=True,
        ego_self_exclusion=True,
    )
    record_flag = plan_flag.evaluations[0]
    assert record_flag["unknown_cell_count"] == 0
    assert record_flag["known_obstacle_cell_count"] == 0