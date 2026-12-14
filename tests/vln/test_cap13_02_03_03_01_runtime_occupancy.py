"""CAP-13-02-03-03-01: runtime occupancy evidence in the planning loop.

The runtime snapshot uses the production capture vocabulary and the production
merge rule; the scene pipeline re-derives the inventory/facts from it and the
composer re-plans. No CARLA, model or Kernel call is involved.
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
    SearchInputs,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.runtime_occupancy import (
    ObservationView,
    merge_cell_grids,
    snapshot_from_capture_cells,
    snapshot_from_capture_result,
    snapshot_from_cell_grid,
)
from vln.carla.scene_target_geometry import (
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_UNKNOWN,
    SceneBoundary,
)
from vln.carla.target_entry_geometry import BOUNDARY_PAINTED
from vln.parking.alignment import AlignmentTolerances
from vln.skills.builtin import build_default_registry
from vln.skills.composer import (
    CompositionStatus,
    ParkingTaskSpec,
)
from vln.carla.connector_topology_planning import (
    TOPOLOGY_DIRECT_ANALYTIC,
    TopologyConfig,
    plan_connector_topology,
)
from vln.skills.production_stages import (
    MeasuredTargetEvidence,
    RuntimeObservationEvidence,
    build_production_registry,
    plan_scene_skill_graph,
)
from vln.skills.scene_pipeline import (
    SceneEvidence,
    compose_scene_graph,
    derive_scene_target_bundle,
)
from vln.skills.validator import SkillGraphValidator

_ORIGIN = (-20.0, -24.0)
_STEP = 0.2
_NX = 160
_NY = 161
_TASK = ParkingTaskSpec(
    task_id="cap13-02-03-03-01",
    target_id="slot_d1__d2",
    slot_node_id="slot_d1__d2_slot",
)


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


def _grid(
    *,
    known=(),
    unknown=(),
    origin=_ORIGIN,
    step=_STEP,
    nx=_NX,
    ny=_NY,
) -> CellGrid:
    statuses = [STATUS_CLEAR] * (nx * ny)
    for ix, iy in known:
        statuses[iy * nx + ix] = STATUS_KNOWN
    for ix, iy in unknown:
        statuses[iy * nx + ix] = STATUS_UNKNOWN
    return CellGrid(
        origin_x=origin[0],
        origin_y=origin[1],
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _view(
    observation_id="obs-1",
    *,
    timestamp="2026-11-18T10:00:00+00:00",
    source="vln.carla.north_w6_required_region_capture",
    coverage=None,
    cells=0,
    viewpoint=(0.0, 0.0),
    yaw=0.0,
):
    return ObservationView(
        observation_id=observation_id,
        source=source,
        timestamp_utc=timestamp,
        coverage_bounds_m=coverage or (-20.0, 12.0, -24.0, 8.2),
        cell_count=cells,
        viewpoint_xy_m=viewpoint,
        viewpoint_yaw_deg=yaw,
    )


def _snapshot(grid: CellGrid, *, scene_id="runtime-scene", view=None):
    return snapshot_from_cell_grid(
        grid,
        scene_id=scene_id,
        view=view or _view(cells=grid.nx * grid.ny),
        source_run_id="run-runtime-01",
        captured_at_utc="2026-11-18T10:00:00+00:00",
    )


def _wall_known() -> list[tuple[int, int]]:
    return _band(-12.0, 0.0, -16.6, -16.0)


def _base_inputs(grid: CellGrid) -> SearchInputs:
    start = types.SimpleNamespace(
        x=-8.75,
        y=5.0,
        yaw_rad=math.radians(-90.0),
        to_metadata=lambda: {
            "x": -8.75,
            "y": 5.0,
            "yaw_rad": math.radians(-90.0),
            "start_id": "synthetic",
        },
    )
    w6 = W6Inputs(
        evidence_dir=Path("."),
        start=start,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=types.SimpleNamespace(
            min_x=-20.0, max_x=12.0, min_y=-24.0, max_y=8.0
        ),
        target_center_xy=(-8.75, -12.75),
        target_heading_rad=math.radians(-90.0),
        edge_y_m=-25.0,
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=Boundary(
            "west", "TEST", (-19.0, -23.0), (-19.0, 7.0), 0.2, True
        ),
        south_line=Boundary("south", "TEST", (-19.0, -23.0), (11.0, -23.0), 0.0, False),
        east_visual_boundary=Boundary(
            "east", "TEST", (11.0, -23.0), (11.0, 7.0), 0.0, False
        ),
        wheel_stop_polygon=(
            (-19.0, -23.0),
            (-19.0, -22.8),
            (-18.8, -22.8),
            (-18.8, -23.0),
        ),
        footprint=Footprint(half_length=2.503, half_width=0.94, front_margin=0.3),
        tolerances=AlignmentTolerances(),
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note="synthetic runtime scene",
    )
    return SearchInputs(w6=w6, cells=grid, corridor_geometry={}, source_hashes={})


def _row_evidence() -> SceneEvidence:
    return SceneEvidence(
        boundaries=(
            SceneBoundary("aisle", (-12.0, -10.0), (0.0, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("back", (-12.0, -15.5), (0.0, -15.5), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d1", (-10.0, -15.5), (-10.0, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d2", (-7.5, -15.5), (-7.5, -10.0), BOUNDARY_PAINTED, "test"),
            SceneBoundary("d3", (-5.0, -15.5), (-5.0, -10.0), BOUNDARY_PAINTED, "test"),
        ),
        source="synthetic_measured_row",
    )


# ----------------------------------------------------------------------
# Snapshot construction and merge semantics
# ----------------------------------------------------------------------


def test_capture_cells_map_to_planning_statuses_and_keep_provenance():
    template = _grid(origin=(0.0, 0.0), nx=5, ny=5)
    records = [
        {"ix": 1, "iy": 1, "final_status": "KNOWN_CLEAR_AT_TESTED_QUERY", "processed": True},
        {"ix": 2, "iy": 1, "final_status": "KNOWN_OBSTACLE", "processed": True},
        {"ix": 3, "iy": 1, "final_status": "ABOVE_VEHICLE_STRUCTURE_HIT", "processed": True},
        {"ix": 4, "iy": 1, "final_status": "KNOWN_CLEAR_AT_TESTED_QUERY", "processed": False},
    ]
    snapshot = snapshot_from_capture_cells(
        records,
        scene_id="capture-test",
        template=template,
        view=_view(
            cells=len(records),
            viewpoint=(-3.0, 2.0),
            yaw=-90.0,
            timestamp="2026-11-18T11:00:00+00:00",
        ),
        source_run_id="capture-run-7",
        captured_at_utc="2026-11-18T11:00:00+00:00",
    )
    assert snapshot.cells.status(1, 1) == STATUS_CLEAR
    assert snapshot.cells.status(2, 1) == STATUS_KNOWN
    assert snapshot.cells.status(3, 1) == STATUS_UNKNOWN  # above-vehicle hit
    assert snapshot.cells.status(4, 1) == STATUS_UNKNOWN  # not processed
    counts = snapshot.counts()
    assert counts[STATUS_CLEAR] == 1
    assert counts[STATUS_KNOWN] == 1
    assert counts[STATUS_UNKNOWN] == 23
    view = snapshot.views[0]
    assert view.source == "vln.carla.north_w6_required_region_capture"
    assert view.timestamp_utc == "2026-11-18T11:00:00+00:00"
    assert view.viewpoint_xy_m == (-3.0, 2.0)
    assert view.viewpoint_yaw_deg == -90.0
    assert snapshot.source_run_id == "capture-run-7"


def test_unobserved_cells_are_unknown_never_clear():
    template = _grid(origin=(0.0, 0.0), nx=10, ny=6)
    snapshot = snapshot_from_capture_cells(
        [{"ix": 0, "iy": 0, "final_status": "KNOWN_CLEAR_AT_TESTED_QUERY", "processed": True}],
        scene_id="partial",
        template=template,
        view=_view(cells=1),
        source_run_id="partial-run",
        captured_at_utc="2026-11-18T11:00:00+00:00",
    )
    counts = snapshot.counts()
    assert counts[STATUS_CLEAR] == 1
    assert counts[STATUS_UNKNOWN] == template.nx * template.ny - 1


def test_merge_uses_the_production_conflict_rule():
    baseline = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=0.2,
        nx=3,
        ny=1,
        statuses=(STATUS_CLEAR, STATUS_KNOWN, STATUS_UNKNOWN),
    )
    observed = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=0.2,
        nx=3,
        ny=1,
        statuses=(STATUS_KNOWN, STATUS_CLEAR, STATUS_CLEAR),
    )
    merged, notes = merge_cell_grids(baseline, observed)
    assert merged.statuses == (STATUS_UNKNOWN, STATUS_KNOWN, STATUS_CLEAR)
    assert any("OLD_CLEAR_VS_NEW_OBSTACLE_CONFLICT" in note for note in notes)
    assert any("KNOWN_OBSTACLE_NOT_DOWNGRADED_TO_CLEAR" in note for note in notes)


# ----------------------------------------------------------------------
# Runtime facts and re-planning
# ----------------------------------------------------------------------


def _startup_bundle():
    return derive_scene_target_bundle(
        "runtime-scene",
        _row_evidence(),
        _base_inputs(_grid(known=_wall_known())),
        target_identity_verified=True,
    )


def _runtime_bundle_with_unknown_band():
    baseline = _grid(known=_wall_known())
    observed = _grid(known=_wall_known() + _band(-19.0, 11.0, 0.5, 0.9))
    merged, notes = merge_cell_grids(baseline, observed)
    assert any("OLD_CLEAR_VS_NEW_OBSTACLE_CONFLICT" in note for note in notes)
    snapshot = _snapshot(merged, view=_view(cells=_NX * _NY))
    evidence = RuntimeObservationEvidence(
        base=_row_evidence(),
        snapshot=snapshot,
        base_search_inputs=_base_inputs(baseline),
    )
    return derive_scene_target_bundle(
        "runtime-scene", evidence, target_identity_verified=True
    )


def test_runtime_evidence_updates_facts_and_connector_selection():
    registry = build_default_registry()
    startup = _startup_bundle()
    runtime = _runtime_bundle_with_unknown_band()

    assert startup.facts.unknown_cell_count == 0
    assert startup.facts.connector_required() is False
    assert runtime.facts.unknown_cell_count > 0
    assert runtime.facts.connector_required() is True
    assert runtime.facts.occupancy_grid_available is True
    assert runtime.slot is not None
    assert runtime.slot.occupancy_status == SLOT_OCCUPANCY_CLEAR
    assert runtime.runtime_observation is not None
    assert runtime.runtime_observation["source_run_id"] == "run-runtime-01"
    assert runtime.session_context()["scene"]["runtime_observation"] is (
        runtime.runtime_observation
    )
    assert runtime.runtime_observation["views"][0]["timestamp_utc"] == (
        "2026-11-18T10:00:00+00:00"
    )

    startup_graph = compose_scene_graph(startup, registry, task=_TASK).composition
    runtime_graph = compose_scene_graph(runtime, registry, task=_TASK).composition
    assert "plan_connector" not in startup_graph.selected_skills
    assert runtime_graph.selected_skills["plan_connector"] == "vln.connector.topology"
    assert (
        startup_graph.graph.structure_fingerprint()
        != runtime_graph.graph.structure_fingerprint()
    )


def test_updated_scene_changes_the_connector_plan_result():
    runtime = _runtime_bundle_with_unknown_band()
    assert runtime.approach_scene is not None
    plan = plan_connector_topology(
        runtime.approach_scene,
        config=TopologyConfig(
            max_candidates=6,
            max_candidates_per_endpoint=6,
            max_endpoints=1,
            topologies=(TOPOLOGY_DIRECT_ANALYTIC,),
        ),
    )
    assert plan.executable_candidate_ids == ()
    assert any(
        result.geometry["status"] != "CLEAR" for result in plan.candidates
    )
    assert any(
        result.geometry["unknown_cell_count"] > 0 for result in plan.candidates
    )


def _slot_state_bundle(*, known=(), unknown=()):
    grid = _grid(known=_wall_known() + list(known), unknown=unknown)
    snapshot = _snapshot(grid)
    evidence = RuntimeObservationEvidence(
        base=_row_evidence(),
        snapshot=snapshot,
        base_search_inputs=_base_inputs(_grid(known=_wall_known())),
    )
    return derive_scene_target_bundle(
        "runtime-scene", evidence, target_identity_verified=True
    )


def test_slot_states_clear_occupied_unknown():
    clear_bundle = _slot_state_bundle()
    assert clear_bundle.inventory.slot("slot_d1__d2").occupancy_status == (
        SLOT_OCCUPANCY_CLEAR
    )

    occupied_bundle = _slot_state_bundle(known=_band(-9.6, -7.9, -13.7, -11.8))
    assert occupied_bundle.inventory.slot("slot_d1__d2").occupancy_status == (
        SLOT_OCCUPANCY_OCCUPIED
    )
    assert (
        occupied_bundle.inventory.slot("slot_d2__d3").occupancy_status
        == SLOT_OCCUPANCY_CLEAR
    )
    assert occupied_bundle.slot is not None
    assert occupied_bundle.slot.slot_id == "slot_d2__d3"

    unknown_bundle = _slot_state_bundle(unknown=_band(-9.6, -7.9, -13.7, -11.8))
    assert unknown_bundle.inventory.slot("slot_d1__d2").occupancy_status == (
        SLOT_OCCUPANCY_UNKNOWN
    )
    assert unknown_bundle.inventory.slot("slot_d1__d2") in (
        unknown_bundle.inventory.unknown_slots
    )


def test_all_slots_occupied_holds_the_graph_pending():
    registry = build_default_registry()
    bundle = _slot_state_bundle(
        known=_band(-9.6, -7.9, -13.7, -11.8) + _band(-7.1, -5.4, -13.7, -11.8)
    )
    assert bundle.slot is None
    composition = compose_scene_graph(bundle, registry, task=_TASK).composition
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "reobserve_scene" in composition.selected_skills
    assert "plan_connector" not in composition.selected_skills


# ----------------------------------------------------------------------
# Identity conflict and stale plans
# ----------------------------------------------------------------------


def test_bound_identity_conflict_never_reuses_the_old_plan():
    from vln.carla.alignment_scene import bay03_alignment_target

    registry = build_production_registry()
    snapshot = _snapshot(_grid())
    result = plan_scene_skill_graph(
        "identity-conflict",
        RuntimeObservationEvidence(
            base=MeasuredTargetEvidence(
                target=bay03_alignment_target(task_id="conflict"),
                obstacle_count=0,
                occupancy_grid_available=True,
            ),
            snapshot=snapshot,
            base_search_inputs=_base_inputs(_grid()),
            bound_bay_id="bay11",
            bound_slot_node_id="bay11_slot",
        ),
        None,
        registry,
        task=ParkingTaskSpec(
            task_id="conflict", target_id="bay11", slot_node_id="bay11_slot"
        ),
        constraints=None,
        target_identity_verified=True,
        extra_facts={"carla_session": "SATISFIED"},
    )
    bundle = result.bundle
    composition = result.composition
    assert bundle.slot is None
    assert bundle.approach_scene is None
    assert bundle.facts.geometry_complete is False
    assert bundle.facts.entry_direction_ambiguous is True
    assert bundle.runtime_observation["conflict"] == "bound_bay_id_mismatch"
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "reobserve_scene" in composition.selected_skills
    assert "plan_connector" not in composition.selected_skills
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
    ).validate(composition.graph)
    assert not validation.ok or not validation.execution_ready


def test_bound_slot_missing_from_inventory_is_a_conflict():
    snapshot = _snapshot(_grid(known=_wall_known()))
    evidence = RuntimeObservationEvidence(
        base=_row_evidence(),
        snapshot=snapshot,
        base_search_inputs=_base_inputs(_grid(known=_wall_known())),
        bound_slot_node_id="missing_slot",
    )
    bundle = derive_scene_target_bundle(
        "missing-bound",
        evidence,
        preferred_slot_id="missing_slot",
        target_identity_verified=True,
    )
    assert bundle.slot is None
    assert bundle.runtime_observation["conflict"] == "bound_target_not_in_inventory"
    assert bundle.facts.entry_direction_ambiguous is True


def test_measured_target_runtime_occupancy_updates_facts_without_a_connector_scene():
    from vln.carla.alignment_scene import bay03_alignment_target

    grid = _grid(unknown=_band(-10.5, -9.0, -21.5, -20.5))
    snapshot = _snapshot(grid)
    bundle = derive_scene_target_bundle(
        "measured-runtime",
        RuntimeObservationEvidence(
            base=MeasuredTargetEvidence(
                target=bay03_alignment_target(task_id="measured-runtime"),
                obstacle_count=1,
                occupancy_grid_available=False,
            ),
            snapshot=snapshot,
            base_search_inputs=_base_inputs(grid),
            bound_bay_id="bay03",
            bound_slot_node_id="park_slot",
        ),
        target_identity_verified=True,
    )
    assert bundle.slot is not None
    assert bundle.slot.occupancy_status == SLOT_OCCUPANCY_UNKNOWN
    assert bundle.facts.occupancy_grid_available is True
    assert bundle.facts.unknown_cell_count > 0
    assert bundle.facts.connector_required() is True
    assert bundle.facts.facts["connector_scene_available"] == "UNSATISFIED"
    assert bundle.approach_scene is None

    composition = compose_scene_graph(
        bundle, build_default_registry(), task=_TASK
    ).composition
    assert composition.status == CompositionStatus.PENDING_EVIDENCE
    assert "connector_required_unavailable" in composition.evidence_gaps
    assert "plan_connector" not in composition.selected_skills

def test_capture_result_adapter_reads_production_fields():
    template = _grid(origin=(0.0, 0.0), nx=4, ny=4)
    result = types.SimpleNamespace(
        run_id="cap-run-42",
        timestamp_utc="2026-11-18T12:00:00+00:00",
        runtime={"capture_region_m": [0.1, 0.9, 0.1, 0.9]},
        cells=(
            {
                "ix": 0,
                "iy": 0,
                "final_status": "KNOWN_OBSTACLE",
                "processed": True,
            },
            {
                "ix": 1,
                "iy": 0,
                "final_status": "KNOWN_CLEAR_AT_TESTED_QUERY",
                "processed": True,
            },
        ),
    )
    snapshot = snapshot_from_capture_result(
        result, scene_id="capture-result", template=template
    )
    assert snapshot.source_run_id == "cap-run-42"
    assert snapshot.captured_at_utc == "2026-11-18T12:00:00+00:00"
    assert snapshot.cells.status(0, 0) == STATUS_KNOWN
    assert snapshot.cells.status(1, 0) == STATUS_CLEAR
    view = snapshot.views[0]
    assert view.source == "vln.carla.north_w6_required_region_capture"
    assert view.cell_count == 2
    assert view.coverage_bounds_m == (0.1, 0.9, 0.1, 0.9)
