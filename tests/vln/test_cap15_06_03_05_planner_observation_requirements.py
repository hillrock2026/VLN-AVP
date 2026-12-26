"""CAP-15-06-03-05: planner UNKNOWN footprint observation requirements.

Pure, offline tests. No CARLA, model or Kernel call.
"""

from __future__ import annotations

import pytest

from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.planner_observation_requirements import (
    CATEGORY_OBSERVABLE_REPROBE,
    CATEGORY_STRUCTURAL_GEOMETRY,
    CATEGORY_UNCLASSIFIED,
    build_planner_observation_requirements,
    classify_unknown_cause,
    focused_region_polygon,
    merge_observation_into_grid,
)
from vln.carla.runtime_occupancy import (
    CellEvidence,
    ObservationView,
    RuntimeOccupancySnapshot,
)

TS_PRIMARY = "2026-01-01T00:00:00+00:00"
TS_OBS = "2026-01-01T00:01:00+00:00"
N = 8


def _grid(statuses, *, origin=0.0, step=1.0, nx=N, ny=N):
    return CellGrid(
        origin_x=origin,
        origin_y=origin,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _evidence(ix, iy, status, cause, *, run_id="run-1", ts=TS_PRIMARY):
    return CellEvidence(
        ix=ix,
        iy=iy,
        status=status,
        capture_status=status,
        cause=cause,
        processed=True,
        in_template=True,
        run_id=run_id,
        evidence_timestamp_utc=ts,
        observation_id="obs-1",
    )


def _snapshot(grid, evidence, *, ts=TS_PRIMARY, run_id="run-1"):
    x0, x1, y0, y1 = grid.coverage_bounds
    view = ObservationView(
        observation_id="obs-1",
        source="test",
        timestamp_utc=ts,
        coverage_bounds_m=(x0, x1, y0, y1),
        cell_count=grid.nx * grid.ny,
    )
    return RuntimeOccupancySnapshot(
        scene_id="scene-test",
        cells=grid,
        views=(view,),
        captured_at_utc=ts,
        source_run_id=run_id,
        cell_evidence=tuple(evidence),
    )


def _plan(cells, *, cause_status=None, outside=0, extra=None):
    connector = {
        "family_id": "DUBINS_LSR_r3.30",
        "path_length_m": 5.412,
        "unknown_pose_count": len(cells),
        "outside_coverage_pose_count": outside,
        "known_obstacle_pose_count": 0,
        "unknown_cell_count": len(cells),
        "unknown_cell_indices": [iy * N + ix for ix, iy in cells],
        "endpoint_footprint_status": "UNKNOWN",
        "pose_count": 57,
        "pose_checks": [
            {
                "index": 0,
                "station_m": 0.0,
                "x_m": 1.0,
                "y_m": 1.0,
                "yaw_deg": -90.0,
                "cell_status": STATUS_UNKNOWN,
                "unknown_cells": ["x%d_y%d" % (ix, iy) for ix, iy in cells],
            }
        ],
    }
    if extra:
        connector.update(extra)
    return {
        "candidates": [
            {
                "candidate_id": "I_staging_LSR",
                "classification": "ALIGNMENT_INCOMPATIBLE",
                "staging_pose": {"endpoint_id": "staging_s0.630_l+0.000"},
                "connector": connector,
            }
        ]
    }


def _unknown_grid(cells, cause_by_cell):
    statuses = [STATUS_CLEAR] * (N * N)
    evidence = []
    for ix, iy in cells:
        statuses[iy * N + ix] = STATUS_UNKNOWN
        evidence.append(_evidence(ix, iy, STATUS_UNKNOWN, cause_by_cell[(ix, iy)]))
    return _grid(statuses), evidence


# --------------------------------------------------------------------------- #
# Cause classification
# --------------------------------------------------------------------------- #


def test_observable_causes_are_classified_observable():
    for cause in (
        "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE",
        "DUPLICATE_PROBE_CONFLICT",
        "QUERY_ORIGIN_INSIDE_GEOMETRY",
        "GROUND_EVIDENCE_INVALID:QUERY_ORIGIN_INSIDE_GEOMETRY",
        "HORIZONTAL_EVIDENCE_UNKNOWN:HORIZONTAL_QUERY_ERROR_OR_ORIGIN_INSIDE_GEOMETRY",
    ):
        info = classify_unknown_cause(cause)
        assert info.category == CATEGORY_OBSERVABLE_REPROBE, cause
        assert info.observable is True


def test_structural_causes_are_not_observable_and_not_camera_cleared():
    for cause in (
        "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED",
        "HORIZONTAL_EVIDENCE_UNKNOWN:CONFIRMED_OBJECT_BBOX_OVERLAPS_CELL_SQUARE",
        "GROUND_EVIDENCE_INVALID:UNATTRIBUTED_GROUND_HIT",
        "BODY_HIT_UNATTRIBUTED_OR_NON_VOLUMETRIC",
    ):
        info = classify_unknown_cause(cause)
        assert info.category == CATEGORY_STRUCTURAL_GEOMETRY, cause
        assert info.observable is False
        assert info.camera_relevant is False


def test_unknown_cause_defaults_to_conservative_classification():
    info = classify_unknown_cause("SOMETHING_NEW")
    assert info.category == CATEGORY_UNCLASSIFIED
    assert info.observable is False
    assert classify_unknown_cause(None).category == CATEGORY_UNCLASSIFIED


# --------------------------------------------------------------------------- #
# Requirement extraction
# --------------------------------------------------------------------------- #


def test_requirements_derived_from_connector_footprint():
    cells = [(2, 2), (2, 3), (3, 3)]
    causes = {cell: "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE" for cell in cells}
    grid, evidence = _unknown_grid(cells, causes)
    snapshot = _snapshot(grid, evidence)
    bundle = build_planner_observation_requirements(_plan(cells), snapshot)

    assert bundle.primary_candidate_id == "I_staging_LSR"
    primary = bundle.primary()
    assert primary is not None
    assert set(primary.unknown_cells) == set(cells)
    assert primary.actionable is True
    assert primary.unknown_pose_count == len(cells)
    assert primary.endpoint_footprint_status == "UNKNOWN"
    # world bounds are the cell-square union (step 1.0)
    assert primary.world_bounds_m == pytest.approx((1.5, 3.5, 1.5, 3.5))
    assert bundle.has_actionable is True
    assert (
        bundle.category_summary.get(CATEGORY_OBSERVABLE_REPROBE, 0) == len(cells)
    )


def test_requirements_fall_back_to_pose_checks_without_indices():
    cells = [(4, 4)]
    causes = {cells[0]: "DUPLICATE_PROBE_CONFLICT"}
    grid, evidence = _unknown_grid(cells, causes)
    snapshot = _snapshot(grid, evidence)
    plan = _plan(cells, extra={"unknown_cell_indices": []})
    bundle = build_planner_observation_requirements(plan, snapshot)
    assert bundle.primary() is not None
    assert bundle.primary().unknown_cells == ((4, 4),)


def test_structural_unknown_is_not_actionable():
    cells = [(1, 1), (1, 2)]
    causes = {
        cell: "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED"
        for cell in cells
    }
    grid, evidence = _unknown_grid(cells, causes)
    bundle = build_planner_observation_requirements(
        _plan(cells), _snapshot(grid, evidence)
    )
    primary = bundle.primary()
    assert primary is not None
    assert primary.actionable is False
    assert bundle.has_actionable is False
    assert "structural_geometry_unknown" in primary.reasons
    assert (
        bundle.category_summary.get(CATEGORY_STRUCTURAL_GEOMETRY, 0) == len(cells)
    )


def test_mixed_structural_cell_dominates_reprobe_cell():
    cells = [(1, 1), (2, 1)]
    causes = {
        (1, 1): "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE",
        (2, 1): "HORIZONTAL_EVIDENCE_UNKNOWN:TARGETED_OBJECT_MESH_UNRESOLVED",
    }
    grid, evidence = _unknown_grid(cells, causes)
    bundle = build_planner_observation_requirements(
        _plan(cells), _snapshot(grid, evidence)
    )
    primary = bundle.primary()
    assert primary is not None
    assert primary.actionable is False
    assert (
        bundle.category_summary.get(CATEGORY_STRUCTURAL_GEOMETRY, 0) == 1
    )
    assert (
        bundle.category_summary.get(CATEGORY_OBSERVABLE_REPROBE, 0) == 1
    )


def test_no_unknown_cells_yields_no_requirements():
    grid = _grid([STATUS_CLEAR] * (N * N))
    bundle = build_planner_observation_requirements(_plan([]), _snapshot(grid, []))
    assert bundle.requirements == ()
    assert bundle.has_actionable is False
    assert "no_planner_candidate_reported_unknown_cells" in bundle.reasons


def test_focused_region_polygon_covers_required_cells():
    cells = [(2, 2), (3, 3)]
    causes = {cell: "DUPLICATE_PROBE_CONFLICT" for cell in cells}
    grid, evidence = _unknown_grid(cells, causes)
    req = build_planner_observation_requirements(
        _plan(cells), _snapshot(grid, evidence)
    ).primary()
    assert req is not None
    polygon = focused_region_polygon(req, margin_m=1.0)
    assert polygon is not None
    xs = [p[0] for p in polygon]
    ys = [p[1] for p in polygon]
    assert min(xs) == pytest.approx(0.5)
    assert max(xs) == pytest.approx(4.5)
    assert min(ys) == pytest.approx(0.5)
    assert max(ys) == pytest.approx(4.5)


# --------------------------------------------------------------------------- #
# Conservative merge (production fusion gate)
# --------------------------------------------------------------------------- #


def _merge_case(old_cell_status, causes):
    primary = _grid([STATUS_UNKNOWN] * (N * N))
    primary = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=1.0,
        nx=N,
        ny=N,
        statuses=tuple(
            old_cell_status if (ix, iy) == (2, 2) else STATUS_CLEAR
            for iy in range(N)
            for ix in range(N)
        ),
    )
    primary_snapshot = _snapshot(primary, [
        _evidence(2, 2, STATUS_UNKNOWN, causes.get((2, 2), "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE"))
    ])
    obs_statuses = [STATUS_UNKNOWN] * (N * N)
    obs_statuses[2 * N + 2] = STATUS_CLEAR
    observation = _grid(obs_statuses)
    observation_snapshot = _snapshot(
        observation,
        [_evidence(2, 2, STATUS_CLEAR, "NO_HITS_ON_TESTED_SEGMENT", run_id="run-2", ts=TS_OBS)],
        ts=TS_OBS,
        run_id="run-2",
    )
    return primary_snapshot, observation_snapshot


def test_clear_observation_merges_unknown_to_clear_and_enables_replan():
    primary_snapshot, observation_snapshot = _merge_case(STATUS_UNKNOWN, {})
    result = merge_observation_into_grid(primary_snapshot, observation_snapshot)
    assert result.stale is False
    assert result.changed is True
    assert result.cells.status(2, 2) == STATUS_CLEAR
    assert result.counts_before[STATUS_UNKNOWN] == 1
    assert result.counts_after[STATUS_CLEAR] >= 1
    assert result.transitions[0]["old_status"] == STATUS_UNKNOWN
    assert result.transitions[0]["new_status"] == STATUS_CLEAR


def test_known_obstacle_is_never_downgraded_by_observation():
    primary_snapshot, observation_snapshot = _merge_case(STATUS_KNOWN, {})
    result = merge_observation_into_grid(primary_snapshot, observation_snapshot)
    assert result.cells.status(2, 2) == STATUS_KNOWN
    assert result.changed is False


def test_stale_observation_is_rejected():
    primary_snapshot, observation_snapshot = _merge_case(STATUS_UNKNOWN, {})
    stale = _snapshot(
        observation_snapshot.cells,
        observation_snapshot.cell_evidence,
        ts=TS_PRIMARY,
        run_id="run-1",
    )
    result = merge_observation_into_grid(primary_snapshot, stale)
    assert result.stale is True
    assert result.changed is False
    assert result.cells.status(2, 2) == STATUS_UNKNOWN
    assert "STALE_OBSERVATION_NOT_NEWER_THAN_PRIMARY" in result.reasons


def test_unknown_observation_does_not_invalidate_evidence():
    primary_snapshot, _ = _merge_case(STATUS_UNKNOWN, {})
    obs_statuses = [STATUS_UNKNOWN] * (N * N)
    observation = _grid(obs_statuses)
    observation_snapshot = _snapshot(
        observation,
        [_evidence(2, 2, STATUS_UNKNOWN, "NO_ECHO", run_id="run-2", ts=TS_OBS)],
        ts=TS_OBS,
        run_id="run-2",
    )
    result = merge_observation_into_grid(primary_snapshot, observation_snapshot)
    assert result.changed is False
    assert result.cells.status(2, 2) == STATUS_UNKNOWN


def test_merge_does_not_mutate_the_primary_snapshot():
    primary_snapshot, observation_snapshot = _merge_case(STATUS_UNKNOWN, {})
    before = tuple(primary_snapshot.cells.statuses)
    merge_observation_into_grid(primary_snapshot, observation_snapshot)
    assert tuple(primary_snapshot.cells.statuses) == before


def test_required_footprint_still_unknown_keeps_fail_closed():
    """If the observation cannot clear the cells, the planner input stays UNKNOWN."""

    primary_snapshot, _ = _merge_case(STATUS_UNKNOWN, {})
    observation = _grid([STATUS_UNKNOWN] * (N * N))
    observation_snapshot = _snapshot(
        observation,
        [_evidence(2, 2, STATUS_UNKNOWN, "NO_ECHO", run_id="run-2", ts=TS_OBS)],
        ts=TS_OBS,
        run_id="run-2",
    )
    result = merge_observation_into_grid(primary_snapshot, observation_snapshot)
    assert result.cells.status(2, 2) == STATUS_UNKNOWN
    assert result.changed is False