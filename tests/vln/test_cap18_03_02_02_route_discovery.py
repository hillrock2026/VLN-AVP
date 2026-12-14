"""CAP-18.03-02-02: target inventory consumption and route eligibility."""

from __future__ import annotations

import json
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_target_discovery import TARGET_INVALID, TARGET_UNKNOWN, TARGET_VALID
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.scene_geometry import load_scene_geometry
from vln.carla.scene_route_discovery import (
    DEFERRED_OCCUPIED,
    DEFERRED_OUTSIDE_COVERAGE,
    DEFERRED_UNKNOWN_OCCUPANCY,
    ELIGIBLE,
    NOT_ELIGIBLE,
    TargetBinding,
    TargetRouteResult,
    load_target_inventory,
    merge_observed_grid,
    preflight_targets,
    search_and_validate_route,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
INVENTORY = (
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-01/targets.json",
    REPO_ROOT / "artifacts/cap-18-03-02-01/clusters/cluster-02/targets.json",
)
MODEL_PATH = REPO_ROOT / "artifacts/cap-18-03-02-01/scene_geometry_model.json"
REAL_RUN = REPO_ROOT / "artifacts/cap-18-03-02-02"


@pytest.fixture(scope="module")
def records():
    if not all(path.is_file() for path in INVENTORY):
        pytest.skip("CAP-18.03-02-01 inventory is absent")
    return load_target_inventory(INVENTORY)


@pytest.fixture(scope="module")
def model():
    if not MODEL_PATH.is_file():
        pytest.skip("CAP-18.03-02-01 scene model is absent")
    return load_scene_geometry(MODEL_PATH)


def occupancy_snapshot(
    scene_id: str,
    status: str,
    *,
    center_xy: tuple[float, float] = (-20.0, -30.0),
):
    step = 0.4
    nx = ny = 24
    origin_x = center_xy[0] - 0.5 * nx * step
    origin_y = center_xy[1] - 0.5 * ny * step
    grid = CellGrid(
        origin_x=origin_x,
        origin_y=origin_y,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(status for _ in range(nx * ny)),
    )
    view = ObservationView(
        observation_id="test-occupancy",
        source="test",
        timestamp_utc="2026-12-08T00:00:00+00:00",
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=nx * ny,
    )
    return RuntimeOccupancySnapshot(
        scene_id=scene_id,
        cells=grid,
        views=(view,),
        captured_at_utc="2026-12-08T00:00:00+00:00",
        source_run_id="test-run",
    )


def test_inventory_consumes_all_targets_and_is_deduped(records):
    assert len(records) == 33
    valid = [item for item in records if item.target_status == TARGET_VALID]
    assert len(valid) == 4
    assert len({item.target_id for item in records}) == len(records)
    assert all(item.source_candidate_id for item in records)


def test_preflight_separates_validity_and_occupancy(records, model):
    scene_id = "test-scene"
    snapshot = occupancy_snapshot(scene_id, STATUS_CLEAR)
    eligibility = preflight_targets(records, model=model, occupancy=snapshot)
    by_id = {item.target_id: item for item in eligibility}
    valid_ids = {
        item.target_id for item in records if item.target_status == TARGET_VALID
    }
    # The synthetic grid only covers a small area; only targets inside it are
    # eligible, the rest stay deferred (never silently promoted).
    for target_id in valid_ids:
        assert target_id in by_id
        assert by_id[target_id].status in (
            ELIGIBLE,
            DEFERRED_OUTSIDE_COVERAGE,
            DEFERRED_UNKNOWN_OCCUPANCY,
        )
    for item in eligibility:
        if item.target_status != TARGET_VALID:
            assert item.status == NOT_ELIGIBLE


def test_preflight_unknown_and_occupied_are_deferred(records, model):
    valid = next(item for item in records if item.target_status == TARGET_VALID)
    only = (valid,)
    center = tuple(valid.geometry["center_xy_m"])
    unknown = preflight_targets(
        only,
        model=model,
        occupancy=occupancy_snapshot("s", STATUS_UNKNOWN, center_xy=center),
    )[0]
    assert unknown.status == DEFERRED_UNKNOWN_OCCUPANCY
    occupied = preflight_targets(
        only,
        model=model,
        occupancy=occupancy_snapshot("s", STATUS_KNOWN, center_xy=center),
    )[0]
    assert occupied.status == DEFERRED_OCCUPIED


def test_preflight_rejects_unknown_target_validity_and_missing_candidate(records, model):
    valid = next(item for item in records if item.target_status == TARGET_VALID)
    unknown_record = replace(valid, target_status=TARGET_UNKNOWN)
    result = preflight_targets(
        (unknown_record,), model=model, occupancy=occupancy_snapshot("s", STATUS_CLEAR)
    )[0]
    assert result.status == NOT_ELIGIBLE
    empty_model = replace(model, candidates=())
    result = preflight_targets(
        (valid,), model=empty_model, occupancy=occupancy_snapshot("s", STATUS_CLEAR)
    )[0]
    assert result.status == NOT_ELIGIBLE
    assert "TARGET_NOT_IN_CURRENT_SCENE" in result.reasons


def test_focused_observation_fuses_unknown_to_clear_conservatively():
    base = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=0.5,
        nx=8,
        ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    focused = CellGrid(
        origin_x=0.0,
        origin_y=0.0,
        step_m=0.5,
        nx=8,
        ny=8,
        statuses=(STATUS_CLEAR,) * 64,
    )
    merged, stat = merge_observed_grid(base, focused)
    assert set(merged.statuses) == {STATUS_CLEAR}
    assert stat["upgraded_unknown_to_clear"] == 64
    obstacle = tuple(
        STATUS_KNOWN if index == 0 else STATUS_CLEAR for index in range(64)
    )
    merged, stat = merge_observed_grid(
        base,
        CellGrid(
            origin_x=0.0,
            origin_y=0.0,
            step_m=0.5,
            nx=8,
            ny=8,
            statuses=obstacle,
        ),
    )
    assert merged.statuses[0] == STATUS_KNOWN
    assert stat["upgraded_unknown_to_obstacle"] == 1


def test_route_infeasibility_does_not_change_target_identity(records):
    record = next(item for item in records if item.target_status == TARGET_VALID)
    binding = TargetBinding(
        target_id=record.target_id,
        candidate_id=record.source_candidate_id,
        status="ENTRY_UNRESOLVED",
        reasons=("no_measured_mouth_boundary",),
    )
    result = search_and_validate_route(
        record=record,
        binding=binding,
        ego=None,
        occupancy=None,
        scene_id="test",
        task_id="test",
    )
    assert isinstance(result, TargetRouteResult)
    assert result.route_feasible is False
    assert result.target_id == record.target_id
    assert record.target_status == TARGET_VALID


def test_real_route_run_artifact_is_read_only():
    summary_path = REAL_RUN / "summary.json"
    if not summary_path.is_file():
        pytest.skip("real route-discovery artifact is absent")
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["task_id"] == "CAP-18.03-02-02"
    assert summary["safety"]["kernel_session"] == "ABSENT_BY_DESIGN"
    assert summary["safety"]["permit"] == "ABSENT_BY_DESIGN"
    assert summary["safety"]["parking_move"] == "NOT_CALLED"
    assert summary["safety"]["apply_control"] is False
    payload = json.loads((REAL_RUN / "route_discovery.json").read_text(encoding="utf-8"))
    assert payload["schema"] == "vln.carla.scene_route_discovery.v1"
    assert payload["summary"]["target_count"] >= 4
    for item in payload["results"]:
        if item["route_feasible"]:
            assert item["validation_ok"] is True
            assert item["assessment"]["route_state"] == "OBSERVED_CLEAR"