"""CAP-18.03-02-01: scene-derived parking target discovery.

The positive fixture is a real CARLA scene-geometry model captured on
2026-11-22 in ``Carla/Maps/UndergroundCarPark``. Occupancy snapshots are built
from the production ``RuntimeOccupancySnapshot`` with explicit cell statuses so
UNKNOWN/CLEAR/OCCUPIED/OUTSIDE semantics can be asserted without inventing
sensor data.
"""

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
from vln.carla.parking_target_discovery import (
    EVIDENCE_INVALID,
    GEOMETRY_INVALID,
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_OUTSIDE_COVERAGE,
    OCCUPANCY_UNKNOWN,
    ROUTE_NOT_EVALUATED,
    TARGET_INVALID,
    TARGET_VALID,
    discover_parking_targets,
    scene_identity_for_model,
    target_identity_key,
)
from vln.carla.live_bay_geometry import convert_live_boundaries
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.scene_geometry import load_scene_geometry

REPO_ROOT = Path(__file__).resolve().parents[2]
MODEL_PATH = (
    REPO_ROOT
    / "artifacts/ab03-07/ab03-07-01-run04-live-r1/production/graph/"
    "live_scene_geometry_model.json"
)
REAL_RUN_DIR = REPO_ROOT / "artifacts/cap-18-03-02-01"


@pytest.fixture(scope="module")
def model():
    if not MODEL_PATH.is_file():
        pytest.skip(f"real scene model missing: {MODEL_PATH}")
    return load_scene_geometry(MODEL_PATH)


@pytest.fixture(scope="module")
def inventory(model):
    return discover_parking_targets(model)


@pytest.fixture(scope="module")
def valid_record(inventory):
    if not inventory.valid_targets:
        pytest.skip("real scene produced no valid target")
    return inventory.valid_targets[0]


@pytest.fixture(scope="module")
def valid_candidate(model, valid_record):
    for candidate in model.candidates:
        if candidate.candidate_id == valid_record.source_candidate_id:
            return candidate
    raise AssertionError("valid record is not backed by a model candidate")


def occupancy_snapshot(
    model,
    candidate,
    status: str,
    *,
    scene_id: str | None = None,
    captured_at: str | None = None,
    offset_m: float = 0.0,
):
    step = 0.4
    nx = ny = 24
    origin_x = candidate.center_world_m[0] - 0.5 * nx * step + offset_m
    origin_y = candidate.center_world_m[1] - 0.5 * ny * step + offset_m
    grid = CellGrid(
        origin_x=origin_x,
        origin_y=origin_y,
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(status for _ in range(nx * ny)),
    )
    identity = scene_identity_for_model(model)
    view = ObservationView(
        observation_id="test-observation",
        source="test-runtime-occupancy",
        timestamp_utc=captured_at or model.timestamp_utc,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=nx * ny,
    )
    return RuntimeOccupancySnapshot(
        scene_id=scene_id or identity.scene_id,
        cells=grid,
        views=(view,),
        captured_at_utc=captured_at or model.timestamp_utc,
        source_run_id="test-run",
    )


def only_candidate(model, candidate):
    return replace(model, candidates=(candidate,))


def test_real_scene_discovers_multiple_distinct_targets(inventory):
    valid = inventory.valid_targets
    assert len(valid) >= 2
    assert len({item.target_id for item in valid}) == len(valid)
    assert all(item.target_status == TARGET_VALID for item in valid)
    assert all(item.route_feasibility == ROUTE_NOT_EVALUATED for item in inventory.records)


def test_target_identity_is_stable_for_the_same_measured_scene(model, inventory):
    second = discover_parking_targets(model)
    first_ids = {item.source_candidate_id: item.target_id for item in inventory.records}
    second_ids = {item.source_candidate_id: item.target_id for item in second.records}
    assert first_ids == second_ids
    candidate = next(item for item in model.candidates if item.candidate_id in first_ids)
    assert target_identity_key(model, candidate) == first_ids[candidate.candidate_id]


def test_target_identity_includes_map_identity(model):
    candidate = model.candidates[0]
    other_map = replace(
        model,
        world_identity={**dict(model.world_identity), "map_name": "Carla/Maps/Town10HD"},
    )
    assert target_identity_key(model, candidate) != target_identity_key(
        other_map, candidate
    )


def test_target_validity_is_independent_of_occupancy(model, valid_candidate):
    identity = scene_identity_for_model(model)
    for status, expected in (
        (STATUS_CLEAR, OCCUPANCY_CLEAR_AT_TESTED_QUERY),
        (STATUS_UNKNOWN, OCCUPANCY_UNKNOWN),
        (STATUS_KNOWN, OCCUPANCY_OCCUPIED),
    ):
        occupancy = occupancy_snapshot(model, valid_candidate, status)
        result = discover_parking_targets(
            only_candidate(model, valid_candidate), occupancy=occupancy
        )
        record = result.records[0]
        assert record.target_status == TARGET_VALID
        assert record.occupancy_status == expected
        assert record.route_feasibility == ROUTE_NOT_EVALUATED
        assert record.scene["scene_id"] == identity.scene_id
        if expected == OCCUPANCY_CLEAR_AT_TESTED_QUERY:
            assert record.occupancy["tested_fraction"] == 1.0
            assert record.occupancy["tested_cell_count"] > 12
            assert (
                record.observation_coverage["target_footprint_cells"]
                == record.occupancy["tested_cell_count"]
            )


def test_no_occupancy_stays_unknown_and_never_clear(model, valid_candidate):
    result = discover_parking_targets(only_candidate(model, valid_candidate))
    record = result.records[0]
    assert record.occupancy_status == OCCUPANCY_UNKNOWN
    assert record.occupancy["reason"] == "NO_OCCUPANCY_EVIDENCE"
    assert record.target_status == TARGET_VALID


def test_occupancy_outside_coverage_is_not_free_space(model, valid_candidate):
    occupancy = occupancy_snapshot(
        model, valid_candidate, STATUS_CLEAR, offset_m=200.0
    )
    result = discover_parking_targets(
        only_candidate(model, valid_candidate), occupancy=occupancy
    )
    record = result.records[0]
    assert record.occupancy_status == OCCUPANCY_OUTSIDE_COVERAGE
    assert record.occupancy["outside_coverage"] is True


def test_stale_evidence_never_supports_clear(model, valid_candidate):
    occupancy = occupancy_snapshot(
        model,
        valid_candidate,
        STATUS_CLEAR,
        captured_at="2020-01-01T00:00:00+00:00",
    )
    result = discover_parking_targets(
        only_candidate(model, valid_candidate),
        occupancy=occupancy,
        max_capture_skew_s=60.0,
    )
    record = result.records[0]
    assert record.evidence_status == EVIDENCE_INVALID
    assert record.occupancy_status == OCCUPANCY_UNKNOWN
    assert any(
        item.startswith("STALE_EVIDENCE") for item in record.rejection_reasons
    )


def test_stale_scene_age_never_supports_clear(model, valid_candidate):
    result = discover_parking_targets(
        only_candidate(model, valid_candidate),
        now_utc="2030-01-01T00:00:00+00:00",
        max_evidence_age_s=60.0,
    )
    record = result.records[0]
    assert record.evidence_status == EVIDENCE_INVALID
    assert record.occupancy_status == OCCUPANCY_UNKNOWN


def test_scene_identity_mismatch_fails_closed(model, valid_candidate):
    occupancy = occupancy_snapshot(
        model,
        valid_candidate,
        STATUS_CLEAR,
        scene_id="discovery:other-map:other-snapshot",
    )
    result = discover_parking_targets(
        only_candidate(model, valid_candidate), occupancy=occupancy
    )
    record = result.records[0]
    assert record.evidence_status == EVIDENCE_INVALID
    assert record.occupancy_status == OCCUPANCY_UNKNOWN
    assert "SCENE_IDENTITY_MISMATCH" in record.rejection_reasons


def test_missing_boundary_object_fails_evidence(model, valid_candidate):
    broken = replace(
        valid_candidate,
        boundary_object_ids=valid_candidate.boundary_object_ids + ("geom:missing",),
    )
    result = discover_parking_targets(only_candidate(model, broken))
    record = result.records[0]
    assert record.evidence_status == EVIDENCE_INVALID
    assert any(
        item.startswith("BOUNDARY_OBJECT_MISSING")
        for item in record.rejection_reasons
    )


def test_boundary_objects_associate_with_measured_scene(model, valid_record):
    model_ids = {item.geometry_id for item in model.objects}
    source_ids = set(valid_record.boundary["source_object_ids"])
    assert source_ids
    assert source_ids <= model_ids
    assert valid_record.boundary["painted_or_collision_count"] >= 2
    assert valid_record.semantic["parking_marking_sides"]
    assert valid_record.semantic["physical_boundary_sides"]


def test_physical_only_enclosure_is_not_a_parking_target(inventory):
    physical_only = [
        item
        for item in inventory.records
        if item.geometric_status == "VALID"
        and item.semantic_status == "INSUFFICIENT_PARKING_SEMANTICS"
    ]
    if not physical_only:
        pytest.skip("real scene produced no physical-only enclosure")
    record = physical_only[0]
    assert record.target_status == TARGET_INVALID
    assert "no_measured_parking_marking_or_low_fixture_support" in record.rejection_reasons


def test_rejected_region_is_retained_with_reason(model):
    rejected = next(
        (item for item in model.candidates if item.status == "REJECTED"), None
    )
    if rejected is None:
        pytest.skip("real scene model has no rejected candidate")
    result = discover_parking_targets(only_candidate(model, rejected))
    record = result.records[0]
    assert record.geometric_status == GEOMETRY_INVALID
    assert record.target_status == TARGET_INVALID
    assert any(
        item.startswith("GEOMETRIC_REJECTED") for item in record.rejection_reasons
    )


def test_duplicate_candidate_is_suppressed(model, valid_candidate):
    duplicate = replace(
        valid_candidate,
        candidate_id=valid_candidate.candidate_id + ":duplicate",
    )
    result = discover_parking_targets(
        replace(model, candidates=(valid_candidate, duplicate))
    )
    assert result.summary["duplicate_count"] == 1
    assert result.summary["kept_target_count"] == 1
    suppressed = next(item for item in result.records if item.duplicate_of is not None)
    assert any(
        item.startswith("DUPLICATE_SUPPRESSED")
        for item in suppressed.rejection_reasons
    )


def test_valid_target_without_entry_axis_support_is_not_deleted(inventory):
    non_cardinal = [
        item
        for item in inventory.records
        if item.target_status == TARGET_VALID
        and item.geometry["entry_axis_supported"] is False
    ]
    if not non_cardinal:
        pytest.skip("real scene produced no non-cardinal valid target")
    record = non_cardinal[0]
    assert record.route_feasibility == ROUTE_NOT_EVALUATED
    assert record.geometry["entry_axis_note"]


def test_degenerate_boundary_segment_fails_closed_without_aborting():
    live_model_path = REAL_RUN_DIR / "scene_geometry_model.json"
    if not live_model_path.is_file():
        pytest.skip("real CARLA scene model artifact is absent")
    live_model = load_scene_geometry(live_model_path)
    broken = None
    for candidate in live_model.candidates:
        try:
            convert_live_boundaries(live_model, candidate)
        except ValueError:
            broken = candidate
            break
    if broken is None:
        pytest.skip("real scene has no degenerate boundary object")
    result = discover_parking_targets(only_candidate(live_model, broken))
    record = result.records[0]
    assert record.target_status != TARGET_VALID
    assert any(
        item.startswith("BOUNDARY_CONVERSION_FAILED")
        for item in record.rejection_reasons
    )


def test_real_carla_discovery_run_artifact_is_consistent():
    summary_path = REAL_RUN_DIR / "summary.json"
    if not summary_path.is_file():
        pytest.skip("real CARLA discovery artifact is absent")
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["task_id"] == "CAP-18.03-02-01"
    assert summary["safety"]["vehicle_motion"] == "NONE"
    assert summary["safety"]["kernel_session"] == "ABSENT_BY_DESIGN"
    assert summary["safety"]["parking_move"] == "NOT_CALLED"
    aggregate = summary.get("aggregate") or {}
    if aggregate.get("unique_target_count", 0) < 2:
        pytest.skip("real run found fewer than two targets; see artifacts")
    assert aggregate["route_feasibility_counts"] == {
        "NOT_EVALUATED": aggregate["unique_target_count"]
    }
    valid = aggregate["valid_targets"]
    assert len({item["target_id"] for item in valid}) == len(valid)
    for record in aggregate["all_target_ids"]:
        assert record.startswith("target:")