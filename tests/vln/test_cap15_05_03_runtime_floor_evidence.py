"""CAP-15-05-03: independent runtime floor evidence.

The replay fixtures are the same saved CAP-15-04-03 phase-1 capture used by
the CAP-15-05-01 tests. The ground measurements are synthetic here (the saved
artifact predates the ground-probe extraction); every rule under test is the
production one. No CARLA, Taichu or Kernel call is involved.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.automatic_target_grounding import (
    OCCUPANCY_CLEAR_AT_TESTED_QUERY,
    OCCUPANCY_CONFLICT,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
    _merge_occupancy,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_floor_evidence import (
    ENVELOPE_FLOOR_BLOCKED,
    ENVELOPE_FLOOR_CLEAR,
    ENVELOPE_FLOOR_UNKNOWN,
    FloorCellSample,
    RuntimeFloorMeasurement,
    assess_envelope_floor,
)
from vln.carla.runtime_occupancy import ObservationView, RuntimeOccupancySnapshot
from vln.carla.runtime_scene_state import (
    ENTRY_CLEARANCE_NOT_EVALUATED,
    FLOOR_EVIDENCE_AVAILABLE,
    FLOOR_EVIDENCE_MEASURED,
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_UNKNOWN,
    OccupancyCaptureClock,
    RuntimeFloorEvidence,
    associate_runtime_scene_state,
    runtime_scene_state_from_metadata,
)
from vln.carla.scene_constraints import extract_scene_constraints
from vln.carla.scene_geometry import DiscoveryConfig, reconstruct_scene_geometry
from vln.carla.scene_snapshot import load_scene_snapshot

ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = ROOT / "docs/evidence/cap-15-04-03/carla/run-01/phase1-screening"
SNAPSHOT = EVIDENCE / "live_scene_snapshot.json"
CELL_EVIDENCE = EVIDENCE / "occupancy_cells_bay03_bay11.json"

GRID_ORIGIN = (-15.2, -24.7)
GRID_STEP = 0.4
GRID_NX = 36
GRID_NY = 50
CAPTURE_FRAME = 170548223
CAPTURED_AT = "2026-11-26T05:18:12+00:00"
SCENE_ID = (
    "Carla/Maps/UndergroundCarPark:ab03-scene-20261126T051810Z-f170548223"
)
BAY03_ENVELOPE = (-9.5, -21.3, math.pi)
GROUND_Z = 5.785046

pytestmark = pytest.mark.skipif(
    not (SNAPSHOT.is_file() and CELL_EVIDENCE.is_file()),
    reason="CAP-15-04-03 phase-1 screening evidence is absent",
)


@pytest.fixture(scope="module")
def snapshot():
    return load_scene_snapshot(SNAPSHOT)


@pytest.fixture(scope="module")
def constraints(snapshot):
    model = reconstruct_scene_geometry(
        snapshot,
        config=DiscoveryConfig(grid_resolution_m=0.5),
        discover_candidates=True,
        source_snapshot_path=str(SNAPSHOT),
    )
    return extract_scene_constraints(
        model, scene_id=SCENE_ID, source_model_path=str(SNAPSHOT)
    )


def _status_map():
    payload = json.loads(CELL_EVIDENCE.read_text(encoding="utf-8"))
    mapping: dict[tuple[int, int], str] = {}
    for bay in payload["bays"].values():
        for cell in bay["cells"]:
            ix_text, iy_text = cell["cell_id"].split("_")
            ix, iy = int(ix_text[1:]), int(iy_text[1:])
            mapping[(ix, iy)] = {
                "KNOWN_OBSTACLE": STATUS_KNOWN,
                "KNOWN_CLEAR_AT_TESTED_QUERY": STATUS_CLEAR,
            }.get(cell["final_status"], STATUS_UNKNOWN)
    return mapping


def _grid(overrides=None):
    mapping = _status_map()
    mapping.update(overrides or {})
    values = [
        mapping.get((ix, iy), STATUS_UNKNOWN)
        for iy in range(GRID_NY)
        for ix in range(GRID_NX)
    ]
    return CellGrid(
        origin_x=GRID_ORIGIN[0],
        origin_y=GRID_ORIGIN[1],
        step_m=GRID_STEP,
        nx=GRID_NX,
        ny=GRID_NY,
        statuses=tuple(values),
    )


def _occupancy(grid):
    return RuntimeOccupancySnapshot(
        scene_id=SCENE_ID,
        cells=grid,
        views=(
            ObservationView(
                observation_id="cap15-05-03-replay",
                source="test:cap15-04-03-grid-replay",
                timestamp_utc=CAPTURED_AT,
                coverage_bounds_m=tuple(grid.coverage_bounds),
                cell_count=grid.nx * grid.ny,
            ),
        ),
        captured_at_utc=CAPTURED_AT,
        source_run_id="cap15-05-03-run",
        merge_notes=(),
    )


def _clock():
    return OccupancyCaptureClock(
        frame_before=CAPTURE_FRAME,
        frame_after=CAPTURE_FRAME,
        captured_at_utc=CAPTURED_AT,
        source="test:saved capture frames",
    )


def _candidate_key(constraints):
    keys = [
        candidate.constraint_candidate_key
        for candidate in constraints.candidates
        if "l806x238" in candidate.original_candidate_id
    ]
    assert len(keys) == 1, keys
    return keys[0]


def _measurement(
    grid,
    *,
    ground_z=GROUND_Z,
    scene_id=SCENE_ID,
    captured_at=CAPTURED_AT,
    skip=(),
    invalid=None,
):
    samples = []
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            if (ix, iy) in skip:
                continue
            x, y = grid.center(ix, iy)
            status, cause, z = "VALID", None, ground_z
            if invalid is not None and (ix, iy) == invalid[0]:
                status, cause, z = "INVALID", invalid[1], None
            samples.append(
                FloorCellSample(
                    ix=ix,
                    iy=iy,
                    x_m=x,
                    y_m=y,
                    status=status,
                    cause=cause,
                    ground_z_m=z,
                    query_id=f"test_ground_x{ix}_y{iy}",
                    timestamp_utc=CAPTURED_AT,
                )
            )
    return RuntimeFloorMeasurement(
        scene_id=scene_id,
        run_id="cap15-05-03-test",
        captured_at_utc=captured_at,
        frame_before=CAPTURE_FRAME,
        frame_after=CAPTURE_FRAME,
        expected_ground_top_m=5.82,
        method="test:world.cast_ray downward ground_probe",
        samples=tuple(samples),
    )


def _associate(
    constraints,
    snapshot,
    grid,
    *,
    floor=None,
    measurement=None,
):
    return associate_runtime_scene_state(
        constraints,
        snapshot,
        _occupancy(grid),
        footprint=PARKING_FOOTPRINT,
        capture_clock=_clock(),
        runtime_scene_id=SCENE_ID,
        candidate_keys=(_candidate_key(constraints),),
        runtime_floor_evidence=floor,
        capture_plane_z_m=5.82,
        capture_plane_source="test:measured static floor z=5.820",
        parking_envelope_pose=BAY03_ENVELOPE,
        parking_envelope_source="test:target_profiles.slot_pose",
        floor_measurement=measurement,
    )


def _envelope_cells(grid):
    """Reproduce the bay03 envelope cell set with the production footprint."""

    from types import SimpleNamespace

    from vln.carla.north_w6_alternative_connector import intersected_cells

    proxy = SimpleNamespace(
        cells=grid, w6=SimpleNamespace(footprint=PARKING_FOOTPRINT)
    )
    cells = intersected_cells(proxy, *BAY03_ENVELOPE)
    assert cells
    return cells


# --------------------------------------------------------------------------- #
# Envelope floor assessment
# --------------------------------------------------------------------------- #


def _simple_cells(n=4):
    return [(ix, iy, STATUS_CLEAR) for iy in range(n) for ix in range(n)]


def _simple_measurement(cells, **kwargs):
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    return _measurement(grid, **kwargs)


def test_full_ground_coverage_is_clear():
    cells = _simple_cells()
    assessment = assess_envelope_floor(
        _simple_measurement(cells),
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_CLEAR
    assert assessment.measured_cell_count == len(cells)
    assert assessment.measured_z_min_m == pytest.approx(GROUND_Z)
    assert assessment.unmeasured_cell_ids == ()


def test_partial_coverage_stays_unknown_and_keeps_cell_difference():
    cells = _simple_cells()
    measurement = _measurement(
        CellGrid(
            origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
            statuses=(STATUS_UNKNOWN,) * 64,
        ),
        skip={(1, 1)},
    )
    assessment = assess_envelope_floor(
        measurement,
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_UNKNOWN
    assert assessment.unmeasured_cell_ids == ("x1_y1",)
    assert assessment.measured_cell_count == len(cells) - 1


def test_missing_measurement_stays_unknown():
    cells = _simple_cells()
    assessment = assess_envelope_floor(
        None,
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_UNKNOWN
    assert len(assessment.unmeasured_cell_ids) == len(cells)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"scene_id": "Carla/Maps/Other:scene"},
        {"captured_at": "2026-11-26T05:00:00+00:00"},
    ],
)
def test_stale_or_foreign_measurement_stays_unknown(kwargs):
    cells = _simple_cells()
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    assessment = assess_envelope_floor(
        _measurement(grid, **kwargs),
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_UNKNOWN


@pytest.mark.parametrize(
    "cause, expected_ids",
    [
        ("QUERY_ERROR", "invalid_cell_ids"),
        ("ORIGIN_INSIDE_GEOMETRY", "invalid_cell_ids"),
        ("GROUND_MISS", "no_echo_cell_ids"),
        ("UNATTRIBUTED_GROUND_HIT", "unattributed_cell_ids"),
        ("GROUND_HEIGHT_ANOMALY", "anomaly_cell_ids"),
    ],
)
def test_invalid_ground_measurement_stays_unknown(cause, expected_ids):
    cells = _simple_cells()
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    assessment = assess_envelope_floor(
        _measurement(grid, invalid=((0, 0), cause)),
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_UNKNOWN
    assert getattr(assessment, expected_ids) == ("x0_y0",)


def test_non_ground_hit_blocks():
    cells = _simple_cells()
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    assessment = assess_envelope_floor(
        _measurement(grid, invalid=((0, 0), "HIT_OUTSIDE_GROUND_BAND")),
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_BLOCKED
    assert assessment.non_ground_cell_ids == ("x0_y0",)


def test_known_obstacle_envelope_cell_blocks():
    cells = [(0, 0, STATUS_KNOWN), (1, 0, STATUS_CLEAR)]
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    assessment = assess_envelope_floor(
        _measurement(grid),
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_BLOCKED
    assert assessment.non_ground_cell_ids == ("x0_y0",)


def test_measured_height_disagreeing_with_static_level_is_unknown():
    cells = _simple_cells()
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=8, ny=8,
        statuses=(STATUS_UNKNOWN,) * 64,
    )
    assessment = assess_envelope_floor(
        _measurement(grid, ground_z=6.5),
        cells,
        runtime_scene_id=SCENE_ID,
        occupancy_captured_at_utc=CAPTURED_AT,
        expected_level_z_m=GROUND_Z,
    )
    assert assessment.status == ENVELOPE_FLOOR_UNKNOWN


def test_measurement_roundtrip_preserves_samples():
    grid = CellGrid(
        origin_x=0.0, origin_y=0.0, step_m=0.4, nx=2, ny=2,
        statuses=(STATUS_UNKNOWN,) * 4,
    )
    measurement = _measurement(grid, skip={(1, 1)})
    reloaded = RuntimeFloorMeasurement.from_metadata(
        measurement.to_metadata()
    )
    assert reloaded.samples == measurement.samples
    assert reloaded.median_ground_z_m == pytest.approx(GROUND_Z)


# --------------------------------------------------------------------------- #
# Production association and fusion
# --------------------------------------------------------------------------- #


def _available_floor():
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_AVAILABLE,
        level_id="L5.785",
        z_m=GROUND_Z,
        source="test:caller-supplied floor level",
        independent_of_candidate_geometry=True,
    )


def _measured_floor():
    return RuntimeFloorEvidence(
        status=FLOOR_EVIDENCE_MEASURED,
        level_id=None,
        z_m=GROUND_Z,
        source="test:ground ray measurement",
        independent_of_candidate_geometry=True,
    )


def test_legacy_input_without_measurement_safely_degrades(constraints, snapshot):
    state = _associate(
        constraints,
        snapshot,
        _grid(),
        floor=_available_floor(),
        measurement=None,
    )
    association = state.candidate_associations[0]
    assert association.parking_envelope_status == "CLEAR"
    assert association.parking_envelope_floor_status == ENVELOPE_FLOOR_UNKNOWN
    assert association.parking_envelope_floor_measured_cell_count == 0
    assert association.parking_envelope_trusted_clear is False
    assert association.occupancy_status == STATE_OCCUPIED
    assert association.entry_clearance_status == ENTRY_CLEARANCE_NOT_EVALUATED


def test_measured_floor_trusts_clear_envelope(constraints, snapshot):
    grid = _grid()
    state = _associate(
        constraints,
        snapshot,
        grid,
        floor=_measured_floor(),
        measurement=_measurement(grid),
    )
    association = state.candidate_associations[0]
    envelope_cells = _envelope_cells(grid)
    assert association.parking_envelope_status == "CLEAR"
    assert association.parking_envelope_floor_status == ENVELOPE_FLOOR_CLEAR
    assert association.parking_envelope_floor_measured_cell_count == len(
        envelope_cells
    )
    assert association.parking_envelope_trusted_clear is True
    # The candidate-pose query still sees the wheel stop.
    assert association.occupancy_status == STATE_OCCUPIED
    assert association.entry_clearance_status == ENTRY_CLEARANCE_NOT_EVALUATED
    assert association.outside_envelope_known_cell_ids

    # Serialisation keeps the measured floor evidence.
    reloaded = runtime_scene_state_from_metadata(state.to_metadata())
    restored = reloaded.candidate_associations[0]
    assert restored.parking_envelope_floor_status == ENVELOPE_FLOOR_CLEAR
    assert restored.parking_envelope_trusted_clear is True


def test_missing_one_envelope_cell_is_not_trusted(constraints, snapshot):
    grid = _grid()
    envelope_cell = _envelope_cells(grid)[0]
    measurement = _measurement(grid, skip={(envelope_cell[0], envelope_cell[1])})
    state = _associate(
        constraints,
        snapshot,
        grid,
        floor=_measured_floor(),
        measurement=measurement,
    )
    association = state.candidate_associations[0]
    assert association.parking_envelope_floor_status == ENVELOPE_FLOOR_UNKNOWN
    assert association.parking_envelope_trusted_clear is False
    assert (
        f"x{envelope_cell[0]}_y{envelope_cell[1]}"
        in association.parking_envelope_floor_unknown_cell_ids
    )


def test_runtime_clear_never_overrides_visual_occupied_or_conflict():
    assert (
        _merge_occupancy(STATE_CLEAR_AT_TESTED_QUERY, False, OCCUPANCY_OCCUPIED)
        == OCCUPANCY_OCCUPIED
    )
    assert (
        _merge_occupancy(STATE_CLEAR_AT_TESTED_QUERY, False, OCCUPANCY_CONFLICT)
        == OCCUPANCY_CONFLICT
    )
    assert (
        _merge_occupancy(STATE_CLEAR_AT_TESTED_QUERY, False, None)
        == OCCUPANCY_CLEAR_AT_TESTED_QUERY
    )
    assert (
        _merge_occupancy(STATE_CLEAR_AT_TESTED_QUERY, False, OCCUPANCY_UNKNOWN)
        == OCCUPANCY_CLEAR_AT_TESTED_QUERY
    )


def test_measured_floor_height_mismatch_blocks_trust(constraints, snapshot):
    grid = _grid()
    state = _associate(
        constraints,
        snapshot,
        grid,
        floor=RuntimeFloorEvidence(
            status=FLOOR_EVIDENCE_MEASURED,
            level_id=None,
            z_m=6.5,
            source="test:ground ray measurement",
            independent_of_candidate_geometry=True,
        ),
        measurement=_measurement(grid, ground_z=6.5),
    )
    association = state.candidate_associations[0]
    assert association.candidate_floor_association != "ASSOCIATED"
    assert association.parking_envelope_trusted_clear is False