"""Tests for the offline w6 required-region inventory.

Synthetic grids isolate the geometry and counting rules. One module-scoped
fixture runs the real CAP-12-03-07-03-03-03A/03B evidence once and checks the
investigation totals.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.north_w6_connector_search import (
    CellGrid,
    PathCandidate,
    Pose2D,
    STATUS_CLEAR,
    line_primitive,
)
from vln.carla.north_w6_required_region import (
    STATUS_OUTSIDE_MEASURED_GRID,
    EvidenceHashMismatch,
    build_halo_cells,
    candidate_cell_associations,
    cell_coordinates,
    cell_status,
    connected_missing_regions,
    geometry_digest,
    load_inventory_inputs,
    missing_cells,
    required_cells_from_candidates,
    sha256_file,
)
from vln.carla.parking_geometry import Footprint

CLEAR = STATUS_CLEAR
UNKNOWN = "UNKNOWN"
OBSTACLE = "KNOWN_OBSTACLE"


def _grid(
    *,
    nx: int = 6,
    ny: int = 6,
    origin: tuple[float, float] = (0.0, 0.0),
    step: float = 0.2,
    overrides: dict[tuple[int, int], str] | None = None,
) -> CellGrid:
    statuses = [CLEAR] * (nx * ny)
    for (ix, iy), status in (overrides or {}).items():
        statuses[iy * nx + ix] = status
    return CellGrid(
        origin_x=origin[0],
        origin_y=origin[1],
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


def _line_candidate(
    candidate_id: str, x: float, y: float, yaw_deg: float, length_m: float
) -> PathCandidate:
    start = Pose2D(x, y, math.radians(yaw_deg))
    line = line_primitive(start, length_m)
    return PathCandidate(
        candidate_id=candidate_id,
        family="LAL",
        endpoint_id="test_endpoint",
        target=line.end,
        primitives=(line,),
    )


def test_full_footprint_intersection_includes_boundary_only_cell():
    # Cell (0, 1) is centred at (0.0, 0.2). Its square y=[0.1, 0.3] overlaps
    # the footprint y=[0.11, 0.19], but the cell centre is outside the footprint.
    footprint = Footprint(half_length=0.05, half_width=0.04, front_margin=0.0)
    grid = _grid()
    candidate = _line_candidate("line", 0.0, 0.15, 0.0, 0.1)
    association = candidate_cell_associations(
        (candidate,), footprint, grid, sample_step_m=0.1
    )["line"]

    assert (0, 1) in association.cells
    for pose in candidate.primitives[0].start, candidate.primitives[0].end:
        assert not footprint.contains(pose.x, pose.y, pose.yaw_rad, 0.0, 0.2)
    # The cell centre alone would have missed this required boundary cell.
    assert {
        cell
        for cell in association.cells
        if footprint.contains(
            candidate.primitives[0].start.x,
            candidate.primitives[0].start.y,
            candidate.primitives[0].start.yaw_rad,
            *cell_coordinates(grid, *cell),
        )
    } < association.cells


def test_required_cells_are_union_of_candidate_associations():
    footprint = Footprint(half_length=0.05, half_width=0.05, front_margin=0.0)
    grid = _grid(nx=20, ny=20)
    first = _line_candidate("first", 0.1, 0.1, 0.0, 0.4)
    second = _line_candidate("second", 0.3, 0.05, 90.0, 0.4)
    inventory = required_cells_from_candidates(
        (first, second), footprint, grid, sample_step_m=0.1
    )

    first_cells = inventory.associations["first"].cells
    second_cells = inventory.associations["second"].cells
    assert first_cells and second_cells
    assert inventory.cells == first_cells | second_cells
    assert first_cells & second_cells
    for cell in first_cells & second_cells:
        assert inventory.candidates_for_cell(cell) == ("first", "second")
    assert inventory.candidates_for_cell((10, 10)) == ()


def test_missing_is_everything_that_is_not_measured_clear():
    grid = _grid(
        nx=2,
        ny=2,
        overrides={
            (1, 0): UNKNOWN,
            (0, 1): OBSTACLE,
        },
    )
    required = {(0, 0), (1, 0), (0, 1), (5, 5)}
    missing = missing_cells(required, grid)

    assert missing == {(1, 0), (0, 1), (5, 5)}
    assert cell_status(grid, 5, 5) == STATUS_OUTSIDE_MEASURED_GRID
    assert cell_status(grid, 0, 0) == CLEAR


def test_halo_is_four_neighbour_and_clear_halo_is_not_recaptured():
    grid = _grid(nx=5, ny=5, overrides={(2, 1): UNKNOWN})
    missing = {(1, 1)}
    halo = build_halo_cells(missing, grid, required_cells={(1, 1)})

    assert halo.halo_cells == {(0, 1), (2, 1), (1, 0), (1, 2)}
    assert (0, 0) not in halo.halo_cells  # diagonal is not a 4-neighbour
    assert halo.known_clear_cells == {(0, 1), (1, 0), (1, 2)}
    assert halo.not_measured_cells == {(2, 1)}
    assert halo.new_capture_cells == {(2, 1)}
    assert halo.capture_cells == {(1, 1), (2, 1)}
    assert not halo.known_clear_cells & halo.capture_cells


def test_connected_missing_regions_use_four_connectivity():
    grid = _grid(nx=10, ny=10)
    missing = {(0, 0), (1, 0), (3, 3), (4, 4), (5, 5)}
    regions = connected_missing_regions(missing, grid)

    assert len(regions) == 4
    assert regions[0].cells == ((0, 0), (1, 0))
    assert regions[1].cells == ((3, 3),)
    assert regions[2].cells == ((4, 4),)
    assert regions[3].cells == ((5, 5),)
    assert [region.region_id for region in regions] == [
        "missing_region_000",
        "missing_region_001",
        "missing_region_002",
        "missing_region_003",
    ]


def test_inventory_is_deterministic_for_the_same_inputs():
    footprint = Footprint(half_length=0.05, half_width=0.05, front_margin=0.0)
    grid = _grid(nx=20, ny=20)
    candidate = _line_candidate("line", 0.1, 0.1, 30.0, 0.5)
    first = required_cells_from_candidates(
        (candidate,), footprint, grid, sample_step_m=0.1
    )
    second = required_cells_from_candidates(
        (candidate,), footprint, grid, sample_step_m=0.1
    )
    missing_first = missing_cells(first.cells, grid)
    missing_second = missing_cells(second.cells, grid)

    assert first.cells == second.cells
    assert first.cell_candidates == second.cell_candidates
    assert geometry_digest(
        first.cells, missing_first, missing_first, grid
    ) == geometry_digest(second.cells, missing_second, missing_second, grid)


@pytest.fixture(scope="module")
def real_inputs():
    return load_inventory_inputs()


@pytest.fixture(scope="module")
def real_inventory(real_inputs):
    inventory = required_cells_from_candidates(
        real_inputs.candidates,
        real_inputs.footprint,
        real_inputs.cells,
        sample_step_m=real_inputs.sample_step_m,
    )
    missing = missing_cells(inventory.cells, real_inputs.cells)
    halo = build_halo_cells(
        missing, real_inputs.cells, required_cells=inventory.cells
    )
    regions = connected_missing_regions(missing, real_inputs.cells)
    return {
        "inventory": inventory,
        "missing": missing,
        "halo": halo,
        "regions": regions,
    }


def test_real_acceptance_totals(real_inputs, real_inventory):
    inventory = real_inventory["inventory"]
    missing = real_inventory["missing"]
    halo = real_inventory["halo"]

    assert len(real_inputs.candidates) == 75
    assert len(inventory.cells) == 2435
    assert len(inventory.cells - missing) == 1206
    assert len(missing) == 1229
    assert len(missing) == len(inventory.cells) - 1206
    assert all(
        cell_status(real_inputs.cells, ix, iy) != CLEAR
        for ix, iy in missing
    )

    exact_id = real_inputs.exact_center_candidate_id
    assert exact_id == "LAL_LONG_R3.00_offline_l+0.000_t+0.000"
    exact_missing = missing & inventory.associations[exact_id].cells
    assert len(exact_missing) == 996

    assert len(halo.halo_cells) == 165
    assert len(halo.known_clear_cells) == 34
    assert len(halo.not_measured_cells) == 131
    assert len(halo.capture_cells) == 1360
    assert len(halo.capture_cells) == len(missing) + len(halo.new_capture_cells)
    assert len(real_inventory["regions"]) == 1


def test_real_evidence_is_not_modified(real_inputs, real_inventory):
    del real_inventory  # the fixture must have completed the computation
    for key, path in real_inputs.source_paths.items():
        assert sha256_file(path) == real_inputs.source_hashes[key]
    assert real_inputs.source_hashes.keys() == {
        "docs/evidence/cap-12-03-07-03-03-03a/run-01/"
        "path_corridor_classification.json",
        "docs/evidence/cap-12-03-07-03-03-03b/run-01/best_path.json",
        "docs/evidence/cap-12-03-07-03-03-03b/run-01/candidates.json",
        "docs/evidence/cap-12-03-07-03-03-03b/run-01/input_index.json",
        "docs/evidence/cap-12-03-07-03-03-03b/run-01/search_config.json",
        "docs/evidence/cap-12-03-07-03-03-03b/run-01/summary.json",
    }


def test_hash_mismatch_and_missing_inputs_fail_explicitly(real_inputs, tmp_path):
    expected = dict(real_inputs.source_hashes)
    first_key = sorted(expected)[0]
    expected[first_key] = "0" * 64
    with pytest.raises(EvidenceHashMismatch):
        load_inventory_inputs(expected_hashes=expected)

    with pytest.raises(FileNotFoundError):
        load_inventory_inputs(corridor_evidence_dir=tmp_path / "absent")

    with pytest.raises(EvidenceHashMismatch):
        load_inventory_inputs(
            expected_hashes={"only/one.json": "0" * 64}
        )
