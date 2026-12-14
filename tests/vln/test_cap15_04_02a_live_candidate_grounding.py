"""CAP-15-04-02A: live candidate discovery for the real run-01 scene.

The run-01 snapshot produced bay03-overlapping candidates that did not reach
``DISCOVERED``: the aligned stall placements only had two supported sides
because the measured painted row line was outside the support margin of the
sampled sub-stall centre, while a cross-aisle rectangle was DISCOVERED but
covered only 25.8 % of the production bay. The correction is a row-level
candidate that spans the measured continuous parallel boundaries; it is
re-evaluated with the unchanged support/approach/unknown rules.

No CARLA, model or Kernel call is involved.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla.live_planning import derive_live_bay_identities
from vln.carla.parking_entities import (
    BAY_ENTITIES,
    polygon_area,
    polygon_intersection_area,
)
from vln.carla.scene_constraints import extract_scene_constraints
from vln.carla.scene_geometry import (
    CANDIDATE_DISCOVERED,
    CANDIDATE_PARTIAL,
    DiscoveryConfig,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import load_scene_snapshot

ROOT = Path(__file__).resolve().parents[2]
RUN01_SNAPSHOT = (
    ROOT
    / "docs/evidence/cap-15-04-02/carla/run-01/live_scene_snapshot.json"
)
SCENE_ID = "cap15-04-02a:run-01"
BAY03 = next(entity for entity in BAY_ENTITIES if entity.bay_id == "bay03")


def _config() -> DiscoveryConfig:
    # The exact production configuration of run-01; no threshold is changed.
    return DiscoveryConfig(
        grid_resolution_m=0.5,
        center_step_cells=2,
        support_margin_m=0.8,
        max_center_samples=6000,
        max_candidates=200,
        max_regions_per_level=50,
    )


@pytest.fixture(scope="module")
def model():
    if not RUN01_SNAPSHOT.is_file():
        pytest.skip("CAP-15-04-02 run-01 snapshot is absent")
    snapshot = load_scene_snapshot(RUN01_SNAPSHOT)
    return reconstruct_scene_geometry(
        snapshot,
        config=_config(),
        discover_candidates=True,
        source_snapshot_path=str(RUN01_SNAPSHOT),
    )


@pytest.fixture(scope="module")
def constraints(model):
    return extract_scene_constraints(
        model,
        scene_id=SCENE_ID,
        source_model_path=str(RUN01_SNAPSHOT),
    )


@pytest.fixture(scope="module")
def bay03_identity(constraints):
    identities = derive_live_bay_identities(constraints)
    return next(item for item in identities if item.bay_id == "bay03")


def _overlap(candidate) -> float:
    return polygon_intersection_area(
        candidate.polygon_xy_m, BAY03.polygon
    ) / polygon_area(BAY03.polygon)


def _row_candidate(model):
    for candidate in model.candidates:
        if (
            candidate.status == CANDIDATE_DISCOVERED
            and candidate.heading_deg % 180.0 == 0.0
            and any(
                "row extension from measured parallel boundaries"
                in item
                for item in candidate.evidence
            )
            and _overlap(candidate) >= 0.30
        ):
            return candidate
    raise AssertionError("no row-level candidate overlaps the bay03 polygon")


def test_run01_scene_qualifies_bay03_with_the_measured_row_candidate(
    model, bay03_identity
) -> None:
    assert model.discovery_config["support_margin_m"] == 0.8
    assert model.discovery_config["center_step_cells"] == 2
    assert model.discovery_config["bay_length_range_m"] == [4.8, 6.6]
    assert model.source_provenance["bay_specific_inputs"] is False

    row = _row_candidate(model)
    # The row is longer than the generic vehicle-stall envelope; that is the
    # measured bay extent, not a lowered threshold.
    assert row.length_m > 6.6
    assert 2.2 <= row.width_m <= 3.2
    valid = [
        support
        for support in row.supported_sides
        if support.validation == "VALID"
    ]
    assert len(valid) >= 3
    assert row.physical_support_count >= 1
    assert row.approach_depth_m >= 3.0
    assert row.open_side is not None
    assert all(
        "unknown geometry near the candidate" not in item
        for item in row.uncertainty
    )
    assert "FREE" in row.not_occupancy_note
    assert "VACANT" in row.not_occupancy_note

    assert bay03_identity.qualified is True
    assert bay03_identity.candidate_key is not None
    assert bay03_identity.candidate_key.endswith(row.candidate_id)
    assert bay03_identity.candidate_status == CANDIDATE_DISCOVERED
    assert bay03_identity.overlap_ratio is not None
    assert bay03_identity.overlap_ratio >= 0.30


def test_run01_has_exactly_one_discovered_bay03_overlap(model) -> None:
    discovered = [
        candidate
        for candidate in model.candidates
        if candidate.status == CANDIDATE_DISCOVERED and _overlap(candidate) >= 0.30
    ]
    assert len(discovered) == 1
    row = discovered[0]
    assert any(
        "row extension from measured parallel boundaries" in item
        for item in row.evidence
    )

    # The cross-aisle rectangle remains DISCOVERED but cannot qualify the
    # production bay: its measured overlap stays below the unchanged 0.30 gate.
    cross = [
        candidate
        for candidate in model.candidates
        if candidate.status == CANDIDATE_DISCOVERED
        and candidate.heading_deg == 90.0
        and 0.0 < _overlap(candidate) < 0.30
    ]
    assert cross

    # The stall-sized aligned placements stay PARTIAL; they are not promoted
    # by the row pass.
    aligned_partial = [
        candidate
        for candidate in model.candidates
        if candidate.status == CANDIDATE_PARTIAL
        and candidate.heading_deg % 180.0 == 0.0
        and _overlap(candidate) >= 0.30
    ]
    assert aligned_partial


def test_insufficient_row_evidence_fails_closed(model, constraints) -> None:
    row = _row_candidate(model)
    candidates = [
        item
        for item in constraints.candidates
        if not item.constraint_candidate_key.endswith(row.candidate_id)
    ]
    identities = derive_live_bay_identities(
        SimpleNamespace(candidates=tuple(candidates))
    )
    bay03 = next(item for item in identities if item.bay_id == "bay03")
    assert bay03.qualified is False
    assert "PRODUCTION_IDENTITY_NOT_MAPPED" in bay03.reasons
    assert "discovered_candidates=0" in bay03.reasons


def _constraint_row(constraints, row):
    return next(
        item
        for item in constraints.candidates
        if item.constraint_candidate_key.endswith(row.candidate_id)
    )


def test_ambiguous_row_evidence_fails_closed(model, constraints) -> None:
    row = _row_candidate(model)
    constraint_row = _constraint_row(constraints, row)
    duplicate = replace(
        constraint_row,
        constraint_candidate_key=(
            constraint_row.constraint_candidate_key + ":duplicate"
        ),
    )
    identities = derive_live_bay_identities(
        SimpleNamespace(candidates=tuple(constraints.candidates) + (duplicate,))
    )
    bay03 = next(item for item in identities if item.bay_id == "bay03")
    assert bay03.qualified is False
    assert "PRODUCTION_IDENTITY_AMBIGUOUS" in bay03.reasons
    assert "discovered_candidates=2" in bay03.reasons


def test_partial_row_candidate_does_not_qualify(model, constraints) -> None:
    row = _row_candidate(model)
    partial = replace(
        _constraint_row(constraints, row),
        candidate_status=CANDIDATE_PARTIAL,
        is_effective_constraint_candidate=False,
    )
    identities = derive_live_bay_identities(
        SimpleNamespace(candidates=(partial,))
    )
    bay03 = next(item for item in identities if item.bay_id == "bay03")
    assert bay03.qualified is False
    assert "PRODUCTION_IDENTITY_NOT_MAPPED" in bay03.reasons