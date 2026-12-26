"""Focused tests for the CAP-12-03-07-03-03-03G obstacle-aware search."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from vln.carla.north_w6_alternative_connector import (
    evaluate_alternative_candidate,
)
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    SearchConfig,
    load_search_inputs,
)
from vln.carla.north_w6_obstacle_aware_search import (
    G_LR_FAMILY,
    G_REFERENCE_FAMILY,
    G_RL_FAMILY,
    REFERENCE_CANDIDATE_ID,
    generate_obstacle_aware_candidates,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
C03 = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
F_OBSTACLES = {("x43_y13", -7.0, -18.8), ("x43_y14", -7.0, -18.6), ("x44_y12", -6.8, -19.0)}


@pytest.fixture(scope="module")
def inputs():
    return load_search_inputs(corridor_evidence_dir=str(F_MERGED))


@pytest.fixture(scope="module")
def provenance(inputs):
    payload = json.loads(
        (F_MERGED / "cell_provenance.json").read_text(encoding="utf-8")
    )
    return {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in payload["cells"]
    }


def test_f_merged_grid_identity(inputs):
    assert (inputs.cells.nx, inputs.cells.ny) == (104, 80)
    assert (inputs.cells.origin_x, inputs.cells.origin_y) == (-15.6, -21.4)
    assert inputs.cells.step_m == pytest.approx(0.2)
    assert len(inputs.cells.statuses) == 8320
    counts = {
        status: inputs.cells.statuses.count(status)
        for status in (
            "KNOWN_CLEAR_AT_TESTED_QUERY",
            "KNOWN_OBSTACLE",
            "UNKNOWN",
        )
    }
    assert counts == {
        "KNOWN_CLEAR_AT_TESTED_QUERY": 5599,
        "KNOWN_OBSTACLE": 237,
        "UNKNOWN": 2484,
    }


def test_f_obstacles_remain_known(inputs, provenance):
    for cell_id, x, y in F_OBSTACLES:
        ix = int(cell_id[1:].split("_y")[0])
        iy = int(cell_id.split("_y")[1])
        assert inputs.cells.status(ix, iy) == "KNOWN_OBSTACLE"
        assert -15.6 + 0.2 * ix == pytest.approx(x)
        assert -21.4 + 0.2 * iy == pytest.approx(y)
        record = provenance[(ix, iy)]
        assert any(
            source["source"] == "f"
            and source["source_status"] == "KNOWN_OBSTACLE"
            for source in record["sources"]
        )


def test_generation_is_deterministic(inputs):
    first, first_failures = generate_obstacle_aware_candidates(inputs)
    second, second_failures = generate_obstacle_aware_candidates(inputs)
    assert first_failures == second_failures
    assert [item.candidate_id for item in first] == [
        item.candidate_id for item in second
    ]
    assert len(first) == 162
    assert any(item.candidate_id == REFERENCE_CANDIDATE_ID for item in first)
    assert any(item.search_family == G_RL_FAMILY for item in first)
    assert any(item.search_family == G_LR_FAMILY for item in first)
    assert all(item.primitives for item in first)
    assert all(item.endpoint_id for item in first)


def test_reference_remains_rejected_under_f_evidence(inputs, provenance):
    candidates, _ = generate_obstacle_aware_candidates(inputs)
    reference = next(
        item for item in candidates if item.candidate_id == REFERENCE_CANDIDATE_ID
    )
    record = evaluate_alternative_candidate(
        inputs,
        reference,
        SearchConfig(),
        provenance_map=provenance,
    )
    assert record["classification"] == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert record["known_obstacle_pose_count"] == 7
    assert record["unknown_pose_count"] == 104
    assert record["outside_coverage_pose_count"] == 0
    assert {cell["cell_id"] for cell in record["known_obstacle_cells"]} == {
        "x43_y13",
        "x43_y14",
        "x44_y12",
    }


def test_unknown_and_obstacle_never_promoted(inputs, provenance):
    candidates, _ = generate_obstacle_aware_candidates(inputs)
    config = SearchConfig()
    for candidate in candidates[:5]:
        record = evaluate_alternative_candidate(
            inputs,
            candidate,
            config,
            provenance_map=provenance,
        )
        if record["unknown_cell_count"]:
            assert record["classification"] != CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        if record["known_obstacle_cell_count"]:
            assert (
                record["classification"]
                == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
            )


def test_generated_candidates_preserve_forward_only_and_endpoint(inputs):
    candidates, _ = generate_obstacle_aware_candidates(inputs)
    endpoint_ids = {item.endpoint_id for item in inputs.w6.endpoints}
    for candidate in candidates:
        assert candidate.endpoint_id in endpoint_ids
        assert all(primitive.length_m > 0 for primitive in candidate.primitives)
        path = candidate.to_path_candidate()
        assert path.endpoint_id in endpoint_ids
        assert path.family.startswith("LALAL_")
