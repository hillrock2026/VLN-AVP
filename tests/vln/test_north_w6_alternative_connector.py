"""Tests for the CAP-12-03-07-03-03-03E alternative connector families."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.north_w6_alternative_connector import (
    FAMILY_C,
    dubins_candidate,
    evaluate_alternative_candidate,
    generate_alternative_candidates,
    intersected_cells,
)
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    Pose2D,
    SearchConfig,
    load_search_inputs,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
MERGED_DIR = (
    REPO_ROOT
    / "docs/evidence/cap-12-03-07-03-03-03c/required_region_merged_r1"
)
BEST_CANDIDATE_ID = (
    "ALT_C_RL_d-35_r14.50_r23.00_l0.00_offline_l+0.000_t-0.150"
)


@pytest.fixture(scope="module")
def inputs():
    return load_search_inputs(corridor_evidence_dir=str(MERGED_DIR))


@pytest.fixture(scope="module")
def provenance_map():
    payload = json.loads(
        (MERGED_DIR / "cell_provenance.json").read_text(encoding="utf-8")
    )
    return {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in payload["cells"]
    }


def test_dubins_straight_line():
    start = Pose2D(0.0, 0.0, 0.0)
    target = Pose2D(10.0, 0.0, 0.0)
    candidate = dubins_candidate(start, target, 1.0, "LSL")
    assert candidate is not None
    assert candidate.path_length_m == pytest.approx(10.0)
    assert len(candidate.primitives) == 1
    end = candidate.primitives[-1].end
    assert math.hypot(end.x - target.x, end.y - target.y) < 1e-6
    assert abs(math.remainder(end.yaw_rad - target.yaw_rad, 2 * math.pi)) < 1e-6


def test_dubins_generic_pose_closes_and_is_forward_only():
    start = Pose2D(-5.1, -9.9, math.radians(-75.0))
    target = Pose2D(-8.97, -13.025, math.pi)
    candidate = dubins_candidate(start, target, 3.0, "RLR")
    assert candidate is not None
    assert all(primitive.length_m > 0.0 for primitive in candidate.primitives)
    end = candidate.primitives[-1].end
    assert math.hypot(end.x - target.x, end.y - target.y) < 1e-5
    assert abs(math.remainder(end.yaw_rad - target.yaw_rad, 2 * math.pi)) < 1e-5
    path_candidate = candidate.to_path_candidate()
    assert path_candidate.family in ("LALAL_RR", "LALAL_RL", "LALAL_LR", "LALAL_LL")


def test_generation_is_deterministic(inputs):
    first, first_failures = generate_alternative_candidates(inputs)
    second, second_failures = generate_alternative_candidates(inputs)
    assert first_failures == second_failures
    assert [item.candidate_id for item in first] == [
        item.candidate_id for item in second
    ]
    assert len(first) > 0
    assert any(item.search_family == FAMILY_C for item in first)


def test_best_unknown_candidate_is_evidence_limited(inputs, provenance_map):
    candidates, _ = generate_alternative_candidates(inputs)
    candidate = next(
        item for item in candidates if item.candidate_id == BEST_CANDIDATE_ID
    )
    record = evaluate_alternative_candidate(
        inputs,
        candidate,
        SearchConfig(),
        provenance_map=provenance_map,
    )
    # CAP-SIM-LOOP-18-WP1: the pinned candidate's r2=3.00 m arc needs the
    # full 45 deg model limit, above the 40.5 deg commandable limit
    # (MAX_STEER_EFF * STEER_COMMAND_LIMIT) the connector evaluator now
    # enforces, so it is steering-infeasible first; hard failures take
    # precedence over the UNKNOWN classification. The evidence-limited
    # signals it was pinned for are still all reported below.
    assert record["classification"] == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert any(
        failure.startswith("steering_limit_exceeded")
        for failure in record["hard_failures"]
    )
    assert record["known_obstacle_cell_count"] == 0
    assert record["outside_coverage_pose_count"] == 0
    assert record["unknown_cell_count"] > 0
    assert record["gap_unknown_cell_count"] > 0
    assert record["forward_only"] is True
    assert record["footprint_validation"] == "COMPLETE_WITHIN_COVERAGE"
    assert (
        record["endpoint_footprint"]["status"]
        == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    )
    assert record["alignment_compatibility"]["within_tolerances"] is True
    assert (
        record["entry_compatibility"]["status"]
        == "GEOMETRIC_COMPATIBLE_PENDING_KINEMATIC_VALIDATION"
    )


def test_unknown_never_becomes_feasible(inputs, provenance_map):
    candidates, _ = generate_alternative_candidates(inputs)
    config = SearchConfig()
    sample = candidates[:8]
    for candidate in sample:
        record = evaluate_alternative_candidate(
            inputs,
            candidate,
            config,
            provenance_map=provenance_map,
        )
        if record["unknown_cell_count"]:
            assert record["classification"] != CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        if record["known_obstacle_cell_count"]:
            assert (
                record["classification"]
                == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
            )


def test_intersected_cells_matches_grid(inputs):
    start = inputs.w6.start
    cells = intersected_cells(inputs, start.x, start.y, start.yaw_rad)
    assert cells
    for ix, iy, status in cells:
        assert status == inputs.cells.status(ix, iy)
        assert 0 <= ix < inputs.cells.nx
        assert 0 <= iy < inputs.cells.ny
