"""Focused tests for CAP-12-03-07-03-03-03F targeted capture and merge."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from vln.carla.north_w6_connector_search import (
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    SearchConfig,
    evaluate_candidate,
    load_search_inputs,
)
from vln.carla.north_w6_f_merge import merge_cell_status, merge_evidence
from vln.carla.north_w6_targeted_capture import (
    CANDIDATE_ID,
    MERGED_DIR,
    build_capture_plan,
    extract_target_set,
    load_candidate_record,
    verify_candidate,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
C03_DIR = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
CAPTURE_DIR = C03_DIR / "03f-targeted-capture-01"
MERGED_F_DIR = CAPTURE_DIR / "merged_evidence"


@pytest.fixture(scope="module")
def inputs():
    return load_search_inputs(corridor_evidence_dir=str(MERGED_DIR))


@pytest.fixture(scope="module")
def candidate_bundle(inputs):
    record = load_candidate_record(CANDIDATE_ID)
    candidate, checks = verify_candidate(inputs, record)
    provenance = json.loads(
        (MERGED_DIR / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance_map = {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in provenance["cells"]
    }
    targets, summary = extract_target_set(
        inputs, candidate, record, provenance_map
    )
    return record, candidate, checks, targets, summary


def test_exact_e_candidate_has_no_parameter_drift(candidate_bundle):
    record, candidate, checks, _targets, _summary = candidate_bundle
    assert all(checks.values())
    assert candidate.candidate_id == CANDIDATE_ID
    assert record["parameters"] == candidate.parameters


def test_target_set_covers_every_e_unknown_cell(candidate_bundle):
    record, _candidate, _checks, targets, summary = candidate_bundle
    assert summary["matches_e_record"] is True
    assert summary["target_count"] == 320
    assert summary["gap_target_count"] == 264
    assert summary["c02_unknown_target_count"] == 56
    assert {item["cell_index"] for item in targets} == set(
        record["unknown_cell_indices"]
    )
    assert len({item["cell_id"] for item in targets}) == len(targets)


def test_capture_plan_is_exact_and_no_broad_scan(candidate_bundle):
    _record, candidate, _checks, targets, _summary = candidate_bundle
    plan = build_capture_plan(
        load_search_inputs(corridor_evidence_dir=str(MERGED_DIR)),
        candidate,
        targets,
        plan_path=Path("/tmp/f_test_plan.json"),
    )
    assert len(plan.cells) == len(targets) == 320
    assert plan.clear_halo_cells == ()
    assert {cell.cell_id for cell in plan.cells} == {
        item["cell_id"] for item in targets
    }
    assert all(cell.role == "TARGET" for cell in plan.cells)
    assert all(cell.status_before == STATUS_UNKNOWN for cell in plan.cells)


def test_capture_plan_origin_uses_authoritative_c03_grid(candidate_bundle):
    record, candidate, _checks, targets, _summary = candidate_bundle
    inputs = load_search_inputs(corridor_evidence_dir=str(MERGED_DIR))
    plan = build_capture_plan(
        inputs,
        candidate,
        targets,
        plan_path=Path("/tmp/f_test_plan_origin.json"),
    )
    assert plan.grid_origin_m == (
        inputs.cells.origin_x,
        inputs.cells.origin_y,
    ) == (-15.6, -21.4)
    assert plan.resolution_m == pytest.approx(inputs.cells.step_m)
    assert plan.resolution_m == pytest.approx(0.2)
    assert {item["cell_index"] for item in targets} == set(
        record["unknown_cell_indices"]
    )
    for item in targets:
        assert item["x_m"] == pytest.approx(-15.6 + 0.2 * item["ix"])
        assert item["y_m"] == pytest.approx(-21.4 + 0.2 * item["iy"])
    assert len(targets) == 320


@pytest.mark.parametrize(
    ("old", "new", "merged"),
    [
        (STATUS_UNKNOWN, STATUS_CLEAR, STATUS_CLEAR),
        (STATUS_UNKNOWN, STATUS_KNOWN, STATUS_KNOWN),
        (STATUS_UNKNOWN, STATUS_UNKNOWN, STATUS_UNKNOWN),
        (STATUS_CLEAR, STATUS_UNKNOWN, STATUS_CLEAR),
        (STATUS_CLEAR, STATUS_KNOWN, STATUS_UNKNOWN),
        (STATUS_KNOWN, STATUS_CLEAR, STATUS_KNOWN),
        (STATUS_KNOWN, STATUS_UNKNOWN, STATUS_KNOWN),
        (STATUS_CLEAR, STATUS_CLEAR, STATUS_CLEAR),
        (STATUS_KNOWN, STATUS_KNOWN, STATUS_KNOWN),
    ],
)
def test_merge_rules_preserve_safety(old, new, merged):
    assert merge_cell_status(old, new)[0] == merged


def test_conflicts_are_not_last_write_wins():
    merged, reason = merge_cell_status(STATUS_CLEAR, STATUS_KNOWN)
    assert merged == STATUS_UNKNOWN
    assert reason == "OLD_CLEAR_VS_NEW_OBSTACLE_CONFLICT"
    merged, reason = merge_cell_status(STATUS_KNOWN, STATUS_CLEAR)
    assert merged == STATUS_KNOWN
    assert reason == "KNOWN_OBSTACLE_NOT_DOWNGRADED_TO_CLEAR"


@pytest.mark.skipif(not CAPTURE_DIR.exists(), reason="F capture evidence absent")
def test_merge_retains_provenance_and_changed_cells(tmp_path):
    result = merge_evidence(
        c03_dir=MERGED_DIR,
        capture_dir=CAPTURE_DIR,
        out_dir=tmp_path / "merged",
        repo_root=REPO_ROOT,
        generated_utc="2026-11-16T00:00:00+00:00",
    )
    assert result["changed_cell_count"] == 218
    assert result["conflict_cell_count"] == 0
    assert result["f_status_counts"] == {
        STATUS_CLEAR: 215,
        STATUS_KNOWN: 3,
        STATUS_UNKNOWN: 102,
    }
    provenance = json.loads(
        (tmp_path / "merged/cell_provenance.json").read_text(encoding="utf-8")
    )
    changed = [
        cell for cell in provenance["cells"]
        if cell["old_status"] != cell["new_status"]
    ]
    assert len(changed) == 218
    assert all(cell["f_target"] for cell in changed)
    assert all(cell["sources"][-1]["source"] == "f" for cell in changed)
    unknown_targets = [
        cell for cell in provenance["cells"]
        if cell["f_target"] and cell["new_status"] == STATUS_UNKNOWN
    ]
    assert len(unknown_targets) == 102
    assert all(cell["old_status"] == STATUS_UNKNOWN for cell in unknown_targets)


@pytest.mark.skipif(not MERGED_F_DIR.exists(), reason="F merged evidence absent")
def test_exact_candidate_reevaluates_deterministically(candidate_bundle):
    _record, candidate, _checks, _targets, _summary = candidate_bundle
    merged_inputs = load_search_inputs(corridor_evidence_dir=str(MERGED_F_DIR))
    first = evaluate_candidate(
        merged_inputs, candidate.to_path_candidate(), SearchConfig()
    )
    second = evaluate_candidate(
        merged_inputs, candidate.to_path_candidate(), SearchConfig()
    )
    assert first.classification == second.classification
    assert first.classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    assert first.unknown_pose_count == second.unknown_pose_count
    assert first.known_cell_pose_count == second.known_cell_pose_count
    assert first.known_cell_pose_count == 7
    assert first.unknown_pose_count == 104
    assert first.footprint_outside_cell_coverage_poses == 0
