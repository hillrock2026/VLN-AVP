"""CAP-18.03-02-03: expanded discovery, identity dedupe and route results."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from vln.carla.scene_expansion import (
    EXPANSION_CANDIDATE_CONFIG,
    geometry_identity_match,
)
from vln.carla.scene_snapshot import load_scene_snapshot

REPO_ROOT = Path(__file__).resolve().parents[2]
OUT = REPO_ROOT / "artifacts/cap-18-03-02-03"
SOURCE = REPO_ROOT / "artifacts/cap-18-03-02-02"


def test_identity_match_uses_measured_geometry():
    first = {
        "center_xy_m": [1.0, -21.0],
        "heading_deg": 0.0,
        "length_m": 6.0,
        "width_m": 2.7,
    }
    near = {
        "center_xy_m": [1.2, -21.1],
        "heading_deg": 1.0,
        "length_m": 6.1,
        "width_m": 2.7,
    }
    far = {
        "center_xy_m": [3.0, -21.0],
        "heading_deg": 0.0,
        "length_m": 6.0,
        "width_m": 2.7,
    }
    assert geometry_identity_match(first, near)
    assert not geometry_identity_match(first, far)


def test_expansion_config_only_changes_candidate_density():
    forbidden = {
        "body_clearance_m",
        "bay_length_range_m",
        "bay_width_range_m",
        "support_margin_m",
        "support_angle_tolerance_deg",
        "approach_min_depth_m",
        "ground_max_thickness_m",
    }
    assert not (set(EXPANSION_CANDIDATE_CONFIG) & forbidden)
    assert EXPANSION_CANDIDATE_CONFIG["center_step_cells"] == 1


def test_expanded_inventory_preserves_unknown_and_outside_states():
    path = OUT / "expanded_inventory.json"
    if not path.is_file():
        pytest.skip("expanded inventory artifact is absent")
    payload = json.loads(path.read_text(encoding="utf-8"))
    summary = payload["summary"]
    allowed = {
        "CLEAR_AT_TESTED_QUERY",
        "OCCUPIED",
        "UNKNOWN",
        "OUTSIDE_COVERAGE",
    }
    for record in payload["successor_inventory"]["records"]:
        assert record["occupancy_status"] in allowed
        if record["occupancy_status"] == "UNKNOWN":
            assert record["occupancy_status"] != "CLEAR_AT_TESTED_QUERY"
    assert summary["new_target_count"] > 0
    assert summary["deduped_against_previous_count"] > 0
    assert summary["no_safety_threshold_changed"] is True


def test_expanded_dedupe_has_no_duplicate_target_identities():
    path = OUT / "expanded_inventory.json"
    if not path.is_file():
        pytest.skip("expanded inventory artifact is absent")
    payload = json.loads(path.read_text(encoding="utf-8"))
    new_ids = payload["new_target_ids"]
    assert len(new_ids) == len(set(new_ids))
    previous = {
        item["matched_previous_target_id"] for item in payload["dedupe"]
    }
    assert not (set(new_ids) & previous)


def test_real_expanded_route_run_is_read_only_and_not_feasible():
    summary_path = OUT / "summary.json"
    route_path = OUT / "route_discovery.json"
    if not summary_path.is_file() or not route_path.is_file():
        pytest.skip("real expanded route artifact is absent")
    summary = json.loads(summary_path.read_text(encoding="utf-8"))
    assert summary["task_id"] == "CAP-18.03-02-03"
    assert summary["safety"]["kernel_session"] == "ABSENT_BY_DESIGN"
    assert summary["safety"]["permit"] == "ABSENT_BY_DESIGN"
    assert summary["safety"]["parking_move"] == "NOT_CALLED"
    assert summary["safety"]["apply_control"] is False
    assert summary["ego_source"]["no_transform_modification"] is True
    route = json.loads(route_path.read_text(encoding="utf-8"))
    for item in route["results"]:
        if item["route_feasible"]:
            assert item["validation_ok"] is True
            assert item["assessment"]["route_state"] == "OBSERVED_CLEAR"
        else:
            assert item["route_feasible"] is False


def test_expanded_model_is_from_same_real_snapshot():
    if not (SOURCE / "scene_snapshot.json").is_file():
        pytest.skip("source snapshot is absent")
    from vln.carla.scene_geometry import load_scene_geometry

    snapshot = load_scene_snapshot(SOURCE / "scene_snapshot.json")
    model_path = OUT / "expanded_geometry_model.json"
    if not model_path.is_file():
        pytest.skip("expanded model is absent")
    model = load_scene_geometry(model_path)
    assert model.snapshot_id == snapshot.snapshot_id
    assert len(model.candidates) > 0