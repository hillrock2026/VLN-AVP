"""Focused tests for the CAP-12-03-07-03-03-03H eastward-sweep search.

Offline only: these tests read the F merged evidence and exercise the unchanged
03B/03E evaluator. They never connect to CARLA or Taichu.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import math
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
    sample_primitives,
)
from vln.carla.north_w6_eastward_sweep import (
    FAMILIES,
    FIXED_ENDPOINT_ID,
    MAX_CANDIDATES,
    build_eastward_lead,
    generate_eastward_sweep_candidates,
    report_lead_sweep_geometry,
    task_input_fingerprint,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
C03 = REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
G_DIR = C03 / "03g-obstacle-aware-route-search-01"
SCRIPT = REPO_ROOT / "scripts/cap12030703303h_eastward_sweep.py"
F_CELLS = {"x43_y13", "x43_y14", "x44_y12"}

#: SHA-256 values recorded by the 03G execution manifest for the F evidence.
F_MERGED_SHA256 = {
    "path_corridor_classification.json": (
        "e451c007901afe10f993eb3db7e2e8a8465dd6ed7b3d0fe9200f8917740ffc39"
    ),
    "corridor_geometry.json": (
        "bc4d634c10022f6fc67f380f3f86288d429e03aac94eafb6fe72f119ce1470d9"
    ),
    "cell_provenance.json": (
        "92b431bedb126f95d56b0ed387ab55927cf2d20c5d589ab47a6078524ecf270a"
    ),
    "merge_summary.json": (
        "c11c75e94f5d5d75b7976db5e69b23d1d877e02f7fa5f610ada5c2a120fedffa"
    ),
    "merge_manifest.json": (
        "2740996d4a3f2589881d23da5a20e54f0edc73bbe481a0e4c74f6784a98bf6b1"
    ),
}


def _load_driver():
    spec = importlib.util.spec_from_file_location("h_eastward_driver", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def driver():
    return driver_module()


@pytest.fixture(scope="module")
def inputs():
    return load_search_inputs(corridor_evidence_dir=str(F_MERGED))


@pytest.fixture(scope="module")
def provenance():
    payload = json.loads(
        (F_MERGED / "cell_provenance.json").read_text(encoding="utf-8")
    )
    return {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in payload["cells"]
    }


@pytest.fixture(scope="module")
def generated(inputs):
    return generate_eastward_sweep_candidates(inputs)


@pytest.fixture(scope="module")
def evaluated(inputs, provenance, generated):
    candidates, _ = generated
    config = SearchConfig()
    records = {}
    for candidate in candidates:
        record = evaluate_alternative_candidate(
            inputs, candidate, config, provenance_map=provenance
        )
        primitive_metadata = [item.to_metadata() for item in candidate.primitives]
        forward = driver_module().forward_only_check(
            inputs, candidate, primitive_metadata
        )
        downstream = driver_module().downstream_check(
            inputs, candidate, record, config
        )
        blocking, primary = driver_module().classify_record(
            record, forward, downstream
        )
        records[candidate.candidate_id] = {
            "candidate": candidate,
            "record": record,
            "forward": forward,
            "downstream": downstream,
            "blocking": blocking,
            "primary": primary,
        }
    return records


_DRIVER = None


def driver_module():
    global _DRIVER
    if _DRIVER is None:
        _DRIVER = _load_driver()
    return _DRIVER


def test_generation_is_deterministic(inputs):
    first, first_meta = generate_eastward_sweep_candidates(inputs)
    second, second_meta = generate_eastward_sweep_candidates(inputs)
    assert first_meta == second_meta
    assert [item.candidate_id for item in first] == [
        item.candidate_id for item in second
    ]
    for left, right in zip(first, second):
        assert [p.to_metadata() for p in left.primitives] == [
            p.to_metadata() for p in right.primitives
        ]


def test_candidate_count_is_bounded(generated):
    candidates, metadata = generated
    assert 0 < len(candidates) <= MAX_CANDIDATES
    assert len(candidates) == 24
    assert metadata["attempt_count"] == 30
    assert metadata["generated_count"] == 24
    assert metadata["generation_failures"] == {
        "A:sweep:negative_middle_straight": 2,
        "B:sweep:negative_middle_straight": 4,
    }
    assert set(metadata["families"]) == set(FAMILIES)
    assert all(count > 0 for count in metadata["families"].values())


def test_start_pose_and_endpoint_are_fixed(inputs, generated):
    candidates, _ = generated
    start = inputs.w6.start
    endpoint = next(
        item for item in inputs.w6.endpoints if item.endpoint_id == FIXED_ENDPOINT_ID
    )
    for candidate in candidates:
        first = candidate.primitives[0].start
        assert math.hypot(first.x - start.x, first.y - start.y) <= 1e-9
        assert abs(math.remainder(first.yaw_rad - start.yaw_rad, 2 * math.pi)) <= 1e-9
        last = candidate.primitives[-1].end
        assert math.hypot(last.x - endpoint.x, last.y - endpoint.y) <= 1e-6
        assert abs(math.remainder(last.yaw_rad - endpoint.yaw_rad, 2 * math.pi)) <= 1e-6
        assert candidate.endpoint_id == FIXED_ENDPOINT_ID


def test_target_bay_identity_is_fixed(inputs, generated, evaluated):
    candidates, _ = generated
    endpoint = next(
        item for item in inputs.w6.endpoints if item.endpoint_id == FIXED_ENDPOINT_ID
    )
    target_center = inputs.w6.target_center_xy
    target_heading = inputs.w6.target_heading_rad
    for candidate in candidates:
        # The connector target is the legal pre-entry endpoint, which stays
        # inside the bay's alignment tolerance; the bay itself is unchanged.
        assert candidate.target.x == pytest.approx(endpoint.x, abs=1e-9)
        assert candidate.target.y == pytest.approx(endpoint.y, abs=1e-9)
        assert candidate.target.yaw_rad == pytest.approx(target_heading)
    for item in evaluated.values():
        downstream = item["downstream"]
        assert downstream["bay_identity"]["target_center_xy_m"] == [
            round(value, 6) for value in target_center
        ]
        assert downstream["bay_identity"]["target_inside_center_region"] is True
        assert (
            downstream["bay_identity"]["target_footprint_inside_usable_region"]
            is True
        )


def test_lead_is_eastward_and_returns_to_start_heading(inputs, generated):
    candidates, _ = generated
    start = inputs.w6.start
    for candidate in candidates:
        params = candidate.parameters
        assert params["lead_displacement"]["eastward_m"] > 0.0
        lead_end = params["lead_end_pose"]
        assert lead_end["yaw_deg"] == pytest.approx(math.degrees(start.yaw_rad))
        geometry = params["sweep_geometry"]
        assert geometry["sweep_arc_present"] is True
        assert geometry["radius_m"] >= inputs.w6.min_legal_radius_m - 1e-9


def test_full_footprint_pose_records_agree_with_evaluator(inputs, evaluated):
    driver = driver_module()
    config = SearchConfig()
    for item in evaluated.values():
        candidate = item["candidate"]
        record = item["record"]
        poses = driver.pose_footprint_checks(inputs, candidate, config)
        assert len(poses) == record["sample_count"]
        known_cells = set()
        unknown_cells = set()
        for pose in poses:
            known_cells.update(pose["known_cells"])
            unknown_cells.update(pose["unknown_cells"])
            assert pose["cells_intersected"] == (
                pose["cells_clear"] + pose["cells_known"] + pose["cells_unknown"]
            )
        known = sorted(
            cell["cell_id"] for cell in record["known_obstacle_cells"]
        )
        assert sorted(known_cells) == known
        assert len(unknown_cells) == record["unknown_cell_count"]
        assert (
            sum(1 for pose in poses if pose["cells_known"] > 0)
            == record["known_obstacle_pose_count"]
        )


def test_unknown_and_known_are_fail_closed(evaluated):
    for item in evaluated.values():
        record = item["record"]
        assert record["classification"] != CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        if record["known_obstacle_cell_count"]:
            assert record["classification"] == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
        elif record["unknown_cell_count"]:
            assert record["classification"] == CLASS_UNKNOWN
        assert item["blocking"]
        assert "UNKNOWN" in item["blocking"]
        if record["known_obstacle_cell_count"]:
            assert "INFEASIBLE_KNOWN_OBSTACLE" in item["blocking"]


def test_outside_grid_is_a_blocking_class(driver):
    synthetic = {
        "hard_failures": [],
        "unknown_reasons": ["footprint_outside_cell_coverage"],
        "unknown_cell_count": 0,
        "unknown_pose_count": 1,
        "outside_coverage_pose_count": 3,
        "classification": CLASS_UNKNOWN,
    }
    forward = {"status": "FORWARD_ONLY_VALID"}
    downstream = {"status": "GEOMETRIC_CONTINUITY_VALID"}
    blocking, primary = driver.classify_record(synthetic, forward, downstream)
    assert "OUTSIDE_GRID" in blocking
    assert primary == "OUTSIDE_GRID"


def test_boundary_failure_is_a_blocking_class(driver):
    synthetic = {
        "hard_failures": ["west_wall_clearance_below_required"],
        "unknown_reasons": [],
        "unknown_cell_count": 0,
        "unknown_pose_count": 0,
        "outside_coverage_pose_count": 0,
        "classification": CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    }
    blocking, primary = driver.classify_record(
        synthetic,
        {"status": "FORWARD_ONLY_VALID"},
        {"status": "GEOMETRIC_CONTINUITY_VALID"},
    )
    assert "INFEASIBLE_BOUNDARY" in blocking
    assert primary == "INFEASIBLE_BOUNDARY"


def test_clearances_keep_production_thresholds(inputs, evaluated):
    for item in evaluated.values():
        record = item["record"]
        assert record["min_obstacle_clearance_m"] is not None
        assert (
            record["min_obstacle_clearance_m"]
            >= inputs.w6.tolerances.obstacle_clearance_m - 1e-9
        )
        assert record["min_boundary_clearance_m"] is not None
        assert (
            record["min_boundary_clearance_m"]
            >= inputs.w6.tolerances.obstacle_clearance_m - 1e-9
        )
        assert not any(
            failure.startswith(("obstacle_clearance_below_required:", "west_wall_clearance_below_required", "wheel_stop_clearance_below_required"))
            for failure in record["hard_failures"]
        )


def test_forward_only_and_primitive_transitions(inputs, evaluated):
    for item in evaluated.values():
        forward = item["forward"]
        assert forward["status"] == "FORWARD_ONLY_VALID"
        assert forward["all_primitive_lengths_positive"] is True
        assert forward["no_reverse_segment"] is True
        assert forward["joints_continuous"] is True
        assert forward["max_joint_position_gap_m"] <= 1e-7
        assert forward["max_joint_heading_gap_deg"] <= 1e-7
        assert forward["steering_within_limit"] is True
        assert forward["curvature_within_min_radius"] is True
        assert not item["record"]["hard_failures"] or all(
            "discontinuity" not in failure
            for failure in item["record"]["hard_failures"]
        )


def test_endpoint_tolerance_and_alignment_compatibility(inputs, evaluated):
    endpoint = next(
        item for item in inputs.w6.endpoints if item.endpoint_id == FIXED_ENDPOINT_ID
    )
    for item in evaluated.values():
        alignment = item["record"]["alignment_compatibility"]
        assert alignment["endpoint_id"] == FIXED_ENDPOINT_ID
        assert abs(alignment["longitudinal_error_m"]) <= (
            inputs.w6.tolerances.longitudinal_m + 1e-9
        )
        assert abs(alignment["lateral_error_m"]) <= (
            inputs.w6.tolerances.lateral_m + 1e-9
        )
        assert alignment["heading_error_deg"] <= (
            inputs.w6.tolerances.heading_deg + 1e-9
        )
        assert alignment["endpoint_footprint_status"] == (
            CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        )
        connector_to_alignment = item["downstream"]["connector_to_alignment"]
        assert connector_to_alignment["status"] == "GEOMETRIC_CONTINUITY_VALID"
        assert connector_to_alignment["endpoint_in_legal_grid"] is True
        assert connector_to_alignment["final_pose_matches_endpoint"] is True
        assert connector_to_alignment["final_heading_matches_target"] is True
        assert item["candidate"].primitives[-1].end.x == pytest.approx(
            endpoint.x, abs=1e-6
        )


def test_alignment_to_entry_is_pending_not_claimed(evaluated):
    for item in evaluated.values():
        handoff = item["downstream"]["alignment_to_entry"]
        assert handoff["status"].startswith("PENDING")
        assert handoff["entry_route_defined_offline"] is False
        assert handoff["not_verifiable_offline"]
        assert item["downstream"]["status"] == "GEOMETRIC_CONTINUITY_VALID"


def test_final_classification_rules(evaluated):
    driver = driver_module()
    for item in evaluated.values():
        record = item["record"]
        blocking = item["blocking"]
        primary = item["primary"]
        if (
            record["known_obstacle_cell_count"] == 0
            and record["unknown_cell_count"] == 0
            and record["outside_coverage_pose_count"] == 0
        ):
            assert primary == "GEOMETRICALLY_FEASIBLE_PENDING_KINEMATIC_VALIDATION"
        else:
            assert primary != "GEOMETRICALLY_FEASIBLE_PENDING_KINEMATIC_VALIDATION"
        assert primary in driver.PRIMARY_PRIORITY or primary == "GEOMETRICALLY_FEASIBLE_PENDING_KINEMATIC_VALIDATION"
        # Multiple reasons are preserved, not collapsed to the first one.
        if record["known_obstacle_cell_count"] and record["unknown_cell_count"]:
            assert "INFEASIBLE_KNOWN_OBSTACLE" in blocking
            assert "UNKNOWN" in blocking


def test_every_eastward_candidate_clears_the_f_cells_but_hits_c02(
    inputs, evaluated
):
    """Fixed-scene property: the lead solves F but enters the C02 cluster."""

    for item in evaluated.values():
        known = {
            cell["cell_id"] for cell in item["record"]["known_obstacle_cells"]
        }
        assert known & F_CELLS == set(), item["candidate"].candidate_id
        assert known, item["candidate"].candidate_id
        assert all(cell.startswith(("x81_", "x82_", "x83_", "x84_", "x85_", "x86_", "x87_")) for cell in known)


def test_shift_window_is_empty(inputs, driver, evaluated):
    reference_candidate = None
    from vln.carla.north_w6_obstacle_aware_search import (
        REFERENCE_CANDIDATE_ID,
        generate_obstacle_aware_candidates,
    )

    candidates, _ = generate_obstacle_aware_candidates(inputs)
    reference_candidate = next(
        item for item in candidates if item.candidate_id == REFERENCE_CANDIDATE_ID
    )
    record = evaluate_alternative_candidate(
        inputs,
        reference_candidate,
        SearchConfig(),
        provenance_map={
            (cell["merged_ix"], cell["merged_iy"]): cell
            for cell in json.loads(
                (F_MERGED / "cell_provenance.json").read_text(encoding="utf-8")
            )["cells"]
        },
    )
    window = driver.corridor_window_analysis(
        inputs, reference_candidate, record, scan_step_m=0.05
    )
    assert window["first_shift_that_hits_c02_known_m"] is not None
    assert window["first_shift_with_f_cells_clear_m"] is not None
    assert (
        window["first_shift_that_hits_c02_known_m"]
        < window["first_shift_with_f_cells_clear_m"]
    )
    assert window["shift_window"]["empty"] is True
    assert window["first_shift_with_zero_unknown_m"] is None
    assert window["minimum_unknown_cell_count_over_scan"] > 0


def test_loop_bottom_strip_is_too_narrow(inputs, driver, generated, evaluated):
    geometries = [
        report_lead_sweep_geometry(item["candidate"].primitives)
        for item in evaluated.values()
    ]
    strip = driver.south_strip_analysis(inputs, geometries)
    assert strip["clear_width_is_sufficient"] is False
    assert strip["widest_available_clear_width_m"] < strip["required_clear_width_m"]
    assert strip["shortfall_m"] > 0.0


def test_north_sweep_topology_is_not_constructible(inputs, driver):
    result = driver.north_sweep_check(inputs)
    assert result["attempt_count"] == 96
    assert result["constructed_count"] == 0
    assert set(result["outcome_counts"]) <= {
        "negative_middle_straight",
        "negative_final_straight",
        "degenerate_middle_heading",
    }


def test_lead_builder_rejects_illegal_parameters(inputs):
    from vln.carla.north_w6_connector_search import Pose2D

    start = inputs.w6.start
    pose = Pose2D(start.x, start.y, start.yaw_rad)
    with pytest.raises(ValueError):
        build_eastward_lead(pose, angle_deg=0.0, straight_m=1.0, radius_m=3.0, min_radius_m=3.0)
    with pytest.raises(ValueError):
        build_eastward_lead(pose, angle_deg=30.0, straight_m=1.0, radius_m=2.0, min_radius_m=3.0)
    with pytest.raises(ValueError):
        build_eastward_lead(pose, angle_deg=30.0, straight_m=-0.1, radius_m=3.0, min_radius_m=3.0)
    primitives, end = build_eastward_lead(
        pose, angle_deg=15.0, straight_m=0.0, radius_m=3.0, min_radius_m=3.0
    )
    assert len(primitives) == 2
    assert end.x > pose.x


def test_task_input_fingerprint_is_stable(inputs):
    first = task_input_fingerprint(inputs)
    second = task_input_fingerprint(inputs)
    assert first == second
    assert first["start_pose"]["x"] == -5.1
    assert first["fixed_endpoint"]["endpoint_id"] == FIXED_ENDPOINT_ID
    assert first["footprint"]["length_m"] == 5.006
    assert first["min_legal_radius_m"] == 3.0
    assert first["cell_grid"]["cell_count"] == 8320


def test_historical_f_evidence_is_unmodified():
    for name, expected in F_MERGED_SHA256.items():
        path = F_MERGED / name
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        assert digest == expected, f"{name} changed"
    manifest = json.loads(
        (G_DIR / "03g_execution_manifest.json").read_text(encoding="utf-8")
    )
    for path, expected in manifest["inputs_sha256"].items():
        if "03f-targeted-capture-01/merged_evidence" in path:
            digest = hashlib.sha256((REPO_ROOT / path).read_bytes()).hexdigest()
            assert digest == expected


def test_sample_poses_stay_inside_the_grid(inputs, evaluated):
    config = SearchConfig()
    for item in evaluated.values():
        poses = sample_primitives(item["candidate"].primitives, config.sample_step_m)
        assert len(poses) == item["record"]["sample_count"]
        assert item["record"]["outside_coverage_pose_count"] == 0
