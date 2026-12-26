"""CAP-SIM-LOOP-13-WP4-A6-A: production execution continuity (offline).

Covers pre-spawn binding validation and the single-session calibration -> Alignment
-> Entry handoff contract. No CARLA, Kernel, Taichu call or motion is created.
"""

from __future__ import annotations

import ast
import importlib.util
import json
import math
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import calibration_start_pose as cal_start
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    EVIDENCE_QUALITY_REAL,
    evaluate_steering_evidence_validity,
)
from vln.nav.binding_runtime import (
    BindingRuntimeError,
    load_binding_artifact_document,
    validate_prebound_binding,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"
NAVIGATE_SCRIPT = REPO_ROOT / "scripts" / "carla_vln_navigate.py"
ALIGN_SCRIPT = REPO_ROOT / "scripts" / "carla_cap07b03_align.py"


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


WP4A_TESTS = _load_module(
    "wp4a6a_calibration_tests",
    REPO_ROOT / "tests" / "vln" / "test_cap_sim_loop_13_wp4a_calibration_start_pose.py",
)


def _binding_document(**overrides):
    metadata = {
        "schema": "vln.parking_target_binding.v1",
        "status": "bound",
        "instruction": "请将车辆停入前方靠近出口的空闲车位",
        "round_index": 1,
        "bay_id": "bay03",
        "slot_node_id": "park_slot",
        "selected_label": "A",
        "prior_bay_id": None,
        "reason": "unified occupancy evidence: VACANT across 2 independent view(s)",
        "executable": True,
        "candidates": [
            {
                "label": "A",
                "bay_id": "bay03",
                "slot_node_id": "park_slot",
                "occupancy": "vacant",
                "visible": True,
                "side": "AHEAD",
                "bearing_deg": -29.315,
                "distance_m": 10.148,
                "image_bbox": [547.88, 225.3, 1091.54, 410.24],
            }
        ],
        "evidence": {
            "request": {
                "raw": "请将车辆停入前方靠近出口的空闲车位",
                "target_kind": "车位",
                "occupancy": "vacant",
                "side": "AHEAD",
                "landmark": "near_exit",
                "landmark_verified": False,
                "notes": [],
            },
            "target_occupancy_assessment": {
                "evidence": [
                    {"occlusion_metrics": {"floor_z": 5.78}},
                    {"occlusion_metrics": {"floor_z": 5.78}},
                ]
            },
        },
    }
    metadata.update(overrides)
    return metadata


def _write_document(tmp_path, metadata) -> Path:
    path = tmp_path / "binding.json"
    path.write_text(json.dumps(metadata, ensure_ascii=False), encoding="utf-8")
    return path


def _live_main():
    tree = ast.parse(LIVE_SCRIPT.read_text(encoding="utf-8"))
    return next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == "main"
    )


def _top_level_function(name: str, path: Path = LIVE_SCRIPT):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return next(
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )


def _call_lines(function, names: set[str]) -> dict[str, list[int]]:
    found: dict[str, list[int]] = {}
    for node in ast.walk(function):
        if not isinstance(node, ast.Call):
            continue
        name = None
        if isinstance(node.func, ast.Name):
            name = node.func.id
        elif isinstance(node.func, ast.Attribute):
            name = node.func.attr
        if name in names:
            found.setdefault(name, []).append(node.lineno)
    return found


def _runtime_dict(function):
    for node in ast.walk(function):
        if not isinstance(node, ast.Assign):
            continue
        if not any(
            isinstance(target, ast.Name) and target.id == "runtime"
            for target in node.targets
        ):
            continue
        if isinstance(node.value, ast.Dict):
            return node.value
    raise AssertionError("runtime dict assignment not found")


def _dict_keys(node: ast.Dict) -> set[str]:
    return {
        key.value
        for key in node.keys
        if isinstance(key, ast.Constant) and isinstance(key.value, str)
    }


# ---------------------------------------------------------------------------
# 1. Binding validation before spawn
# ---------------------------------------------------------------------------


def test_prebound_binding_instruction_mismatch_is_rejected(tmp_path) -> None:
    artifact, metadata = load_binding_artifact_document(
        _write_document(tmp_path, _binding_document())
    )
    with pytest.raises(BindingRuntimeError, match="instruction"):
        validate_prebound_binding(
            artifact,
            instruction="请将车辆停入右侧靠近出口的空闲车位",
            target_bay_id="bay03",
            target_slot_node_id="park_slot",
            artifact_metadata=metadata,
            expected_floor_z=5.78,
        )


def test_prebound_binding_matching_current_task_passes(tmp_path) -> None:
    artifact, metadata = load_binding_artifact_document(
        _write_document(tmp_path, _binding_document())
    )
    validation = validate_prebound_binding(
        artifact,
        instruction="请将车辆停入前方靠近出口的空闲车位",
        target_bay_id="bay03",
        target_slot_node_id="park_slot",
        artifact_metadata=metadata,
        expected_floor_z=5.78,
    )
    assert validation["ok"] is True
    assert validation["target_bay_id"] == "bay03"
    assert validation["target_slot_node_id"] == "park_slot"
    assert validation["constraints_match"] is True
    assert validation["direction_checked"] is True
    assert validation["floor_checked"] is True


def test_prebound_binding_rejects_identity_direction_and_floor_conflicts(
    tmp_path,
) -> None:
    artifact, metadata = load_binding_artifact_document(
        _write_document(tmp_path, _binding_document())
    )
    with pytest.raises(BindingRuntimeError, match="target|identity"):
        validate_prebound_binding(
            artifact,
            instruction="请将车辆停入前方靠近出口的空闲车位",
            target_bay_id="bay11",
            target_slot_node_id="bay11_slot",
            artifact_metadata=metadata,
            expected_floor_z=5.78,
        )
    wrong_direction = _binding_document()
    wrong_direction["candidates"][0]["side"] = "LEFT"
    wrong_direction["evidence"]["request"]["side"] = "LEFT"
    artifact, metadata = load_binding_artifact_document(
        _write_document(tmp_path, wrong_direction)
    )
    with pytest.raises(BindingRuntimeError, match="evidence|direction"):
        validate_prebound_binding(
            artifact,
            instruction="请将车辆停入前方靠近出口的空闲车位",
            target_bay_id="bay03",
            target_slot_node_id="park_slot",
            artifact_metadata=metadata,
            expected_floor_z=5.78,
        )
    wrong_floor = _binding_document()
    wrong_floor["evidence"]["target_occupancy_assessment"]["evidence"][0][
        "occlusion_metrics"
    ]["floor_z"] = 4.0
    artifact, metadata = load_binding_artifact_document(
        _write_document(tmp_path, wrong_floor)
    )
    with pytest.raises(BindingRuntimeError, match="floor"):
        validate_prebound_binding(
            artifact,
            instruction="请将车辆停入前方靠近出口的空闲车位",
            target_bay_id="bay03",
            target_slot_node_id="park_slot",
            artifact_metadata=metadata,
            expected_floor_z=5.78,
        )


def test_live_parking_validates_prebound_binding_before_carla_spawn() -> None:
    main = _live_main()
    calls = _call_lines(
        main,
        {
            "validate_prebound_binding",
            "Session",
            "spawn_vehicle",
            "_start_planner_bridge",
        },
    )
    validation_line = min(calls["validate_prebound_binding"])
    assert validation_line < min(calls["Session"])
    assert validation_line < min(calls["spawn_vehicle"])
    assert validation_line < min(calls["_start_planner_bridge"])


def test_navigate_requires_task_instruction_and_validates_binding() -> None:
    source = NAVIGATE_SCRIPT.read_text(encoding="utf-8")
    assert (
        "--target-binding-json requires --parking-instruction"
        in source
    )
    assert "validate_prebound_binding(" in source


# ---------------------------------------------------------------------------
# 2. Single-session calibration -> Alignment -> Entry continuity
# ---------------------------------------------------------------------------


def test_live_parking_alignment_and_entry_keep_session_and_ego() -> None:
    main = _live_main()
    alignment = _top_level_function("_run_alignment")
    keys = _dict_keys(_runtime_dict(alignment))
    assert {"session", "ego", "host_session_id", "keep_runtime"} <= keys
    calls = _call_lines(main, {"_run_alignment", "main"})
    entry_call_line = max(calls["main"])
    alignment_call_line = min(calls["_run_alignment"])
    assert alignment_call_line < entry_call_line

    assign_lines = [
        node.lineno
        for node in ast.walk(main)
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Attribute)
        and isinstance(target.value, ast.Name)
        and target.value.id == "align03"
        and target.attr == "SESSION_ID"
    ]
    assert assign_lines and min(assign_lines) < alignment_call_line

    entry_assign_lines = [
        node.lineno
        for node in ast.walk(main)
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Attribute)
        and isinstance(target.value, ast.Name)
        and target.value.id == "entry04"
        and target.attr == "SESSION_ID"
    ]
    assert entry_assign_lines and min(entry_assign_lines) < entry_call_line

    runtime_dicts = [
        node.value
        for node in ast.walk(main)
        if isinstance(node, ast.keyword)
        and node.arg == "runtime"
        and isinstance(node.value, ast.Dict)
    ]
    entry_runtime = next(
        node
        for node in runtime_dicts
        if {"session", "ego"} <= _dict_keys(node)
    )
    assert {"session", "ego"} <= _dict_keys(entry_runtime)


def test_live_parking_verifies_calibration_pose_handoff_before_entry() -> None:
    main = _live_main()
    calls = _call_lines(
        main,
        {
            "verify_calibration_pose_handoff",
            "main",
            "_run_alignment",
        },
    )
    handoff_line = min(calls["verify_calibration_pose_handoff"])
    entry_call_line = max(calls["main"])
    assert min(calls["_run_alignment"]) < handoff_line < entry_call_line


def test_approach_is_not_repeated_after_calibration_alignment() -> None:
    main = _live_main()
    calls = _call_lines(
        main, {"_run_approach", "_run_alignment", "_run_entry_restaging"}
    )
    assert len(calls["_run_approach"]) == 1
    assert len(calls["_run_alignment"]) == 1
    assert len(calls["_run_entry_restaging"]) == 1
    assert (
        calls["_run_approach"][0]
        < calls["_run_alignment"][0]
        < calls["_run_entry_restaging"][0]
    )
    restaging = _top_level_function("_run_entry_restaging")
    restaging_calls = _call_lines(
        restaging, {"_run_approach", "_run_alignment"}
    )
    assert restaging_calls.get("_run_approach", []) == []
    assert restaging_calls.get("_run_alignment", []) == []


def test_calibration_pose_handoff_verifier_accepts_and_rejects() -> None:
    result = {
        "calibration_start_pose_continuous": {"enabled": True},
        "post_calibration_state": {
            "x": -3.811,
            "y": -16.1919,
            "yaw_rad": -1.452555,
            "frame": 1941195,
        },
        "initial_state": {
            "x": -3.811,
            "y": -16.1919,
            "yaw_rad": -1.452555,
            "frame": 1941195,
        },
        "post_calibration_state_refresh": {"ok": True},
        "calibration_post_calibration_reobservation": {
            "validation_ok": True,
            "consistency_ok": True,
        },
    }
    ok, reasons = cal_start.verify_calibration_pose_handoff(result)
    assert ok is True and reasons == []

    lost_pose = dict(result)
    lost_pose["initial_state"] = {
        "x": -4.0002,
        "y": -17.1467,
        "yaw_rad": -1.552398,
        "frame": 1940417,
    }
    ok, reasons = cal_start.verify_calibration_pose_handoff(lost_pose)
    assert ok is False
    assert any("not_passed_to_alignment" in reason for reason in reasons)

    missing_reobs = dict(result)
    missing_reobs.pop("calibration_post_calibration_reobservation")
    ok, reasons = cal_start.verify_calibration_pose_handoff(missing_reobs)
    assert ok is False
    assert "post_calibration_reobservation_missing" in reasons

    non_continuous = {"calibration_executed": False}
    assert cal_start.verify_calibration_pose_handoff(non_continuous) == (True, [])


def test_calibration_continuation_uses_live_ego_pose(
    monkeypatch, tmp_path
) -> None:
    request = WP4A_TESTS._request()
    pre = WP4A_TESTS._observation(
        request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging"
    )
    post = WP4A_TESTS._observation(
        request, frame=121, phase="post_staging"
    )
    with WP4A_TESTS.CAP08._load_align("wp4a6a_align_continuity") as align03:
        continuation = {}
        run = WP4A_TESTS._run_helper(
            align03,
            monkeypatch,
            tmp_path,
            request=request,
            pre_observation=pre,
            post_observation=post,
            continuation=continuation,
        )
    assert run.code == 0, continuation
    live_transform = run.ego.get_transform()
    assert continuation["post_state"]["x"] == pytest.approx(
        live_transform.location.x
    )
    assert continuation["post_state"]["y"] == pytest.approx(
        live_transform.location.y
    )
    assert continuation["post_state"]["yaw_rad"] == pytest.approx(
        math.radians(live_transform.rotation.yaw)
    )


def test_expired_steering_evidence_is_not_live_eligible() -> None:
    captured = (datetime.now(timezone.utc) - timedelta(seconds=3700)).isoformat()
    evidence = ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("fixture-transactions",),
        quality=EVIDENCE_QUALITY_REAL,
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.1, 0.15),
        sample_count=300,
        high_command_sample_count=300,
        response_ratio_low=0.79,
        response_ratio_median=0.85,
        response_ratio_high=0.95,
        max_observed_command=0.9,
        notes="expired evidence fixture",
        scope_notes="offline",
        captured_at=captured,
        source_episode_id="expired-run",
        source_telemetry_ref="fixture-transactions",
        measurement_method="fixture",
        support_envelope_deg=31.995,
    )
    validity = evaluate_steering_evidence_validity(
        evidence,
        expectation=SimpleNamespace(
            vehicle_id="vehicle.dodge.charger",
            map_name="Carla/Maps/UndergroundCarPark",
            episode_id=None,
        ),
    )
    assert validity.live_eligible is False
    assert validity.freshness_ok is False
    assert "evidence_expired" in validity.reasons


def test_kernel_authorization_failure_stops_without_motion(
    monkeypatch, tmp_path
) -> None:
    request = WP4A_TESTS._request()
    pre = WP4A_TESTS._observation(
        request, x=-1.0, y=-10.0, yaw_rad=0.0, frame=100, phase="pre_staging"
    )
    post = WP4A_TESTS._observation(request, frame=121, phase="post_staging")
    with WP4A_TESTS.CAP08._load_align("wp4a6a_align_kernel_denied") as align03:
        run = WP4A_TESTS._run_helper(
            align03,
            monkeypatch,
            tmp_path,
            request=request,
            pre_observation=pre,
            post_observation=post,
            execution_result={
                "ok": False,
                "reason": "kernel_authorization_denied",
                "state": {"x": -1.0, "y": -10.0, "speed": 0.0},
                "record": {"ok": False},
            },
        )
    assert run.code == 3
    assert run.result["status"] == "SAFE_STOP"
    assert "calibration_staging_execution_failed" in run.result["error"]
    assert run.acquisition_calls == []
    assert run.ego.get_transform().location.x == pytest.approx(-1.0)
    assert run.ego.get_transform().location.y == pytest.approx(-10.0)
