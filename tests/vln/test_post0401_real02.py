"""Narrow tests for POST-04-01-REAL-02 bookkeeping and verdict logic.

No CARLA, no Taichu, no model mock. The tests prove the bookkeeping and result
mapping; they do not claim a real observation or a real model answer.
"""

from __future__ import annotations

import math
import tempfile
from pathlib import Path

import pytest

from vln.carla.parking_entities import CameraPose
from vln.nav.post0401_validation import (
    RESULT_BLOCKED,
    RESULT_FAILED,
    RESULT_PARTIAL,
    RESULT_PASS_BINDING,
    RESULT_SAFE_REFUSAL,
    VIEW_EAST,
    VIEW_SOUTH,
    VIEWS,
    audit_experiment_source,
    build_request_record,
    build_response_record,
    classify_experiment,
    cleanup_assessment,
    local_camera_transform,
    view_identity_and_occupancy,
)

EGO = CameraPose(-5.0997, -9.9013, 5.7848, -75.0001, 0.2054, 0.0036)


def test_view_constants_match_geo01():
    assert VIEW_EAST["name"] == "east"
    assert VIEW_EAST["geo01_candidate_index"] == 200161
    assert VIEW_EAST["position"] == (-2.5, -21.14, 7.53)
    assert VIEW_EAST["yaw_deg"] == 180.0
    assert VIEW_EAST["pitch_deg"] == -18.353
    assert VIEW_EAST["geo01_combined_occlusion_ratio"] == 0.014583

    assert VIEW_SOUTH["name"] == "south"
    assert VIEW_SOUTH["geo01_candidate_index"] == 405
    assert VIEW_SOUTH["position"] == (-8.3353, -25.4867, 8.28)
    assert VIEW_SOUTH["yaw_deg"] == 97.0
    assert VIEW_SOUTH["pitch_deg"] == -24.2678
    assert VIEW_SOUTH["geo01_combined_occlusion_ratio"] == 0.007292

    distance = math.dist(VIEW_EAST["position"], VIEW_SOUTH["position"])
    assert distance > 5.0


@pytest.mark.parametrize("view", VIEWS, ids=[item["name"] for item in VIEWS])
def test_local_camera_transform_reproduces_requested_pose(view):
    local = local_camera_transform(EGO, view)
    delta = local["delta"]
    assert delta["position_error_m"] <= 0.02
    assert abs(delta["dyaw_deg"]) <= 0.10
    assert abs(delta["dpitch_deg"]) <= 0.10
    assert abs(delta["droll_deg"]) <= 0.30
    assert delta["within_tolerance"]
    assert local["local_offset"] != [0.0, 0.0, 0.0]
    assert local["requested_world_pose"]["x"] == view["position"][0]


def _record() -> dict:
    return {
        "camera": {
            "role_name": "vln_cap07a_bind_cam",
            "image_frame": 101,
            "world_transform": {"x": -2.5, "y": -21.14, "z": 7.53},
            "raw_png": "east/raw.png",
            "raw_png_sha256": "a" * 64,
        },
        "ego_pose": {"x": -5.0997, "y": -9.9013, "z": 5.7848},
        "overlay_png": "east/overlay.png",
        "overlay_png_sha256": "b" * 64,
        "projected": [
            {"bay_id": "bay03", "label": "A", "all_in_frame": True},
            {"bay_id": "bay11", "label": "B", "all_in_frame": True},
        ],
        "binding": {
            "status": "bound",
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "selected_label": "A",
            "candidates": [
                {"bay_id": "bay03", "label": "A", "occupancy": "vacant"},
                {"bay_id": "bay11", "label": "B", "occupancy": "occupied"},
            ],
        },
        "parse": {
            "ok": True,
            "occupancies": {"A": "vacant", "B": "occupied"},
            "selected": "A",
        },
        "model_text": "A: 空闲\nB: 占用\nSelected: A",
    }


def _identity_meta(status: str = "CONFIRMED") -> dict:
    return {
        "parking_bay_id": "bay03",
        "slot_node_id": "park_slot",
        "label": "A",
        "frame_id": 101,
        "identity_status": status,
        "all_corners_in_frame": True,
    }


def _evidence_meta(acceptance: str = "ACCEPTED") -> dict:
    return {
        "parking_bay_id": "bay03",
        "slot_node_id": "park_slot",
        "occupancy": "vacant",
        "acceptance_status": acceptance,
        "exclusion_reasons": [] if acceptance == "ACCEPTED" else ["TARGET_REGION_OCCLUDED"],
        "identity_status": "CONFIRMED",
        "occlusion_metrics": {"critical_occluded_ratio": 0.0, "verified": True},
    }


def _binding_meta(status: str = "bound", bay: str = "bay03") -> dict:
    return {
        "status": status,
        "bay_id": bay,
        "slot_node_id": "park_slot",
        "selected_label": "A" if bay == "bay03" else "B",
    }


def test_identity_and_occupancy_are_separate_and_raw_output_is_kept():
    record = _record()
    summary = view_identity_and_occupancy(
        record=record,
        evidence_metadata=_evidence_meta(),
        identity_metadata=_identity_meta(),
        binding_metadata=_binding_meta(),
        model_call={"ok": True, "raw_text": record["model_text"], "metadata": {}},
    )
    assert summary["identity"]["map_identity_status"] == "CONFIRMED"
    assert summary["identity"]["target_label"] == "A"
    assert summary["identity"]["model_selected_bay_id"] == "bay03"
    assert summary["identity"]["model_selection_matches_target"] is True
    assert summary["occupancy"]["target_occupancy"] == "vacant"
    assert summary["occupancy"]["raw_model_output"] == record["model_text"]
    assert summary["occupancy"]["raw_model_output_preserved"] is True

    # Change only the model occupancy. Identity must not change.
    record["parse"]["occupancies"]["A"] = "occupied"
    record["model_text"] = "A: 占用\nB: 占用\nSelected: A"
    summary2 = view_identity_and_occupancy(
        record=record,
        evidence_metadata=_evidence_meta(),
        identity_metadata=_identity_meta(),
        binding_metadata=_binding_meta(),
        model_call={"ok": True, "raw_text": record["model_text"], "metadata": {}},
    )
    assert summary2["identity"]["map_identity_status"] == "CONFIRMED"
    assert summary2["identity"]["model_selected_bay_id"] == "bay03"
    assert summary2["occupancy"]["target_occupancy"] == "occupied"
    assert summary2["occupancy"]["raw_model_output"] == record["model_text"]


def test_missing_target_label_is_recorded_as_no_identity_label():
    record = _record()
    record["projected"] = []
    record["binding"] = {}
    record["parse"] = {"ok": False}
    summary = view_identity_and_occupancy(
        record=record,
        evidence_metadata=None,
        identity_metadata=None,
        binding_metadata=None,
        model_call=None,
    )
    assert summary["identity"]["map_identity_status"] == "MISSING"
    assert summary["identity"]["target_label"] == ""
    assert summary["occupancy"]["target_occupancy"] == "unknown"
    assert summary["evidence"] == {}


def test_build_response_record_preserves_raw_text_and_server_ids():
    raw = "A: 空闲\nB: 占用\nSelected: A\n"
    call = {
        "ok": True,
        "raw_text": raw,
        "metadata": {
            "server_response_id": "chatcmpl-1",
            "response_model": "ZDTaichu5.0-9B",
            "usage": {"prompt_tokens": 1000, "completion_tokens": 20},
            "http_status": 200,
        },
        "latency_ms": 1234.5,
        "error": None,
        "image_path": "east/overlay.png",
        "instruction": "prompt",
    }
    response = build_response_record(call)
    assert response["available"] is True
    assert response["raw_model_output"] == raw
    assert response["server_response_id"] == "chatcmpl-1"
    assert response["usage"]["completion_tokens"] == 20
    assert response["latency_ms"] == 1234.5


def test_build_request_record_contains_prompt_and_parameters():
    record = _record()
    record["prompt"] = "请判断候选车位"
    record["instruction"] = "请将车辆停入左侧靠近出口的空闲车位"
    record["visible_labels"] = ["A", "B"]
    request = build_request_record(
        view=VIEW_EAST,
        record=record,
        endpoint="http://127.0.0.1:8100/v1/chat/completions",
        max_new_tokens=1024,
        temperature=0.0,
        enable_thinking=True,
        model_name=None,
    )
    assert request["prompt"] == "请判断候选车位"
    assert request["max_new_tokens"] == 1024
    assert request["temperature"] == 0.0
    assert request["enable_thinking"] is True
    assert request["model_input_image"] == "east/overlay.png"
    assert request["labels"] == ["A", "B"]


def _assessment(**overrides) -> dict:
    base = {
        "decision_code": "VACANT_SUFFICIENT",
        "occupancy": "VACANT",
        "sufficient": True,
        "accepted_count": 2,
        "independent_view_count": 2,
    }
    base.update(overrides)
    return base


def _view(name: str = "east", **overrides) -> dict:
    base = {
        "name": name,
        "model_call_ok": True,
        "target_fully_visible": True,
        "evidence_present": True,
        "evidence_accepted": "ACCEPTED",
        "binding_status": "bound",
        "binding_bay_id": "bay03",
        "binding_slot_node_id": "park_slot",
        "identity_status": "CONFIRMED",
        "occupancy": "vacant",
    }
    base.update(overrides)
    return base


def test_classify_experiment_pass_requires_both_bindings_and_two_views():
    result, reasons = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[_view("east"), _view("south")],
        assessment=_assessment(),
    )
    assert result == RESULT_PASS_BINDING
    assert "two independent accepted VACANT views" in reasons


def test_classify_experiment_partial_when_selection_is_inconsistent():
    result, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[_view("east"), _view("south", binding_bay_id="bay11")],
        assessment=_assessment(),
    )
    assert result == RESULT_PARTIAL


def test_classify_experiment_partial_when_only_one_view_accepted():
    result, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[_view("east"), _view("south", evidence_present=False)],
        assessment=_assessment(
            decision_code="INSUFFICIENT_VACANT",
            sufficient=False,
            accepted_count=1,
            independent_view_count=1,
        ),
    )
    assert result == RESULT_PARTIAL


def test_classify_experiment_safe_refusal_when_no_evidence():
    result, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[
            _view("east", evidence_present=False, evidence_accepted=None),
            _view("south", evidence_present=False, evidence_accepted=None),
        ],
        assessment=_assessment(
            decision_code="NO_ACCEPTED_EVIDENCE",
            occupancy="UNKNOWN",
            sufficient=False,
            accepted_count=0,
            independent_view_count=0,
        ),
    )
    assert result == RESULT_SAFE_REFUSAL


def test_classify_experiment_safe_refusal_when_target_occupied():
    result, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[_view("east", occupancy="occupied")],
        assessment=_assessment(
            decision_code="OCCUPIED_CONFIRMED",
            occupancy="OCCUPIED",
            sufficient=True,
        ),
    )
    assert result == RESULT_SAFE_REFUSAL


def test_classify_experiment_blocked_when_all_model_calls_fail():
    result, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[
            _view("east", model_call_ok=False),
            _view("south", model_call_ok=False),
        ],
        assessment=_assessment(
            decision_code="NO_TARGET_EVIDENCE",
            occupancy="UNKNOWN",
            sufficient=False,
            accepted_count=0,
        ),
    )
    assert result == RESULT_BLOCKED


def test_classify_experiment_failed_on_constraint_or_implementation_error():
    constraints, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=False,
        view_results=[_view("east"), _view("south")],
        assessment=_assessment(),
    )
    assert constraints == RESULT_FAILED
    implementation, _ = classify_experiment(
        scene_reproduced=True,
        constraints_ok=True,
        view_results=[_view("east"), _view("south")],
        assessment=_assessment(),
        implementation_error="camera pose mismatch",
    )
    assert implementation == RESULT_FAILED


def _cleanup(**overrides) -> dict:
    base = {
        "leftover_vln_actors": 0,
        "settings_restored": True,
        "actors_before_count": 16,
        "actors_after_count": 16,
        "destroy_errors": [],
    }
    base.update(overrides)
    return base


def _pose(x: float = -5.0997) -> dict:
    return {"x": x, "y": -9.9013, "z": 5.7848, "yaw": -75.0, "pitch": 0.0, "roll": 0.0}


def test_cleanup_assessment_requires_static_vehicles_and_no_leftovers():
    ok = cleanup_assessment(
        cleanup=_cleanup(),
        ego_before=_pose(),
        ego_after=_pose(),
        car_before=_pose(-9.4923),
        car_after=_pose(-9.4923),
        sensor_actor_ids=[44, 45],
    )
    assert ok["cleanup_ok"] is True
    assert ok["ego_unchanged"] is True
    assert ok["parked_unchanged"] is True

    moved = cleanup_assessment(
        cleanup=_cleanup(),
        ego_before=_pose(),
        ego_after=_pose(-4.0),
        car_before=_pose(-9.4923),
        car_after=_pose(-9.4923),
        sensor_actor_ids=[44],
    )
    assert moved["cleanup_ok"] is False
    leftover = cleanup_assessment(
        cleanup=_cleanup(leftover_vln_actors=1),
        ego_before=_pose(),
        ego_after=_pose(),
        car_before=_pose(-9.4923),
        car_after=_pose(-9.4923),
        sensor_actor_ids=[],
    )
    assert leftover["cleanup_ok"] is False
    settings = cleanup_assessment(
        cleanup=_cleanup(settings_restored=False),
        ego_before=_pose(),
        ego_after=_pose(),
        car_before=_pose(-9.4923),
        car_after=_pose(-9.4923),
        sensor_actor_ids=[],
    )
    assert settings["cleanup_ok"] is False


def test_audit_flags_kernel_import_and_motion_call():
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "bad.py"
        path.write_text(
            "from vln.client import HostClient\n"
            "def f(vehicle):\n"
            "    HostClient()\n"
            "    vehicle.apply_control(None)\n",
            encoding="utf-8",
        )
        audit = audit_experiment_source(str(path))
        assert audit["kernel_or_motion_code_present"] is True
        assert audit["forbidden_imports"]
        assert "apply_control" in audit["forbidden_calls"]


def test_real02_script_audit_has_no_kernel_or_motion_entry():
    script = Path(__file__).resolve().parents[2] / "scripts/carla_post0401_real02_binding.py"
    assert script.is_file()
    audit = audit_experiment_source(str(script))
    assert audit["kernel_or_motion_code_present"] is False
    assert "vln.vlm.server_client" in audit["imports"]
