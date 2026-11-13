"""POST-04-01-REAL-02 experiment bookkeeping and result logic.

Pure Python: no CARLA import, no model import, no Kernel import. The runnable
script owns the simulator and the model call; this module only records what the
production Target Binding path produced and maps it to the experiment verdict.

The two view poses are copied verbatim from POST-04-01-GEO-01:

* east  candidate 200161: (-2.5, -21.14, 7.53), yaw 180.0, pitch -18.353
* south candidate 405:    (-8.3353, -25.4867, 8.28), yaw 97.0, pitch -24.2678

They are camera observation poses, not vehicle targets. This module never
commands a vehicle.
"""

from __future__ import annotations

import ast
import math
from typing import Any, Mapping, Optional, Sequence

from vln.carla.observability_scan import compose_camera_pose, world_to_local_camera_pose
from vln.carla.parking_entities import CameraPose

__all__ = [
    "EXPERIMENT_ID",
    "TARGET_BAY_ID",
    "TARGET_SLOT_NODE_ID",
    "REQUIRED_FOV_DEG",
    "REQUIRED_WIDTH",
    "REQUIRED_HEIGHT",
    "VIEW_EAST",
    "VIEW_SOUTH",
    "VIEWS",
    "POSE_POSITION_TOLERANCE_M",
    "POSE_ANGLE_TOLERANCE_DEG",
    "CAMERA_ROLL_TOLERANCE_DEG",
    "RESULT_PASS_BINDING",
    "RESULT_PARTIAL",
    "RESULT_SAFE_REFUSAL",
    "RESULT_BLOCKED",
    "RESULT_FAILED",
    "RESULT_DESCRIPTIONS",
    "camera_pose_delta",
    "local_camera_transform",
    "view_identity_and_occupancy",
    "build_request_record",
    "build_response_record",
    "classify_experiment",
    "cleanup_assessment",
    "audit_experiment_source",
]

EXPERIMENT_ID = "M1-VLN-AVP-POST-04-01-REAL-02"
TARGET_BAY_ID = "bay03"
TARGET_SLOT_NODE_ID = "park_slot"
REQUIRED_FOV_DEG = 110.0
REQUIRED_WIDTH = 1280
REQUIRED_HEIGHT = 720

VIEW_EAST = {
    "name": "east",
    "geo01_candidate_index": 200161,
    "position": (-2.5, -21.14, 7.53),
    "yaw_deg": 180.0,
    "pitch_deg": -18.353,
    "roll_deg": 0.0,
    "geo01_dynamic_occlusion_ratio": 0.0,
    "geo01_static_occlusion_ratio": 0.014583,
    "geo01_combined_occlusion_ratio": 0.014583,
}
VIEW_SOUTH = {
    "name": "south",
    "geo01_candidate_index": 405,
    "position": (-8.3353, -25.4867, 8.28),
    "yaw_deg": 97.0,
    "pitch_deg": -24.2678,
    "roll_deg": 0.0,
    "geo01_dynamic_occlusion_ratio": 0.0,
    "geo01_static_occlusion_ratio": 0.007292,
    "geo01_combined_occlusion_ratio": 0.007292,
}
VIEWS = (VIEW_EAST, VIEW_SOUTH)

POSE_POSITION_TOLERANCE_M = 0.02
POSE_ANGLE_TOLERANCE_DEG = 0.10
CAMERA_ROLL_TOLERANCE_DEG = 0.30

RESULT_PASS_BINDING = "PASS_BINDING"
RESULT_PARTIAL = "PARTIAL"
RESULT_SAFE_REFUSAL = "SAFE_REFUSAL"
RESULT_BLOCKED = "BLOCKED"
RESULT_FAILED = "FAILED"

RESULT_DESCRIPTIONS = {
    RESULT_PASS_BINDING: (
        "both views produced accepted real evidence and a trusted bay03 binding"
    ),
    RESULT_PARTIAL: (
        "real observation or model evidence exists, but it is insufficient for a "
        "trusted binding"
    ),
    RESULT_SAFE_REFUSAL: (
        "the production evidence gate refused the binding; refusal is a valid "
        "safety outcome"
    ),
    RESULT_BLOCKED: "CARLA, Taichu or the production entry could not run",
    RESULT_FAILED: "the experiment was invalid or violated a task constraint",
}


def _wrap_deg(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def _view_world_pose(view: Mapping[str, Any]) -> CameraPose:
    position = view["position"]
    return CameraPose(
        float(position[0]),
        float(position[1]),
        float(position[2]),
        float(view["yaw_deg"]),
        float(view["pitch_deg"]),
        float(view["roll_deg"]),
    )


def camera_pose_delta(requested: CameraPose, actual: CameraPose) -> dict:
    """Requested-vs-actual camera pose difference in metres and degrees."""

    dx = actual.x - requested.x
    dy = actual.y - requested.y
    dz = actual.z - requested.z
    dyaw = _wrap_deg(actual.yaw_deg - requested.yaw_deg)
    dpitch = _wrap_deg(actual.pitch_deg - requested.pitch_deg)
    droll = _wrap_deg(actual.roll_deg - requested.roll_deg)
    position_error = math.sqrt(dx * dx + dy * dy + dz * dz)
    return {
        "dx_m": round(dx, 6),
        "dy_m": round(dy, 6),
        "dz_m": round(dz, 6),
        "position_error_m": round(position_error, 6),
        "dyaw_deg": round(dyaw, 6),
        "dpitch_deg": round(dpitch, 6),
        "droll_deg": round(droll, 6),
        "position_within_tolerance": position_error <= POSE_POSITION_TOLERANCE_M,
        "yaw_within_tolerance": abs(dyaw) <= POSE_ANGLE_TOLERANCE_DEG,
        "pitch_within_tolerance": abs(dpitch) <= POSE_ANGLE_TOLERANCE_DEG,
        "roll_within_tolerance": abs(droll) <= CAMERA_ROLL_TOLERANCE_DEG,
        "within_tolerance": (
            position_error <= POSE_POSITION_TOLERANCE_M
            and abs(dyaw) <= POSE_ANGLE_TOLERANCE_DEG
            and abs(dpitch) <= POSE_ANGLE_TOLERANCE_DEG
            and abs(droll) <= CAMERA_ROLL_TOLERANCE_DEG
        ),
    }


def local_camera_transform(ego_pose: CameraPose, view: Mapping[str, Any]) -> dict:
    """Express a GEO-01 world camera pose in the production ego frame.

    ``capture_binding_frame`` accepts only offset/pitch/yaw. Attaching the
    camera with those values reproduces the requested position/yaw/pitch; the
    only residual is a small world roll inherited from the ego's settle pose.
    """

    requested = _view_world_pose(view)
    local = world_to_local_camera_pose(ego_pose, requested)
    offset = (local.x, local.y, local.z)
    attached = compose_camera_pose(
        ego_pose,
        offset,
        local_pitch_deg=local.pitch_deg,
        local_yaw_deg=local.yaw_deg,
        local_roll_deg=0.0,
    )
    delta = camera_pose_delta(requested, attached)
    return {
        "view": view["name"],
        "geo01_candidate_index": view["geo01_candidate_index"],
        "requested_world_pose": {
            "x": requested.x,
            "y": requested.y,
            "z": requested.z,
            "yaw_deg": requested.yaw_deg,
            "pitch_deg": requested.pitch_deg,
            "roll_deg": requested.roll_deg,
        },
        "ego_pose": {
            "x": ego_pose.x,
            "y": ego_pose.y,
            "z": ego_pose.z,
            "yaw_deg": ego_pose.yaw_deg,
            "pitch_deg": ego_pose.pitch_deg,
            "roll_deg": ego_pose.roll_deg,
        },
        "local_offset": [round(value, 6) for value in offset],
        "local_pitch_deg": round(local.pitch_deg, 6),
        "local_yaw_deg": round(local.yaw_deg, 6),
        "local_roll_ignored_deg": round(local.roll_deg, 6),
        "attached_world_pose": {
            "x": round(attached.x, 6),
            "y": round(attached.y, 6),
            "z": round(attached.z, 6),
            "yaw_deg": round(attached.yaw_deg, 6),
            "pitch_deg": round(attached.pitch_deg, 6),
            "roll_deg": round(attached.roll_deg, 6),
        },
        "delta": delta,
        "note": (
            "The camera is attached to the stationary ego so the production "
            "capture function is reused unchanged. Its world pose is the GEO-01 "
            "observation pose; the residual world roll comes from the ego settle "
            "orientation and is small (see delta)."
        ),
    }


def _occupancy_by_label(record: Mapping[str, Any]) -> dict[str, str]:
    parse = record.get("parse") or {}
    occupancies = parse.get("occupancies") or {}
    return {str(key): str(value) for key, value in occupancies.items()}


def _label_by_bay(record: Mapping[str, Any]) -> dict[str, str]:
    result: dict[str, str] = {}
    for item in (record.get("binding") or {}).get("candidates") or ():
        bay_id = item.get("bay_id")
        label = item.get("label")
        if bay_id and label:
            result[str(bay_id)] = str(label)
    if result:
        return result
    for item in record.get("projected") or ():
        bay_id = item.get("bay_id")
        label = item.get("label")
        if bay_id and label:
            result[str(bay_id)] = str(label)
    return result


def view_identity_and_occupancy(
    *,
    record: Mapping[str, Any],
    evidence_metadata: Optional[Mapping[str, Any]],
    identity_metadata: Optional[Mapping[str, Any]],
    binding_metadata: Optional[Mapping[str, Any]],
    model_call: Optional[Mapping[str, Any]],
) -> dict:
    """Keep map-projected identity and model occupancy as separate records."""

    labels = _label_by_bay(record)
    target_label = labels.get(TARGET_BAY_ID, "")
    adjacent_label = labels.get("bay11", "")
    occupancies = _occupancy_by_label(record)
    occupancies_by_bay = {
        bay_id: occupancies.get(label, "unknown")
        for bay_id, label in labels.items()
    }
    selected_label = (record.get("parse") or {}).get("selected") or ""
    selected_bay = next(
        (bay_id for bay_id, label in labels.items() if label == selected_label),
        None,
    )
    target_projection = next(
        (
            item
            for item in record.get("projected") or ()
            if item.get("bay_id") == TARGET_BAY_ID
        ),
        None,
    )
    all_corners_in_frame = bool(
        (target_projection or {}).get("all_in_frame")
    )
    map_identity = (
        identity_metadata.get("identity_status")
        if identity_metadata is not None
        else "MISSING"
    )
    target_occupancy = (
        occupancies.get(target_label, "unknown") if target_label else "unknown"
    )
    identity_consistent = bool(
        target_label and selected_label and selected_label == target_label
    )
    if not target_label:
        identity_note = "target bay was not labelled in this image"
    elif not selected_label:
        identity_note = "model answered without selecting a candidate label"
    elif selected_bay == TARGET_BAY_ID:
        identity_note = "model selected the label that the map assigns to bay03"
    else:
        identity_note = (
            "model selected a different candidate label"
            + (f" (maps to {selected_bay})" if selected_bay else "")
        )
    return {
        "view": record.get("camera", {}).get("role_name")
        or record.get("viewpoint")
        or "",
        "frame_id": (record.get("camera") or {}).get("image_frame"),
        "image_ref": record.get("overlay_png"),
        "raw_image_ref": (record.get("camera") or {}).get("raw_png"),
        "image_sha256": record.get("overlay_png_sha256"),
        "raw_image_sha256": (record.get("camera") or {}).get("raw_png_sha256"),
        "camera": dict(record.get("camera") or {}),
        "ego_pose": dict(record.get("ego_pose") or {}),
        "labels": {
            "bay03": target_label,
            "bay11": adjacent_label,
            "all": dict(labels),
        },
        "identity": {
            "source": "map_geometry_projection",
            "map_identity_status": map_identity,
            "target_label": target_label,
            "all_corners_in_frame": all_corners_in_frame,
            "model_selected_label": selected_label,
            "model_selected_bay_id": selected_bay,
            "model_selection_matches_target": identity_consistent,
            "model_identity_note": identity_note,
            "identity_observation": dict(identity_metadata or {}),
        },
        "occupancy": {
            "source": "real_taichu_image_response",
            "target_label": target_label,
            "target_occupancy": target_occupancy,
            "occupancies_by_label": dict(occupancies),
            "occupancies_by_bay": occupancies_by_bay,
            "parse_ok": bool((record.get("parse") or {}).get("ok")),
            "raw_model_output": record.get("model_text") or "",
            "raw_model_output_preserved": bool(record.get("model_text")),
            "model_call": dict(model_call or {}),
        },
        "evidence": dict(evidence_metadata or {}),
        "binding": dict(binding_metadata or {}),
    }


def build_request_record(
    *,
    view: Mapping[str, Any],
    record: Mapping[str, Any],
    endpoint: str,
    max_new_tokens: int,
    temperature: float,
    enable_thinking: bool,
    model_name: Optional[str],
) -> dict:
    camera = record.get("camera") or {}
    return {
        "experiment": EXPERIMENT_ID,
        "view": view["name"],
        "geo01_candidate_index": view["geo01_candidate_index"],
        "endpoint": endpoint,
        "model_name": model_name,
        "max_new_tokens": max_new_tokens,
        "temperature": temperature,
        "enable_thinking": enable_thinking,
        "instruction": record.get("instruction"),
        "labels": list((record.get("visible_labels") or ())),
        "prompt": record.get("prompt"),
        "model_input_image": record.get("overlay_png"),
        "model_input_image_sha256": record.get("overlay_png_sha256"),
        "raw_image": camera.get("raw_png"),
        "raw_image_sha256": camera.get("raw_png_sha256"),
        "camera_world_transform": camera.get("world_transform"),
        "fov_deg": camera.get("fov"),
        "width": camera.get("width"),
        "height": camera.get("height"),
        "frame_id": camera.get("image_frame"),
    }


def build_response_record(call: Optional[Mapping[str, Any]]) -> dict:
    if call is None:
        return {
            "available": False,
            "raw_model_output": "",
            "error": "no model call was made",
        }
    metadata = dict(call.get("metadata") or {})
    return {
        "available": bool(call.get("ok")),
        "raw_model_output": call.get("raw_text") or "",
        "error": call.get("error"),
        "latency_ms": call.get("latency_ms"),
        "image_path": call.get("image_path"),
        "instruction_chars": len(str(call.get("instruction") or "")),
        "server_response_id": metadata.get("server_response_id"),
        "response_model": metadata.get("response_model"),
        "usage": metadata.get("usage"),
        "usage_source": metadata.get("usage_source"),
        "finish_reason": metadata.get("finish_reason"),
        "reasoning_content": metadata.get("reasoning_content"),
        "request_body_sha256": metadata.get("request_body_sha256"),
        "assistant_content_sha256": metadata.get("assistant_content_sha256"),
        "request_body_bytes": metadata.get("request_body_bytes"),
        "http_status": metadata.get("http_status"),
        "image": metadata.get("image"),
        "server_metadata": metadata,
    }


def _get(source: Any, name: str, default: Any = None) -> Any:
    if isinstance(source, Mapping):
        return source.get(name, default)
    return getattr(source, name, default)


def classify_experiment(
    *,
    scene_reproduced: bool,
    constraints_ok: bool,
    view_results: Sequence[Mapping[str, Any]],
    assessment: Any,
    implementation_error: Optional[str] = None,
) -> tuple[str, tuple[str, ...]]:
    """Map the real run to the task's five result states.

    PASS requires two independent accepted VACANT views and both production
    bindings to select bay03/park_slot. Model correctness alone is never
    enough; the evidence gate is authoritative.
    """

    reasons: list[str] = []
    if implementation_error:
        return RESULT_FAILED, (implementation_error,)
    if not scene_reproduced:
        return RESULT_BLOCKED, ("GEO-01 scene was not reproduced",)
    if not constraints_ok:
        return RESULT_FAILED, ("vehicle or cleanup constraints were not proven",)
    calls_ok = [item for item in view_results if item.get("model_call_ok")]
    if not calls_ok:
        return RESULT_BLOCKED, ("no view produced a successful Taichu call",)

    decision = str(_get(assessment, "decision_code", "") or "")
    occupancy = str(_get(assessment, "occupancy", "") or "")
    sufficient = bool(_get(assessment, "sufficient", False))
    accepted_count = int(_get(assessment, "accepted_count", 0) or 0)

    if decision == "VACANT_SUFFICIENT" and occupancy == "VACANT" and sufficient:
        bindings_ok = all(
            item.get("binding_status") == "bound"
            and item.get("binding_bay_id") == TARGET_BAY_ID
            and item.get("binding_slot_node_id") == TARGET_SLOT_NODE_ID
            for item in view_results
        )
        if bindings_ok:
            return RESULT_PASS_BINDING, ("two independent accepted VACANT views",)
        return RESULT_PARTIAL, (
            "evidence gate accepted two VACANT views, but at least one model "
            "selection did not bind bay03/park_slot",
        )
    if decision in {
        "OCCUPIED_CONFIRMED",
        "OCCUPANCY_CONFLICT",
        "UNRESOLVED_OCCUPIED_SIGNAL",
    }:
        return RESULT_SAFE_REFUSAL, (f"production gate decision: {decision}",)
    if accepted_count > 0 or decision == "INSUFFICIENT_VACANT":
        return RESULT_PARTIAL, (
            "some target evidence exists but the production gate did not reach "
            f"two independent accepted VACANT views (decision={decision})",
        )
    if decision in {"NO_ACCEPTED_EVIDENCE", "IDENTITY_UNKNOWN", "NO_TARGET_EVIDENCE"}:
        return RESULT_SAFE_REFUSAL, (f"production gate decision: {decision}",)
    reasons.append(f"unclassified production gate decision: {decision}")
    return RESULT_SAFE_REFUSAL, tuple(reasons)


def _pose_close(
    first: Optional[Mapping[str, Any]],
    second: Optional[Mapping[str, Any]],
    *,
    position_m: float = 0.02,
    angle_deg: float = 0.2,
) -> bool:
    if first is None or second is None:
        return False
    for key in ("x", "y", "z"):
        if abs(float(first[key]) - float(second[key])) > position_m:
            return False
    for key in ("yaw", "pitch", "roll"):
        if abs(_wrap_deg(float(first[key]) - float(second[key]))) > angle_deg:
            return False
    return True


def cleanup_assessment(
    *,
    cleanup: Mapping[str, Any],
    ego_before: Optional[Mapping[str, Any]],
    ego_after: Optional[Mapping[str, Any]],
    car_before: Optional[Mapping[str, Any]],
    car_after: Optional[Mapping[str, Any]],
    sensor_actor_ids: Sequence[int],
) -> dict:
    ego_unchanged = _pose_close(ego_before, ego_after)
    car_unchanged = _pose_close(car_before, car_after)
    leftover = int(cleanup.get("leftover_vln_actors", -1))
    settings_restored = bool(cleanup.get("settings_restored", False))
    destroy_errors = list(cleanup.get("destroy_errors") or ())
    ok = (
        ego_unchanged
        and car_unchanged
        and leftover == 0
        and settings_restored
    )
    return {
        "sensor_actor_ids": list(sensor_actor_ids),
        "ego_before": dict(ego_before or {}),
        "ego_after": dict(ego_after or {}),
        "car_before": dict(car_before or {}),
        "car_after": dict(car_after or {}),
        "ego_unchanged": ego_unchanged,
        "parked_unchanged": car_unchanged,
        "leftover_vln_actors": leftover,
        "settings_restored": settings_restored,
        "destroy_errors": destroy_errors,
        "actors_before_count": cleanup.get("actors_before_count"),
        "actors_after_count": cleanup.get("actors_after_count"),
        "cleanup_ok": ok,
    }


def audit_experiment_source(path: str) -> dict:
    """AST audit: no Kernel host, no vehicle motion entry point."""

    source = open(path, encoding="utf-8").read()
    tree = ast.parse(source)
    imports: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imports.extend(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imports.append(node.module)
    forbidden_import_prefixes = (
        "vln.client",
        "vln.ipc",
        "vln.carla.kernel_bridge",
        "kernel_bridge",
        "HostClient",
    )
    forbidden_imports = sorted(
        {
            name
            for name in imports
            if any(
                name == prefix or name.startswith(prefix + ".")
                for prefix in forbidden_import_prefixes
            )
        }
    )
    calls: list[str] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            function = node.func
            if isinstance(function, ast.Name):
                calls.append(function.id)
            elif isinstance(function, ast.Attribute):
                calls.append(function.attr)
    forbidden_calls = sorted(
        {
            name
            for name in calls
            if name in ("HostClient", "apply_control", "VehicleControl", "parking_move")
        }
    )
    return {
        "path": path,
        "imports": sorted(set(imports)),
        "forbidden_imports": forbidden_imports,
        "forbidden_calls": forbidden_calls,
        "kernel_or_motion_code_present": bool(forbidden_imports or forbidden_calls),
        "note": (
            "The runnable script must not construct a Kernel client or command "
            "vehicle motion. Holding the parking brake happens in the shared "
            "scene setup, not here."
        ),
    }
