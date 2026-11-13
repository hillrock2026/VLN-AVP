#!/usr/bin/env python3
"""POST-04-01-REAL-02: real Taichu Target Binding from the GEO-01 poses.

The script reconstructs the POST-04-01-REAL-01 scene, places a temporary RGB
camera at each of the two GEO-01 observation poses, runs the production
Target Binding round (same prompt, same parser, same evidence gate), and
records the raw images, the raw model responses and the production verdict.

It never moves the ego, never creates a Kernel session, never requests a
motion authorization and never calls parking.move. The only vehicle control is
the parking brake applied by the shared scene setup while everything is
stationary.

The two camera poses are observation poses, not vehicle targets.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Optional
from urllib import request as urlrequest

REPO_ROOT = Path(__file__).resolve().parents[1]
for path in (REPO_ROOT / "src", REPO_ROOT / "scripts"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

import carla  # noqa: E402

import carla_post0401_geo01_observability_scan as geo01  # noqa: E402
import carla_vln_bind_target as binder  # noqa: E402
from vln.carla.parking_entities import CameraPose  # noqa: E402
from vln.carla.parking_verdict import BAY03_ID, BAY03_CENTER, PARKING_SLOT_NODE_ID  # noqa: E402
from vln.carla.session import leftover_actors  # noqa: E402
from vln.nav.binding_recovery import assess_target_occupancy  # noqa: E402
from vln.nav.parking_request import parse_parking_instruction  # noqa: E402
from vln.nav.post0401_validation import (  # noqa: E402
    EXPERIMENT_ID,
    REQUIRED_FOV_DEG,
    REQUIRED_HEIGHT,
    REQUIRED_WIDTH,
    RESULT_BLOCKED,
    RESULT_DESCRIPTIONS,
    RESULT_FAILED,
    TARGET_BAY_ID,
    TARGET_SLOT_NODE_ID,
    VIEWS,
    audit_experiment_source,
    build_request_record,
    build_response_record,
    camera_pose_delta,
    classify_experiment,
    cleanup_assessment,
    local_camera_transform,
    view_identity_and_occupancy,
)
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"
MODEL_MAX_NEW_TOKENS = 1024
MODEL_TEMPERATURE = 0.0
MODEL_ENABLE_THINKING = True
MODEL_TIMEOUT_S = 240.0
TAICHU_HEALTH_URL = "http://127.0.0.1:8100/health"
DEFAULT_TAICHU_CHAT_URL = "http://127.0.0.1:8100/v1/chat/completions"


class RecordingBackend:
    """Thin adapter around the production Taichu backend.

    ``run_binding_round`` calls ``generate_image``; this adapter keeps the
    production call shape while recording the raw response and the server's
    own identifiers. It never retries and never rewrites the text.
    """

    def __init__(self, backend: ZDTaichuServerBackend) -> None:
        self.backend = backend
        self.calls: list[dict] = []

    def generate_image(self, image_path: str, instruction: str) -> str:
        started = time.perf_counter()
        try:
            text, metadata = self.backend.generate_image_with_metadata(
                image_path, instruction
            )
        except Exception as error:
            self.calls.append(
                {
                    "ok": False,
                    "image_path": str(image_path),
                    "instruction": instruction,
                    "raw_text": "",
                    "metadata": {},
                    "latency_ms": round((time.perf_counter() - started) * 1000.0, 3),
                    "error": f"{type(error).__name__}: {error}",
                }
            )
            raise
        self.calls.append(
            {
                "ok": True,
                "image_path": str(image_path),
                "instruction": instruction,
                "raw_text": text,
                "metadata": metadata,
                "latency_ms": round((time.perf_counter() - started) * 1000.0, 3),
                "error": None,
            }
        )
        return text


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def log(message: str) -> None:
    print(f"[real02 {datetime.now().strftime('%H:%M:%S')}] {message}", flush=True)


def _write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=1, ensure_ascii=False) + "\n", encoding="utf-8"
    )


def _git(*args: str) -> str:
    try:
        return subprocess.run(
            ["git", *args],
            cwd=REPO_ROOT,
            capture_output=True,
            text=True,
            timeout=20,
            check=False,
        ).stdout.strip()
    except Exception:
        return ""


def _sha256(path: Path) -> str:
    import hashlib

    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _taichu_health() -> dict:
    try:
        with urlrequest.urlopen(TAICHU_HEALTH_URL, timeout=15) as response:
            return {
                "url": TAICHU_HEALTH_URL,
                "status_code": response.status,
                "body": json.loads(response.read().decode("utf-8")),
            }
    except Exception as error:
        return {
            "url": TAICHU_HEALTH_URL,
            "error": f"{type(error).__name__}: {error}",
        }


def _pose_from_camera_metadata(metadata: dict) -> CameraPose:
    return CameraPose(
        float(metadata["x"]),
        float(metadata["y"]),
        float(metadata["z"]),
        float(metadata["yaw"]),
        float(metadata["pitch"]),
        float(metadata["roll"]),
    )


def _image_quality_summary(record: dict) -> dict:
    quality = (record.get("candidate_quality") or {}).get(TARGET_BAY_ID) or {}
    target = quality.get("target_quality") or {}
    full = quality.get("full_quality") or {}
    occlusion = quality.get("occlusion") or {}
    regions = occlusion.get("regions") or {}
    critical = regions.get("critical") or {}
    sample_count = int(critical.get("sample_count", 0) or 0)
    in_frame = int(critical.get("in_frame_count", 0) or 0)
    return {
        "view": record.get("camera", {}).get("role_name"),
        "frame_id": (record.get("camera") or {}).get("image_frame"),
        "image_width": (record.get("camera") or {}).get("width"),
        "image_height": (record.get("camera") or {}).get("height"),
        "roi_bbox": quality.get("roi_bbox"),
        "production_quality_status": quality.get("quality_status", "MISSING"),
        "production_quality_reasons": list(quality.get("quality_reasons") or ()),
        "production_quality_score": quality.get("quality_score"),
        "target_metrics": target.get("metrics"),
        "full_metrics": full.get("metrics"),
        "critical_sample_count": sample_count,
        "critical_in_frame": in_frame,
        "critical_in_frame_ratio": (
            round(in_frame / sample_count, 6) if sample_count else 0.0
        ),
        "intrusion_3d_ratio": quality.get("intrusion_3d_ratio"),
        "visual_overlap_2d_ratio": quality.get("visual_overlap_2d_ratio"),
        "occluder_unknown": quality.get("occluder_unknown"),
        "occlusion_verified": quality.get("occlusion_verified"),
        "critical_occluded_ratio": quality.get("critical_occluded_ratio"),
        "boundary_occluded_ratio": quality.get("boundary_occluded_ratio"),
        "surface_occluded_ratio": quality.get("surface_occluded_ratio"),
        "upper_occluded_ratio": quality.get("upper_occluded_ratio"),
        "occlusion": occlusion,
        "note": (
            "Metrics are the production _candidate_quality values. The scan does "
            "not add thresholds; quality_status is the production gate result."
        ),
    }


def _copy_alias(source: Optional[str], destination: Path) -> Optional[str]:
    if not source:
        return None
    source_path = Path(source)
    if not source_path.is_file():
        return None
    shutil.copy2(source_path, destination)
    return str(destination)


def _view_result(
    *,
    view: dict,
    record: dict,
    binding,
    evidence,
    identity,
    model_call: Optional[dict],
    pose_delta: dict,
    ego_before: dict,
    ego_after: dict,
    car_before: dict,
    car_after: dict,
) -> dict:
    binding_meta = binding.to_metadata() if binding is not None else {}
    evidence_meta = evidence.to_metadata() if evidence is not None else None
    identity_meta = identity.to_metadata() if identity is not None else None
    summary = view_identity_and_occupancy(
        record=record,
        evidence_metadata=evidence_meta,
        identity_metadata=identity_meta,
        binding_metadata=binding_meta,
        model_call=model_call,
    )
    labels = summary["labels"]
    return {
        "name": view["name"],
        "geo01_candidate_index": view["geo01_candidate_index"],
        "model_call_ok": bool(model_call and model_call.get("ok")),
        "model_call_count": 1 if model_call else 0,
        "target_fully_visible": bool(
            labels.get("bay03")
            and (summary["identity"].get("all_corners_in_frame"))
        ),
        "target_label": labels.get("bay03"),
        "adjacent_label": labels.get("bay11"),
        "identity_status": summary["identity"].get("map_identity_status"),
        "identity_selection_matches_target": summary["identity"].get(
            "model_selection_matches_target"
        ),
        "occupancy": summary["occupancy"].get("target_occupancy"),
        "raw_model_output": summary["occupancy"].get("raw_model_output"),
        "evidence_present": evidence is not None,
        "evidence_accepted": (
            evidence_meta.get("acceptance_status") if evidence_meta else None
        ),
        "evidence_exclusion_reasons": (
            list(evidence_meta.get("exclusion_reasons") or ())
            if evidence_meta
            else []
        ),
        "binding_status": binding_meta.get("status"),
        "binding_bay_id": binding_meta.get("bay_id"),
        "binding_slot_node_id": binding_meta.get("slot_node_id"),
        "binding_selected_label": binding_meta.get("selected_label"),
        "image_quality_status": (
            ((_image_quality_summary(record)).get("production_quality_status"))
        ),
        "camera_pose_delta": pose_delta,
        "ego_unchanged": geo01._poses_close(ego_before, ego_after),
        "parked_unchanged": geo01._poses_close(car_before, car_after),
        "summary": summary,
    }


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument(
        "--output",
        default=str(REPO_ROOT / "docs/evidence/post-04-01-real-02"),
    )
    args = parser.parse_args(argv)

    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    trace = geo01.Trace()
    runtime: dict[str, Any] = {
        "experiment": EXPERIMENT_ID,
        "started_utc": _utc_now(),
        "instruction": INSTRUCTION,
        "target_bay_id": TARGET_BAY_ID,
        "target_slot_node_id": TARGET_SLOT_NODE_ID,
        "views_requested": [
            {
                "name": view["name"],
                "geo01_candidate_index": view["geo01_candidate_index"],
                "position": list(view["position"]),
                "yaw_deg": view["yaw_deg"],
                "pitch_deg": view["pitch_deg"],
                "roll_deg": view["roll_deg"],
            }
            for view in VIEWS
        ],
        "model_calls": [],
        "vehicle_motion_commands": 0,
        "kernel_motion_authorizations": 0,
        "parking_move_requests": 0,
        "status": "RUNNING",
    }
    scene = None
    scene_closed = False
    cleanup_meta: Optional[dict] = None
    view_results: list[dict] = []
    view_files: dict[str, dict] = {}
    assessment_meta: Optional[dict] = None
    scene_check: Optional[dict] = None
    implementation_error: Optional[str] = None
    fatal_error: Optional[str] = None
    fatal_kind: Optional[str] = None
    ego_start = None
    car_start = None
    sensor_ids: list[int] = []
    recording_backends: list[dict] = []

    try:
        environment = {
            "experiment": EXPERIMENT_ID,
            "started_utc": runtime["started_utc"],
            "git_branch": _git("branch", "--show-current"),
            "git_head": _git("rev-parse", "HEAD"),
            "git_status_short": _git("status", "--short").splitlines(),
            "python": sys.version,
            "script": str(Path(__file__).resolve().relative_to(REPO_ROOT)),
            "script_sha256": _sha256(Path(__file__).resolve()),
            "taichu_health": _taichu_health(),
            "taichu_chat_endpoint": DEFAULT_TAICHU_CHAT_URL,
            "model_parameters": {
                "max_new_tokens": MODEL_MAX_NEW_TOKENS,
                "temperature": MODEL_TEMPERATURE,
                "enable_thinking": MODEL_ENABLE_THINKING,
                "timeout_s": MODEL_TIMEOUT_S,
                "model_name": None,
            },
            "source_audit": audit_experiment_source(str(Path(__file__).resolve())),
            "process_before": geo01._process_snapshot(),
        }
        _write_json(output / "environment.json", environment)
        runtime["environment"] = environment
        if environment["source_audit"]["kernel_or_motion_code_present"]:
            raise RuntimeError(
                "source audit found a Kernel or motion entry point: "
                f"{environment['source_audit']}"
            )

        log("connecting to CARLA")
        scene = geo01.Scene(args.host, args.port, trace)
        leftovers_before = leftover_actors(scene.world)
        if leftovers_before:
            raise RuntimeError(
                "world already contains vln_ actors; refusing to reuse an unknown "
                f"scene: {[(a.id, a.type_id) for a in leftovers_before]}"
            )
        log("spawning W6 ego and bay11 charger (shared GEO-01 scene setup)")
        scene.start()
        ego_meta = geo01._transform_metadata(scene.ego)
        car_meta = geo01._transform_metadata(scene.parked)
        ego_start = ego_meta
        car_start = car_meta
        ego_pose = CameraPose(
            ego_meta["x"],
            ego_meta["y"],
            ego_meta["z"],
            ego_meta["yaw"],
            ego_meta["pitch"],
            ego_meta["roll"],
        )
        car_box = geo01._occluder_box(scene.parked, BAY03_CENTER)
        scene_check = geo01._verify_scene(scene, car_box)
        _write_json(
            output / "scene_check.json",
            {
                **scene_check,
                "map": scene.world.get_map().name,
                "server_version": scene.server_version,
                "ego_start": ego_meta,
                "car_start": car_meta,
                "actors_before": scene.actors_before,
                "settings_before": scene.settings_before,
                "frame_before": scene.frame_before,
            },
        )
        runtime["scene_check"] = scene_check
        if not scene_check["reproduced"]:
            raise RuntimeError(
                "GEO-01 scene was not reproduced: "
                + "; ".join(scene_check["errors"])
            )
        log("scene reproduced exactly")

        instruction = parse_parking_instruction(INSTRUCTION)
        evidence_objects = []
        identity_objects = []

        for view in VIEWS:
            name = view["name"]
            view_dir = output / name
            view_dir.mkdir(parents=True, exist_ok=True)
            local = local_camera_transform(ego_pose, view)
            if not local["delta"]["within_tolerance"]:
                implementation_error = (
                    f"{name}: attached camera pose differs from GEO-01 pose: "
                    f"{local['delta']}"
                )
                raise RuntimeError(implementation_error)
            log(
                f"{name}: camera local offset={local['local_offset']} "
                f"pitch={local['local_pitch_deg']} yaw={local['local_yaw_deg']} "
                f"pose_delta={local['delta']}"
            )
            backend = RecordingBackend(
                ZDTaichuServerBackend(
                    max_new_tokens=MODEL_MAX_NEW_TOKENS,
                    timeout=MODEL_TIMEOUT_S,
                    temperature=MODEL_TEMPERATURE,
                    enable_thinking=MODEL_ENABLE_THINKING,
                )
            )
            ego_before = geo01._transform_metadata(scene.ego)
            car_before = geo01._transform_metadata(scene.parked)
            record = None
            binding = None
            model_error = None
            try:
                binding, record = binder.run_binding_round(
                    scene,
                    scene.ego,
                    request=instruction,
                    round_index=0,
                    prior=None,
                    backend=backend,
                    out_dir=view_dir,
                    fov=REQUIRED_FOV_DEG,
                    camera_offset=tuple(local["local_offset"]),
                    camera_pitch=local["local_pitch_deg"],
                    camera_yaw=local["local_yaw_deg"],
                    label_order="near_to_far",
                    name=f"real02_{name}",
                )
            except binder.BindingModelError as error:
                model_error = str(error)
                record_path = view_dir / f"real02_{name}.json"
                if record_path.is_file():
                    record = json.loads(record_path.read_text(encoding="utf-8"))
                log(f"{name}: model call failed: {model_error}")
            except Exception as error:
                model_error = f"{type(error).__name__}: {error}"
                record_path = view_dir / f"real02_{name}.json"
                if record_path.is_file():
                    record = json.loads(record_path.read_text(encoding="utf-8"))
                implementation_error = (
                    f"{name}: production binding round raised {model_error}"
                )
                log(implementation_error)
            ego_after = geo01._transform_metadata(scene.ego)
            car_after = geo01._transform_metadata(scene.parked)
            if record is None:
                raise RuntimeError(
                    f"{name}: production round produced no record "
                    f"(model_error={model_error})"
                )
            camera_meta = record.get("camera") or {}
            projected_bay03 = next(
                (
                    item
                    for item in record.get("projected") or ()
                    if item.get("bay_id") == TARGET_BAY_ID
                ),
                None,
            )
            if (
                projected_bay03 is None
                or not projected_bay03.get("all_in_frame")
                or not projected_bay03.get("label")
            ):
                implementation_error = (
                    f"{name}: bay03 is not fully visible and labelled in the "
                    f"production projection: {projected_bay03}"
                )
                raise RuntimeError(implementation_error)
            actual_pose = _pose_from_camera_metadata(
                camera_meta.get("world_transform") or {}
            )
            requested_pose = CameraPose(
                float(view["position"][0]),
                float(view["position"][1]),
                float(view["position"][2]),
                float(view["yaw_deg"]),
                float(view["pitch_deg"]),
                float(view["roll_deg"]),
            )
            pose_delta = camera_pose_delta(requested_pose, actual_pose)
            if not pose_delta["within_tolerance"]:
                implementation_error = (
                    f"{name}: actual camera pose differs from requested pose: "
                    f"{pose_delta}"
                )
                raise RuntimeError(implementation_error)
            sensor_ids.append(int(camera_meta.get("actor_id", -1)))
            calls = backend.calls
            model_call = calls[0] if calls else None
            if len(calls) > 1:
                implementation_error = (
                    f"{name}: production made {len(calls)} model calls"
                )
                raise RuntimeError(implementation_error)
            built = None
            if model_call is not None and model_call.get("ok"):
                built = binder.build_normal_binding_evidence(
                    record,
                    attempt_index=1,
                    view=f"real02_{name}",
                    target_bay_id=TARGET_BAY_ID,
                    target_slot_node_id=TARGET_SLOT_NODE_ID,
                )
            evidence = identity = None
            if built is not None:
                evidence, identity = built
                evidence_objects.append(evidence)
                identity_objects.append(identity)
            elif model_call is not None and model_call.get("ok"):
                implementation_error = (
                    f"{name}: no map-projected bay03 evidence; visible labels="
                    f"{record.get('visible_labels')} projected="
                    f"{record.get('projected')}"
                )
            quality_summary = _image_quality_summary(record)
            request_record = build_request_record(
                view=view,
                record=record,
                endpoint=backend.backend.endpoint,
                max_new_tokens=MODEL_MAX_NEW_TOKENS,
                temperature=MODEL_TEMPERATURE,
                enable_thinking=MODEL_ENABLE_THINKING,
                model_name=None,
            )
            request_record["local_camera_transform"] = local
            response_record = build_response_record(model_call)
            view_result = _view_result(
                view=view,
                record=record,
                binding=binding,
                evidence=evidence,
                identity=identity,
                model_call=model_call,
                pose_delta=pose_delta,
                ego_before=ego_before,
                ego_after=ego_after,
                car_before=car_before,
                car_after=car_after,
            )
            view_result["model_error"] = model_error
            view_result["quality_summary"] = quality_summary
            view_result["scene_reproduced"] = bool(scene_check["reproduced"])
            view_results.append(view_result)
            runtime["model_calls"].append(
                {
                    "view": name,
                    "call_count": len(calls),
                    "ok": bool(model_call and model_call.get("ok")),
                    "error": model_call.get("error") if model_call else model_error,
                    "latency_ms": model_call.get("latency_ms") if model_call else None,
                    "server_response_id": (
                        (model_call.get("metadata") or {}).get("server_response_id")
                        if model_call
                        else None
                    ),
                    "usage": (
                        (model_call.get("metadata") or {}).get("usage")
                        if model_call
                        else None
                    ),
                }
            )
            raw_alias = _copy_alias(
                (record.get("camera") or {}).get("raw_png"), view_dir / "image.png"
            )
            overlay_alias = _copy_alias(
                record.get("overlay_png"), view_dir / "overlay.png"
            )
            metadata = {
                "experiment": EXPERIMENT_ID,
                "view": name,
                "geo01_candidate_index": view["geo01_candidate_index"],
                "geo01_geometry": {
                    "dynamic_occlusion_ratio": view["geo01_dynamic_occlusion_ratio"],
                    "static_occlusion_ratio": view["geo01_static_occlusion_ratio"],
                    "combined_occlusion_ratio": view["geo01_combined_occlusion_ratio"],
                },
                "pose_requested": local["requested_world_pose"],
                "attached_expected_pose": local["attached_world_pose"],
                "actual_camera_pose": camera_meta.get("world_transform"),
                "pose_delta": pose_delta,
                "local_camera_transform": local,
                "camera": camera_meta,
                "ego_pose_at_capture": record.get("ego_pose"),
                "ego_before": ego_before,
                "ego_after": ego_after,
                "car_before": car_before,
                "car_after": car_after,
                "image_frame": camera_meta.get("image_frame"),
                "raw_image": (record.get("camera") or {}).get("raw_png"),
                "raw_image_sha256": (record.get("camera") or {}).get(
                    "raw_png_sha256"
                ),
                "model_input_image": record.get("overlay_png"),
                "model_input_sha256": record.get("overlay_png_sha256"),
                "image_aliases": {"raw": raw_alias, "overlay": overlay_alias},
                "labels": list(record.get("visible_labels") or ()),
                "projected_bay03": projected_bay03,
                "bay03_in_image": bool((projected_bay03 or {}).get("all_in_frame")),
                "production_round_record": str(view_dir / f"real02_{name}.json"),
            }
            evidence_payload = {
                "experiment": EXPERIMENT_ID,
                "view": name,
                "identity": view_result["summary"]["identity"],
                "occupancy": view_result["summary"]["occupancy"],
                "evidence": view_result["summary"]["evidence"],
                "binding": view_result["summary"]["binding"],
                "acceptance": {
                    "evidence_status": view_result["evidence_accepted"],
                    "exclusion_reasons": view_result["evidence_exclusion_reasons"],
                },
                "raw_model_output": record.get("model_text"),
                "raw_model_output_preserved": bool(record.get("model_text")),
            }
            _write_json(view_dir / "metadata.json", metadata)
            _write_json(view_dir / "image_quality.json", quality_summary)
            _write_json(view_dir / "request.json", request_record)
            _write_json(view_dir / "response.json", response_record)
            _write_json(view_dir / "evidence.json", evidence_payload)
            view_files[name] = {
                "metadata": str(view_dir / "metadata.json"),
                "image_quality": str(view_dir / "image_quality.json"),
                "request": str(view_dir / "request.json"),
                "response": str(view_dir / "response.json"),
                "evidence": str(view_dir / "evidence.json"),
                "raw_image": raw_alias,
                "overlay_image": overlay_alias,
                "production_record": str(view_dir / f"real02_{name}.json"),
            }
            recording_backends.append(
                {"view": name, "calls": len(calls)}
            )
            log(
                f"{name}: frame={camera_meta.get('image_frame')} "
                f"labels={record.get('visible_labels')} "
                f"model_text={record.get('model_text')!r}"
            )

        frames = [
            int((item.get("summary") or {}).get("frame_id"))
            for item in view_results
            if (item.get("summary") or {}).get("frame_id") is not None
        ]
        current_frame = max(frames) if frames else None
        assessment = assess_target_occupancy(
            evidence_objects,
            target_bay_id=TARGET_BAY_ID,
            target_slot_node_id=TARGET_SLOT_NODE_ID,
            identity_observations=identity_objects,
            current_frame=current_frame,
            min_views=2,
        )
        assessment_meta = assessment.to_metadata()
        runtime["assessment"] = assessment_meta
        runtime["view_files"] = view_files

        final_ego = geo01._transform_metadata(scene.ego)
        final_car = geo01._transform_metadata(scene.parked)
        log("cleaning up temporary actors and restoring world settings")
        try:
            cleanup = scene.close()
        except Exception as error:
            cleanup = {
                "destroy_errors": [f"{type(error).__name__}: {error}"],
                "leftover_vln_actors": len(leftover_actors(scene.world)),
                "settings_restored": False,
                "actors_after_count": -1,
            }
        scene_closed = True
        cleanup_meta = cleanup_assessment(
            cleanup=cleanup,
            ego_before=ego_start,
            ego_after=final_ego,
            car_before=car_start,
            car_after=final_car,
            sensor_actor_ids=sensor_ids,
        )
        _write_json(output / "cleanup.json", cleanup_meta)
        runtime["cleanup"] = cleanup_meta
        runtime["vehicle_control_commands"] = list(scene.control_commands)

        constraints_ok = bool(cleanup_meta.get("cleanup_ok")) and all(
            item.get("ego_unchanged") and item.get("parked_unchanged")
            for item in view_results
        )
        if implementation_error:
            final_result, final_reasons = RESULT_FAILED, (implementation_error,)
        else:
            final_result, final_reasons = classify_experiment(
                scene_reproduced=bool(scene_check["reproduced"]),
                constraints_ok=constraints_ok,
                view_results=view_results,
                assessment=assessment_meta,
                implementation_error=None,
            )
        runtime["status"] = final_result
        runtime["final_reasons"] = list(final_reasons)
        binding_result = {
            "experiment": EXPERIMENT_ID,
            "target_bay_id": TARGET_BAY_ID,
            "target_slot_node_id": TARGET_SLOT_NODE_ID,
            "instruction": INSTRUCTION,
            "views": view_results,
            "assessment": assessment_meta,
            "final_result": final_result,
            "final_result_description": RESULT_DESCRIPTIONS[final_result],
            "final_reasons": list(final_reasons),
            "binding_trusted": final_result == "PASS_BINDING",
            "constraints": cleanup_meta,
            "model_calls": runtime["model_calls"],
            "view_files": view_files,
            "scene_check": scene_check,
            "safety": {
                "kernel_motion_authorizations": 0,
                "parking_move_requests": 0,
                "carla_execution_requests": 0,
                "vehicle_motion_commands": 0,
                "vehicle_control_commands": runtime.get(
                    "vehicle_control_commands", []
                ),
                "source_audit": audit_experiment_source(str(Path(__file__).resolve())),
            },
        }
        _write_json(output / "binding_result.json", binding_result)
        runtime["binding_result"] = str(output / "binding_result.json")
        log(
            f"final result: {final_result}; reasons={list(final_reasons)}"
        )

    except Exception as error:
        fatal_error = f"{type(error).__name__}: {error}"
        fatal_kind = RESULT_BLOCKED if not view_results else RESULT_FAILED
        runtime["fatal_error"] = fatal_error
        runtime["traceback"] = traceback.format_exc()
        runtime["status"] = fatal_kind
        log(f"run failed: {fatal_error}")
    finally:
        if scene is not None and not scene_closed:
            try:
                final_ego = geo01._transform_metadata(scene.ego)
                final_car = geo01._transform_metadata(scene.parked)
            except Exception:
                final_ego = None
                final_car = None
            log("cleaning up temporary actors and restoring world settings")
            try:
                cleanup = scene.close()
            except Exception as error:
                cleanup = {
                    "destroy_errors": [f"{type(error).__name__}: {error}"],
                    "leftover_vln_actors": len(leftover_actors(scene.world)),
                    "settings_restored": False,
                    "actors_after_count": -1,
                }
            scene_closed = True
            cleanup_meta = cleanup_assessment(
                cleanup=cleanup,
                ego_before=ego_start,
                ego_after=final_ego,
                car_before=car_start,
                car_after=final_car,
                sensor_actor_ids=sensor_ids,
            )
            _write_json(output / "cleanup.json", cleanup_meta)
            runtime["cleanup"] = cleanup_meta
            runtime["vehicle_control_commands"] = list(scene.control_commands)
        elif cleanup_meta is not None:
            _write_json(output / "cleanup.json", cleanup_meta)
        if not (output / "binding_result.json").is_file():
            _write_json(
                output / "binding_result.json",
                {
                    "experiment": EXPERIMENT_ID,
                    "target_bay_id": TARGET_BAY_ID,
                    "target_slot_node_id": TARGET_SLOT_NODE_ID,
                    "instruction": INSTRUCTION,
                    "views": view_results,
                    "assessment": assessment_meta,
                    "final_result": runtime.get("status"),
                    "final_result_description": RESULT_DESCRIPTIONS.get(
                        runtime.get("status"), ""
                    ),
                    "final_reasons": runtime.get("final_reasons")
                    or [runtime.get("fatal_error")],
                    "binding_trusted": False,
                    "constraints": cleanup_meta,
                    "model_calls": runtime["model_calls"],
                    "view_files": view_files,
                    "scene_check": scene_check,
                    "fatal_error": runtime.get("fatal_error"),
                },
            )
        runtime["finished_utc"] = _utc_now()
        runtime["runtime_trace"] = trace.events
        runtime["process_after"] = geo01._process_snapshot()
        runtime["source_audit"] = audit_experiment_source(str(Path(__file__).resolve()))
        runtime["safety"] = {
            "model_calls": sum(
                int(item.get("call_count", 0)) for item in runtime["model_calls"]
            ),
            "prompts_sent": sum(
                int(item.get("call_count", 0)) for item in runtime["model_calls"]
            ),
            "kernel_motion_authorizations": 0,
            "parking_move_requests": 0,
            "carla_execution_requests": 0,
            "vehicle_motion_commands": 0,
            "vehicle_control_commands": runtime.get("vehicle_control_commands", []),
            "process_before": runtime.get("environment", {}).get("process_before"),
            "process_after": runtime["process_after"],
            "source_audit": runtime["source_audit"],
            "note": (
                "No Kernel client is imported or constructed; the only "
                "VehicleControl call is the shared scene setup's parking brake."
            ),
        }
        _write_json(output / "runtime_trace.json", trace.events)
        _write_json(output / "run_result.json", runtime)
        log(f"wrote evidence to {output}")
    return 0 if runtime.get("status") not in (RESULT_FAILED, RESULT_BLOCKED) else 4


if __name__ == "__main__":
    raise SystemExit(main())
