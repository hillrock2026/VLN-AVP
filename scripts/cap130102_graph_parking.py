#!/usr/bin/env python
"""CAP-13-01-02: run one real parking task as an automatically composed Skill Graph.

The graph is composed from measured scene facts and the registered production
capabilities, validated, and then executed **inside one existing Agent-Kernel
session**. Every stage is the existing production stage runner:

* task understanding / binding / verification  -> ``carla_cap08c02_live_parking``
  and ``carla_cap08c01_session_parking`` helpers;
* approach motion                               -> ``carla_vln_navigate.main``;
* alignment motion                              -> ``carla_cap07b03_align.main``;
* entry motion                                  -> ``carla_cap07b04_entry.main``;
* pose refinement                               -> ``carla_cap07b05_refine._callback``;
* final verification + completion gate          -> ``carla_cap07b06_final_verify``.

All vehicle motion therefore still goes through AgentIntent ``parking.move``,
the single-use bridge permit, the HMAC token and the Kernel context-revision
guard. This script creates no second session, no second runtime and no direct
CARLA control path of its own; it only decides *which* production stage runs
next, and records what the Kernel and the vehicle actually did.

Usage (canonical W7)::

    /home/gaosong/workspace/.venv-carla010/bin/python \
        scripts/cap130102_graph_parking.py \
        --scenario-config configs/cap12_w7_yaw90_scenario.json \
        --output-dir docs/evidence/cap-13-01-02/carla/run-01 \
        --session-id cap13-01-02-w7-r1

``--compose-only`` composes + validates the graph and exits without touching
CARLA motion.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from dataclasses import replace
import math
import os
import shutil
import sys
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

import carla  # noqa: E402

import carla_cap07b03_align as align03  # noqa: E402
import carla_parking_nav as nav01b  # noqa: E402
import carla_cap07b04_entry as entry04  # noqa: E402
import carla_cap07b05_refine as refine05  # noqa: E402
import carla_cap07b06_final_verify as final06  # noqa: E402
import carla_cap08c01_session_parking as session01  # noqa: E402
import carla_cap08c02_live_parking as live  # noqa: E402
import carla_vln_bind_target as binder  # noqa: E402
import carla_vln_navigate as nav01e  # noqa: E402

from vln.carla.approach_feasibility import (  # noqa: E402
    ApproachPlanStatus,
    plan_approach_endpoint,
)
from vln.carla.entry_scene import build_bay03_entry_route  # noqa: E402
from vln.carla.terminal_approach import (  # noqa: E402
    joint_terminal_stage_required,
)
from vln.carla.authorization import (  # noqa: E402
    authorization_config_environment,
)
from vln.carla.kernel_bridge import CarlaExecutionBridge  # noqa: E402
from vln.carla.parking_geometry import Footprint, footprint_clearance  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    PARKING_FOOTPRINT,
    PARKING_SLOT_HEADING_RAD,
    PARKING_STOP_SPEED_MPS,
)
from vln.carla.parking_scenarios import ParkingScenario  # noqa: E402
from vln.carla.underground_carpark_parking import PARKING_SLOT_XY  # noqa: E402
from vln.carla.runtime_occupancy import (  # noqa: E402
    ObservationView,
    snapshot_from_capture_result,
    snapshot_from_cell_grid,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    STATUS_KNOWN,
    STATUS_UNKNOWN,
)
from vln.carla.session import cleanup_session, leftover_actors  # noqa: E402
from vln.carla.target_region_capture import (  # noqa: E402
    build_target_region_spec,
    capture_target_region,
)
from vln.carla.target_approach import approach_node_for_slot  # noqa: E402
from vln.nav.target_binding import assert_binding_matches_target  # noqa: E402
from vln.nav.binding_runtime import load_binding_artifact  # noqa: E402
from vln.client.host_client import HostClient  # noqa: E402
from vln.parking.autonomous import (  # noqa: E402
    approach_state_from_result,
    authorize_entry,
)
from vln.parking.entry import EntryTolerances  # noqa: E402
from vln.session_closure import (  # noqa: E402
    close_kernel_session,
    determine_session_close_reason,
)
from vln.skills import (  # noqa: E402
    BindingKind,
    JointCandidateEvidence,
    ParkingTaskSpec,
    PlannerGraphStatus,
    PlanningEvidence,
    SkillGraphValidator,
    TaskConstraints,
    VehicleSnapshot,
    approach_verdict_from_endpoint_plan,
    build_default_registry,
    build_production_graph_context,
    compose_planner_graph,
    submit_to_runtime,
)
from vln.runtime_mode import (  # noqa: E402
    DeploymentAuthorizationRequired,
    RunMode,
    RunModeError,
    require_production_authorization,
    runtime_policy_for_mode,
    verify_signer_capable_host,
)
from vln.skills.requirement_composition import (  # noqa: E402
    compose_requirement_graph,
    requirement_report_payloads,
)
from vln.carla.planner_adapter import (  # noqa: E402
    PlannerAdapterResult,
    adapt_and_plan_joint_parking,
    replay_adapter_result_from_joint_plan,
)
from vln.carla.joint_parking import (  # noqa: E402
    VehicleStartPose,
    live_ego_start,
    obstacles_from_object_attribution,
    plan_joint_parking,
    start_from_scenario,
)
from vln.carla.joint_execution import (  # noqa: E402
    joint_connector_plan_from_candidate,
)
from vln.carla.alignment_reachability import (  # noqa: E402
    MAX_LATERAL_WORSENING_M,
    alignment_region_margin_for_terminal,
)
from vln.carla.automatic_target_grounding import (  # noqa: E402
    GROUNDING_GROUNDED,
    PLANNING_READY,
    ground_targets,
)
from vln.carla.active_observation import (  # noqa: E402
    build_conflict_reobserve_request,
    frames_are_independent,
    plan_active_observation,
)
from vln.carla.targeted_observation import (  # noqa: E402
    MAX_TARGETED_VIEWS,
    build_targeted_observation_link,
    build_targeted_observation_requests,
    plan_targeted_observation,
)
from vln.carla.parking_entities import EgoPose2D, bay_entity  # noqa: E402
from vln.nav.binding_recovery import (  # noqa: E402
    EVIDENCE_SOURCE_ACTIVE_OBSERVATION,
    RECOVERY_VACANT,
    assess_target_occupancy,
    build_recovery_binding,
)
from vln.nav.target_binding import CandidateObservation  # noqa: E402
from vln.carla.auto_task_understanding import (  # noqa: E402
    UNDERSTANDING_MODEL_CALL_FAILED,
    UNDERSTANDING_MODEL_OUTPUT_INVALID,
    taichu_text_generator,
    taichu_vision_callable,
    understand_parking_task,
)
from vln.carla.live_planning import (  # noqa: E402
    build_live_runtime_state,
    build_live_scene_geometry_input,
    capture_live_occupancy,
    derive_live_bay_identities,
    live_scene_dynamic_evidence,
    probe_live_dynamic_identities,
    qualified_identity_mappings,
    verify_live_boundary_evidence,
)
from vln.carla.dynamic_obstacle_constraint import (  # noqa: E402
    build_dynamic_obstacle_constraint,
)
from vln.carla.wp2_live_integration import (  # noqa: E402
    apply_wp2_r2_gate_to_requirements,
    build_wp2_skill_graph_evidence,
    run_live_wp2_r2_staging_planning,
)
from vln.carla.steering_calibration import (  # noqa: E402
    load_forward_evidence_from_run,
)
from vln.carla.planner_observation_requirements import (  # noqa: E402
    build_planner_observation_requirements,
    focused_region_polygon,
    merge_observation_into_grid,
)
from vln.carla.scene_constraints import extract_scene_constraints  # noqa: E402
from vln.carla.scene_geometry import (  # noqa: E402
    DiscoveryConfig,
    reconstruct_scene_geometry,
)
from vln.carla.scene_snapshot import collect_scene_snapshot  # noqa: E402
from vln.nav.parking_request import parse_parking_instruction  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402
from vln.carla.north_w6_connector_search import load_cell_grid  # noqa: E402
from vln.skills.episode import SkillGraphEpisode  # noqa: E402
from vln.skills.kernel_dispatch import (  # noqa: E402
    KernelMotionDelegate,
    KernelSessionLink,
    MotionLedger,
)
from vln.skills.graph_update import TargetIdentity  # noqa: E402
from vln.carla.scene_target_geometry import (  # noqa: E402
    SLOT_OCCUPANCY_OCCUPIED,
)
from vln.skills.live_observation import (  # noqa: E402
    DECISION_REPLAN,
    DECISION_SAFE_STOP,
    decision_blocks_execution,
    decision_node_outcome,
    occupancy_grid_of,
    run_runtime_observation_checkpoint,
)
from vln.skills.live_driver import (  # noqa: E402
    LiveDriverAdapters,
    LiveDriverScene,
    run_live_driver,
)
from vln.skills.live_pipeline import (  # noqa: E402
    ListEventSink,
    LivePipelineStatus,
)
from vln.skills.lifecycle_evidence import (  # noqa: E402
    build_after_entry_bundle,
    build_reobservation_bundle,
    validate_after_entry_bundle,
    validate_reobservation_bundle,
)
from vln.skills.production_stages import (  # noqa: E402
    MeasuredTargetEvidence,
    RuntimeObservationEvidence,
    SceneGraphResult,
    attach_simulation_stage_executors,
    attach_stage_executors,
    build_production_registry,
    plan_scene_skill_graph,
    resolve_measured_alignment_target,
)
from vln.simulation_motion import (  # noqa: E402
    DirectTaichuModelClient,
    SIMULATION_MOTION_CAPABILITY,
    SimulationMotionDelegate,
    SimulationMotionError,
    SimulationMotionGateway,
    SimulationMotionNotAuthorized,
    SimulationSessionLink,
    build_stage_motion_request,
    is_simulation_motion_client,
    simulation_provenance,
)
from vln.skills.production_requirement_execution import (  # noqa: E402
    ProductionRequirementStatus,
    ProductionStageStop,
    build_requirement_context,
    execute_production_requirement_graph,
    plan_trust,
    upstream_evidence,
)
from vln.carla.production_entry_adaptation import (  # noqa: E402
    build_production_scene_plan,
)
from vln.carla.entry_clearance import (  # noqa: E402
    entry_trajectory_from_joint_plan,
)
from vln.carla.live_candidate_grounding import (  # noqa: E402
    compose_adapter_result_for_candidate,
    evaluate_live_candidate_grounding,
)
from vln.carla.target_profiles import resolve_target_profile  # noqa: E402
from vln.carla.parking_target_descriptor import (  # noqa: E402
    resolve_target_descriptor,
)
from vln.carla.scene_derived_planning import (  # noqa: E402
    STATUS_PRODUCTION_EXECUTABLE,
)
from vln.skills.requirement_extraction import (  # noqa: E402
    PlannerRequirementEvidence,
    extract_skill_requirements,
)
from vln.skills.runtime_replan import (  # noqa: E402
    replan_after_runtime_observation,
    runtime_replan_request,
)
from vln.skills.session_runtime import (  # noqa: E402
    GraphSessionRunner,
    GraphRunState,
    GraphUpdateApplication,
    NodeState,
)

TASK_ID = "cap13-01-02"
SCHEMA = "vln.cap130102.graph_parking.v1"
DEFAULT_KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/cap18-03-08-43-r3a-build/kernel_host"
)

STAGE_OF_NODE = {
    "understand_task": "GOAL_UNDERSTANDING",
    "bind_target": "TARGET_BINDING",
    "plan_approach": "APPROACH_PLANNING",
    "execute_approach": "APPROACH",
    "verify_target_occupancy": "TARGET_VERIFICATION",
    "align_vehicle": "ALIGNMENT",
    "verify_alignment": "ALIGNMENT_VERIFICATION",
    "enter_bay": "ENTRY",
    "verify_entry": "ENTRY_VERIFICATION",
    "refine_pose": "POSE_REFINEMENT",
    "verify_final": "FINAL_VERIFICATION",
    "completion_gate": "COMPLETION",
}


def _align_focused_polygon_to_grid(
    polygon, primary_grid, *, margin_m: float
):
    """Snap the focused polygon so the observation grid shares cell centres.

    The production merge now rejects a half-cell offset instead of resolving it
    with a floating-point round tie-break, so the focused capture must start on
    the primary grid. Only the minima are shifted (outwards), never inwards.
    """

    step = float(primary_grid.step_m)
    margin = max(0.0, float(margin_m))
    xs = [float(point[0]) for point in polygon]
    ys = [float(point[1]) for point in polygon]
    x_min = min(xs) - margin
    y_min = min(ys) - margin
    kx = math.ceil((x_min - primary_grid.origin_x) / step - 1e-9)
    ky = math.ceil((y_min - primary_grid.origin_y) / step - 1e-9)
    aligned_x = primary_grid.origin_x + kx * step + margin
    aligned_y = primary_grid.origin_y + ky * step + margin
    x_max = max(xs)
    y_max = max(ys)
    return (
        (aligned_x, aligned_y),
        (x_max, aligned_y),
        (x_max, y_max),
        (aligned_x, y_max),
    )


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, indent=2, sort_keys=True, default=str, ensure_ascii=False)
        + "\n",
        encoding="utf-8",
    )


def _write_live_identity_probe_evidence(
    path: Path, evidence, *, summary_path: Optional[Path] = None
) -> dict:
    """Persist full hit-level semantic-lidar evidence, failing loudly.

    Raw hit evidence and the summary live in separate documents:
    ``path`` carries every hit (frame + rig + validity) and the evidence
    digest; ``summary_path`` carries only the summary fields plus the digest
    and raw-file reference.
    """

    try:
        payload = evidence.to_metadata(include_hits=True)
    except Exception as error:  # noqa: BLE001 - explicit serialization failure
        raise RuntimeError(
            "dynamic identity probe evidence serialization failed: "
            f"{type(error).__name__}: {error}"
        ) from error
    try:
        text = (
            json.dumps(
                payload,
                indent=2,
                sort_keys=True,
                ensure_ascii=False,
                allow_nan=False,
            )
            + "\n"
        )
    except (TypeError, ValueError) as error:
        raise RuntimeError(
            "dynamic identity probe evidence JSON encoding failed: "
            f"{type(error).__name__}: {error}"
        ) from error
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        path.write_text(text, encoding="utf-8")
    except OSError as error:
        raise RuntimeError(
            "dynamic identity probe evidence write failed: "
            f"{type(error).__name__}: {error}"
        ) from error
    file_sha256 = hashlib.sha256(text.encode("utf-8")).hexdigest()
    summary_file_sha256 = None
    if summary_path is not None:
        try:
            summary_payload = evidence.to_metadata(include_hits=False)
            summary_payload["evidence_digest"] = payload["evidence_digest"]
            summary_payload["raw_evidence_path"] = str(path)
            summary_payload["raw_evidence_file_sha256"] = file_sha256
            summary_text = (
                json.dumps(
                    summary_payload,
                    indent=2,
                    sort_keys=True,
                    ensure_ascii=False,
                    allow_nan=False,
                )
                + "\n"
            )
        except Exception as error:  # noqa: BLE001
            raise RuntimeError(
                "dynamic identity probe summary serialization failed: "
                f"{type(error).__name__}: {error}"
            ) from error
        summary_path.parent.mkdir(parents=True, exist_ok=True)
        try:
            summary_path.write_text(summary_text, encoding="utf-8")
        except OSError as error:
            raise RuntimeError(
                "dynamic identity probe summary write failed: "
                f"{type(error).__name__}: {error}"
            ) from error
        summary_file_sha256 = hashlib.sha256(
            summary_text.encode("utf-8")
        ).hexdigest()
    return {
        "schema": payload.get("schema"),
        "path": str(path),
        "file_sha256": file_sha256,
        "summary_path": (
            None if summary_path is None else str(summary_path)
        ),
        "summary_file_sha256": summary_file_sha256,
        "evidence_digest": payload.get("evidence_digest"),
        "raw_hits_included": "hits" in payload,
        "hit_count": len(payload.get("hits") or ()),
        "probe_frame_before": payload.get("frame_before"),
        "probe_frame_after": payload.get("frame_after"),
        "captured_at_utc": payload.get("captured_at_utc"),
        "frame_provenance": payload.get("frame_provenance"),
        "hit_summary": payload.get("hit_summary"),
    }


def _capture_live_vision_views(session, ego, out_dir: Path) -> list[dict]:
    """Capture the current live ego RGB views with the existing camera helper.

    Uses ``carla_vln_bind_target.capture_binding_frame`` (the same helper as
    the production binding views) for each production ``GOAL_VIEWS`` spec.
    The helper spawns and destroys its own temporary sensor camera per view;
    no vehicle control is applied and no extra scene actor is created.
    """

    out_dir.mkdir(parents=True, exist_ok=True)
    records: list[dict] = []
    for view_name, offset, pitch, yaw, fov in session01.GOAL_VIEWS:
        observation_id = f"live_task_vision_{view_name}"
        started = _utc_now()
        (
            frame,
            raw_path,
            camera_meta,
            ego_meta,
            camera_pose,
            ego_pose,
        ) = binder.capture_binding_frame(
            session,
            ego,
            out_dir,
            name=observation_id,
            fov=fov,
            camera_offset=offset,
            camera_pitch=pitch,
            camera_yaw=yaw,
        )
        finished = _utc_now()
        path = Path(raw_path).resolve()
        payload = path.read_bytes()
        records.append(
            {
                "observation_id": observation_id,
                "view": view_name,
                "path": str(path),
                "sha256": hashlib.sha256(payload).hexdigest(),
                "bytes": len(payload),
                "width": int(frame.width),
                "height": int(frame.height),
                "frame_id": int(frame.frame_id),
                "timestamp_s": float(frame.timestamp),
                "camera": dict(camera_meta),
                "ego": dict(ego_meta),
                "camera_offset": list(offset),
                "camera_pitch": float(pitch),
                "camera_yaw": float(yaw),
                "fov": float(fov),
                "capture_started_utc": started,
                "capture_completed_utc": finished,
                "source": (
                    "carla.sensor.camera.rgb via "
                    "carla_vln_bind_target.capture_binding_frame"
                ),
            }
        )
    return records


def _run_live_vision_task_understanding(
    instruction: str,
    constraints,
    runtime_state,
    *,
    backend,
    image_paths,
    image_provenance=None,
    max_prompt_candidates: int = 12,
    task_id=None,
    source_paths=None,
    target_candidate_key=None,
):
    """Run production task understanding with real live RGB images.

    No text-only fallback is permitted: missing images fail before any call,
    and a multimodal call that did not carry every image or did not return a
    parsed understanding raises instead of being reported as vision success.
    """

    paths = tuple(os.fspath(path) for path in (image_paths or ()))
    if not paths:
        raise ValueError(
            "live vision task understanding requires real image_paths; "
            "refusing a text-only fallback"
        )
    def _forbid_text_only(prompt: str) -> str:
        raise RuntimeError(
            "text-only fallback is forbidden when live RGB images are required"
        )

    task = understand_parking_task(
        instruction,
        constraints,
        runtime_state,
        generate=_forbid_text_only,
        image_paths=paths,
        generate_images=taichu_vision_callable(backend),
        image_provenance=image_provenance,
        max_prompt_candidates=max_prompt_candidates,
        task_id=task_id,
        source_paths=source_paths,
        target_candidate_key=target_candidate_key,
    )
    metadata = dict(task.prompt_metadata or {})
    vision_meta = metadata.get("vision_model_metadata")
    reasons: list[str] = []
    if metadata.get("vision_input_requested") is not True:
        reasons.append("vision_input_not_requested")
    if metadata.get("vision_input_mode") != "IMAGE_PARTS_DATA_URI":
        reasons.append("vision_input_mode_not_data_uri")
    if metadata.get("vision_call_error"):
        reasons.append(
            "vision_call_error:" + str(metadata.get("vision_call_error"))
        )
    if metadata.get("observation_image_count") != len(paths):
        reasons.append(
            "observation_image_count_mismatch:"
            f"{metadata.get('observation_image_count')}!={len(paths)}"
        )
    if not isinstance(vision_meta, dict):
        reasons.append("vision_model_metadata_missing")
    else:
        if vision_meta.get("image_count") != len(paths):
            reasons.append(
                "request_image_count_mismatch:"
                f"{vision_meta.get('image_count')}!={len(paths)}"
            )
        if vision_meta.get("payload_image_count") != len(paths):
            reasons.append(
                "payload_image_count_mismatch:"
                f"{vision_meta.get('payload_image_count')}!={len(paths)}"
            )
        if vision_meta.get("http_status") != 200:
            reasons.append(
                f"http_status:{vision_meta.get('http_status')}"
            )
        if not str(vision_meta.get("server_response_id") or "").strip():
            reasons.append("server_response_id_missing")
    if task.taichu_called is not True:
        reasons.append("taichu_not_called")
    if task.understanding_status in (
        UNDERSTANDING_MODEL_CALL_FAILED,
        UNDERSTANDING_MODEL_OUTPUT_INVALID,
    ):
        reasons.append(f"understanding_status:{task.understanding_status}")
    if reasons:
        raise RuntimeError(
            "live vision task understanding failed: " + "; ".join(reasons)
        )
    return task


def _vision_request_proof(vision_meta: dict, expected_count: int) -> dict:
    """Client-side proof that the HTTP body carried every live image data URI."""

    images = vision_meta.get("images") or []
    payload = vision_meta.get("image_provenance") or {}
    payload_images = (
        payload.get("images") if isinstance(payload, dict) else None
    ) or []
    content_parts_ok = (
        len(images) == expected_count
        and all(
            isinstance(item, dict)
            and item.get("content_part_type") == "image_url"
            and int(item.get("encoded_chars") or 0) > 0
            for item in images
        )
    )
    payload_ok = (
        isinstance(payload, dict)
        and payload.get("count") == expected_count
        and payload.get("status") == "OK"
        and len(payload_images) == expected_count
        and all(item.get("status") == "OK" for item in payload_images)
    )
    source_shas = [
        item.get("sha256") for item in images if isinstance(item, dict)
    ]
    serialized_shas = [
        item.get("sha256") for item in payload_images if isinstance(item, dict)
    ]
    hashes_match = (
        len(source_shas) == expected_count
        and len(serialized_shas) == expected_count
        and source_shas == serialized_shas
    )
    return {
        "evidence_level": "CLIENT_HTTP_REQUEST",
        "expected_image_count": expected_count,
        "request_image_parts": len(images),
        "payload_image_count": vision_meta.get("payload_image_count"),
        "content_parts_are_image_url_data_uri": bool(content_parts_ok),
        "payload_image_provenance_ok": bool(payload_ok),
        "source_matches_serialized_sha256": bool(hashes_match),
        "image_data_uri_verified": bool(
            content_parts_ok and payload_ok and hashes_match
        ),
        "non_claim": (
            "client-side HTTP request body evidence only; server internal "
            "visual reasoning correctness is not verified here"
        ),
    }


def _live_vision_provenance_payload(
    *,
    task,
    instruction: str,
    session_id: str,
    run_id: str,
    runtime_scene_id: str,
    captured_at_utc: str,
    records,
) -> dict:
    metadata = dict(task.prompt_metadata or {})
    vision_meta = metadata.get("vision_model_metadata") or {}
    raw_bytes = (task.raw_model_output or "").encode("utf-8")
    provenance = {
        "schema": "vln.cap130102.live_vision_task_understanding.v1",
        "task_id": TASK_ID,
        "run_id": run_id,
        "session_id": session_id,
        "runtime_scene_id": runtime_scene_id,
        "scene_id": runtime_scene_id,
        "captured_at_utc": captured_at_utc,
        "instruction": instruction,
        "image_count": len(records),
        "images": [dict(item) for item in records],
        "vision_input_requested": bool(
            metadata.get("vision_input_requested")
        ),
        "vision_input_mode": metadata.get("vision_input_mode"),
        "prompt_metadata": {
            "prompt_chars": metadata.get("prompt_chars"),
            "prompt_sha256": metadata.get("prompt_sha256"),
            "context_sha256": metadata.get("context_sha256"),
            "observation_image_count": metadata.get(
                "observation_image_count"
            ),
            "observation_images": metadata.get("observation_images"),
        },
        "vision_model_metadata": vision_meta,
        "http_summary": {
            "http_status": vision_meta.get("http_status"),
            "server_response_id": vision_meta.get("server_response_id"),
            "request_body_sha256": vision_meta.get(
                "request_body_sha256"
            ),
            "request_body_bytes": vision_meta.get("request_body_bytes"),
            "response_body_sha256": vision_meta.get(
                "response_body_sha256"
            ),
            "response_bytes": vision_meta.get("response_bytes"),
            "assistant_content_sha256": vision_meta.get(
                "assistant_content_sha256"
            ),
            "image_count": vision_meta.get("image_count"),
            "payload_image_count": vision_meta.get("payload_image_count"),
            "image_provenance": vision_meta.get("image_provenance"),
            "images": vision_meta.get("images"),
            "request_contains_image_data_uri": _vision_request_proof(
                vision_meta, len(records)
            ),
        },
        "model_output": {
            "raw_output_sha256": hashlib.sha256(raw_bytes).hexdigest(),
            "raw_output_bytes": len(raw_bytes),
            "taichu_called": task.taichu_called,
            "model_duration_ms": task.model_duration_ms,
        },
        "parsed_understanding": {
            "understanding_status": task.understanding_status,
            "grounding_status": task.grounding_status,
            "planning_readiness": task.planning_readiness,
            "target_selection": task.filters.target_selection,
            "target_bay_id": task.filters.target_bay_id,
            "floor_requirement": task.filters.floor_requirement,
            "side_requirement": task.filters.side_requirement,
            "preferred_entry_side": getattr(
                task.filters, "preferred_entry_side", None
            ),
            "eligible_candidate_count": len(
                task.eligible_candidate_keys
            ),
        },
        "constraint_handling": {
            "user_instruction": instruction,
            "user_explicit_constraint_preserved": (
                task.filters.target_selection is not None
            ),
            "constraint_provenance": task.constraint_provenance,
            "conflicts": list(task.conflicts),
            "reasons": list(task.reasons),
            "model_understanding": (
                None
                if task.model_understanding is None
                else task.model_understanding.to_metadata()
                if hasattr(task.model_understanding, "to_metadata")
                else str(task.model_understanding)
            ),
        },
        "safety": {
            "model_output_is_advisory": True,
            "unknown_occupied_conflict_not_promoted": True,
            "kernel_authorization": "ABSENT_BY_DESIGN",
            "motion_allowed": False,
        },
    }
    return provenance


def _build_live_integration_skill_graph_evidence(
    *,
    live_wp2_r2: dict,
    live_task,
    live_grounding,
    live_planner,
    registry,
    profile,
    target,
    start,
    cells,
    obstacle_points,
    scene_id: str,
    task_id: str,
    provenance: dict,
) -> dict:
    """Build real SkillGraph requirements/contracts that consume WP2-R2.

    The planner result is wrapped with the existing production adapter, the
    requirements are extracted with the production extractor, the WP2-R2
    verdict is applied as a hard gate, and the graph is composed/validated by
    the production composer. No Kernel session, authorization or motion is
    created. A blocked WP2-R2 result can only yield EVIDENCE_PENDING/BLOCKED.
    """

    plan = None
    extraction = None
    composition = None
    validation = None
    plan_reasons: list[str] = []
    if (
        live_planner is not None
        and profile is not None
        and target is not None
        and start is not None
        and cells is not None
    ):
        try:
            plan = build_production_scene_plan(
                live_planner,
                profile,
                target,
                start,
                cells,
                scene_id=scene_id,
                task_id=task_id,
                obstacle_points=tuple(
                    (float(point[0]), float(point[1]))
                    for point in (obstacle_points or ())
                ),
            )
            extraction = extract_skill_requirements(
                plan,
                evidence=PlannerRequirementEvidence(
                    require_refinement=True
                ),
                registry=registry,
            )
            extraction = apply_wp2_r2_gate_to_requirements(
                extraction, live_wp2_r2
            )
            composition = compose_requirement_graph(
                extraction,
                registry,
                facts={
                    "carla_session": "SATISFIED",
                    "vehicle_stopped": "SATISFIED",
                    "occupancy_grid_available": "SATISFIED",
                },
                task_id=task_id,
            )
            validation = composition.validation
        except Exception as error:  # noqa: BLE001 - recorded fail-closed
            plan_reasons.append(
                f"SKILL_GRAPH_EXTRACTION_ERROR:{type(error).__name__}:{error}"
            )
    else:
        plan_reasons.append(
            "LIVE_SKILL_GRAPH_INPUT_UNAVAILABLE:"
            "live_planner/profile/target/start/cells missing"
        )
    evidence_provenance = dict(provenance)
    if plan_reasons:
        evidence_provenance["skill_graph_plan_reasons"] = plan_reasons
    evidence = build_wp2_skill_graph_evidence(
        live_wp2_r2,
        task=live_task,
        grounding=live_grounding,
        requirement_extraction=extraction,
        registry=registry,
        graph_validation=validation,
        provenance=evidence_provenance,
    )
    if plan_reasons:
        evidence["graph_blocking_reasons"] = list(
            dict.fromkeys(
                [
                    *evidence.get("graph_blocking_reasons", []),
                    *plan_reasons,
                ]
            )
        )
        evidence["graph_readiness"] = False
        evidence["graph_readiness_status"] = "EVIDENCE_PENDING"
    return {
        "plan": None if plan is None else plan.to_metadata(),
        "extraction": (
            None if extraction is None else extraction.to_metadata()
        ),
        "composition": (
            None if composition is None else composition.to_metadata()
        ),
        "validation": (
            None
            if validation is None
            else validation.to_dict()
            if hasattr(validation, "to_dict")
            else validation
        ),
        "evidence": evidence,
    }


def _write_live_integration_artifacts(
    output: Path,
    *,
    live_scene_input: dict,
    live_wp2_r2: dict,
    skill_graph_bundle: dict,
    run_provenance: dict,
) -> None:
    """Write the three correlated integration artifacts at the run root."""

    def _attach(payload: dict) -> dict:
        document = dict(payload)
        document["run_provenance"] = dict(run_provenance)
        return document

    _write_json(
        output / "live_scene_geometry_input.json",
        _attach(live_scene_input),
    )
    _write_json(
        output / "live_wp2_r2_result.json", _attach(live_wp2_r2)
    )
    _write_json(
        output / "wp2_skill_graph_evidence.json",
        _attach(skill_graph_bundle["evidence"]),
    )
    _write_json(
        output / "wp2_skill_graph_plan.json",
        {
            "plan": skill_graph_bundle.get("plan"),
            "extraction": skill_graph_bundle.get("extraction"),
            "composition": skill_graph_bundle.get("composition"),
            "validation": skill_graph_bundle.get("validation"),
        },
    )
    _write_json(output / "run_provenance.json", run_provenance)


def _planner_unknown_observation_round(
    *,
    planner,
    live_capture,
    session,
    carla_module,
    target_geometry,
    runtime_scene_id,
    transform,
    dirs,
    args,
    task,
    grounding,
    constraints,
    runtime_state,
    ego_start,
    ego_actor_id,
    enable_dynamic_identity_probe,
    now_utc,
) -> dict:
    """One Planner-UNKNOWN -> focused re-observation -> production merge round.

    The requirement set is derived from the planner's own sampled connector
    footprints. A focused read-only CARLA capture re-probes exactly those
    cells; only production-accepted CLEAR/KNOWN evidence is merged (never a
    downgrade). The planner is re-run only when the observation actually changed
    an occupancy status. Nothing here fabricates a status or a feasible plan.
    """

    plan_metadata = (
        planner.plan.to_metadata()
        if planner.plan is not None
        else {"candidates": []}
    )
    requirements = build_planner_observation_requirements(
        plan_metadata, live_capture.occupancy
    )
    _write_json(
        dirs["graph"] / "planner_observation_requirements.json",
        requirements.to_metadata(),
    )
    summary: dict = {
        "status": "SKIPPED",
        "requirements": {
            "primary_candidate_id": requirements.primary_candidate_id,
            "has_actionable": requirements.has_actionable,
            "requirement_count": len(requirements.requirements),
            "category_summary": dict(requirements.category_summary),
            "cause_summary": dict(requirements.cause_summary),
        },
        "reasons": [],
    }
    primary = requirements.primary()
    if primary is None or not primary.unknown_cells:
        summary["status"] = "NO_UNKNOWN_FOOTPRINT"
        return {"summary": summary, "planner": None}
    polygon = focused_region_polygon(
        primary, margin_m=float(args.live_planner_obs_margin_m)
    )
    if polygon is None:
        summary["status"] = "NO_FOCUSED_REGION"
        return {"summary": summary, "planner": None}
    polygon = _align_focused_polygon_to_grid(
        polygon,
        live_capture.grid,
        margin_m=float(args.live_planner_obs_capture_margin_m),
    )

    observation = capture_live_occupancy(
        session.world,
        carla_module,
        target=target_geometry,
        scene_id=runtime_scene_id,
        run_id=f"{TASK_ID}-planner-obs-{int(time.time())}",
        timestamp_utc=_utc_now(),
        ego_x=float(transform.location.x),
        ego_y=float(transform.location.y),
        ego_yaw_rad=math.radians(float(transform.rotation.yaw)),
        polygon=polygon,
        resolution_m=float(live_capture.grid.step_m),
        margin_m=float(args.live_planner_obs_capture_margin_m),
        max_cells=args.live_max_cells,
        ego_actor_id=int(ego_actor_id),
        enable_dynamic_identity_probe=bool(enable_dynamic_identity_probe),
    )
    merge = merge_observation_into_grid(
        live_capture.occupancy, observation.occupancy
    )
    _write_json(
        dirs["graph"] / "planner_observation_round.json",
        {
            "schema": "vln.carla.planner_observation_round.v1",
            "primary_requirement": primary.to_metadata(),
            "requirements": requirements.to_metadata(),
            "focused_polygon": [[float(x), float(y)] for x, y in polygon],
            "observation": observation.to_dict(),
            "merge": merge.to_metadata(),
        },
    )
    summary["observation"] = {
        "candidate_id": primary.candidate_id,
        "focused_polygon": [[round(float(x), 6), round(float(y), 6)] for x, y in polygon],
        "captured_at_utc": observation.captured_at_utc,
        "frame_before": observation.frame_before,
        "frame_after": observation.frame_after,
        "status_counts": observation.to_dict().get("status_counts"),
    }
    summary["merge"] = {
        "stale": merge.stale,
        "changed": merge.changed,
        "merged_cell_count": merge.merged_cell_count,
        "observed_cell_count": merge.observed_cell_count,
        "counts_before": dict(merge.counts_before),
        "counts_after": dict(merge.counts_after),
        "reasons": list(merge.reasons),
    }
    if not merge.changed:
        summary["status"] = "NO_EVIDENCE_GAIN"
        summary["reasons"].append(
            "focused observation did not change any required cell; planner "
            "re-evaluation skipped (fail-closed)"
        )
        return {"summary": summary, "planner": None}

    planner_after = adapt_and_plan_joint_parking(
        task,
        grounding,
        constraints,
        runtime_state,
        target_geometry=target_geometry,
        ego_start=ego_start,
        cells=merge.cells,
        known_obstacles=(),
        unknown_obstacles=(),
        evidence_dir=dirs["graph"] / "live_planning_after_observation",
        max_endpoints=5,
        max_candidates=40,
        store_poses=True,
        now_utc=now_utc,
        max_start_age_s=120.0,
        constraints_path=str(dirs["graph"] / "live_scene_constraints.json"),
        runtime_path=str(dirs["graph"] / "live_runtime_state.json"),
        ego_self_exclusion=True,
        entry_maneuver_search=bool(
            getattr(args, "live_entry_maneuver_search", False)
        ),
    )
    planner_after.save(
        dirs["graph"] / "live_planner_result_after_observation.json"
    )
    summary["status"] = "REPLANNED"
    summary["planner_after"] = {
        "status": planner_after.status,
        "gate_status": planner_after.gate.status,
        "planner_status": planner_after.planner_status,
        "planner_call_count": planner_after.planner_call_count,
        "selected_plan_candidate_id": planner_after.selected_plan_candidate_id,
        "blocking_reasons": list(planner_after.blocking_reasons),
    }
    return {"summary": summary, "planner": planner_after}


def _kernel_records(payload) -> list[dict]:
    """Harvest real Kernel correlations out of a stage result."""

    records: list[dict] = []
    if not isinstance(payload, dict):
        return records
    for key in ("kernel_correlations", "kernel_executions", "kernel"):
        value = payload.get(key)
        if isinstance(value, dict):
            value = [value]
        if not isinstance(value, (list, tuple)):
            continue
        for item in value:
            if isinstance(item, dict) and item.get("request_id"):
                records.append(
                    {
                        "request_id": item.get("request_id"),
                        "intent_id": item.get("intent_id"),
                        "session_id": item.get("session_id"),
                        "capability_id": item.get("capability_id", "parking.move"),
                        "execution_status": item.get("execution_status"),
                        "submission_status": item.get("submission_status"),
                        "observation_status": item.get("observation_status"),
                        "context_revision": item.get("context_revision"),
                        "moved_m": item.get("moved_m"),
                        "stop_reason": item.get("stop_reason"),
                    }
                )
    for round_record in payload.get("rounds") or ():
        if isinstance(round_record, dict):
            records.extend(_kernel_records(round_record))
    return records


def _state(session, ego) -> dict:
    return entry04._state(session, ego)


# A replay may only execute against the scene the archived plan was produced
# from. These are explicit tolerances, not defaults: the archived start pose
# and the live spawn are both first-class values and must agree.
REPLAY_MAX_START_POSITION_DELTA_M = 0.5
REPLAY_MAX_START_HEADING_DELTA_DEG = 5.0
REPLAY_MAX_TARGET_CENTER_DELTA_M = 0.10
REPLAY_MAX_VEHICLE_SPEED_MPS = 0.05


def _wrap_deg(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def _replay_consistency_record(
    adapter_result: PlannerAdapterResult,
    scenario: ParkingScenario,
    session,
    ego,
    measured_target,
) -> dict:
    """Compare the archived joint plan with the live session that will run it."""

    plan = adapter_result.plan
    if plan is None or plan.selected is None:
        raise RuntimeError("replay consistency requires a selected joint plan")
    start = plan.start_pose
    actual = _state(session, ego)
    position_delta = math.hypot(
        float(actual["x"]) - start.x, float(actual["y"]) - start.y
    )
    heading_delta = abs(
        _wrap_deg(float(actual["yaw_deg"]) - math.degrees(start.yaw_rad))
    )
    speed = float(actual.get("speed") or 0.0)
    target_meta = measured_target.to_metadata()
    measured_center = target_meta.get("bay_center")
    reassessment = dict((plan.inputs_metadata or {}).get("reassessment") or {})
    archived_center = reassessment.get("target_center_xy_m")
    center_delta = None
    if isinstance(measured_center, (list, tuple)) and isinstance(
        archived_center, (list, tuple)
    ):
        center_delta = math.hypot(
            float(measured_center[0]) - float(archived_center[0]),
            float(measured_center[1]) - float(archived_center[1]),
        )
    reasons: list[str] = []
    if position_delta > REPLAY_MAX_START_POSITION_DELTA_M:
        reasons.append(
            f"EGO_START_POSITION_DELTA_M:{position_delta:.4f}"
        )
    if heading_delta > REPLAY_MAX_START_HEADING_DELTA_DEG:
        reasons.append(f"EGO_START_HEADING_DELTA_DEG:{heading_delta:.4f}")
    if speed > REPLAY_MAX_VEHICLE_SPEED_MPS:
        reasons.append(f"VEHICLE_NOT_STOPPED_MPS:{speed:.4f}")
    if center_delta is None:
        reasons.append("ARCHIVED_TARGET_CENTER_MISSING")
    elif center_delta > REPLAY_MAX_TARGET_CENTER_DELTA_M:
        reasons.append(f"TARGET_CENTER_DELTA_M:{center_delta:.4f}")
    if plan.target_id != scenario.target_bay:
        reasons.append(
            f"TARGET_ID_MISMATCH:{plan.target_id}!={scenario.target_bay}"
        )
    return {
        "schema": "vln.skills.replay_consistency.v1",
        "source_path": (adapter_result.provenance or {}).get("source_path"),
        "archived_scene_id": plan.scene_id,
        "consistent": not reasons,
        "reasons": reasons,
        "current_ego_pose": {
            "x": actual["x"],
            "y": actual["y"],
            "yaw_deg": actual["yaw_deg"],
            "speed_mps": round(speed, 4),
            "frame": actual["frame"],
        },
        "archived_start_pose": {
            "x": start.x,
            "y": start.y,
            "yaw_deg": round(math.degrees(start.yaw_rad), 6),
            "speed_mps": start.speed_mps,
            "captured_at_utc": start.captured_at_utc,
        },
        "position_delta_m": round(position_delta, 6),
        "heading_delta_deg": round(heading_delta, 6),
        "target_identity": (
            f"{scenario.target_bay}/{scenario.target_slot_node}"
        ),
        "target_center_delta_m": (
            None if center_delta is None else round(center_delta, 6)
        ),
        "map_name": str(session.world.get_map().name),
        "checked_at_utc": _utc_now(),
    }


def _joint_handoff_record(
    adapter_result: PlannerAdapterResult,
    graph_result,
) -> dict:
    """Prove the graph consumes the exact archived connector trajectory."""

    plan = adapter_result.plan
    selected = None if plan is None else plan.selected
    archived = (
        []
        if selected is None
        else [
            [float(value) for value in pose]
            for pose in (selected.connector or {}).get("path") or ()
        ]
    )
    execution_plan = graph_result.joint_execution_plan or {}
    execution = [
        [float(value) for value in pose]
        for pose in execution_plan.get("poses") or ()
    ]
    same_length = bool(archived) and len(archived) == len(execution)
    max_delta = None
    if same_length:
        max_delta = max(
            abs(a - b)
            for archived_pose, execution_pose in zip(archived, execution)
            for a, b in zip(archived_pose, execution_pose)
        )
    graph = graph_result.graph
    candidate_id = None if selected is None else selected.candidate_id
    bound = bool(
        graph is not None
        and any(
            binding.kind == BindingKind.CONTEXT
            and binding.ref == "scene.joint_candidate"
            for node in graph.nodes
            for binding in node.inputs
        )
    )
    return {
        "schema": "vln.skills.joint_handoff.v1",
        "candidate_id": candidate_id,
        "graph_joint_candidate_id": (
            None if graph is None else graph.metadata.get("joint_candidate_id")
        ),
        "scene_joint_candidate_bound": bound,
        "terminal_kind": execution_plan.get("terminal_kind"),
        "archived_pose_count": len(archived),
        "execution_pose_count": len(execution),
        "max_pose_delta": max_delta,
        "trajectory_preserved": bool(
            same_length
            and max_delta is not None
            and max_delta <= 1e-5
            and candidate_id is not None
            and graph is not None
            and graph.metadata.get("joint_candidate_id") == candidate_id
            and bound
        ),
    }


class _SharedHostClient:
    """Session-owned HostClient facade handed to the production stage runners.

    ``carla_cap07b04_entry.main`` closes whatever host client it is given (it has
    no ``keep_runtime`` guard, unlike ``carla_cap07b03_align`` and
    ``carla_vln_navigate``). A closed client would be silently re-spawned by
    ``HostClient.start()``, producing a *second* kernel_host with no sessions -
    which is how run-01 lost the session after Entry. The graph runner owns the
    session transport, so ``close()`` here is intentionally a no-op.
    """

    def __init__(self, inner) -> None:
        self._inner = inner
        self.close_requests = 0

    def send(self, request):
        return self._inner.send(request)

    def request_line(self, text):
        return self._inner.request_line(text)

    def start(self):
        return self._inner.start()

    @property
    def stderr_lines(self):
        return self._inner.stderr_lines

    @property
    def pid(self):
        return self._inner.pid

    def is_running(self):
        return self._inner.is_running()

    def close(self, timeout: float = 5.0):
        self.close_requests += 1

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


class _SharedBridge:
    """Same ownership rule for the execution bridge and its single-use permits."""

    def __init__(self, inner) -> None:
        self._inner = inner
        self.close_requests = 0

    @property
    def endpoint(self):
        return self._inner.endpoint

    @property
    def token(self):
        return self._inner.token

    @property
    def transactions(self):
        return self._inner.transactions

    def set_handler(self, handler):
        return self._inner.set_handler(handler)

    def register_permit(self, **kwargs):
        return self._inner.register_permit(**kwargs)

    def revoke_permit(self, request_id):
        return self._inner.revoke_permit(request_id)

    def get_transaction(self, request_id):
        return self._inner.get_transaction(request_id)

    def start(self):
        return self._inner.start()

    def close(self):
        self.close_requests += 1

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()


def _run_requirement_production_path(
    *,
    planner_adapter_result: PlannerAdapterResult,
    profile,
    target,
    start: VehicleStartPose,
    cells,
    obstacle_points,
    executors: dict,
    session_context: dict,
    registry,
    link: KernelSessionLink,
    output: Path,
    dirs: dict,
    scenario,
    instruction: str,
    args,
    run: dict,
    state: dict,
    run_state: dict,
) -> dict:
    """Production planner output -> requirement graph -> Agent-Kernel.

    The requirement graph covers the four motion capabilities. The existing
    production stages that the requirement vocabulary defers (task
    understanding, binding, approach endpoint planning, target verification)
    are executed through the same attached executors: binding/planning before
    the graph, target verification between Approach and Alignment. The final
    verification and completion gate run after the graph; only the gate can
    report ``parking_completed``.
    """

    graph_dir = dirs["graph"]

    def _call(skill_id: str, inputs: dict) -> dict:
        executor = executors.get(skill_id)
        if not callable(executor):
            raise RuntimeError(f"no production executor for {skill_id}")
        result = executor(dict(inputs))
        if not isinstance(result, dict):
            raise RuntimeError(
                f"{skill_id} returned {type(result).__name__}, not a mapping"
            )
        return result

    def _fail(status: str, error=None, **extra) -> dict:
        return {
            "failed": True,
            "status": status,
            "error": error,
            **extra,
        }

    if args.resume:
        return _fail(
            "REQUIREMENT_RESUME_UNSUPPORTED",
            "the requirement graph cannot resume an archived planner graph",
        )

    try:
        understanding = _call(
            "vln.task.understanding", {"session_context": session_context}
        )
        if understanding.get("outcome") != "OK":
            return _fail(
                "TASK_UNDERSTANDING_" + str(understanding.get("outcome")),
                understanding.get("failure_reason"),
            )
        binding = _call(
            "vln.binding.scene",
            {
                "session_context": session_context,
                "binding_instruction": understanding.get("binding_instruction"),
            },
        )
        if binding.get("outcome") != "OK":
            return _fail(
                "TARGET_BINDING_" + str(binding.get("outcome")),
                binding.get("failure_reason"),
            )
        selected = (
            None
            if planner_adapter_result.plan is None
            else planner_adapter_result.plan.selected
        )
        if selected is None:
            return _fail("PLANNER_SELECTED_CANDIDATE_MISSING")
        approach_plan = _call(
            "vln.approach.endpoint_plan",
            {
                "session_context": session_context,
                "binding": binding.get("binding"),
                "task_id": TASK_ID,
                "joint_candidate": selected.to_metadata(),
            },
        )
        if approach_plan.get("outcome") != "OK":
            return _fail(
                "APPROACH_PLANNING_" + str(approach_plan.get("outcome")),
                approach_plan.get("failure_reason"),
            )

        adapted = build_production_scene_plan(
            planner_adapter_result,
            profile,
            target,
            start,
            cells,
            scene_id=f"{scenario.scenario_id}:{scenario.start_node}",
            task_id=TASK_ID,
            obstacle_points=obstacle_points,
        )
        _write_json(graph_dir / "requirement_plan.json", adapted.to_metadata())
        plan_record = {
            "plan_status": adapted.status,
            "plan_reasons": list(adapted.reasons),
            "stage_status": dict(adapted.stage_status),
        }
        if adapted.status != STATUS_PRODUCTION_EXECUTABLE:
            return _fail(
                "REQUIREMENT_PLAN_" + str(adapted.status),
                "; ".join(adapted.reasons),
                plan=plan_record,
            )

        identity, digest = plan_trust(adapted)
        revision_record = link.session_get()
        revision = revision_record.get("context_revision")
        if type(revision) is not int:
            return _fail("SESSION_REVISION_UNAVAILABLE")
        context = build_requirement_context(
            session_context=session_context,
            instruction=instruction,
            scenario=scenario,
            identity=identity,
            digest=digest,
            observation_revision=revision,
            upstream={
                "plan_approach": {
                    "endpoint_plan_path": approach_plan.get(
                        "endpoint_plan_path"
                    ),
                    "joint_execution_plan_path": approach_plan.get(
                        "joint_execution_plan_path"
                    ),
                    "joint_execution_plan": approach_plan.get(
                        "joint_execution_plan"
                    ),
                },
                "bind_target": {
                    "binding_path": binding.get("binding_path"),
                },
            },
            reobserve_request={
                "scene_id": adapted.planning_input.scene_id,
                "target_bay_id": scenario.target_bay,
                "target_slot_node_id": scenario.target_slot_node,
                "reason": "reobserve requested by the requirement graph",
            },
        )
        _write_json(
            graph_dir / "requirement_context.json",
            _requirement_context_record(context),
        )

        requirement_runner = (
            GraphSessionRunner(
                registry,
                link=link,
                state_path=(
                    output / "graph" / "requirement_graph_run_state.json"
                ),
            )
        )

        def after_approach(_round_result):
            approach_run = run.get("approach_run") or {}
            raw_approach = approach_run.get("result") or {}
            if not raw_approach:
                raise ProductionStageStop(
                    ProductionRequirementStatus.BLOCKED,
                    ("APPROACH_RESULT_UNAVAILABLE_FOR_VERIFICATION",),
                )
            verification = _call(
                "vln.verification.live_target",
                {
                    "session_context": session_context,
                    "binding": binding.get("binding"),
                    "approach_result": raw_approach,
                },
            )
            if verification.get("outcome") != "OK":
                raise ProductionStageStop(
                    ProductionRequirementStatus.SAFE_STOP,
                    (
                        verification.get("failure_reason")
                        or "live target verification failed",
                    ),
                    details={
                        "verification": verification.get("verification"),
                        "summary": verification.get("summary"),
                    },
                )
            if verification.get("graph_update_request") is not None:
                raise ProductionStageStop(
                    ProductionRequirementStatus.BLOCKED,
                    ("RUNTIME_REPLAN_NOT_SUPPORTED_IN_REQUIREMENT_GRAPH",),
                    details={
                        "graph_update_request": verification.get(
                            "graph_update_request"
                        )
                    },
                )
            return {
                "upstream": upstream_evidence(
                    "verify_target_occupancy",
                    {
                        "verification_path": verification.get(
                            "verification_path"
                        ),
                        "entry_authorization_path": verification.get(
                            "entry_authorization_path"
                        ),
                    },
                    identity=identity,
                    digest=digest,
                )
            }

        ego_actor = session_context.get("ego")
        velocity = ego_actor.get_velocity()
        ego_speed = math.hypot(float(velocity.x), float(velocity.y))
        requirement = execute_production_requirement_graph(
            adapted,
            registry,
            requirement_runner,
            link=link,
            context=context,
            facts={
                "carla_session": "SATISFIED",
                "vehicle_stopped": (
                    "SATISFIED" if ego_speed <= 0.05 else "UNSATISFIED"
                ),
                "occupancy_grid_available": "SATISFIED",
            },
            planner_evidence=PlannerRequirementEvidence(require_refinement=True),
            after_approach=after_approach,
        )
        _write_json(
            graph_dir / "requirement_extraction.json",
            None
            if requirement.extraction is None
            else requirement.extraction.to_metadata(),
        )
        _write_json(
            graph_dir / "requirement_composition.json",
            None
            if requirement.composition is None
            else requirement.composition.to_metadata(),
        )
        _write_json(
            graph_dir / "requirement_execution.json",
            requirement.to_metadata(),
        )
        composition = requirement.composition
        validation = None if composition is None else composition.validation
        requirement_metadata = requirement.to_metadata()
        if composition is None or validation is None:
            return _fail(
                requirement.status,
                "; ".join(requirement.reasons),
                requirement=requirement_metadata,
            )
        final_state = requirement.final_state
        if final_state is None:
            final_state = GraphRunState(
                graph_id=composition.graph.graph_id,
                graph_revision=composition.graph.fingerprint(),
                session_id=link.session_id,
                context_revision=link.context_revision,
                status=requirement.status,
                task_outcome="UNKNOWN",
                parking_completed=False,
                nodes={},
            )
        final_out = None
        gate_out = None
        if requirement.status == ProductionRequirementStatus.COMPLETED:
            final_out = _call(
                "vln.verification.final",
                {
                    "session_context": session_context,
                    "after_entry_bundle": (
                        requirement.outputs.get("enter_bay") or {}
                    ).get("after_entry_bundle"),
                    "refinement_result": (
                        requirement.outputs.get("refine_pose") or {}
                    ).get("refinement_result"),
                },
            )
            if final_out.get("outcome") != "OK":
                final_state = replace(
                    final_state,
                    status="SAFE_STOP",
                    task_outcome="UNKNOWN",
                    parking_completed=False,
                )
                return {
                    "failed": False,
                    "status": "FINAL_VERIFICATION_"
                    + str(final_out.get("outcome")),
                    "error": final_out.get("failure_reason"),
                    "composition": composition,
                    "validation": validation,
                    "run_state": final_state,
                    "requirement": requirement,
                    "final": final_out,
                    "gate": None,
                    "plan": plan_record,
                }
            gate_out = _call(
                "vln.verification.completion_gate",
                {
                    "session_context": session_context,
                    "final_verification": final_out.get("final_verification"),
                },
            )
            gate_completed = bool(gate_out.get("parking_completed") is True)
            final_state = replace(
                final_state,
                status="EXECUTED" if gate_completed else "NOT_COMPLETED",
                task_outcome="SUCCESS" if gate_completed else "UNKNOWN",
                parking_completed=gate_completed,
            )
            overall = "PASS" if gate_completed else "NOT_COMPLETED"
        else:
            final_state = replace(
                final_state,
                status=str(requirement.status),
                parking_completed=False,
            )
            overall = requirement.status
        return {
            "failed": False,
            "status": overall,
            "error": None,
            "composition": composition,
            "validation": validation,
            "run_state": final_state,
            "requirement": requirement,
            "final": final_out,
            "gate": gate_out,
            "plan": plan_record,
        }
    except Exception as error:  # noqa: BLE001 - recorded by the caller
        return _fail(
            "REQUIREMENT_EXECUTION_ERROR",
            f"{type(error).__name__}: {error}",
        )


def _run_live_pipeline_production_path(
    *,
    planner_adapter_result,
    profile,
    target,
    start,
    cells,
    obstacle_points,
    executors: dict,
    session_context: dict,
    registry,
    link: KernelSessionLink,
    output: Path,
    dirs: dict,
    scenario,
    instruction: str,
    args,
    run: dict,
    state: dict,
    run_state: dict,
    observation: dict,
    grounding: dict,
    scene_id: str,
    wp2_r2_planning: dict | None = None,
    live_task=None,
    live_grounding=None,
) -> dict:
    """CAP-15-DEMO-01-03: live scene half -> ``run_live_pipeline``.

    The CARLA world, ego, Agent-Kernel session, bridge and production stage
    executors are the existing live driver objects. Only the orchestration is
    delegated to :func:`vln.skills.live_pipeline.run_live_pipeline`; every
    motion still runs through the attached ``KernelMotionDelegate`` stages and
    the single-use Agent-Kernel ``parking.move`` permit path.
    """

    graph_dir = dirs["graph"]

    def _call(skill_id: str, inputs: dict) -> dict:
        executor = executors.get(skill_id)
        if not callable(executor):
            raise RuntimeError(f"no production executor for {skill_id}")
        result = executor(dict(inputs))
        if not isinstance(result, dict):
            raise RuntimeError(
                f"{skill_id} returned {type(result).__name__}, not a mapping"
            )
        return result

    def _fail(status: str, error=None, **extra) -> dict:
        return {
            "failed": True,
            "status": status,
            "error": error,
            **extra,
        }

    selected = (
        None
        if planner_adapter_result.plan is None
        else planner_adapter_result.plan.selected
    )
    if selected is None:
        return _fail("PLANNER_SELECTED_CANDIDATE_MISSING")

    adapted = build_production_scene_plan(
        planner_adapter_result,
        profile,
        target,
        start,
        cells,
        scene_id=scene_id,
        task_id=TASK_ID,
        obstacle_points=obstacle_points,
    )
    _write_json(graph_dir / "requirement_plan.json", adapted.to_metadata())
    plan_record = {
        "plan_status": adapted.status,
        "plan_reasons": list(adapted.reasons),
        "stage_status": dict(adapted.stage_status),
    }
    if adapted.status != STATUS_PRODUCTION_EXECUTABLE:
        return _fail(
            "REQUIREMENT_PLAN_" + str(adapted.status),
            "; ".join(adapted.reasons),
            plan=plan_record,
        )

    identity, digest = plan_trust(adapted)
    session_record = link.session_get()
    if not session_record.get("accepted"):
        return _fail("SESSION_NOT_ACTIVE")
    revision = session_record.get("context_revision")
    if type(revision) is not int:
        return _fail("SESSION_REVISION_UNAVAILABLE")

    ego_actor = session_context.get("ego")
    velocity = ego_actor.get_velocity()
    ego_speed = math.hypot(float(velocity.x), float(velocity.y))
    facts = {
        "carla_session": "SATISFIED",
        "vehicle_stopped": "SATISFIED" if ego_speed <= 0.05 else "UNSATISFIED",
        "occupancy_grid_available": "SATISFIED",
    }

    binding_state: dict = {}
    sink = ListEventSink()

    def understand_task(text: str) -> dict:
        return _call(
            "vln.task.understanding",
            {"session_context": session_context, "instruction": text},
        )

    def bind_target(understanding: dict) -> dict:
        result = _call(
            "vln.binding.scene",
            {
                "session_context": session_context,
                "binding_instruction": understanding.get("binding_instruction"),
            },
        )
        binding_state["result"] = result
        return result

    def plan_approach(
        binding: dict, joint_candidate
    ) -> dict:
        return _call(
            "vln.approach.endpoint_plan",
            {
                "session_context": session_context,
                "binding": binding.get("binding"),
                "task_id": TASK_ID,
                "joint_candidate": joint_candidate,
            },
        )

    def after_approach(_round_result) -> dict:
        approach_run = run.get("approach_run") or {}
        raw_approach = approach_run.get("result") or {}
        if not raw_approach:
            raise ProductionStageStop(
                ProductionRequirementStatus.BLOCKED,
                ("APPROACH_RESULT_UNAVAILABLE_FOR_VERIFICATION",),
            )
        verification = _call(
            "vln.verification.live_target",
            {
                "session_context": session_context,
                "binding": (binding_state.get("result") or {}).get("binding"),
                "approach_result": raw_approach,
            },
        )
        if verification.get("outcome") != "OK":
            raise ProductionStageStop(
                ProductionRequirementStatus.SAFE_STOP,
                (
                    verification.get("failure_reason")
                    or "live target verification failed",
                ),
                details={
                    "verification": verification.get("verification"),
                    "summary": verification.get("summary"),
                },
            )
        if verification.get("graph_update_request") is not None:
            raise ProductionStageStop(
                ProductionRequirementStatus.BLOCKED,
                ("RUNTIME_REPLAN_NOT_SUPPORTED_IN_REQUIREMENT_GRAPH",),
                details={
                    "graph_update_request": verification.get(
                        "graph_update_request"
                    )
                },
            )
        return {
            "upstream": upstream_evidence(
                "verify_target_occupancy",
                {
                    "verification_path": verification.get("verification_path"),
                    "entry_authorization_path": verification.get(
                        "entry_authorization_path"
                    ),
                },
                identity=identity,
                digest=digest,
            )
        }

    def final_verify(outputs) -> dict:
        return _call(
            "vln.verification.final",
            {
                "session_context": session_context,
                "after_entry_bundle": (
                    outputs.get("enter_bay") or {}
                ).get("after_entry_bundle"),
                "refinement_result": (
                    outputs.get("refine_pose") or {}
                ).get("refinement_result"),
            },
        )

    def completion_gate(final_verification) -> dict:
        return _call(
            "vln.verification.completion_gate",
            {
                "session_context": session_context,
                "final_verification": final_verification,
            },
        )

    def _pipeline_revision() -> int:
        revision = link.context_revision
        if type(revision) is int:
            return revision
        record = link.session_get()
        value = record.get("context_revision")
        if type(value) is not int:
            raise ValueError("SESSION_REVISION_UNAVAILABLE")
        return value

    driver_scene = LiveDriverScene(
        plan=adapted,
        session_context=session_context,
        scenario=scenario,
        facts=facts,
        observation_revision=revision,
        scene_id=scene_id,
        observation=dict(observation),
        grounding=dict(grounding),
        joint_candidate=selected.to_metadata(),
        reobserve_request={
            "scene_id": adapted.planning_input.scene_id,
            "target_bay_id": scenario.target_bay,
            "target_slot_node_id": scenario.target_slot_node,
            "reason": "reobserve requested by the live pipeline",
        },
        planner_evidence=PlannerRequirementEvidence(require_refinement=True),
        wp2_r2_planning=dict(wp2_r2_planning or {}),
        observation_revision_source=_pipeline_revision,
    )
    adapters = LiveDriverAdapters(
        understand_task=understand_task,
        bind_target=bind_target,
        plan_approach=plan_approach,
        after_approach=after_approach,
        final_verify=final_verify,
        completion_gate=completion_gate,
        scene=driver_scene,
        task_id=TASK_ID,
        events=sink,
        require_refinement=True,
    )
    runner = GraphSessionRunner(
        registry,
        link=link,
        state_path=output / "graph" / "live_pipeline_run_state.json",
    )
    try:
        outcome = run_live_driver(
            instruction,
            adapters=adapters,
            registry=registry,
            link=link,
            runner=runner,
        )
    except Exception as error:  # noqa: BLE001 - recorded by the caller
        _write_json(
            graph_dir / "live_pipeline_events.json",
            [event.to_dict() for event in sink.events],
        )
        return _fail(
            "LIVE_PIPELINE_EXECUTION_ERROR",
            f"{type(error).__name__}: {error}",
        )

    pipeline = outcome.pipeline
    requirement = pipeline.requirement
    composition = None if requirement is None else requirement.composition
    validation = None if composition is None else composition.validation
    wp2_graph_evidence = None
    if wp2_r2_planning:
        wp2_graph_evidence = build_wp2_skill_graph_evidence(
            wp2_r2_planning,
            task=live_task,
            grounding=live_grounding,
            requirement_extraction=(
                None if requirement is None else requirement.extraction
            ),
            registry=registry,
            graph_validation=validation,
        )
        _write_json(
            graph_dir / "wp2_skill_graph_evidence.json",
            wp2_graph_evidence,
        )
    _write_json(graph_dir / "live_pipeline_result.json", pipeline.to_metadata())
    _write_json(
        graph_dir / "live_pipeline_events.json",
        [event.to_dict() for event in pipeline.events],
    )
    _write_json(
        graph_dir / "live_pipeline_driver_evidence.json", outcome.evidence
    )
    if requirement is not None:
        _write_json(
            graph_dir / "requirement_execution.json",
            requirement.to_metadata(),
        )
    if composition is not None:
        _write_json(
            graph_dir / "requirement_composition.json",
            composition.to_metadata(),
        )
    return {
        "failed": False,
        "status": pipeline.status,
        "error": (
            None
            if pipeline.parking_completed
            else "; ".join(pipeline.reasons) or pipeline.status
        ),
        "pipeline": pipeline,
        "requirement": requirement,
        "composition": composition,
        "validation": validation,
        "plan": plan_record,
        "driver_evidence": outcome.evidence,
        "events": sink.events,
        "wp2_skill_graph_evidence": wp2_graph_evidence,
    }


def _requirement_context_record(context: dict) -> dict:
    """JSON-safe context audit (path, source kind, identity, digest)."""

    def _walk(value):
        from vln.skills.parameter_instantiation import ParameterEvidence

        if isinstance(value, ParameterEvidence):
            return {
                "source_kind": value.source_kind,
                "source": value.source,
                "value_type": type(value.value).__name__,
                "value_digest": hashlib.sha256(
                    json.dumps(
                        value.value, sort_keys=True, default=str
                    ).encode("utf-8")
                ).hexdigest(),
                "target_identity": dict(value.target_identity),
                "plan_digest": value.plan_digest,
                "observation_revision": value.observation_revision,
            }
        if isinstance(value, dict):
            return {key: _walk(item) for key, item in value.items()}
        return {"value_type": type(value).__name__}

    return _walk(context)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--kernel-host", default=str(DEFAULT_KERNEL_HOST))
    parser.add_argument(
        "--output-dir",
        default=f"docs/evidence/cap-13-01-02/carla/run-{int(time.time())}",
    )
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--session-id", default=f"{TASK_ID}-s1-{int(time.time())}")
    parser.add_argument("--scenario-config", required=True)
    parser.add_argument("--instruction", default=None)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--model-timeout", type=float, default=240.0)
    parser.add_argument("--kernel-exec-timeout-ms", type=int, default=180000)
    parser.add_argument("--binding-recovery-max-views", type=int, default=3)
    parser.add_argument("--binding-recovery-min-vacant", type=int, default=2)
    parser.add_argument(
        "--prebound-binding-json",
        default=None,
        help=(
            "VALIDATION ONLY: reuse a real bound target artifact produced in "
            "the same scene; identity is checked and live target verification "
            "still runs from the execution pose"
        ),
    )
    parser.add_argument("--approach-continuation", default="baseline")
    parser.add_argument(
        "--joint-terminal-fine-approach",
        action="store_true",
        help=(
            "two-stage Approach: coarse evaluated joint connector to a "
            "distinct staging pose, then a bounded audited terminal connector "
            "into the original endpoint through a second Kernel authorization. "
            "Always on when a joint connector is planned for the production "
            "0.10 m gate; the single-stage coarse connector cannot meet it"
        ),
    )
    parser.add_argument(
        "--joint-terminal-staging-offset-m",
        type=float,
        default=2.4,
        help=(
            "with --joint-terminal-fine-approach, coarse-connector stop "
            "distance before the evaluated endpoint"
        ),
    )
    parser.add_argument(
        "--runtime-observation",
        choices=("off", "advisory", "enforce"),
        default="advisory",
        help=(
            "runtime target-region occupancy checkpoint after binding: "
            "off, advisory (record the decision, keep the pre-composed graph) "
            "or enforce (hold/stop on REOBSERVE/REPLAN/SAFE_STOP)"
        ),
    )
    parser.add_argument(
        "--runtime-observation-max-cells",
        type=int,
        default=4000,
        help="hard cell cap for one runtime target-region capture",
    )
    # Mid-obstacle injection is the existing carla_vln_navigate mechanism: the
    # obstacle is spawned from inside the Kernel-invoked driving segment, i.e.
    # only after the vehicle has really started moving.
    parser.add_argument(
        "--mid-obstacle-round",
        type=int,
        default=0,
        help="drive round in which the mid-segment obstacle appears; 0 disables",
    )
    parser.add_argument(
        "--mid-obstacle-edge",
        default="w8,park_entry",
        help="FROM,TO approach graph edge the moving segment must be on",
    )
    parser.add_argument("--mid-obstacle-edge-s", type=float, default=1.5)
    parser.add_argument("--mid-obstacle-trigger-edge-s", type=float, default=0.2)
    parser.add_argument(
        "--mid-obstacle-blueprint", default="static.prop.trafficcone01"
    )
    parser.add_argument("--mid-obstacle-z", type=float, default=5.8)
    parser.add_argument("--mid-obstacle-yaw-offset-deg", type=float, default=90.0)
    # Post-approach injection reuses the same real spawn mechanism, but from
    # the graph runner itself: the obstacle appears while the vehicle is
    # already stopped at the approach endpoint, right before the second
    # runtime observation decides whether the remaining plan still holds.
    parser.add_argument(
        "--post-approach-obstacle-x",
        type=float,
        default=None,
        help="world x of the post-approach obstacle; with --post-approach-obstacle-y it enables the injection",
    )
    parser.add_argument(
        "--post-approach-obstacle-y",
        type=float,
        default=None,
        help="world y of the post-approach obstacle; with --post-approach-obstacle-x it enables the injection",
    )
    parser.add_argument(
        "--post-approach-obstacle-z",
        type=float,
        default=5.8,
        help="spawn z of the post-approach obstacle (same band as the mid-segment obstacle)",
    )
    parser.add_argument(
        "--post-approach-obstacle-yaw-deg",
        type=float,
        default=90.0,
        help="world yaw in degrees of the post-approach obstacle",
    )
    parser.add_argument(
        "--post-approach-obstacle-blueprint",
        default="static.prop.trafficcone01",
        help="CARLA blueprint of the post-approach obstacle",
    )
    # Measured static.prop.trafficcone01 bbox from the carla-demo-04b evidence.
    # The declared outline is what the pre-run geometry audit uses; the live
    # actor keeps its real CARLA bbox.
    parser.add_argument(
        "--post-approach-obstacle-half-length-m",
        type=float,
        default=0.34,
        help="declared obstacle half length for the pre-run geometry audit",
    )
    parser.add_argument(
        "--post-approach-obstacle-half-width-m",
        type=float,
        default=0.583,
        help="declared obstacle half width for the pre-run geometry audit",
    )
    parser.add_argument(
        "--compose-only",
        action="store_true",
        help="compose and validate the graph, then exit (no CARLA, no motion)",
    )
    parser.add_argument(
        "--skip-approach-evidence",
        action="store_true",
        help=(
            "do not run the offline joint Approach/Alignment/Entry endpoint "
            "check before composition; by default a scene with no feasible "
            "endpoint is refused before a CARLA session is created"
        ),
    )
    parser.add_argument(
        "--joint-corridor-capture",
        default=None,
        help=(
            "path to an AB-02 capture_result.json; when set, the start -> "
            "connector -> staging -> Entry joint plan runs before composition "
            "and an infeasible plan is refused before CARLA"
        ),
    )
    parser.add_argument(
        "--joint-object-attribution",
        default=None,
        help="body-height object attribution JSON paired with the corridor capture",
    )
    parser.add_argument(
        "--planner-adapter-result",
        default=None,
        help=(
            "path to a real PlannerAdapterResult JSON from AB-03. When set, the "
            "graph is composed after the production executors are attached with "
            "compose_planner_graph(execution_profile='production') and submitted "
            "through the existing GraphSessionRunner; a non-PLANNED result is "
            "refused before any CARLA session is created"
        ),
    )
    parser.add_argument(
        "--joint-plan-replay",
        default=None,
        help=(
            "path to an archived real joint parking plan JSON (top-level plan "
            "or a {'plan': ...} capture). The selected evaluated connector is "
            "replayed into the same production graph; the run refuses unless "
            "the live ego pose, target geometry and map are consistent with "
            "the archived plan. Replay is a handoff verification, not live "
            "planning"
        ),
    )
    parser.add_argument(
        "--live-planning",
        action="store_true",
        help=(
            "derive the planner authority from the current session: live "
            "combined occupancy capture, live task understanding, live visual "
            "occupancy evidence, AB-03 grounding and the AB-02 joint planner. "
            "A non-READY grounding or non-FEASIBLE plan stops before any Kernel "
            "session or motion"
        ),
    )
    parser.add_argument(
        "--live-grounding-only",
        action="store_true",
        help=(
            "with --live-planning: run live capture, Taichu task "
            "understanding, binding, candidate generation and the "
            "candidate-specific final grounding, then exit before any "
            "Agent-Kernel session or motion (read-only validation)"
        ),
    )
    parser.add_argument(
        "--live-integration-only",
        action="store_true",
        help=(
            "with --live-planning: run the live RGB vision task "
            "understanding, live scene geometry input, WP2-R2 staging "
            "planning and the SkillGraph evidence integration, then exit "
            "before any Agent-Kernel session, authorization or motion. "
            "Artifacts are written even when evidence gates produce "
            "SAFE_STOP/EVIDENCE_PENDING"
        ),
    )
    parser.add_argument(
        "--live-pipeline",
        action="store_true",
        help=(
            "with --live-planning: orchestrate the composed requirement graph "
            "through vln.skills.live_pipeline.run_live_pipeline instead of the "
            "legacy requirement entry. The live scene half (binding + approach "
            "planning) is injected as plan_scene; after-approach verification, "
            "final verification and the completion gate stay the production "
            "stages. Motion still uses the attached KernelMotionDelegate stages"
        ),
    )
    parser.add_argument(
        "--live-geometry-resolution-m",
        type=float,
        default=0.5,
        help="scene-geometry grid resolution used on the live snapshot",
    )
    parser.add_argument(
        "--live-active-observation",
        action=argparse.BooleanOptionalAction,
        default=True,
        help=(
            "on a conflict/UNKNOWN Grounding result, request and acquire new "
            "scene-driven target-region views without moving the ego"
        ),
    )
    parser.add_argument("--live-active-views", type=int, default=2)
    parser.add_argument("--live-model-url", default="http://127.0.0.1:8100")
    parser.add_argument("--live-max-new-tokens", type=int, default=256)
    parser.add_argument("--live-max-prompt-candidates", type=int, default=12)
    parser.add_argument("--live-wp2-max-poses", type=int, default=5)
    parser.add_argument(
        "--live-wp2-reverse-profile-dir",
        default=str(REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"),
    )
    parser.add_argument(
        "--forward-steering-evidence-run",
        default=None,
        help=(
            "path to a completed real forward calibration run (or its "
            "alignment directory). Fresh forward steering evidence is rebuilt "
            "from that run's raw kernel_bridge_transactions with the unchanged "
            "calibration-only producer and validated against the current "
            "vehicle/map/freshness (1800 s TTL). Omitted means no stale static "
            "evidence is used: the WP2 live gate fails closed"
        ),
    )
    parser.add_argument(
        "--forward-steering-evidence-experiment-id",
        default=None,
        help=(
            "optional calibration experiment id override/selection for the "
            "evidence run; default derives it from the calibration artifact"
        ),
    )
    parser.add_argument(
        "--live-binding-max-new-tokens", type=int, default=512
    )
    parser.add_argument("--live-timeout", type=float, default=240.0)
    parser.add_argument("--live-resolution-m", type=float, default=0.4)
    parser.add_argument("--live-max-cells", type=int, default=6000)
    parser.add_argument(
        "--live-dynamic-identity-probe",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "CAP-15-06-03-06: resolve dynamic-actor ray-hit identity with a "
            "downward sensor.lidar.ray_cast_semantic fan per actor before the "
            "occupancy capture. The ego is braked; the probe ticks the simulator "
            "and never commands motion. Off by default (fail-closed UNKNOWN for "
            "unverified dynamic overlaps)"
        ),
    )
    parser.add_argument(
        "--live-planner-observation",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "CAP-15-06-03-05: when the live joint planner is INFEASIBLE on "
            "UNKNOWN connector footprint cells, derive observation requirements "
            "from the sampled poses, run one focused read-only capture over the "
            "required region and re-run the planner only if the production "
            "occupancy evidence changed. Read-only; no session or motion"
        ),
    )
    parser.add_argument(
        "--live-entry-maneuver-search",
        action=argparse.BooleanOptionalAction,
        default=False,
        help=(
            "CAP-15-07-02B: per endpoint, derive and gate a scene Entry "
            "maneuver family (production route + forward-only Dubins family "
            "from the measured final pose and bay mouth) with the production "
            "Entry route audit and the production swept-cell query. The "
            "selected maneuver is carried on the candidate. Read-only"
        ),
    )
    parser.add_argument("--live-planner-obs-margin-m", type=float, default=0.6)
    parser.add_argument(
        "--live-planner-obs-capture-margin-m", type=float, default=0.2
    )
    parser.add_argument(
        "--resume",
        default=None,
        help="path to a graph_run_state.json from an interrupted run",
    )
    parser.add_argument(
        "--run-mode",
        choices=sorted(RunMode.ALL),
        default=RunMode.DEFAULT,
        help=(
            "explicit runtime capability boundary: development_planning "
            "(no deployment key/session/motion), simulation_development "
            "(explicit local simulation, no production evidence) or "
            "production_execution (strict authorization + Agent-Kernel motion)"
        ),
    )
    parser.add_argument(
        "--simulation-motion",
        action="store_true",
        default=False,
        help=(
            "explicitly enable the simulation_development motion execution "
            "boundary. Motion is forbidden by default; this flag is only "
            "valid with --run-mode simulation_development and never creates "
            "a production Kernel session/permit/HMAC."
        ),
    )
    args = parser.parse_args(argv)
    try:
        runtime_policy = runtime_policy_for_mode(args.run_mode)
    except RunModeError as error:
        parser.error(str(error))
    if args.simulation_motion and not runtime_policy.simulation_development:
        parser.error(
            "--simulation-motion requires --run-mode simulation_development"
        )
    if args.live_pipeline and not runtime_policy.production_execution:
        parser.error(
            "--live-pipeline requires --run-mode production_execution"
        )

    if args.live_grounding_only and not args.live_planning:
        parser.error("--live-grounding-only requires --live-planning")
    if args.live_integration_only and not args.live_planning:
        parser.error("--live-integration-only requires --live-planning")
    if args.live_integration_only and args.live_grounding_only:
        parser.error(
            "--live-integration-only and --live-grounding-only are mutually "
            "exclusive"
        )
    if args.live_integration_only and args.live_pipeline:
        parser.error(
            "--live-integration-only is read-only and cannot be combined "
            "with --live-pipeline"
        )

    if args.live_pipeline:
        if not args.live_planning:
            parser.error("--live-pipeline requires --live-planning")
        if args.live_grounding_only:
            parser.error(
                "--live-pipeline and --live-grounding-only are mutually "
                "exclusive (execution vs read-only grounding)"
            )
        if args.compose_only:
            parser.error("--live-pipeline requires the live session")
        for flag, value in (
            ("--planner-adapter-result", args.planner_adapter_result),
            ("--joint-plan-replay", args.joint_plan_replay),
            ("--joint-corridor-capture", args.joint_corridor_capture),
        ):
            if value is not None:
                parser.error(
                    f"{flag} is not compatible with --live-pipeline: the live "
                    "pipeline derives its own scene plan"
                )

    if args.joint_plan_replay:
        if args.live_planning:
            parser.error(
                "--joint-plan-replay and --live-planning are mutually exclusive "
                "(archived replay vs live planning authority)"
            )
        if args.planner_adapter_result:
            parser.error(
                "--joint-plan-replay and --planner-adapter-result are mutually "
                "exclusive"
            )
        if args.joint_corridor_capture:
            parser.error(
                "--joint-plan-replay and --joint-corridor-capture are mutually "
                "exclusive"
            )
        if args.compose_only:
            parser.error(
                "--joint-plan-replay requires the live session: the production "
                "graph is composed after executors are attached"
            )
        if args.runtime_observation != "off":
            parser.error(
                "--joint-plan-replay requires --runtime-observation off: a "
                "runtime replan would replace the replayed graph"
            )

    if args.live_planning:
        if args.planner_adapter_result:
            parser.error(
                "--live-planning and --planner-adapter-result are mutually "
                "exclusive (live planning authority vs historical replay)"
            )
        if args.joint_corridor_capture:
            parser.error(
                "--live-planning and --joint-corridor-capture are mutually "
                "exclusive"
            )
        if args.compose_only:
            parser.error(
                "--live-planning requires the live session; it cannot compose "
                "offline"
            )
        if args.runtime_observation == "enforce":
            parser.error(
                "--live-planning does not allow enforce replanning: the "
                "planner-driven graph must not be replaced at runtime"
            )
        if args.live_resolution_m <= 0.0 or args.live_max_cells <= 0:
            parser.error(
                "--live-resolution-m and --live-max-cells must be positive"
            )
        if args.live_active_views < 1:
            parser.error("--live-active-views must be positive")

    if args.mid_obstacle_round < 0:
        parser.error("--mid-obstacle-round must be non-negative")
    if args.mid_obstacle_round:
        edge = str(args.mid_obstacle_edge).split(",")
        if len(edge) != 2 or not all(part.strip() for part in edge):
            parser.error("--mid-obstacle-edge must be FROM,TO")
        if (
            not math.isfinite(args.mid_obstacle_edge_s)
            or not math.isfinite(args.mid_obstacle_trigger_edge_s)
            or args.mid_obstacle_edge_s <= 0.0
            or args.mid_obstacle_trigger_edge_s < 0.0
            or args.mid_obstacle_trigger_edge_s >= args.mid_obstacle_edge_s
        ):
            parser.error(
                "--mid-obstacle-trigger-edge-s must be in "
                "[0, --mid-obstacle-edge-s)"
            )
        if not (
            math.isfinite(args.mid_obstacle_z)
            and 4.0 <= args.mid_obstacle_z <= 8.0
        ):
            parser.error("--mid-obstacle-z must be in [4.0, 8.0]")
        if not str(args.mid_obstacle_blueprint).strip():
            parser.error("--mid-obstacle-blueprint must be non-blank")

    post_obstacle_xy = (args.post_approach_obstacle_x, args.post_approach_obstacle_y)
    if (post_obstacle_xy[0] is None) != (post_obstacle_xy[1] is None):
        parser.error(
            "--post-approach-obstacle-x and --post-approach-obstacle-y "
            "must be given together"
        )
    if post_obstacle_xy[0] is not None:
        if not math.isfinite(post_obstacle_xy[0]) or not math.isfinite(
            post_obstacle_xy[1]
        ):
            parser.error(
                "--post-approach-obstacle-x/y must be finite"
            )
        if not (
            math.isfinite(args.post_approach_obstacle_z)
            and 4.0 <= args.post_approach_obstacle_z <= 8.0
        ):
            parser.error("--post-approach-obstacle-z must be in [4.0, 8.0]")
        if not math.isfinite(args.post_approach_obstacle_yaw_deg):
            parser.error("--post-approach-obstacle-yaw-deg must be finite")
        if not str(args.post_approach_obstacle_blueprint).strip():
            parser.error(
                "--post-approach-obstacle-blueprint must be non-blank"
            )
        for flag, value in (
            (
                "--post-approach-obstacle-half-length-m",
                args.post_approach_obstacle_half_length_m,
            ),
            (
                "--post-approach-obstacle-half-width-m",
                args.post_approach_obstacle_half_width_m,
            ),
        ):
            if not math.isfinite(value) or value <= 0.0:
                parser.error(f"{flag} must be a positive finite number")

    scenario = ParkingScenario.from_path(Path(args.scenario_config))
    instruction = args.instruction or scenario.instruction
    if post_obstacle_xy[0] is not None:
        # Pre-run, production-geometry audit: no CARLA access has happened yet.
        position_problems = _post_approach_position_problems(
            bay_id=scenario.target_bay,
            slot_node_id=scenario.target_slot_node,
            x=float(args.post_approach_obstacle_x),
            y=float(args.post_approach_obstacle_y),
            yaw_deg=float(args.post_approach_obstacle_yaw_deg),
            half_length_m=float(args.post_approach_obstacle_half_length_m),
            half_width_m=float(args.post_approach_obstacle_half_width_m),
        )
        if position_problems:
            parser.error(
                "--post-approach-obstacle position rejected by the production "
                "geometry audit: " + "; ".join(position_problems)
            )

    output = (REPO_ROOT / args.output_dir).resolve()
    output.mkdir(parents=True, exist_ok=True)
    dirs = {
        name: output / name
        for name in (
            "graph",
            "goal_understanding",
            "target_binding",
            "approach",
            "target_verification",
            "alignment",
            "entry",
            "refinement",
            "final",
        )
    }
    for path in dirs.values():
        path.mkdir(parents=True, exist_ok=True)

    host_exe = Path(args.kernel_host)
    result: dict = {
        "schema": SCHEMA,
        "task_id": TASK_ID,
        "scenario_id": scenario.scenario_id,
        "scenario_config": str(Path(args.scenario_config).resolve()),
        "scenario_config_hash": scenario.config_hash,
        "session_id": args.session_id,
        "instruction": instruction,
        "started_utc": _utc_now(),
        "finished_utc": None,
        "git_head": os.popen("git rev-parse HEAD").read().strip()
        if (REPO_ROOT / ".git").exists()
        else None,
        "compose_only": bool(args.compose_only),
        "run_mode": runtime_policy.mode,
        "runtime_mode": runtime_policy.to_metadata(),
        "status": "NOT_RUN",
        "parking_completed": False,
        "graph": None,
        "validation": None,
        "execution_plan": None,
        "run_state": None,
        "episode": None,
        "session": {},
        "runtime_observation_policy": args.runtime_observation,
        "dynamic_replan_eligible": args.runtime_observation == "enforce",
        "runtime_observations": {},
        "mid_obstacle": {},
        "post_approach_obstacle": None,
        "dynamic_obstacles": None,
        "error": None,
    }

    # ------------------------------------------------------------------
    # 1. compose the graph from the measured scene evidence
    # ------------------------------------------------------------------
    # The scene target is derived by the production scene pipeline: the
    # measured target record is converted into a real target inventory and
    # SceneFacts, and the graph is composed from the registry's discovered
    # capabilities (no hand-built SceneFacts, no fixed node list).
    registry = build_production_registry()
    planner_adapter_result = None
    planner_graph_result = None
    replay_plan_metadata = None
    replay_source_path = None
    replay_consistency = None
    if args.joint_plan_replay is not None:
        replay_source_path = str(Path(args.joint_plan_replay).resolve())
        replay_document = json.loads(
            Path(replay_source_path).read_text(encoding="utf-8")
        )
        if not isinstance(replay_document, dict):
            parser.error("--joint-plan-replay must contain a JSON object")
        nested = replay_document.get("plan")
        replay_plan_metadata = dict(
            nested if isinstance(nested, dict) else replay_document
        )
        result["joint_plan_replay"] = {"path": replay_source_path}
    planner_source = (
        "REPLAY"
        if args.joint_plan_replay
        else ("LIVE" if args.live_planning else "PLANNER_RESULT")
    )
    result["planner_source"] = planner_source
    if args.planner_adapter_result is not None:
        if args.joint_corridor_capture:
            parser.error(
                "--planner-adapter-result and --joint-corridor-capture are "
                "mutually exclusive"
            )
        if args.runtime_observation != "off":
            parser.error(
                "--planner-adapter-result requires --runtime-observation off: "
                "runtime replanning would replace the planner-driven graph"
            )
        if args.compose_only:
            parser.error(
                "--planner-adapter-result requires the live session: the "
                "production graph is composed after executors are attached"
            )
        adapter_result_path = Path(args.planner_adapter_result).resolve()
        planner_adapter_result = PlannerAdapterResult.load(adapter_result_path)
        result["planner_adapter_result"] = {
            "path": str(adapter_result_path),
            "status": planner_adapter_result.status,
            "task_id": planner_adapter_result.task_id,
            "bay_id": planner_adapter_result.bay_id,
            "slot_node_id": planner_adapter_result.slot_node_id,
            "planner_status": planner_adapter_result.planner_status,
            "planner_call_count": planner_adapter_result.planner_call_count,
        }
        if planner_adapter_result.status != "PLANNED":
            result["status"] = "PLANNER_NOT_READY"
            result["error"] = (
                "planner adapter result is "
                f"{planner_adapter_result.status}; no executable graph is "
                "composed: "
                + "; ".join(planner_adapter_result.blocking_reasons)
            )
            _write_json(output / "result.json", result)
            return 3
        if (
            planner_adapter_result.bay_id != scenario.target_bay
            or planner_adapter_result.slot_node_id != scenario.target_slot_node
        ):
            result["status"] = "PLANNER_TARGET_MISMATCH"
            result["error"] = (
                "planner target "
                f"{planner_adapter_result.bay_id}/"
                f"{planner_adapter_result.slot_node_id} does not match the "
                f"session scenario {scenario.target_bay}/"
                f"{scenario.target_slot_node}"
            )
            _write_json(output / "result.json", result)
            return 3
    live_constraints = None
    live_identities = ()
    live_mappings = ()
    live_capture = None
    live_ego = None
    task_spec = ParkingTaskSpec(
        task_id=TASK_ID,
        target_id=scenario.target_bay,
        slot_node_id=scenario.target_slot_node,
        instruction=instruction,
    )
    scene_id = f"{scenario.scenario_id}:{scenario.start_node}"
    measured_target = resolve_measured_alignment_target(
        scenario.target_bay,
        scenario.target_slot_node,
        task_id=TASK_ID,
    )
    if measured_target is None:
        result["status"] = "SCENE_TARGET_UNAVAILABLE"
        result["error"] = (
            "no measured target geometry for "
            f"{scenario.target_bay}/{scenario.target_slot_node}"
        )
        _write_json(output / "result.json", result)
        return 2
    if replay_plan_metadata is not None:
        try:
            planner_adapter_result = replay_adapter_result_from_joint_plan(
                replay_plan_metadata,
                task_id=TASK_ID,
                scene_id=f"{scenario.scenario_id}:{scenario.start_node}",
                bay_id=scenario.target_bay,
                slot_node_id=scenario.target_slot_node,
                target_geometry=measured_target,
                source_path=replay_source_path,
            )
        except (TypeError, ValueError) as error:
            result["status"] = "JOINT_PLAN_REPLAY_INVALID"
            result["error"] = f"{type(error).__name__}: {error}"
            _write_json(output / "result.json", result)
            return 3
        result["planner_adapter_result"] = {
            "path": replay_source_path,
            "source": "REPLAY",
            "status": planner_adapter_result.status,
            "task_id": planner_adapter_result.task_id,
            "bay_id": planner_adapter_result.bay_id,
            "slot_node_id": planner_adapter_result.slot_node_id,
            "planner_status": planner_adapter_result.planner_status,
            "planner_call_count": planner_adapter_result.planner_call_count,
            "selected_plan_candidate_id": (
                planner_adapter_result.selected_plan_candidate_id
            ),
        }
    # The production joint endpoint planner is deterministic and needs no
    # session. Running it before composition lets an infeasible scene fail
    # closed before a CARLA world or Agent-Kernel session exists. The check is
    # optimistic (no runtime obstacle points), so it can only refuse scenes
    # that are already infeasible without obstacles.
    planning_evidence = PlanningEvidence()
    # A planner-driven session already carries real joint-plan evidence; the
    # optimistic pre-session endpoint check must not veto it. Live planning
    # produces its own current-scene planner result before execution.
    if (
        not args.skip_approach_evidence
        and planner_adapter_result is None
        and not args.live_planning
    ):
        endpoint_plan = plan_approach_endpoint(
            task_id=TASK_ID,
            target=measured_target,
            route_points=_approach_route_points(measured_target, scenario),
            footprint=measured_target.footprint,
        )
        verdict = approach_verdict_from_endpoint_plan(
            endpoint_plan,
            planner="vln.approach.endpoint_plan",
            source="pre-session joint endpoint check (no runtime obstacles)",
        )
        result["approach_evidence"] = verdict.to_dict()
        planning_evidence = PlanningEvidence(approach=verdict)

    if args.joint_corridor_capture:
        if not args.joint_object_attribution:
            parser.error(
                "--joint-corridor-capture requires --joint-object-attribution"
            )
        corridor_grid = load_cell_grid(args.joint_corridor_capture)
        attribution = json.loads(
            Path(args.joint_object_attribution).read_text(encoding="utf-8")
        )
        obstacles = obstacles_from_object_attribution(
            attribution, source_path=str(Path(args.joint_object_attribution).resolve())
        )
        joint_start = start_from_scenario(
            scenario,
            captured_at_utc=_utc_now(),
            source=(
                "scenario config spawn recorded for AB-02 joint planning "
                "(not a live ego transform)"
            ),
        )
        joint_plan = plan_joint_parking(
            measured_target,
            joint_start,
            corridor_grid,
            known_obstacles=obstacles,
            evidence_dir=str(Path(args.joint_corridor_capture).resolve().parent),
            scene_id=scene_id,
            max_endpoints=5,
            max_candidates=40,
        )
        result["joint_start"] = joint_start.to_metadata()
        result["joint_plan"] = joint_plan.to_metadata()
        _write_json(dirs["graph"] / "joint_plan.json", joint_plan.to_metadata())
        if joint_plan.selected is None:
            result["status"] = "JOINT_INFEASIBLE"
            result["error"] = "; ".join(joint_plan.reasons)
            _write_json(output / "result.json", result)
            return 2
        joint_meta = joint_plan.selected.to_metadata()
        joint_evidence = JointCandidateEvidence(
            candidate_id=joint_meta["candidate_id"],
            feasible=joint_meta["feasible"],
            start_pose=joint_meta["start_pose"],
            connector=joint_meta["connector"],
            staging_pose=joint_meta["staging_pose"],
            approach=joint_meta["approach"],
            alignment=joint_meta["alignment"],
            entry=joint_meta["entry"],
            rejection_reasons=tuple(joint_meta["rejection_reasons"]),
            soft_costs=joint_meta["soft_costs"],
            connector_planner=joint_meta["connector_planner"],
            source="AB-02 joint planner",
        )
        planning_evidence = PlanningEvidence(
            approach=planning_evidence.approach,
            joint=joint_evidence,
        )

    try:
        descriptor = _require_target_descriptor(
            measured_target, context="scene_graph"
        )
    except RuntimeError as error:
        result["status"] = "TARGET_DESCRIPTOR_UNAVAILABLE"
        result["error"] = str(error)
        _write_json(output / "result.json", result)
        return 2
    scene_graph = plan_scene_skill_graph(
        scene_id,
        _measured_target_evidence(
            measured_target,
            descriptor=descriptor,
            obstacle_count=1 if scenario.parked_obstacle_bay else 0,
            occupancy_grid_available=False,
            source=(
                "vln.skills.production_stages.resolve_measured_alignment_target"
            ),
        ),
        None,
        registry,
        task=task_spec,
        constraints=TaskConstraints(require_refinement=True),
        target_identity_verified=False,
        extra_facts={"carla_session": "SATISFIED"},
        planning=planning_evidence,
    )
    composition = scene_graph.composition
    scene_context_from_evidence = scene_graph.context
    result["scene_targets"] = scene_graph.bundle.to_metadata()
    _write_json(dirs["graph"] / "scene_targets.json", result["scene_targets"])
    result["composition"] = composition.to_dict()
    _write_json(dirs["graph"] / "composition.json", composition.to_dict())
    if composition.graph is None:
        result["status"] = (
            "INFEASIBLE"
            if composition.status == "INFEASIBLE"
            else "NO_CANDIDATE_SKILL"
        )
        result["error"] = "; ".join(composition.unresolved_constraints)
        _write_json(output / "result.json", result)
        return 2

    # Executors are attached below (they need the live session); until then the
    # graph can already be structurally validated.
    validation = SkillGraphValidator(
        registry,
        context_types=composition.context_types,
        facts=composition.facts,
        planning=planning_evidence,
    ).validate(composition.graph)
    result["validation_declared_only"] = validation.to_dict()
    _write_json(dirs["graph"] / "validation_declared_only.json", validation.to_dict())

    if args.compose_only:
        result["status"] = "COMPOSED_ONLY"
        result["graph"] = composition.graph.to_dict()
        result["validation"] = validation.to_dict()
        _write_json(dirs["graph"] / "graph.json", composition.graph.to_dict())
        _write_json(dirs["graph"] / "validation.json", validation.to_dict())
        result["finished_utc"] = _utc_now()
        _write_json(output / "result.json", result)
        print(json.dumps({"status": result["status"], "nodes": composition.graph.node_ids}))
        return 0

    if not runtime_policy.production_execution and not args.live_planning:
        # Development/Planning mode without live planning: compose and validate
        # the declared SkillGraph only. No CARLA, no Kernel Host/Bridge/Session
        # and no motion capability are initialized.
        result["status"] = (
            "DEVELOPMENT_PLANNING_COMPOSED"
            if validation.ok
            else "DEVELOPMENT_PLANNING_GRAPH_INVALID"
        )
        result["graph"] = composition.graph.to_dict()
        result["validation"] = validation.to_dict()
        result["development_planning"] = {
            "schema": "vln.development_planning.result.v1",
            "run_mode": runtime_policy.mode,
            "runtime_mode": runtime_policy.to_metadata(),
            "scene_id": scene_id,
            "instruction": instruction,
            "graph_validated": bool(validation.ok),
            "execution_profile": "development_planning",
            "execution_authorized": False,
            "kernel_session_created": False,
            "motion_allowed": False,
            "production_evidence_allowed": False,
            "entry_executed": False,
            "parking_completed": False,
            "error": None if validation.ok else "; ".join(validation.error_codes()),
        }
        result["error"] = result["development_planning"]["error"]
        result["finished_utc"] = _utc_now()
        _write_json(dirs["graph"] / "development_graph.json", composition.graph.to_dict())
        _write_json(dirs["graph"] / "development_validation.json", validation.to_dict())
        _write_json(output / "result.json", result)
        print(
            json.dumps(
                {
                    "status": result["status"],
                    "run_mode": runtime_policy.mode,
                    "nodes": composition.graph.node_ids,
                }
            )
        )
        return 0 if validation.ok else 3

    # ------------------------------------------------------------------
    # 2. one CARLA world, one bridge, one Kernel session
    # ------------------------------------------------------------------
    bridge_state = None
    bridge = None
    host_client = None
    session = None
    ego = None
    link = None
    old_env: dict = {}
    run_state: dict = {"revisions": [], "stages": {}}
    state: dict = {
        "session_id": args.session_id,
        "instruction": instruction,
        "target": {
            "bay_id": None,
            "slot_node_id": None,
            "target_id": None,
            "approach_node_id": None,
        },
        "current_stage": "GOAL_UNDERSTANDING",
        "completed_stages": [],
        "stage_results": {},
        "goal_understanding": None,
        "target_binding": None,
        "binding_recovery": None,
        "target_occupancy_assessment": None,
        "approach": None,
        "target_verification": None,
        "alignment": None,
        "recovery_state": {
            "attempts": 0,
            "max_attempts": session01.MAX_VERIFICATION_ATTEMPTS,
            "used": False,
        },
        "last_execution": None,
        "final_verification": None,
        "completion_gate": None,
    }
    run: dict = {
        "binding": None,
        "binding_path": None,
        "approach_plan": None,
        "approach_run": None,
        "verification": None,
        "alignment_run": None,
        "entry_after_kwargs": None,
        "refinement": None,
        "final": None,
        "kernel_records": [],
        "graph_updates": [],
    }

    def _set_stage(stage: str, *, status: str, request_id: str, completed=None) -> dict:
        state["current_stage"] = stage
        if completed is not None:
            state["completed_stages"] = list(completed)
        entry04.PARKING_CONTEXT = session01._context_payload(state)
        response = session01._write_context_state(
            host_client, args.session_id, state, status=status, request_id=request_id
        )
        revision = response.get("context_revision")
        if isinstance(revision, int):
            entry04.CONTEXT_REVISION = revision
            align03.CONTEXT_REVISION = revision
            if link is not None:
                link.context_revision = revision
        run_state["revisions"].append(
            {
                "stage": stage,
                "status": status,
                "context_revision": revision,
                "turn": response.get("turn"),
                "request_id": request_id,
            }
        )
        return response

    try:
        if runtime_policy.production_execution:
            bridge_state = live.bridge_runner._start_planner_bridge(
                args.python,
                max_new_tokens=args.max_new_tokens,
                model_timeout=args.model_timeout,
                enable_thinking=True,
                log_path=output / "planner_bridge_stderr.log",
                cwd=REPO_ROOT,
            )
            result["planner_bridge"] = {
                "endpoint": bridge_state["endpoint"],
                "ready": bridge_state["ready"],
                "command_without_token": bridge_state["command_without_token"],
            }
            old_env = {
                key: os.environ.get(key)
                for key in (
                    "VLN_TAICHU_PLANNER_BRIDGE",
                    "VLN_TAICHU_PLANNER_TOKEN",
                    "VLN_TAICHU_PLANNER_TIMEOUT_MS",
                    "PYTHONPATH",
                )
            }
            os.environ.update(live.bridge_runner._planner_env(bridge_state))

        session = nav01b.Session(
            args.host, args.port, str(output), map_name="UndergroundCarPark"
        )
        leftovers = leftover_actors(session.world)
        if leftovers:
            raise RuntimeError(
                "world already contains vln_ actors; refusing to run on an "
                "unknown scene: "
                + ", ".join(
                    f"{getattr(actor, 'id', None)}:"
                    f"{getattr(actor, 'type_id', None)}:"
                    f"{getattr(actor, 'attributes', {}).get('role_name')}"
                    for actor in leftovers
                )
            )
        ego = session.spawn_vehicle(
            nav01e.EGO_ROLE,
            scenario.spawn["x"],
            scenario.spawn["y"],
            scenario.spawn["z"],
            scenario.spawn["yaw_deg"],
        )
        parked = None
        if scenario.parked_obstacle_bay:
            obstacle_offset = scenario.parked_obstacle_offset_m
            parked = binder.spawn_parked_vehicle(
                session,
                scenario.parked_obstacle_bay,
                offset_m=(
                    None
                    if obstacle_offset == (0.0, 0.0)
                    else obstacle_offset
                ),
            )
        session.tick(40)
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
        session.tick(10)
        result["parked_obstacle"] = (
            None
            if parked is None
            else {"actor_id": int(parked.id), "type_id": parked.type_id}
        )
        result["initial_state"] = _state(session, ego)

        if args.live_planning:
            map_name = str(session.world.get_map().name)
            # Phase A: capture the current live ego RGB views before any
            # snapshot/occupancy so every observation belongs to this run.
            # There is no text-only fallback: a capture failure stops here.
            live_vision_records: list[dict] = []
            try:
                live_vision_records = _capture_live_vision_views(
                    session, ego, output / "live_vision"
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                result["status"] = "LIVE_VISION_CAPTURE_FAILED"
                result["error"] = f"{type(error).__name__}: {error}"
                result["live_vision_capture"] = {
                    "status": "FAILED",
                    "error": result["error"],
                    "image_count": 0,
                    "source": "live CARLA sensor.camera.rgb",
                }
                _write_json(output / "result.json", result)
                return 3
            result["live_vision_capture"] = {
                "status": "CAPTURED" if live_vision_records else "FAILED",
                "image_count": len(live_vision_records),
                "images": [
                    {
                        "view": item["view"],
                        "path": item["path"],
                        "sha256": item["sha256"],
                        "bytes": item["bytes"],
                        "width": item["width"],
                        "height": item["height"],
                        "frame_id": item["frame_id"],
                        "timestamp_s": item["timestamp_s"],
                    }
                    for item in live_vision_records
                ],
                "source": "live CARLA sensor.camera.rgb",
            }
            if not live_vision_records:
                result["status"] = "LIVE_VISION_CAPTURE_FAILED"
                result["error"] = "no live RGB view was captured"
                _write_json(output / "result.json", result)
                return 3
            _write_json(
                output / "live_vision_capture.json",
                result["live_vision_capture"],
            )
            # The semantic-lidar identity probe ticks the simulator. Run it
            # before the snapshot so the snapshot, the occupancy capture and
            # the runtime association all share one world frame.
            transform = ego.get_transform()
            identity_probe_evidence_ref: dict = {}
            identity_probe = None
            if args.live_dynamic_identity_probe:
                identity_probe = probe_live_dynamic_identities(
                    session.world,
                    carla,
                    target=measured_target,
                    scene_id=f"{map_name}:cap15060306-preprobe-{int(time.time())}",
                    timestamp_utc=_utc_now(),
                    ego_x=float(transform.location.x),
                    ego_y=float(transform.location.y),
                    ego_yaw_rad=math.radians(float(transform.rotation.yaw)),
                    ego_actor_id=int(ego.id),
                    resolution_m=args.live_resolution_m,
                )
                result["live_identity_probe"] = identity_probe.to_metadata()
            # One scene identity for the snapshot, the occupancy capture and
            # the runtime association.
            snapshot = collect_scene_snapshot(
                session.world,
                carla,
                ego_actor_id=int(ego.id),
                server_version=session.client.get_server_version(),
                client_version=session.client.get_client_version(),
                endpoint=f"{args.host}:{args.port}",
            )
            snapshot.save(output / "live_scene_snapshot.json")
            runtime_scene_id = f"{map_name}:{snapshot.snapshot_id}"
            transform = ego.get_transform()
            if identity_probe is not None:
                identity_probe = replace(
                    identity_probe, scene_id=runtime_scene_id
                )
                live_occupancy_timestamp = _utc_now()
                probe_capture_frame = int(session.world.get_snapshot().frame)
                identity_probe = identity_probe.bind_capture_frame(
                    capture_frame_before=probe_capture_frame,
                    capture_frame_after=probe_capture_frame,
                    capture_timestamp_utc=live_occupancy_timestamp,
                )
                result["live_identity_probe"] = identity_probe.to_metadata()
                try:
                    identity_probe_evidence_ref = (
                        _write_live_identity_probe_evidence(
                            output / "live_dynamic_identity_probe.json",
                            identity_probe,
                            summary_path=(
                                output
                                / "live_dynamic_identity_probe_summary.json"
                            ),
                        )
                    )
                except Exception as error:  # noqa: BLE001 - fail closed
                    result["status"] = (
                        "LIVE_DYNAMIC_IDENTITY_EVIDENCE_WRITE_FAILED"
                    )
                    result["error"] = (
                        f"{type(error).__name__}: {error}"
                    )
                    _write_json(output / "result.json", result)
                    return 3
                result["live_dynamic_identity_probe_evidence"] = (
                    identity_probe_evidence_ref
                )
                if (
                    identity_probe.frame_provenance is None
                    or not identity_probe.frame_provenance.valid
                ):
                    result["status"] = (
                        "LIVE_DYNAMIC_IDENTITY_PROVENANCE_INVALID"
                    )
                    result["error"] = (
                        "probe evidence is invalid for the occupancy capture "
                        "frame: "
                        + (
                            ""
                            if identity_probe.frame_provenance is None
                            else "|".join(
                                identity_probe.frame_provenance.reasons
                            )
                        )
                    )
                    _write_json(output / "result.json", result)
                    return 3
            else:
                live_occupancy_timestamp = _utc_now()
            live_capture = capture_live_occupancy(
                session.world,
                carla,
                target=measured_target,
                scene_id=runtime_scene_id,
                run_id=f"{TASK_ID}-live-occupancy-{int(time.time())}",
                timestamp_utc=live_occupancy_timestamp,
                ego_x=float(transform.location.x),
                ego_y=float(transform.location.y),
                ego_yaw_rad=math.radians(float(transform.rotation.yaw)),
                resolution_m=args.live_resolution_m,
                max_cells=args.live_max_cells,
                ego_actor_id=int(ego.id),
                enable_dynamic_identity_probe=args.live_dynamic_identity_probe,
                identity_probe_evidence=identity_probe,
                identity_probe_evidence_ref=identity_probe_evidence_ref,
            )
            if (
                identity_probe is not None
                and live_capture.identity_probe is not None
                and live_capture.identity_probe.evidence_digest()
                != identity_probe_evidence_ref.get("evidence_digest")
            ):
                result["status"] = (
                    "LIVE_DYNAMIC_IDENTITY_PROBE_CAPTURE_FRAME_MISMATCH"
                )
                result["error"] = (
                    "capture re-bound the probe evidence to a different frame "
                    "window; refusing to continue"
                )
                _write_json(output / "result.json", result)
                return 3
            result["live_occupancy"] = live_capture.to_dict()
            _write_json(
                dirs["graph"] / "live_occupancy.json",
                live_capture.to_dict(),
            )
            live_model = reconstruct_scene_geometry(
                snapshot,
                config=DiscoveryConfig(
                    grid_resolution_m=args.live_geometry_resolution_m
                ),
                discover_candidates=True,
                source_snapshot_path="live_scene_snapshot.json",
            )
            live_model.save(dirs["graph"] / "live_scene_geometry_model.json")
            live_constraints = extract_scene_constraints(
                live_model,
                scene_id=runtime_scene_id,
                source_model_path=str(
                    dirs["graph"] / "live_scene_geometry_model.json"
                ),
            )
            live_constraints_path = live_constraints.save(
                dirs["graph"] / "live_scene_constraints.json"
            )
            live_identities = derive_live_bay_identities(live_constraints)
            live_mappings = qualified_identity_mappings(live_identities)
            result["live_identities"] = [
                identity.to_dict() for identity in live_identities
            ]
            live_target_identity = next(
                (
                    identity
                    for identity in live_identities
                    if identity.bay_id == scenario.target_bay
                ),
                None,
            )
            if (
                live_target_identity is None
                or not live_target_identity.qualified
            ):
                result["status"] = "LIVE_GROUNDING_NOT_READY"
                result["error"] = (
                    "no qualified production identity mapping from the live "
                    f"scene for {scenario.target_bay}/"
                    f"{scenario.target_slot_node}: "
                    + (
                        "no association"
                        if live_target_identity is None
                        else "; ".join(live_target_identity.reasons)
                    )
                )
                _write_json(output / "result.json", result)
                return 3
            # A replayed/provided selected joint plan already carries the
            # actual Approach/Alignment/Entry pose sequence, so Entry
            # Clearance can be assessed against this capture and participate
            # in grounding readiness. The live-planning path has no plan yet
            # at grounding time and therefore stays NOT_ASSESSED.
            live_entry_trajectory = None
            if (
                planner_adapter_result is not None
                and planner_adapter_result.plan is not None
                and planner_adapter_result.plan.selected is not None
            ):
                try:
                    live_entry_trajectory = entry_trajectory_from_joint_plan(
                        planner_adapter_result.plan,
                        measured_target,
                        scene_id=runtime_scene_id,
                        observation_revision=live_capture.captured_at_utc,
                        observation_frame=live_capture.frame_after,
                        task_id=TASK_ID,
                        evidence_refs=(
                            "planner_adapter_result",
                            "live_occupancy",
                            "live_scene_constraints",
                        ),
                        constraint_candidate_key=(
                            live_target_identity.candidate_key
                        ),
                    )
                except (TypeError, ValueError) as error:
                    result["status"] = "LIVE_ENTRY_TRAJECTORY_INVALID"
                    result["error"] = (
                        "the selected joint plan has no assessable swept "
                        f"trajectory: {type(error).__name__}: {error}"
                    )
                    _write_json(output / "result.json", result)
                    return 3
            live_runtime_state = build_live_runtime_state(
                live_constraints,
                snapshot,
                live_capture,
                target=measured_target,
                candidate_key=live_target_identity.candidate_key,
                runtime_scene_id=runtime_scene_id,
                source_paths={
                    "constraints": str(live_constraints_path),
                    "snapshot": "live_scene_snapshot.json",
                    "occupancy": "live_occupancy.json",
                },
                entry_trajectory=live_entry_trajectory,
            )
            live_runtime_state.save(dirs["graph"] / "live_runtime_state.json")
            result["live_runtime_state"] = {
                "runtime_scene_id": live_runtime_state.runtime_scene_id,
                "association_status": live_runtime_state.association_status,
                "is_valid_runtime_state": live_runtime_state.is_valid_runtime_state,
                "ego_available": live_runtime_state.ego.available,
                "entry_clearance_status": (
                    None
                    if live_entry_trajectory is None
                    else live_runtime_state.candidate_associations[
                        0
                    ].entry_clearance_status
                ),
            }

            backend = ZDTaichuServerBackend(
                base_url=args.live_model_url,
                timeout=args.live_timeout,
                max_new_tokens=args.live_max_new_tokens,
                temperature=0.0,
                enable_thinking=False,
            )
            live_vision_run_id = f"{TASK_ID}-{args.session_id}"
            try:
                live_task = _run_live_vision_task_understanding(
                    instruction,
                    live_constraints,
                    live_runtime_state,
                    backend=backend,
                    image_paths=[item["path"] for item in live_vision_records],
                    image_provenance=[
                        {
                            "view": item["view"],
                            "observation_id": item["observation_id"],
                            "frame_id": item["frame_id"],
                            "timestamp_s": item["timestamp_s"],
                            "camera": item["camera"],
                            "ego": item["ego"],
                            "camera_offset": item["camera_offset"],
                            "camera_pitch": item["camera_pitch"],
                            "camera_yaw": item["camera_yaw"],
                            "fov": item["fov"],
                            "capture_started_utc": item["capture_started_utc"],
                            "capture_completed_utc": item[
                                "capture_completed_utc"
                            ],
                            "source": item["source"],
                        }
                        for item in live_vision_records
                    ],
                    max_prompt_candidates=args.live_max_prompt_candidates,
                    task_id=f"{TASK_ID}-live-task-{int(time.time())}",
                    source_paths={
                        "constraints": str(live_constraints_path),
                        "runtime_state": str(
                            dirs["graph"] / "live_runtime_state.json"
                        ),
                    },
                    target_candidate_key=live_target_identity.candidate_key,
                )
            except Exception as error:  # noqa: BLE001 - fail closed
                result["status"] = "LIVE_VISION_TASK_UNDERSTANDING_FAILED"
                result["error"] = f"{type(error).__name__}: {error}"
                result["live_vision_task_understanding"] = {
                    "status": "FAILED",
                    "error": result["error"],
                    "image_count": len(live_vision_records),
                    "images": [
                        {
                            "view": item["view"],
                            "path": item["path"],
                            "sha256": item["sha256"],
                            "frame_id": item["frame_id"],
                        }
                        for item in live_vision_records
                    ],
                    "text_only_fallback": False,
                }
                _write_json(output / "result.json", result)
                return 3
            live_task.save(output / "live_parking_task.json")
            live_vision_provenance = _live_vision_provenance_payload(
                task=live_task,
                instruction=instruction,
                session_id=args.session_id,
                run_id=live_vision_run_id,
                runtime_scene_id=runtime_scene_id,
                captured_at_utc=live_capture.captured_at_utc,
                records=live_vision_records,
            )
            _write_json(
                output / "live_vision_provenance.json",
                live_vision_provenance,
            )
            vision_meta = live_task.prompt_metadata.get(
                "vision_model_metadata"
            ) or {}
            result["live_vision_task_understanding"] = {
                "status": "COMPLETED",
                "run_id": live_vision_run_id,
                "image_count": len(live_vision_records),
                "images": [
                    {
                        "view": item["view"],
                        "path": item["path"],
                        "sha256": item["sha256"],
                        "frame_id": item["frame_id"],
                        "timestamp_s": item["timestamp_s"],
                    }
                    for item in live_vision_records
                ],
                "vision_input_mode": live_task.prompt_metadata.get(
                    "vision_input_mode"
                ),
                "http_status": vision_meta.get("http_status"),
                "server_response_id": vision_meta.get(
                    "server_response_id"
                ),
                "request_body_sha256": vision_meta.get(
                    "request_body_sha256"
                ),
                "assistant_content_sha256": vision_meta.get(
                    "assistant_content_sha256"
                ),
                "payload_image_count": vision_meta.get(
                    "payload_image_count"
                ),
                "model_output_sha256": hashlib.sha256(
                    (live_task.raw_model_output or "").encode("utf-8")
                ).hexdigest(),
                "model_output_bytes": len(
                    (live_task.raw_model_output or "").encode("utf-8")
                ),
                "understanding_status": live_task.understanding_status,
                "grounding_status": live_task.grounding_status,
                "conflicts": list(live_task.conflicts),
                "constraint_provenance": live_task.constraint_provenance,
                "request_proof": _vision_request_proof(
                    vision_meta, len(live_vision_records)
                ),
            }
            result["live_task"] = {
                "task_id": live_task.task_id,
                "understanding_status": live_task.understanding_status,
                "grounding_status": live_task.grounding_status,
                "planning_readiness": live_task.planning_readiness,
                "target_selection": live_task.filters.target_selection,
                "target_bay_id": live_task.filters.target_bay_id,
                "eligible_candidate_count": len(live_task.eligible_candidate_keys),
            }

            try:
                parsed_instruction = parse_parking_instruction(instruction)
            except Exception as error:  # noqa: BLE001 - recorded in the run
                result["live_binding_error"] = (
                    f"{type(error).__name__}: {error}"
                )
                parsed_instruction = None
            live_binding = live._run_binding(
                session=session,
                ego=ego,
                out_dir=dirs["target_binding"] / "live_grounding",
                parsed_instruction=parsed_instruction,
                target_bay_id=scenario.target_bay,
                target_slot_node_id=scenario.target_slot_node,
                recovery_max_views=args.binding_recovery_max_views,
                recovery_min_vacant=args.binding_recovery_min_vacant,
                max_new_tokens=args.live_binding_max_new_tokens,
                enable_thinking=False,
            )
            live_evidence = tuple(live_binding.get("occupancy_evidence") or ())
            live_identities_observed = tuple(
                live_binding.get("identity_observations") or ()
            )
            result["live_binding"] = {
                "ok": bool(live_binding.get("ok")),
                "reason": live_binding.get("reason"),
                "evidence_count": len(live_evidence),
                "identity_observation_count": len(live_identities_observed),
                "assessment": live_binding.get("assessment_summary"),
            }
            current_frame = max(
                (
                    int(item.frame_id)
                    for item in live_evidence
                    if isinstance(item.frame_id, int)
                ),
                default=int(session.world.get_snapshot().frame),
            )
            live_grounding = ground_targets(
                live_task,
                live_constraints,
                live_runtime_state,
                identity_mappings=live_mappings,
                occupancy_evidence=live_evidence,
                identity_observations=live_identities_observed,
                current_frame=current_frame,
                min_views=args.binding_recovery_min_vacant,
                dynamic_obstacle_constraint=build_dynamic_obstacle_constraint(
                    live_scene_dynamic_evidence(live_capture)
                ),
                constraints_path=str(live_constraints_path),
                runtime_path=str(dirs["graph"] / "live_runtime_state.json"),
            )
            live_grounding.save(dirs["graph"] / "live_grounding.json")
            result["live_grounding"] = {
                "grounding_status": live_grounding.grounding_status,
                "planning_readiness": live_grounding.planning_readiness,
                "selected_candidate_key": live_grounding.selected_candidate_key,
                "selected_bay_id": live_grounding.selected_bay_id,
                "selected_slot_node_id": live_grounding.selected_slot_node_id,
                "occupancy_counts": dict(live_grounding.occupancy_counts),
                "blocking_reasons": list(live_grounding.blocking_reasons),
            }
            active_attempted = False
            if (
                args.live_active_observation
                and (
                    live_grounding.grounding_status != GROUNDING_GROUNDED
                    or live_grounding.planning_readiness != PLANNING_READY
                )
            ):
                active_attempted = True
                entity = bay_entity(scenario.target_bay)
                target_candidate = live_constraints.candidate_by_key(
                    live_target_identity.candidate_key
                )
                floor_z = next(
                    (
                        float(level.z_m)
                        for level in live_constraints.floor_levels
                        if level.level_id == target_candidate.level_id
                    ),
                    None,
                )
                if floor_z is None:
                    result["status"] = "LIVE_ACTIVE_OBSERVATION_BLOCKED"
                    result["error"] = (
                        "target candidate floor level is absent from the live "
                        "static floor model"
                    )
                    _write_json(output / "result.json", result)
                    return 3
                ego_pose = EgoPose2D(
                    float(transform.location.x),
                    float(transform.location.y),
                    float(transform.rotation.yaw),
                )
                occluders, occluder_unknown = binder._occluder_boxes(
                    session, ego, entity
                )
                active_backend = ZDTaichuServerBackend(
                    base_url=args.live_model_url,
                    timeout=args.live_timeout,
                    max_new_tokens=args.live_binding_max_new_tokens,
                    temperature=0.0,
                    enable_thinking=False,
                )
                reobserve_dir = dirs["target_binding"] / "active_observation"
                reobserve_attempted = False
                new_evidence: list = []
                new_identities: list = []
                active_acquisitions: list = []
                targeted_requests = build_targeted_observation_requests(
                    live_binding.get("assessment") or {},
                    live_evidence,
                    entity=entity,
                    floor_z_m=floor_z,
                    max_views=min(MAX_TARGETED_VIEWS, args.live_active_views),
                )
                if targeted_requests:
                    reobserve_attempted = True
                    reobserve_dir = (
                        dirs["target_binding"] / "targeted_observation"
                    )
                    budget = min(MAX_TARGETED_VIEWS, args.live_active_views)
                    acquisition_index = 0
                    targeted_plan_records = []
                    for request_index, targeted_request in enumerate(
                        targeted_requests
                    ):
                        if budget <= 0:
                            targeted_plan_records.append(
                                {
                                    "request_id": targeted_request.request_id,
                                    "claim_evidence_id": (
                                        targeted_request.claim.evidence_id
                                    ),
                                    "status": "DEFERRED_BUDGET",
                                }
                            )
                            continue
                        targeted_request.save(
                            reobserve_dir
                            / f"{request_index:02d}_{targeted_request.request_id}_request.json"
                        )
                        targeted_plan = plan_targeted_observation(
                            targeted_request,
                            ego=ego_pose,
                            entity=entity,
                            ego_z=float(transform.location.z),
                            floor_z=floor_z,
                            width=binder.CAM_W,
                            height=binder.CAM_H,
                            occluders=occluders,
                            max_views=budget,
                        )
                        targeted_plan.save(
                            reobserve_dir
                            / f"{request_index:02d}_{targeted_plan.plan_id}_plan.json"
                        )
                        budget -= len(targeted_plan.selected_views)
                        targeted_plan_records.append(
                            {
                                "request_id": targeted_request.request_id,
                                "claim_evidence_id": (
                                    targeted_request.claim.evidence_id
                                ),
                                "plan_id": targeted_plan.plan_id,
                                "ready": targeted_plan.ready,
                                "status": (
                                    "READY"
                                    if targeted_plan.ready
                                    else str(
                                        targeted_plan.planning.get(
                                            "not_ready_reason"
                                        )
                                        or "NOT_READY"
                                    )
                                ),
                                "candidate_count": targeted_plan.planning.get(
                                    "candidate_count"
                                ),
                                "eligible_count": targeted_plan.planning.get(
                                    "eligible_count"
                                ),
                                "ego_motion": dict(
                                    targeted_plan.planning.get("ego_motion")
                                    or {}
                                ),
                                "selected": [
                                    item.candidate.to_metadata()
                                    for item in targeted_plan.selected_views
                                ],
                            }
                        )
                        for view in targeted_plan.selected_views:
                            candidate = view.candidate
                            record = {
                                "candidate": candidate.to_metadata(),
                                "evaluation": view.to_metadata(),
                                "claim_evidence_id": (
                                    targeted_request.claim.evidence_id
                                ),
                                "plan_id": targeted_plan.plan_id,
                                "status": "PENDING",
                            }
                            if parsed_instruction is None:
                                record["status"] = "SKIPPED"
                                record["reason"] = (
                                    "no parsed parking instruction"
                                )
                                active_acquisitions.append(record)
                                continue
                            try:
                                evidence, identity, capture = (
                                    binder.run_target_occupancy_observation(
                                        session,
                                        ego,
                                        target_bay_id=scenario.target_bay,
                                        request=parsed_instruction,
                                        backend=active_backend,
                                        out_dir=reobserve_dir,
                                        name=(
                                            f"targeted_{acquisition_index:02d}_"
                                            f"{candidate.name}"
                                        ),
                                        viewpoint=candidate.name,
                                        fov=candidate.fov,
                                        camera_offset=candidate.offset,
                                        camera_pitch=candidate.pitch,
                                        camera_yaw=candidate.yaw,
                                        evidence_source=(
                                            EVIDENCE_SOURCE_ACTIVE_OBSERVATION
                                        ),
                                    )
                                )
                            except Exception as error:  # noqa: BLE001
                                record["status"] = "CAPTURE_FAILED"
                                record["reason"] = (
                                    f"{type(error).__name__}: {error}"
                                )
                                active_acquisitions.append(record)
                                continue
                            acquisition_index += 1
                            record["capture"] = {
                                key: capture.get(key)
                                for key in (
                                    "frame_id",
                                    "timestamp",
                                    "camera",
                                    "ego_pose",
                                    "raw_png",
                                    "overlay_png",
                                    "model_text",
                                    "model_error",
                                )
                                if key in capture
                            }
                            prior_frames = list(
                                targeted_request.prior_frame_ids
                            ) + [
                                int(item.frame_id) for item in new_evidence
                            ]
                            independent, frame_reason = (
                                frames_are_independent(
                                    int(evidence.frame_id), prior_frames
                                )
                            )
                            record["frame_independence"] = frame_reason
                            if not independent:
                                record["status"] = "REJECTED"
                                record["reason"] = frame_reason
                                active_acquisitions.append(record)
                                continue
                            link = build_targeted_observation_link(
                                targeted_request,
                                targeted_plan,
                                view,
                                actual_frame_id=int(evidence.frame_id),
                                actual_camera_pose=evidence.camera_pose,
                            )
                            evidence = replace(
                                evidence,
                                evidence_source=(
                                    EVIDENCE_SOURCE_ACTIVE_OBSERVATION
                                ),
                                targeted_observation=link,
                            )
                            new_evidence.append(evidence)
                            new_identities.append(identity)
                            record["status"] = "ACQUIRED"
                            record["targeted_observation"] = link
                            record["evidence"] = evidence.to_metadata()
                            record["identity"] = identity.to_metadata()
                            active_acquisitions.append(record)
                    _write_json(
                        reobserve_dir / "acquisitions.json",
                        {
                            "requests": [
                                request.to_dict()
                                for request in targeted_requests
                            ],
                            "plans": targeted_plan_records,
                            "acquisitions": active_acquisitions,
                        },
                    )
                    result["targeted_observation_plans"] = (
                        targeted_plan_records
                    )
                    result["targeted_observation_acquisitions"] = [
                        {
                            "status": item["status"],
                            "candidate": item["candidate"]["name"],
                            "claim_evidence_id": item.get(
                                "claim_evidence_id"
                            ),
                            "plan_id": item.get("plan_id"),
                            "reason": item.get("reason"),
                            "frame_independence": item.get(
                                "frame_independence"
                            ),
                        }
                        for item in active_acquisitions
                    ]
                else:
                    request = build_conflict_reobserve_request(
                        live_binding.get("assessment") or {},
                        live_evidence,
                        entity=entity,
                        floor_z_m=floor_z,
                        min_new_views=args.live_active_views,
                    )
                    if request is not None:
                        reobserve_attempted = True
                        request.save(
                            reobserve_dir / "reobserve_request.json"
                        )
                        result["reobserve_request"] = request.to_dict()
                        active_plan = plan_active_observation(
                            request,
                            ego=ego_pose,
                            entity=entity,
                            ego_z=float(transform.location.z),
                            floor_z=floor_z,
                            width=binder.CAM_W,
                            height=binder.CAM_H,
                            occluders=occluders,
                            max_views=args.live_active_views,
                        )
                        _write_json(
                            reobserve_dir / "candidate_plan.json",
                            {
                                **active_plan.to_dict(),
                                "occluder_count": len(occluders),
                                "occluder_unknown": bool(
                                    occluder_unknown
                                ),
                            },
                        )
                        result["active_observation_plan"] = {
                            "selected_count": len(
                                active_plan.selected_views
                            ),
                            "evaluated_count": len(
                                active_plan.evaluated_candidates
                            ),
                            "selected": [
                                item.candidate.to_metadata()
                                for item in active_plan.selected_views
                            ],
                        }
                        for index, view in enumerate(
                            active_plan.selected_views
                        ):
                            candidate = view.candidate
                            record = {
                                "candidate": candidate.to_metadata(),
                                "evaluation": view.to_metadata(),
                                "status": "PENDING",
                            }
                            if parsed_instruction is None:
                                record["status"] = "SKIPPED"
                                record["reason"] = (
                                    "no parsed parking instruction"
                                )
                                active_acquisitions.append(record)
                                continue
                            try:
                                evidence, identity, capture = (
                                    binder.run_target_occupancy_observation(
                                        session,
                                        ego,
                                        target_bay_id=scenario.target_bay,
                                        request=parsed_instruction,
                                        backend=active_backend,
                                        out_dir=reobserve_dir,
                                        name=(
                                            f"active_{index:02d}_"
                                            f"{candidate.name}"
                                        ),
                                        viewpoint=candidate.name,
                                        fov=candidate.fov,
                                        camera_offset=candidate.offset,
                                        camera_pitch=candidate.pitch,
                                        camera_yaw=candidate.yaw,
                                    )
                                )
                            except Exception as error:  # noqa: BLE001
                                record["status"] = "CAPTURE_FAILED"
                                record["reason"] = (
                                    f"{type(error).__name__}: {error}"
                                )
                                active_acquisitions.append(record)
                                continue
                            record["capture"] = {
                                key: capture.get(key)
                                for key in (
                                    "frame_id",
                                    "timestamp",
                                    "camera",
                                    "ego_pose",
                                    "raw_png",
                                    "overlay_png",
                                    "model_text",
                                    "model_error",
                                )
                                if key in capture
                            }
                            prior_frames = list(request.prior_frame_ids) + [
                                int(item.frame_id) for item in new_evidence
                            ]
                            independent, frame_reason = (
                                frames_are_independent(
                                    int(evidence.frame_id), prior_frames
                                )
                            )
                            record["frame_independence"] = frame_reason
                            if not independent:
                                record["status"] = "REJECTED"
                                record["reason"] = frame_reason
                                active_acquisitions.append(record)
                                continue
                            new_evidence.append(evidence)
                            new_identities.append(identity)
                            record["status"] = "ACQUIRED"
                            record["evidence"] = evidence.to_metadata()
                            record["identity"] = identity.to_metadata()
                            active_acquisitions.append(record)
                        _write_json(
                            reobserve_dir / "acquisitions.json",
                            {
                                "request": request.to_dict(),
                                "acquisitions": active_acquisitions,
                            },
                        )
                        result["active_observation_acquisitions"] = [
                            {
                                "status": item["status"],
                                "candidate": item["candidate"]["name"],
                                "reason": item.get("reason"),
                                "frame_independence": item.get(
                                    "frame_independence"
                                ),
                            }
                            for item in active_acquisitions
                        ]
                if reobserve_attempted:
                    all_evidence = tuple(live_evidence) + tuple(new_evidence)
                    all_identities = (
                        tuple(live_identities_observed)
                        + tuple(new_identities)
                    )
                    current_frame_after = max(
                        (
                            int(item.frame_id)
                            for item in all_evidence
                            if isinstance(item.frame_id, int)
                        ),
                        default=int(session.world.get_snapshot().frame),
                    )
                    reassessment = assess_target_occupancy(
                        list(all_evidence),
                        target_bay_id=scenario.target_bay,
                        target_slot_node_id=scenario.target_slot_node,
                        identity_observations=list(all_identities),
                        current_frame=current_frame_after,
                        min_views=args.binding_recovery_min_vacant,
                        max_frame_age=300,
                    )
                    _write_json(
                        reobserve_dir / "occupancy_reassessment.json",
                        reassessment.to_metadata(),
                    )
                    result["occupancy_reassessment"] = {
                        "occupancy": reassessment.occupancy,
                        "sufficient": reassessment.sufficient,
                        "decision_code": reassessment.decision_code,
                        "occupied_evidence_ids": list(
                            reassessment.occupied_evidence_ids
                        ),
                        "vacant_evidence_ids": list(
                            reassessment.vacant_evidence_ids
                        ),
                        "unresolved_occupied_ids": list(
                            reassessment.unresolved_occupied_ids
                        ),
                        "resolved_occupied_claim_ids": list(
                            reassessment.resolved_occupied_claim_ids
                        ),
                        "claim_resolutions": [
                            dict(item)
                            for item in reassessment.claim_resolutions
                        ],
                        "targeted_resolution_checks": [
                            dict(item)
                            for item in reassessment.targeted_resolution_checks
                        ],
                    }
                    live_evidence = all_evidence
                    live_identities_observed = all_identities
                    current_frame = current_frame_after
                    # Rebuild the runtime state from a fresh live capture
                    # instead of re-consuming the pre-reobserve one. The
                    # original capture's world frame is fixed evidence; when
                    # its window was unstable (frame_before != frame_after),
                    # or its ego anchor went stale, only a fresh capture can
                    # restore a provable temporal association. Scene identity
                    # stays the original runtime scene id: the vehicle is
                    # braked and the static scene did not change, and the
                    # constraints, task understanding and bindings all
                    # reference that id.
                    transform = ego.get_transform()
                    # Reobserve never reuses a probe from an earlier frame
                    # window. When the probe is enabled it runs fresh in the
                    # reobserved capture frame; otherwise no stale evidence is
                    # supplied at all.
                    reobserve_probe = None
                    reobserve_probe_ref: dict = {}
                    reobserve_timestamp = _utc_now()
                    if args.live_dynamic_identity_probe:
                        reobserve_probe = probe_live_dynamic_identities(
                            session.world,
                            carla,
                            target=measured_target,
                            scene_id=runtime_scene_id,
                            timestamp_utc=reobserve_timestamp,
                            ego_x=float(transform.location.x),
                            ego_y=float(transform.location.y),
                            ego_yaw_rad=math.radians(
                                float(transform.rotation.yaw)
                            ),
                            ego_actor_id=int(ego.id),
                            resolution_m=args.live_resolution_m,
                        )
                        reobserve_probe = reobserve_probe.bind_capture_frame(
                            capture_frame_before=int(
                                session.world.get_snapshot().frame
                            ),
                            capture_frame_after=int(
                                session.world.get_snapshot().frame
                            ),
                            capture_timestamp_utc=reobserve_timestamp,
                        )
                        try:
                            reobserve_probe_ref = (
                                _write_live_identity_probe_evidence(
                                    output
                                    / "live_dynamic_identity_probe_reobserve.json",
                                    reobserve_probe,
                                    summary_path=(
                                        output
                                        / "live_dynamic_identity_probe_reobserve_summary.json"
                                    ),
                                )
                            )
                        except Exception as error:  # noqa: BLE001
                            result["status"] = (
                                "LIVE_DYNAMIC_IDENTITY_EVIDENCE_WRITE_FAILED"
                            )
                            result["error"] = (
                                f"{type(error).__name__}: {error}"
                            )
                            _write_json(output / "result.json", result)
                            return 3
                        result[
                            "live_dynamic_identity_probe_evidence_reobserve"
                        ] = reobserve_probe_ref
                        identity_probe = reobserve_probe
                        identity_probe_evidence_ref = reobserve_probe_ref
                        if (
                            reobserve_probe.frame_provenance is None
                            or not reobserve_probe.frame_provenance.valid
                        ):
                            result["status"] = (
                                "LIVE_DYNAMIC_IDENTITY_PROVENANCE_INVALID"
                            )
                            result["error"] = (
                                "reobserve probe evidence is invalid for the "
                                "occupancy capture frame: "
                                + (
                                    ""
                                    if reobserve_probe.frame_provenance
                                    is None
                                    else "|".join(
                                        reobserve_probe.frame_provenance.reasons
                                    )
                                )
                            )
                            _write_json(output / "result.json", result)
                            return 3
                    reobserved_capture = capture_live_occupancy(
                        session.world,
                        carla,
                        target=measured_target,
                        scene_id=runtime_scene_id,
                        run_id=(
                            f"{TASK_ID}-live-occupancy-reobserve-"
                            f"{int(time.time())}"
                        ),
                        timestamp_utc=reobserve_timestamp,
                        ego_x=float(transform.location.x),
                        ego_y=float(transform.location.y),
                        ego_yaw_rad=math.radians(
                            float(transform.rotation.yaw)
                        ),
                        resolution_m=args.live_resolution_m,
                        max_cells=args.live_max_cells,
                        ego_actor_id=int(ego.id),
                        enable_dynamic_identity_probe=False,
                        identity_probe_evidence=reobserve_probe,
                        identity_probe_evidence_ref=reobserve_probe_ref,
                    )
                    if (
                        reobserve_probe is not None
                        and reobserved_capture.identity_probe is not None
                        and reobserved_capture.identity_probe.evidence_digest()
                        != reobserve_probe_ref.get("evidence_digest")
                    ):
                        result["status"] = (
                            "LIVE_DYNAMIC_IDENTITY_PROBE_CAPTURE_FRAME_MISMATCH"
                        )
                        result["error"] = (
                            "reobserve capture re-bound the probe evidence to "
                            "a different frame window; refusing to continue"
                        )
                        _write_json(output / "result.json", result)
                        return 3
                    _write_json(
                        dirs["graph"] / "live_occupancy_after_reobserve.json",
                        reobserved_capture.to_dict(),
                    )
                    if (
                        planner_adapter_result is not None
                        and planner_adapter_result.plan is not None
                        and planner_adapter_result.plan.selected is not None
                    ):
                        try:
                            live_entry_trajectory = (
                                entry_trajectory_from_joint_plan(
                                    planner_adapter_result.plan,
                                    measured_target,
                                    scene_id=runtime_scene_id,
                                    observation_revision=(
                                        reobserved_capture.captured_at_utc
                                    ),
                                    observation_frame=(
                                        reobserved_capture.frame_after
                                    ),
                                    task_id=TASK_ID,
                                    evidence_refs=(
                                        "planner_adapter_result",
                                        "live_occupancy_after_reobserve",
                                        "live_scene_constraints",
                                    ),
                                    constraint_candidate_key=(
                                        live_target_identity.candidate_key
                                    ),
                                )
                            )
                        except (TypeError, ValueError) as error:
                            result["status"] = "LIVE_ENTRY_TRAJECTORY_INVALID"
                            result["error"] = (
                                "the selected joint plan has no assessable "
                                "swept trajectory after the reobserve "
                                f"recapture: {type(error).__name__}: {error}"
                            )
                            _write_json(output / "result.json", result)
                            return 3
                    live_capture = reobserved_capture
                    live_runtime_state = build_live_runtime_state(
                        live_constraints,
                        snapshot,
                        live_capture,
                        target=measured_target,
                        candidate_key=live_target_identity.candidate_key,
                        runtime_scene_id=runtime_scene_id,
                        source_paths={
                            "constraints": str(live_constraints_path),
                            "snapshot": "live_scene_snapshot.json",
                            "occupancy": "live_occupancy_after_reobserve.json",
                        },
                        entry_trajectory=live_entry_trajectory,
                    )
                    live_runtime_state.save(
                        dirs["graph"] / "live_runtime_state.json"
                    )
                    live_runtime_state.save(
                        dirs["graph"]
                        / "live_runtime_state_after_reobserve.json"
                    )
                    result["live_runtime_state_after_reobserve"] = {
                        "runtime_scene_id": (
                            live_runtime_state.runtime_scene_id
                        ),
                        "association_status": (
                            live_runtime_state.association_status
                        ),
                        "is_valid_runtime_state": (
                            live_runtime_state.is_valid_runtime_state
                        ),
                        "ego_available": live_runtime_state.ego.available,
                        "capture_frame_before": live_capture.frame_before,
                        "capture_frame_after": live_capture.frame_after,
                        "ego_recheck": (
                            None
                            if live_capture.ego_recheck is None
                            else live_capture.ego_recheck.to_metadata()
                        ),
                    }
                    live_grounding = ground_targets(
                        live_task,
                        live_constraints,
                        live_runtime_state,
                        identity_mappings=live_mappings,
                        occupancy_evidence=all_evidence,
                        identity_observations=all_identities,
                        current_frame=current_frame_after,
                        min_views=args.binding_recovery_min_vacant,
                        dynamic_obstacle_constraint=(
                            build_dynamic_obstacle_constraint(
                                live_scene_dynamic_evidence(live_capture)
                            )
                        ),
                        constraints_path=str(live_constraints_path),
                        runtime_path=str(
                            dirs["graph"] / "live_runtime_state.json"
                        ),
                    )
                    live_grounding.save(
                        dirs["graph"] / "live_grounding_after_reobserve.json"
                    )
                    result["live_grounding_after_reobserve"] = {
                        "grounding_status": live_grounding.grounding_status,
                        "planning_readiness": live_grounding.planning_readiness,
                        "selected_candidate_key": (
                            live_grounding.selected_candidate_key
                        ),
                        "selected_bay_id": live_grounding.selected_bay_id,
                        "occupancy_counts": dict(
                            live_grounding.occupancy_counts
                        ),
                        "blocking_reasons": list(
                            live_grounding.blocking_reasons
                        ),
                    }
            if (
                live_grounding.grounding_status != GROUNDING_GROUNDED
                or live_grounding.planning_readiness != PLANNING_READY
            ):
                grounding_status = (
                    "LIVE_GROUNDING_NOT_READY_AFTER_REOBSERVE"
                    if active_attempted
                    else "LIVE_GROUNDING_NOT_READY"
                )
                if args.live_integration_only:
                    result.setdefault(
                        "live_integration_grounding_gate", {}
                    ).update(
                        {
                            "status": grounding_status,
                            "grounding_status": (
                                live_grounding.grounding_status
                            ),
                            "planning_readiness": (
                                live_grounding.planning_readiness
                            ),
                            "blocking_reasons": list(
                                live_grounding.blocking_reasons
                            ),
                        }
                    )
                else:
                    result["status"] = grounding_status
                    result["error"] = "; ".join(
                        live_grounding.blocking_reasons
                    )
                    if args.live_pipeline:
                        result["live_pipeline_blocked_at"] = result["status"]
                        result["live_pipeline_note"] = (
                            "the live pipeline was not entered: live grounding "
                            "refused before any Agent-Kernel session or motion"
                        )
                    _write_json(output / "result.json", result)
                    return 3
            target_mismatch = (
                live_grounding.selected_bay_id != scenario.target_bay
                or live_grounding.selected_slot_node_id
                != scenario.target_slot_node
            )
            live_target_geometry = None
            if target_mismatch:
                if args.live_integration_only:
                    result.setdefault(
                        "live_integration_grounding_gate", {}
                    )["target_mismatch"] = (
                        "live grounding selected "
                        f"{live_grounding.selected_bay_id}/"
                        f"{live_grounding.selected_slot_node_id}, scenario is "
                        f"{scenario.target_bay}/"
                        f"{scenario.target_slot_node}"
                    )
                else:
                    result["status"] = "LIVE_TARGET_MISMATCH"
                    result["error"] = (
                        "live grounding selected "
                        f"{live_grounding.selected_bay_id}/"
                        f"{live_grounding.selected_slot_node_id}, but the "
                        f"session scenario is {scenario.target_bay}/"
                        f"{scenario.target_slot_node}"
                    )
                    _write_json(output / "result.json", result)
                    return 3
            else:
                live_target_geometry = resolve_measured_alignment_target(
                    live_grounding.selected_bay_id,
                    live_grounding.selected_slot_node_id,
                    task_id=live_task.task_id,
                )
            if live_target_geometry is None:
                if args.live_integration_only:
                    live_target_geometry = measured_target
                    result.setdefault(
                        "live_integration_grounding_gate", {}
                    )["target_geometry_source"] = (
                        "scenario measured target (grounding not selected)"
                    )
                else:
                    result["status"] = "LIVE_TARGET_GEOMETRY_MISSING"
                    result["error"] = (
                        "no measured AlignmentTarget for the live selected target"
                    )
                    _write_json(output / "result.json", result)
                    return 3
            runtime_ego = live_runtime_state.ego
            live_ego = None
            if (
                not runtime_ego.available
                or runtime_ego.location_xyz_m is None
                or runtime_ego.yaw_deg is None
            ):
                if args.live_integration_only:
                    result.setdefault(
                        "live_integration_grounding_gate", {}
                    )["ego_missing"] = True
                else:
                    result["status"] = "LIVE_EGO_MISSING"
                    result["error"] = "runtime scene state has no live ego pose"
                    _write_json(output / "result.json", result)
                    return 3
            else:
                ego_x, ego_y, ego_z = runtime_ego.location_xyz_m
                live_ego = VehicleStartPose(
                    x=float(ego_x),
                    y=float(ego_y),
                    z=float(ego_z),
                    yaw_rad=math.radians(float(runtime_ego.yaw_deg)),
                    speed_mps=0.0,
                    source="live runtime scene snapshot ego (vehicle braked)",
                    captured_at_utc=_utc_now(),
                    frame=runtime_ego.frame,
                )
            # WP3-B Phase 2A/2C: hand the current real CARLA scene evidence to
            # the WP2-R2 production staging discovery. Reverse is only passed
            # when the existing freshness policy accepts it as live; the
            # historical STALE calibration stays disqualified.
            live_descriptor = _require_target_descriptor(
                live_target_geometry, context="live_wp2_r2"
            )
            live_floor_z = None
            if live_capture.floor_measurement is not None:
                live_floor_z = live_capture.floor_measurement.median_ground_z_m
            if (
                live_floor_z is None
                and live_runtime_state.runtime_floor_evidence.z_m is not None
            ):
                live_floor_z = float(
                    live_runtime_state.runtime_floor_evidence.z_m
                )
            live_observation_id = (
                live_capture.occupancy.views[0].observation_id
                if live_capture.occupancy.views
                else None
            )
            try:
                live_boundary_evidence = verify_live_boundary_evidence(
                    session.world,
                    carla,
                    target=live_target_geometry,
                    descriptor=live_descriptor,
                    floor_z_m=live_floor_z,
                    timestamp_utc=live_capture.captured_at_utc,
                    frame=live_capture.frame_after,
                    scene_id=runtime_scene_id,
                    observation_id=live_observation_id,
                )
                live_boundary_status = live_boundary_evidence["status"]
            except Exception as error:  # noqa: BLE001 - fail closed
                live_boundary_status = "BOUNDARY_UNVERIFIED"
                live_boundary_evidence = {
                    "schema": "vln.carla.live_boundary_evidence.v1",
                    "status": live_boundary_status,
                    "verified": False,
                    "source": (
                        "vln.carla.live_planning:"
                        "verify_live_boundary_evidence"
                    ),
                    "error": f"{type(error).__name__}: {error}",
                    "descriptor_boundary_verified": bool(
                        live_descriptor.boundary_verified
                    ),
                    "boundary_semantics": [],
                    "reasons": ["LIVE_BOUNDARY_VERIFICATION_ERROR"],
                }
            live_boundary_evidence = {
                **live_boundary_evidence,
                "geometry_production_ready": bool(
                    live_descriptor.geometry_production_ready
                ),
            }
            session01._write_json(
                dirs["graph"] / "live_boundary_evidence.json",
                live_boundary_evidence,
            )
            result["live_boundary_verification"] = {
                "status": live_boundary_status,
                "verified": bool(
                    live_boundary_evidence.get("verified", False)
                ),
                "live_verification_status": live_boundary_evidence.get(
                    "live_verification_status"
                ),
                "descriptor_boundary_verified": live_boundary_evidence.get(
                    "descriptor_boundary_verified"
                ),
                "entry_edge_id": live_boundary_evidence.get("entry_edge_id"),
                "entry_status": live_boundary_evidence.get("entry_status"),
                "semantics_status_counts": live_boundary_evidence.get(
                    "semantics_status_counts"
                ),
                "reasons": list(
                    live_boundary_evidence.get("reasons") or ()
                ),
            }
            live_scene_input = build_live_scene_geometry_input(
                scene_id=runtime_scene_id,
                captured_at_utc=live_capture.captured_at_utc,
                map_name=str(session.world.get_map().name),
                carla_endpoint=f"{args.host}:{args.port}",
                runtime_state=live_runtime_state,
                capture=live_capture,
                target=live_target_geometry,
                scene_revision=runtime_scene_id,
                boundary_status=live_boundary_status,
                boundary_evidence=live_boundary_evidence,
                source_paths={
                    "snapshot": str(output / "live_scene_snapshot.json"),
                    "occupancy": str(dirs["graph"] / "live_occupancy.json"),
                    "constraints": str(live_constraints_path),
                    "runtime_state": str(
                        dirs["graph"] / "live_runtime_state.json"
                    ),
                    **(
                        {
                            "dynamic_identity_probe": str(
                                live_capture.identity_probe_evidence_ref.get(
                                    "path"
                                )
                            )
                        }
                        if live_capture.identity_probe_evidence_ref.get(
                            "path"
                        )
                        else {}
                    ),
                },
                provenance={
                    "scene_capture": (
                        "collect_scene_snapshot+capture_live_occupancy"
                    ),
                    "runtime_scene_id": runtime_scene_id,
                },
            )
            session01._write_json(
                dirs["graph"] / "live_scene_geometry_input.json",
                live_scene_input,
            )
            evidence_expectation = align03._entry_expectation(session, ego)
            forward_evidence = None
            if args.forward_steering_evidence_run:
                forward_evidence, forward_evidence_loader_meta = (
                    load_forward_evidence_from_run(
                        args.forward_steering_evidence_run,
                        vehicle_id=ego.type_id,
                        map_name=str(session.world.get_map().name),
                        now_utc=datetime.now(timezone.utc),
                        experiment_id=(
                            args.forward_steering_evidence_experiment_id
                        ),
                        expectation=evidence_expectation,
                    )
                )
            else:
                forward_evidence_loader_meta = {
                    "schema": "vln.carla.forward_evidence_loader.v1",
                    "source": "unavailable",
                    "run_path": None,
                    "reasons": [
                        "forward_steering_evidence_run_not_configured"
                    ],
                    "live_eligible": False,
                    "non_claim": (
                        "no stale static evidence is used; pass "
                        "--forward-steering-evidence-run with a completed real "
                        "calibration run"
                    ),
                }
            session01._write_json(
                dirs["graph"] / "forward_steering_evidence_loader.json",
                forward_evidence_loader_meta,
            )
            result["forward_steering_evidence_loader"] = (
                forward_evidence_loader_meta
            )
            live_wp2_r2 = run_live_wp2_r2_staging_planning(
                task_id=TASK_ID,
                scene_input=live_scene_input,
                target=live_target_geometry,
                now_utc=datetime.now(timezone.utc),
                forward_evidence=forward_evidence,
                evidence_expectation=evidence_expectation,
                reverse_profile_path=args.live_wp2_reverse_profile_dir,
                max_poses=int(args.live_wp2_max_poses),
            )
            session01._write_json(
                dirs["graph"] / "live_wp2_r2_result.json", live_wp2_r2
            )
            live_wp2_r2_summary = {
                "schema": live_wp2_r2.get("schema"),
                "status": live_wp2_r2.get("status"),
                "decision": live_wp2_r2.get("decision"),
                "termination_reason": live_wp2_r2.get("termination_reason"),
                "planner_invoked": live_wp2_r2.get("planner_invoked"),
                "discovery_entrypoint": live_wp2_r2.get("discovery_entrypoint"),
                "direction_counts": live_wp2_r2.get("direction_counts"),
                "candidate_generation_counts": live_wp2_r2.get(
                    "candidate_generation_counts"
                ),
                "candidate_count": live_wp2_r2.get("candidate_count"),
                "evaluated_candidate_count": live_wp2_r2.get(
                    "evaluated_candidate_count"
                ),
                "selector_invocation_count": (
                    (live_wp2_r2.get("entry_route_selector") or {}).get(
                        "invocation_count"
                    )
                ),
                "entry_qualification_invocation_count": (
                    (live_wp2_r2.get("entry_qualification") or {}).get(
                        "invocation_count"
                    )
                ),
                "execution_ready": live_wp2_r2.get("execution_ready"),
                "kernel_authorization": live_wp2_r2.get(
                    "kernel_authorization"
                ),
                "top_rejection_reasons": live_wp2_r2.get(
                    "top_rejection_reasons"
                ),
                "live_scene_input": live_wp2_r2.get("live_scene_input"),
                "dynamic_attribution_evidence": live_wp2_r2.get(
                    "dynamic_attribution_evidence"
                ),
                "forward_evidence_valid": (
                    (live_wp2_r2.get("forward_evidence") or {}).get("valid")
                ),
                "reverse_profile": {
                    key: (live_wp2_r2.get("reverse_profile") or {}).get(key)
                    for key in (
                        "freshness_status",
                        "qualification_status",
                        "live_eligible",
                        "production_fresh",
                        "reverse_qualified_live",
                        "profile_passed_to_discovery",
                        "reasons",
                    )
                },
            }
            result["live_scene_geometry_input"] = {
                "schema": live_scene_input.get("schema"),
                "adapter_status": live_scene_input.get("adapter_status"),
                "obstacle_point_count": live_scene_input.get(
                    "obstacle_point_count"
                ),
                "occupancy_status": (
                    live_scene_input.get("occupancy") or {}
                ).get("status"),
                "boundary_status": (
                    live_scene_input.get("boundary") or {}
                ).get("status"),
                "live_ego_status": (
                    live_scene_input.get("live_ego_pose") or {}
                ).get("status"),
                "dynamic_identity_status": (
                    live_scene_input.get("dynamic_actor_identity") or {}
                ).get("status"),
                "dynamic_attribution_status": (
                    live_scene_input.get(
                        "dynamic_actor_to_cell_attribution"
                    )
                    or {}
                ).get("status"),
                "dynamic_attribution_evidence_digest": (
                    live_scene_input.get(
                        "dynamic_attribution_evidence_digest"
                    )
                ),
                "aabb_overlap_confirmed_cell_count": (
                    live_scene_input.get(
                        "dynamic_actor_to_cell_attribution"
                    )
                    or {}
                ).get("aabb_overlap_confirmed_cell_count"),
                "semantic_hit_attributed_cell_count": (
                    live_scene_input.get(
                        "dynamic_actor_to_cell_attribution"
                    )
                    or {}
                ).get("semantic_hit_attributed_cell_count"),
                "remaining_unknown_cell_count": (
                    live_scene_input.get(
                        "dynamic_actor_to_cell_attribution"
                    )
                    or {}
                ).get("remaining_unknown_cell_count"),
                "unknown_fields": live_scene_input.get("unknown_fields"),
            }
            result["live_wp2_r2"] = live_wp2_r2_summary
            if live_ego is None:
                # Only the read-only integration path can reach here without a
                # live ego (normal production planning already stopped above).
                run_provenance = {
                    "schema": "vln.cap130102.live_integration_provenance.v1",
                    "run_id": f"{TASK_ID}-{args.session_id}",
                    "task_id": TASK_ID,
                    "session_id": args.session_id,
                    "runtime_scene_id": runtime_scene_id,
                    "scene_id": runtime_scene_id,
                    "scene_revision": runtime_scene_id,
                    "captured_at_utc": live_capture.captured_at_utc,
                    "frame_before": live_capture.frame_before,
                    "frame_after": live_capture.frame_after,
                    "instruction": instruction,
                    "live_ego_actor_id": int(ego.id),
                    "kernel_session_created": False,
                    "kernel_authorization": "ABSENT_BY_DESIGN",
                    "motion_allowed": False,
                    "parking_completed": False,
                }
                live_profile = resolve_target_profile(
                    scenario.target_bay, scenario.target_slot_node
                )
                skill_graph_bundle = (
                    _build_live_integration_skill_graph_evidence(
                        live_wp2_r2=live_wp2_r2,
                        live_task=live_task,
                        live_grounding=live_grounding,
                        live_planner=None,
                        registry=registry,
                        profile=live_profile,
                        target=live_target_geometry,
                        start=None,
                        cells=live_capture.grid,
                        obstacle_points=live_scene_input.get(
                            "obstacle_points"
                        ),
                        scene_id=runtime_scene_id,
                        task_id=TASK_ID,
                        provenance=run_provenance,
                    )
                )
                _write_live_integration_artifacts(
                    output,
                    live_scene_input=live_scene_input,
                    live_wp2_r2=live_wp2_r2,
                    skill_graph_bundle=skill_graph_bundle,
                    run_provenance=run_provenance,
                )
                result["wp2_skill_graph_evidence"] = skill_graph_bundle[
                    "evidence"
                ]
                result["live_integration"] = {
                    "status": "LIVE_INTEGRATION_SAFE_STOP",
                    "reason": "LIVE_EGO_MISSING",
                    "graph_readiness": False,
                    "kernel_authorization": "ABSENT_BY_DESIGN",
                    "parking_completed": False,
                }
                result["status"] = "LIVE_INTEGRATION_SAFE_STOP"
                result["error"] = "runtime scene state has no live ego pose"
                _write_json(output / "result.json", result)
                return 3
            live_planner = adapt_and_plan_joint_parking(
                live_task,
                live_grounding,
                live_constraints,
                live_runtime_state,
                target_geometry=live_target_geometry,
                ego_start=live_ego,
                cells=live_capture.grid,
                known_obstacles=(),
                unknown_obstacles=(),
                evidence_dir=dirs["graph"] / "live_planning",
                max_endpoints=5,
                max_candidates=40,
                store_poses=True,
                now_utc=datetime.now(timezone.utc),
                max_start_age_s=120.0,
                constraints_path=str(live_constraints_path),
                runtime_path=str(dirs["graph"] / "live_runtime_state.json"),
                ego_self_exclusion=True,
                entry_maneuver_search=bool(
                    getattr(args, "live_entry_maneuver_search", False)
                ),
            )
            live_planner.save(
                dirs["graph"] / "live_planner_result_pre_observation.json"
            )
            result["live_planner_pre_observation"] = {
                "status": live_planner.status,
                "planner_status": live_planner.planner_status,
                "planner_call_count": live_planner.planner_call_count,
                "selected_plan_candidate_id": live_planner.selected_plan_candidate_id,
                "blocking_reasons": list(live_planner.blocking_reasons),
            }
            if (
                args.live_planner_observation
                and live_planner.status != "PLANNED"
            ):
                try:
                    observation_round = _planner_unknown_observation_round(
                        planner=live_planner,
                        live_capture=live_capture,
                        session=session,
                        carla_module=carla,
                        target_geometry=live_target_geometry,
                        runtime_scene_id=runtime_scene_id,
                        transform=transform,
                        dirs=dirs,
                        args=args,
                        task=live_task,
                        grounding=live_grounding,
                        constraints=live_constraints,
                        runtime_state=live_runtime_state,
                        ego_start=live_ego,
                        ego_actor_id=int(ego.id),
                        enable_dynamic_identity_probe=(
                            args.live_dynamic_identity_probe
                        ),
                        now_utc=datetime.now(timezone.utc),
                    )
                    result["planner_observation_round"] = observation_round["summary"]
                    if observation_round.get("planner") is not None:
                        live_planner = observation_round["planner"]
                except Exception as error:  # noqa: BLE001 - recorded, non-fatal
                    result["planner_observation_round"] = {
                        "status": "ERROR",
                        "error": f"{type(error).__name__}: {error}",
                    }
            live_planner = replace(
                live_planner,
                source_references={
                    **dict(live_planner.source_references),
                    "session_id": args.session_id,
                    "scene_id": runtime_scene_id,
                    "task_id": live_task.task_id,
                    "target_bay_id": live_grounding.selected_bay_id,
                    "target_slot_node_id": (
                        live_grounding.selected_slot_node_id
                    ),
                    "constraints": str(live_constraints_path),
                    "runtime_state": str(
                        dirs["graph"] / "live_runtime_state.json"
                    ),
                },
                provenance={
                    **dict(live_planner.provenance),
                    "live_planning": True,
                    "session_id": args.session_id,
                    "runtime_scene_id": runtime_scene_id,
                    "identity_candidate_key": (
                        live_target_identity.candidate_key
                    ),
                    "captured_at_utc": _utc_now(),
                },
            )
            live_planner.save(dirs["graph"] / "live_planner_result.json")
            result["live_planner"] = {
                "status": live_planner.status,
                "gate_status": live_planner.gate.status,
                "planner_status": live_planner.planner_status,
                "planner_call_count": live_planner.planner_call_count,
                "selected_plan_candidate_id": live_planner.selected_plan_candidate_id,
                "blocking_reasons": list(live_planner.blocking_reasons),
            }
            if args.live_integration_only:
                # Phase C/D: build real SkillGraph requirements/contracts that
                # consume the current task, grounding and WP2-R2 result, then
                # stop before any Agent-Kernel session or motion.
                run_provenance = {
                    "schema": "vln.cap130102.live_integration_provenance.v1",
                    "run_id": f"{TASK_ID}-{args.session_id}",
                    "task_id": TASK_ID,
                    "session_id": args.session_id,
                    "runtime_scene_id": runtime_scene_id,
                    "scene_id": runtime_scene_id,
                    "scene_revision": runtime_scene_id,
                    "captured_at_utc": live_capture.captured_at_utc,
                    "frame_before": live_capture.frame_before,
                    "frame_after": live_capture.frame_after,
                    "instruction": instruction,
                    "live_ego_actor_id": int(ego.id),
                    "live_task_id": live_task.task_id,
                    "live_vision_run_id": live_vision_run_id,
                    "kernel_session_created": False,
                    "kernel_authorization": "ABSENT_BY_DESIGN",
                    "motion_allowed": False,
                    "parking_completed": False,
                }
                live_profile = resolve_target_profile(
                    scenario.target_bay, scenario.target_slot_node
                )
                if live_profile is None:
                    result["status"] = "LIVE_INTEGRATION_PROFILE_MISSING"
                    result["error"] = (
                        "no measured production target profile for "
                        f"{scenario.target_bay}/{scenario.target_slot_node}"
                    )
                    _write_json(output / "result.json", result)
                    return 3
                skill_graph_bundle = (
                    _build_live_integration_skill_graph_evidence(
                        live_wp2_r2=live_wp2_r2,
                        live_task=live_task,
                        live_grounding=live_grounding,
                        live_planner=live_planner,
                        registry=registry,
                        profile=live_profile,
                        target=live_target_geometry,
                        start=live_ego,
                        cells=live_capture.grid,
                        obstacle_points=live_scene_input.get(
                            "obstacle_points"
                        ),
                        scene_id=runtime_scene_id,
                        task_id=TASK_ID,
                        provenance=run_provenance,
                    )
                )
                _write_live_integration_artifacts(
                    output,
                    live_scene_input=live_scene_input,
                    live_wp2_r2=live_wp2_r2,
                    skill_graph_bundle=skill_graph_bundle,
                    run_provenance=run_provenance,
                )
                _write_json(
                    dirs["graph"] / "wp2_skill_graph_evidence.json",
                    skill_graph_bundle["evidence"],
                )
                if skill_graph_bundle.get("extraction") is not None:
                    _write_json(
                        dirs["graph"] / "requirement_extraction.json",
                        skill_graph_bundle["extraction"],
                    )
                if skill_graph_bundle.get("composition") is not None:
                    _write_json(
                        dirs["graph"] / "requirement_composition.json",
                        skill_graph_bundle["composition"],
                    )
                evidence = skill_graph_bundle["evidence"]
                if evidence.get("graph_readiness") is True:
                    integration_status = "LIVE_INTEGRATION_READY"
                elif (
                    str((live_wp2_r2 or {}).get("decision") or "")
                    == "SAFE_STOP"
                    or result.get("live_integration_grounding_gate")
                ):
                    integration_status = "LIVE_INTEGRATION_SAFE_STOP"
                else:
                    integration_status = (
                        "LIVE_INTEGRATION_EVIDENCE_PENDING"
                    )
                result["wp2_skill_graph_evidence"] = evidence
                result["live_integration"] = {
                    "status": integration_status,
                    "run_id": run_provenance["run_id"],
                    "runtime_scene_id": runtime_scene_id,
                    "scene_revision": runtime_scene_id,
                    "frame_before": live_capture.frame_before,
                    "frame_after": live_capture.frame_after,
                    "graph_readiness": evidence.get("graph_readiness"),
                    "graph_readiness_status": evidence.get(
                        "graph_readiness_status"
                    ),
                    "graph_blocking_reasons": list(
                        evidence.get("graph_blocking_reasons") or ()
                    ),
                    "wp2_decision": (live_wp2_r2 or {}).get("decision"),
                    "wp2_termination_reason": (live_wp2_r2 or {}).get(
                        "termination_reason"
                    ),
                    "kernel_session_created": False,
                    "kernel_authorization": "ABSENT_BY_DESIGN",
                    "motion_allowed": False,
                    "parking_completed": False,
                }
                result["status"] = integration_status
                result["error"] = (
                    None
                    if evidence.get("graph_readiness") is True
                    else "; ".join(
                        evidence.get("graph_blocking_reasons") or ()
                    )
                    or integration_status
                )
                result["finished_utc"] = _utc_now()
                _write_json(output / "result.json", result)
                print(
                    json.dumps(
                        {
                            "status": result["status"],
                            "run_id": run_provenance["run_id"],
                            "graph_readiness": evidence.get(
                                "graph_readiness"
                            ),
                            "kernel_authorization": "ABSENT_BY_DESIGN",
                            "motion_allowed": False,
                            "parking_completed": False,
                        },
                        ensure_ascii=False,
                    )
                )
                return 0 if evidence.get("graph_readiness") is True else 3
            if live_planner.status != "PLANNED":
                result["status"] = "LIVE_PLANNER_NOT_FEASIBLE"
                result["error"] = "; ".join(live_planner.blocking_reasons)
                _write_json(output / "result.json", result)
                return 3
            # Stage C/D: candidate-specific evidence on the same capture, then
            # final readiness. Only a candidate whose complete assessment is
            # READY may be composed for execution; no new planner call.
            live_candidate_grounding = evaluate_live_candidate_grounding(
                task=live_task,
                constraints=live_constraints,
                snapshot=snapshot,
                capture=live_capture,
                target=live_target_geometry,
                candidate_key=live_target_identity.candidate_key,
                runtime_scene_id=runtime_scene_id,
                source_paths={
                    "constraints": str(live_constraints_path),
                    "snapshot": "live_scene_snapshot.json",
                    "occupancy": "live_occupancy.json",
                },
                identity_mappings=live_mappings,
                occupancy_evidence=live_evidence,
                identity_observations=live_identities_observed,
                current_frame=current_frame,
                min_views=args.binding_recovery_min_vacant,
                joint_plan=live_planner.plan,
                constraints_path=str(live_constraints_path),
                runtime_path=str(dirs["graph"] / "live_runtime_state.json"),
            )
            live_candidate_grounding.save(
                dirs["graph"] / "live_candidate_grounding.json"
            )
            result["live_candidate_grounding"] = {
                "planning_readiness": (
                    live_candidate_grounding.planning_readiness
                ),
                "selected_candidate_id": (
                    live_candidate_grounding.selected_candidate_id
                ),
                "planner_selected_candidate_id": (
                    live_candidate_grounding.provenance.get(
                        "planner_selected_candidate_id"
                    )
                ),
                "plan_grid_consistent": (
                    live_candidate_grounding.plan_grid_consistent
                ),
                "blocking_reasons": list(
                    live_candidate_grounding.blocking_reasons
                ),
                "candidates": [
                    {
                        "candidate_id": item.candidate_id,
                        "evaluation_status": item.evaluation_status,
                        "entry_clearance_status": (
                            item.entry_clearance_status
                        ),
                        "final_ready": item.final_ready,
                        "blocking_reasons": list(item.blocking_reasons),
                    }
                    for item in live_candidate_grounding.evaluations
                ],
            }
            if (
                live_candidate_grounding.planning_readiness
                != PLANNING_READY
            ):
                result["status"] = "LIVE_CANDIDATE_GROUNDING_NOT_READY"
                result["error"] = "; ".join(
                    live_candidate_grounding.blocking_reasons
                )
                if args.live_pipeline:
                    result["live_pipeline_blocked_at"] = result["status"]
                    result["live_pipeline_note"] = (
                        "the live pipeline was not entered: the existing "
                        "candidate Entry-clearance/planner gate refused before "
                        "any Agent-Kernel session or motion"
                    )
                _write_json(output / "result.json", result)
                return 3
            if (
                live_candidate_grounding.selected_candidate_id
                != live_planner.selected_plan_candidate_id
            ):
                live_planner = compose_adapter_result_for_candidate(
                    live_planner,
                    live_candidate_grounding.selected_candidate_id,
                )
                result["live_candidate_grounding"][
                    "reselected_candidate_id"
                ] = live_candidate_grounding.selected_candidate_id
            if args.live_grounding_only:
                result["status"] = "LIVE_CANDIDATE_GROUNDING_READY"
                result["finished_utc"] = _utc_now()
                _write_json(output / "result.json", result)
                return 0
            planner_adapter_result = live_planner

        if not runtime_policy.production_execution:
            if planner_adapter_result is None:
                result["status"] = "DEVELOPMENT_PLANNING_NO_PLANNER_RESULT"
                result["error"] = "no live planner result is available"
                result["finished_utc"] = _utc_now()
                _write_json(output / "result.json", result)
                return 3
            ego_pose = live_ego_start(ego, captured_at_utc=_utc_now())
            if not ego_pose.stopped:
                result["status"] = "DEVELOPMENT_PLANNING_EGO_NOT_STOPPED"
                result["error"] = (
                    "development planning requires a stopped ego; "
                    f"speed={ego_pose.speed_mps:.3f} m/s"
                )
                result["finished_utc"] = _utc_now()
                _write_json(output / "result.json", result)
                return 3
            if runtime_policy.simulation_development and args.simulation_motion:
                if not isinstance(live_binding, dict):
                    live_binding = {}
                if (
                    not live_binding.get("ok")
                    or live_binding.get("binding") is None
                    or not live_binding.get("binding_path")
                ):
                    # The live-planning front half may have resolved an
                    # occupancy conflict through targeted observation after the
                    # initial binding round. Reuse the same final occupancy
                    # evidence and the existing recovery-binding builder; no
                    # new model call and no invented target identity.
                    if (
                        live_grounding.grounding_status != GROUNDING_GROUNDED
                        or live_grounding.selected_bay_id
                        != scenario.target_bay
                        or live_grounding.selected_slot_node_id
                        != scenario.target_slot_node
                    ):
                        result["status"] = "SIMULATION_BINDING_UNAVAILABLE"
                        result["error"] = (
                            "simulation motion requires a real accepted live "
                            "binding from the live planning front half"
                        )
                        result["finished_utc"] = _utc_now()
                        _write_json(output / "result.json", result)
                        return 3
                    final_assessment = assess_target_occupancy(
                        list(live_evidence),
                        target_bay_id=scenario.target_bay,
                        target_slot_node_id=scenario.target_slot_node,
                        identity_observations=list(
                            live_identities_observed
                        ),
                        current_frame=current_frame,
                        min_views=args.binding_recovery_min_vacant,
                        max_frame_age=300,
                    )
                    identity_observation = next(
                        (
                            item
                            for item in live_identities_observed
                            if item.parking_bay_id
                            == scenario.target_bay
                            and item.slot_node_id
                            == scenario.target_slot_node
                            and item.identity_status == "CONFIRMED"
                        ),
                        None,
                    )
                    if (
                        final_assessment.occupancy != RECOVERY_VACANT
                        or not final_assessment.sufficient
                        or identity_observation is None
                        or not identity_observation.side
                    ):
                        result["status"] = "SIMULATION_BINDING_UNAVAILABLE"
                        result["error"] = (
                            "live occupancy reassessment did not produce a "
                            "VACANT sufficient target: "
                            f"occupancy={final_assessment.occupancy}, "
                            f"sufficient={final_assessment.sufficient}, "
                            f"decision_code={final_assessment.decision_code}"
                        )
                        result["finished_utc"] = _utc_now()
                        _write_json(output / "result.json", result)
                        return 3
                    candidate = CandidateObservation(
                        label=(
                            identity_observation.label
                            if str(identity_observation.label).strip()
                            else ""
                        ),
                        bay_id=scenario.target_bay,
                        slot_node_id=scenario.target_slot_node,
                        occupancy="unknown",
                        visible=bool(
                            identity_observation.all_corners_in_frame
                        ),
                        side=identity_observation.side,
                        bearing_deg=float(
                            identity_observation.bearing_deg
                        ),
                        distance_m=float(
                            identity_observation.distance_m
                        ),
                        image_bbox=identity_observation.image_bbox,
                    )
                    if not candidate.visible or not candidate.label:
                        result["status"] = "SIMULATION_BINDING_UNAVAILABLE"
                        result["error"] = (
                            "live target identity observation is not a "
                            "visible labelled candidate"
                        )
                        result["finished_utc"] = _utc_now()
                        _write_json(output / "result.json", result)
                        return 3
                    simulation_binding = build_recovery_binding(
                        SimpleNamespace(raw=instruction),
                        target_bay_id=scenario.target_bay,
                        target_slot_node_id=scenario.target_slot_node,
                        assessment=final_assessment,
                        candidate=candidate,
                        round_index=0,
                        evidence={
                            "source": (
                                "simulation_development live occupancy "
                                "reassessment after targeted observation"
                            ),
                            "runtime_mode": (
                                RunMode.SIMULATION_DEVELOPMENT
                            ),
                            "simulation_development": True,
                            "production_evidence_allowed": False,
                            "targeted_observation_evidence_count": len(
                                live_evidence
                            ),
                        },
                    )
                    if not simulation_binding.executable:
                        result["status"] = "SIMULATION_BINDING_UNAVAILABLE"
                        result["error"] = (
                            "simulation binding builder refused the target: "
                            f"{simulation_binding.reason}"
                        )
                        result["finished_utc"] = _utc_now()
                        _write_json(output / "result.json", result)
                        return 3
                    binding_path = (
                        dirs["target_binding"]
                        / "live_grounding"
                        / "binding.json"
                    )
                    session01._write_json(
                        binding_path, simulation_binding.to_metadata()
                    )
                    live_binding = {
                        **live_binding,
                        "ok": True,
                        "binding": simulation_binding,
                        "binding_metadata": (
                            simulation_binding.to_metadata()
                        ),
                        "binding_path": str(binding_path),
                        "assessment": final_assessment.to_metadata(),
                        "assessment_summary": (
                            final_assessment.to_summary()
                        ),
                        "reason": simulation_binding.reason,
                        "binding_source": (
                            "live occupancy reassessment + targeted observation"
                        ),
                    }
                    result["live_binding"][
                        "resolved_binding_from_reassessment"
                    ] = True
                try:
                    sim_gateway = SimulationMotionGateway(
                        runtime_policy,
                        simulation_motion_enabled=True,
                        run_id=args.session_id,
                        session_id=args.session_id,
                    )
                except SimulationMotionNotAuthorized as error:
                    result["status"] = "SIMULATION_MOTION_NOT_AUTHORIZED"
                    result["error"] = str(error)
                    result["finished_utc"] = _utc_now()
                    _write_json(output / "result.json", result)
                    return 3
                try:
                    sim_gateway.create_session(args.session_id)
                except SimulationMotionError as error:
                    result["status"] = "SIMULATION_SESSION_ERROR"
                    result["error"] = str(error)
                    result["finished_utc"] = _utc_now()
                    _write_json(output / "result.json", result)
                    return 3
                host_client = sim_gateway.host_client
                bridge = sim_gateway.bridge
                sim_link = SimulationSessionLink(sim_gateway, args.session_id)
                link = sim_link
                entry04.SESSION_ID = args.session_id
                align03.SESSION_ID = args.session_id
                entry04.CONTEXT_REVISION = 0
                align03.CONTEXT_REVISION = 0
                entry04.PARKING_CONTEXT = session01._context_payload(state)
                result["simulation_motion"] = {
                    "schema": "vln.simulation.motion_run.v1",
                    "enabled": True,
                    "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                    "session_id": args.session_id,
                    "production_session_created": False,
                    "production_authorization_required": False,
                    "production_evidence_allowed": False,
                    "simulation_provenance": sim_gateway.provenance,
                }

                def _sim_direct_model_factory(**kwargs):
                    return DirectTaichuModelClient(
                        session_id=kwargs.get("session_id"),
                        context_revision=kwargs.get("context_revision"),
                        request_id_prefix=(
                            kwargs.get("request_id_prefix") or "sim-verify"
                        ),
                        domain=kwargs.get("domain"),
                        timeout=float(
                            getattr(args, "model_timeout", 240.0) or 240.0
                        ),
                        max_new_tokens=4096,
                        enable_thinking=True,
                        simulation_provenance_data=sim_gateway.provenance,
                    )

                live_task_meta = (
                    live_task.to_metadata()
                    if hasattr(live_task, "to_metadata")
                    else {"instruction": instruction}
                )
                sim_understanding = {
                    "ok": True,
                    "task_id": getattr(live_task, "task_id", None),
                    "instruction": instruction,
                    "understanding_status": getattr(
                        live_task, "understanding_status", None
                    ),
                    "grounding_status": getattr(
                        live_task, "grounding_status", None
                    ),
                    "planning_readiness": getattr(
                        live_task, "planning_readiness", None
                    ),
                    "selected_bay_id": live_grounding.selected_bay_id,
                    "selected_slot_node_id": (
                        live_grounding.selected_slot_node_id
                    ),
                    "selected_candidate_key": (
                        live_grounding.selected_candidate_key
                    ),
                    "source": (
                        "live Taichu understand_parking_task (live planning "
                        "front half)"
                    ),
                    "live_task": live_task_meta,
                }

                session_context = {
                    "session": session,
                    "ego": ego,
                    "host_client": host_client,
                    "bridge": bridge,
                    "session_id": args.session_id,
                    "scenario": scenario,
                    "instruction": instruction,
                    "state": state,
                    "run": run,
                    "link": sim_link,
                    "args": args,
                    "dirs": dirs,
                    "output": output,
                    "set_stage": _set_stage,
                    "scene_graph": scene_graph,
                    "composition": composition,
                    "registry": registry,
                    "task_spec": task_spec,
                    "dynamic_obstacles": None,
                    "runtime_geometry_probe": None,
                    "simulation_motion": sim_gateway,
                    "verification_model_client_factory": (
                        _sim_direct_model_factory
                    ),
                }

                def sim_task_understanding(inputs):
                    _set_stage(
                        "GOAL_UNDERSTANDING",
                        status="running",
                        request_id=f"{TASK_ID}-sim-stage-task",
                    )
                    state["goal_understanding"] = sim_understanding
                    state["stage_results"]["GOAL_UNDERSTANDING"] = {
                        "ok": True,
                        "source": sim_understanding["source"],
                    }
                    _set_stage(
                        "GOAL_UNDERSTANDING",
                        status="completed",
                        completed=["GOAL_UNDERSTANDING"],
                        request_id=f"{TASK_ID}-sim-stage-task-done",
                    )
                    return {
                        "outcome": "OK",
                        "task_understanding": sim_understanding,
                        "binding_instruction": instruction,
                        "summary": {
                            "ok": True,
                            "grounding_status": sim_understanding.get(
                                "grounding_status"
                            ),
                            "planning_readiness": sim_understanding.get(
                                "planning_readiness"
                            ),
                        },
                        "artifact_refs": [
                            str(output / "live_parking_task.json")
                        ],
                    }

                def sim_bind_target(inputs):
                    _set_stage(
                        "TARGET_BINDING",
                        status="running",
                        request_id=f"{TASK_ID}-sim-stage-binding",
                    )
                    binding = live_binding["binding"]
                    binding_path = str(live_binding["binding_path"])
                    assert_binding_matches_target(
                        binding,
                        target_bay_id=scenario.target_bay,
                        target_slot_node_id=scenario.target_slot_node,
                    )
                    binding_metadata = live_binding.get(
                        "binding_metadata"
                    ) or binding.to_metadata()
                    run["binding"] = binding
                    run["binding_path"] = binding_path
                    state["target"] = {
                        "bay_id": binding.bay_id,
                        "slot_node_id": binding.slot_node_id,
                        "target_id": binding.bay_id,
                        "approach_node_id": approach_node_for_slot(
                            binding.slot_node_id
                        ),
                    }
                    state["target_binding"] = binding_metadata
                    state["binding_recovery"] = live_binding.get(
                        "recovery_context"
                    ) or live_binding.get("recovery")
                    state["target_occupancy_assessment"] = live_binding.get(
                        "assessment_summary"
                    )
                    if args.runtime_observation != "off":
                        baseline_record, baseline_checkpoint, _ = (
                            _runtime_observation_record(
                                session_context,
                                binding,
                                args,
                                checkpoint_id="after_binding",
                                role="baseline",
                            )
                        )
                        state["runtime_observation_baseline"] = (
                            baseline_record
                        )
                        run["runtime_observation_baseline"] = (
                            baseline_record
                        )
                        session01._write_json(
                            dirs["target_binding"]
                            / "runtime_observation_baseline.json",
                            baseline_record,
                        )
                        baseline_failure = _runtime_baseline_failure(
                            baseline_checkpoint, baseline_record, args
                        )
                        if baseline_failure is not None:
                            _set_stage(
                                "TARGET_BINDING",
                                status="blocked",
                                request_id=f"{TASK_ID}-sim-stage-binding-runtime-baseline",
                            )
                            return {
                                "outcome": "SAFE_STOP",
                                "failure_reason": baseline_failure,
                                "summary": baseline_record,
                                "artifact_refs": [
                                    str(
                                        dirs["target_binding"]
                                        / "runtime_observation_baseline.json"
                                    )
                                ],
                            }
                        session_context["scene_graph"] = SceneGraphResult(
                            bundle=baseline_checkpoint.runtime_bundle,
                            composition=session_context["composition"],
                        )
                        session_context["runtime_baseline_checkpoint_id"] = (
                            "after_binding"
                        )
                    state["stage_results"]["TARGET_BINDING"] = {
                        "ok": True,
                        "source": (
                            "live binding from the live planning front half"
                        ),
                    }
                    _set_stage(
                        "TARGET_BINDING",
                        status="completed",
                        completed=[
                            "GOAL_UNDERSTANDING",
                            "TARGET_BINDING",
                        ],
                        request_id=f"{TASK_ID}-sim-stage-binding-done",
                    )
                    return {
                        "outcome": "OK",
                        "binding": binding,
                        "binding_path": binding_path,
                        "binding_metadata": binding_metadata,
                        "summary": {
                            "bay_id": binding.bay_id,
                            "slot_node_id": binding.slot_node_id,
                            "status": binding.status,
                        },
                        "artifact_refs": [binding_path],
                    }

                executors = _build_executors(
                    session_context,
                    run,
                    state,
                    run_state,
                    dirs,
                    args,
                    scenario,
                    instruction,
                )
                executors["vln.task.understanding"] = (
                    sim_task_understanding
                )
                executors["vln.binding.scene"] = sim_bind_target
                attached = attach_simulation_stage_executors(
                    registry, executors
                )
                result["attached_executors"] = list(attached)
                vehicle_snapshot = VehicleSnapshot(
                    stopped=True,
                    speed_mps=float(ego_pose.speed_mps),
                    collision_count=0,
                )
                planner_graph_result = _compose_simulation_graph(
                    planner_adapter_result,
                    registry,
                    task_spec,
                    vehicle_snapshot,
                )
                result["planner_graph"] = planner_graph_result.to_metadata()
                _write_json(
                    dirs["graph"] / "simulation_planner_graph.json",
                    planner_graph_result.to_metadata(),
                )
                if (
                    not planner_graph_result.graph_validated
                    or planner_graph_result.graph is None
                    or planner_graph_result.validation is None
                ):
                    result["status"] = (
                        "SIMULATION_GRAPH_NOT_VALIDATED:"
                        f"{planner_graph_result.status}"
                    )
                    result["error"] = "; ".join(
                        planner_graph_result.blocking_reasons
                    )
                    result["finished_utc"] = _utc_now()
                    _write_json(output / "result.json", result)
                    return 3
                if not planner_graph_result.validation.execution_ready:
                    result["status"] = "SIMULATION_GRAPH_NOT_EXECUTION_READY"
                    result["error"] = (
                        "the composed simulation SkillGraph is validated but "
                        "not execution-ready"
                    )
                    result["finished_utc"] = _utc_now()
                    _write_json(output / "result.json", result)
                    return 3
                composition = planner_graph_result.composition
                validation = planner_graph_result.validation
                session_context["composition"] = composition
                session_context["registry"] = registry
                result["composition"] = composition.to_dict()
                result["validation"] = validation.to_dict()
                result["graph"] = composition.graph.to_dict()
                _write_json(
                    dirs["graph"] / "composition.json",
                    composition.to_dict(),
                )
                _write_json(
                    dirs["graph"] / "validation.json",
                    validation.to_dict(),
                )
                _write_json(
                    dirs["graph"] / "graph.json",
                    composition.graph.to_dict(),
                )
                selected_joint = (
                    None
                    if planner_adapter_result.plan is None
                    else planner_adapter_result.plan.selected
                )
                scene_context_planner = {
                    **scene_context_from_evidence["scene"],
                    "scene_id": composition.graph.scene_id,
                    "scenario": scenario,
                    **(
                        {}
                        if selected_joint is None
                        else {
                            "joint_candidate": (
                                selected_joint.to_metadata()
                            )
                        }
                    ),
                    "reobserve_request": {
                        "scene_id": composition.graph.scene_id,
                        "target_bay_id": scenario.target_bay,
                        "target_slot_node_id": scenario.target_slot_node,
                        "reason": "reobserve requested by the simulation graph",
                    },
                }
                context_binding = build_production_graph_context(
                    composition.graph,
                    registry,
                    task_id=composition.graph.task_id,
                    instruction=instruction,
                    session_context=session_context,
                    scene_context=scene_context_planner,
                    vehicle=vehicle_snapshot,
                    vehicle_source="SESSION_EGO_SNAPSHOT",
                    expected_task_id=composition.graph.task_id,
                    expected_scene_id=composition.graph.scene_id,
                )
                result["production_context"] = context_binding.to_dict()
                _write_json(
                    dirs["graph"] / "simulation_context_binding.json",
                    context_binding.to_dict(),
                )
                if not context_binding.ready:
                    result["status"] = "SIMULATION_CONTEXT_BINDING_NOT_READY"
                    result["error"] = "; ".join(
                        tuple(context_binding.missing)
                        + tuple(context_binding.invalid)
                    )
                    result["finished_utc"] = _utc_now()
                    _write_json(output / "result.json", result)
                    return 3
                runner = GraphSessionRunner(
                    registry,
                    link=sim_link,
                    state_path=(
                        output
                        / "graph"
                        / "simulation_graph_run_state.json"
                    ),
                )
                submission = submit_to_runtime(
                    planner_graph_result,
                    runner,
                    context_binding=context_binding,
                )
                result["runtime_submission"] = submission.to_dict()
                if not submission.accepted or submission.run_state is None:
                    result["status"] = "SIMULATION_RUNTIME_NOT_ACCEPTED"
                    result["error"] = "; ".join(submission.reasons)
                    result["finished_utc"] = _utc_now()
                    _write_json(output / "result.json", result)
                    return 3
                run_result = submission.run_state
                try:
                    live._session_get(
                        host_client,
                        args.session_id,
                        f"{TASK_ID}-sim-final-session-get",
                    )
                except Exception:
                    pass
                sim_gate = state.get("completion_gate") or {}
                sim_completed = bool(
                    state.get("simulation_parking_completed") is True
                    and sim_gate.get("simulation_parking_completed") is True
                    and sim_gate.get("parking_completed") is False
                    and run_result.parking_completed is False
                )
                transactions = sim_gateway.bridge.transactions
                _write_json(
                    output / "simulation_motion_transactions.json",
                    {
                        "schema": "vln.simulation.motion_transactions.v1",
                        "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                        "simulation_provenance": sim_gateway.provenance,
                        "transactions": transactions,
                    },
                )
                result["run_state"] = run_result.to_dict()
                result["status"] = (
                    "SIMULATION_PARKING_COMPLETED"
                    if sim_completed
                    else str(run_result.status or "SIMULATION_NOT_COMPLETED")
                )
                result["parking_completed"] = False
                result["simulation_parking_completed"] = sim_completed
                result["task_outcome"] = run_result.task_outcome
                result["kernel_authorizations"] = []
                result["simulation_motion"]["transactions"] = len(
                    transactions
                )
                result["simulation_motion"]["completion_gate"] = sim_gate
                result["simulation_motion"]["final_verification"] = (
                    run.get("final") or {}
                ).get("verifier")
                result["simulation_motion"]["final_state"] = (
                    _state(session, ego)
                )
                result["final"] = {
                    "final_verification": (
                        (run.get("final") or {}).get("verifier")
                    ),
                    "completion_gate": sim_gate,
                    "simulation_parking_completed": sim_completed,
                    "parking_completed": False,
                    "production_completion_emitted": False,
                }
                result["refinement"] = {
                    key: (run.get("refinement") or {}).get(key)
                    for key in ("status", "decision")
                    if isinstance(run.get("refinement"), dict)
                }
                result["state"] = state
                result["stage_revisions"] = run_state["revisions"]
                result["simulation_provenance"] = sim_gateway.provenance
                result["finished_utc"] = _utc_now()
                episode_payload = {
                    "schema": "vln.skill.graph_episode.v1",
                    "episode_id": "simg-"
                    + hashlib.sha256(
                        (
                            f"{composition.graph.fingerprint()}|"
                            f"{run_result.task_outcome}|"
                            f"{sim_completed}"
                        ).encode("utf-8")
                    ).hexdigest()[:24],
                    "task_id": composition.graph.task_id,
                    "scene_id": composition.graph.scene_id,
                    "session_id": args.session_id,
                    "created_at": _utc_now(),
                    "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
                    "evidence_scope": RunMode.SIMULATION_DEVELOPMENT,
                    "production_evidence_allowed": False,
                    "simulation_development": True,
                    "simulation_motion": True,
                    "simulation_provenance": sim_gateway.provenance,
                    "graph_id": composition.graph.graph_id,
                    "graph_sha256": composition.graph.fingerprint(),
                    "graph": composition.graph.to_dict(),
                    "composition_status": composition.status,
                    "validation": validation.to_dict(),
                    "task_outcome": run_result.task_outcome,
                    "parking_completed": False,
                    "simulation_parking_completed": sim_completed,
                    "production_completion_emitted": False,
                    "kernel_request_ids": [],
                    "simulation_motion_transactions": len(transactions),
                    "runtime_observation_policy": args.runtime_observation,
                    "runtime_observations": {
                        "baseline": run.get(
                            "runtime_observation_baseline"
                        ),
                        "after_approach": run.get(
                            "runtime_observation_after_approach"
                        ),
                    },
                    "dynamic_obstacles": run.get("dynamic_obstacles"),
                    "final_verification": (
                        (run.get("final") or {}).get("verifier")
                    ),
                    "completion_gate": sim_gate,
                    "initial_state": result.get("initial_state"),
                    "final_state": _state(session, ego),
                    "scene": {
                        "scenario_id": scenario.scenario_id,
                        "start_node": scenario.start_node,
                        "runtime_scene_id": runtime_scene_id,
                    },
                }
                _write_json(output / "episode.json", episode_payload)
                result["episode"] = {
                    "episode_id": episode_payload["episode_id"],
                    "path": str(output / "episode.json"),
                    "graph_id": episode_payload["graph_id"],
                    "graph_sha256": episode_payload["graph_sha256"],
                }
                _write_json(output / "result.json", result)
                print(
                    json.dumps(
                        {
                            "status": result["status"],
                            "run_mode": runtime_policy.mode,
                            "parking_completed": False,
                            "simulation_parking_completed": sim_completed,
                            "transactions": len(transactions),
                            "output_dir": str(output),
                        },
                        ensure_ascii=False,
                    )
                )
                return 0 if sim_completed else 3
            development_registry = build_default_registry()
            development_graph = _compose_development_graph(
                planner_adapter_result,
                development_registry,
                task_spec,
                speed_mps=float(ego_pose.speed_mps),
            )
            _write_json(
                dirs["graph"] / "development_planner_graph.json",
                development_graph.to_metadata(),
            )
            if development_graph.composition is not None:
                _write_json(
                    dirs["graph"] / "development_composition.json",
                    development_graph.composition.to_dict(),
                )
            if development_graph.validation is not None:
                _write_json(
                    dirs["graph"] / "development_validation.json",
                    development_graph.validation.to_dict(),
                )
            if development_graph.graph is not None:
                _write_json(
                    dirs["graph"] / "development_graph.json",
                    development_graph.graph.to_dict(),
                )
            development_payload = {
                "schema": "vln.development_planning.result.v1",
                "run_mode": runtime_policy.mode,
                "runtime_mode": runtime_policy.to_metadata(),
                "scene_id": runtime_scene_id,
                "instruction": instruction,
                "live_task": result.get("live_task"),
                "live_grounding": result.get("live_grounding"),
                "live_planner": result.get("live_planner"),
                "planner_graph": development_graph.to_metadata(),
                "graph_validated": development_graph.graph_validated,
                "execution_profile": "development_planning",
                "execution_authorized": False,
                "kernel_session_created": False,
                "motion_allowed": False,
                "production_evidence_allowed": False,
                "evidence_scope": runtime_policy.evidence_scope,
                "entry_executed": False,
                "parking_completed": False,
                "reasons": list(development_graph.blocking_reasons),
            }
            _write_json(
                dirs["graph"] / "development_planning.json",
                development_payload,
            )
            result["development_planning"] = development_payload
            result["planner_graph"] = development_graph.to_metadata()
            result["graph"] = (
                None
                if development_graph.graph is None
                else development_graph.graph.to_dict()
            )
            result["validation"] = (
                None
                if development_graph.validation is None
                else development_graph.validation.to_dict()
            )
            result["composition"] = (
                None
                if development_graph.composition is None
                else development_graph.composition.to_dict()
            )
            result["status"] = (
                "DEVELOPMENT_PLANNING_GRAPH_VALIDATED"
                if development_graph.status
                == PlannerGraphStatus.GRAPH_VALIDATED
                else "DEVELOPMENT_PLANNING_GRAPH_NOT_VALIDATED"
            )
            result["error"] = (
                None
                if development_graph.status == PlannerGraphStatus.GRAPH_VALIDATED
                else "; ".join(development_graph.blocking_reasons)
                or development_graph.status
            )
            result["finished_utc"] = _utc_now()
            _write_json(output / "result.json", result)
            print(
                json.dumps(
                    {
                        "status": result["status"],
                        "run_mode": runtime_policy.mode,
                        "graph_validated": development_graph.graph_validated,
                        "motion_allowed": False,
                        "parking_completed": False,
                    },
                    ensure_ascii=False,
                )
            )
            return 0 if development_graph.status == PlannerGraphStatus.GRAPH_VALIDATED else 3

        # Production execution capability initialization: strict deployment
        # authorization and signer-capable Host are required only here.
        if not host_exe.is_file() or not os.access(host_exe, os.X_OK):
            result["status"] = "BLOCKED_DEPLOYMENT_AUTHORIZATION"
            result["error"] = f"kernel_host is not executable: {host_exe}"
            result["finished_utc"] = _utc_now()
            _write_json(output / "result.json", result)
            return 3
        if not verify_signer_capable_host(host_exe):
            result["status"] = "BLOCKED_DEPLOYMENT_AUTHORIZATION"
            result["error"] = (
                "PRODUCTION_HOST_NOT_SIGNER_CAPABLE: refusing legacy Host "
                f"{host_exe}"
            )
            result["finished_utc"] = _utc_now()
            _write_json(output / "result.json", result)
            return 3
        try:
            production_key, production_key_id = require_production_authorization(
                runtime_policy
            )
        except DeploymentAuthorizationRequired as error:
            result["status"] = "BLOCKED_DEPLOYMENT_AUTHORIZATION"
            result["error"] = str(error)
            result["finished_utc"] = _utc_now()
            _write_json(output / "result.json", result)
            return 3
        result["production_authorization_configured"] = True

        def _no_stage(permit):
            return {
                "status": "rejected",
                "stop_reason": "no_stage_handler_configured",
                "pre_state": _state(session, ego),
                "post_state": _state(session, ego),
                "stopped": True,
                "segment_success": False,
            }

        bridge = CarlaExecutionBridge(
            _no_stage,
            authorization_key=production_key,
            authorization_key_id=production_key_id,
        )
        bridge.start()
        host_env = {
            **os.environ.copy(),
            **authorization_config_environment(
                production_key, production_key_id
            ),
            "VLN_CARLA_EXEC_BRIDGE": bridge.endpoint,
            "VLN_CARLA_EXEC_TOKEN": bridge.token,
            "VLN_CARLA_EXEC_TIMEOUT_MS": str(args.kernel_exec_timeout_ms),
        }
        host_client = HostClient([str(host_exe)], env=host_env)
        shared_host = _SharedHostClient(host_client)
        shared_bridge = _SharedBridge(bridge)
        created = session01._session_control(
            host_client,
            "session.create",
            {"session_id": args.session_id},
            f"{TASK_ID}-session-create",
            session_id=args.session_id,
        )
        if not created.get("accepted"):
            raise RuntimeError(f"session.create failed: {created.get('error') or created}")
        entry04.SESSION_ID = args.session_id
        align03.SESSION_ID = args.session_id
        entry04.CONTEXT_REVISION = created.get("context_revision")
        align03.CONTEXT_REVISION = created.get("context_revision")
        entry04.PARKING_CONTEXT = session01._context_payload(state)
        result["session"]["create"] = created
        link = KernelSessionLink(
            host_client,
            session_id=args.session_id,
            task_id=TASK_ID,
            bridge=bridge,
            context_revision=created.get("context_revision"),
            ledger=MotionLedger(output / "graph" / "motion_ledger.json"),
            request_id_prefix=TASK_ID,
        )

        # --------------------------------------------------------------
        # 3. stage executors: thin adapters over the production stages
        # --------------------------------------------------------------
        session_context = {
            "session": session,
            "ego": ego,
            # Stage runners receive the shared facades: they may use the session
            # but must not tear it down (see _SharedHostClient).
            "host_client": shared_host,
            "bridge": shared_bridge,
            "real_host_client": host_client,
            "real_bridge": bridge,
            "session_id": args.session_id,
            "scenario": scenario,
            "instruction": instruction,
            "state": state,
            "run": run,
            "link": link,
            "args": args,
            "dirs": dirs,
            "output": output,
            "set_stage": _set_stage,
            "scene_graph": scene_graph,
            "composition": composition,
            "registry": registry,
            "task_spec": task_spec,
            # Populated by an accepted enforce replan; consumed by the
            # remaining Alignment/Entry planners through a merged geometry
            # probe. Advisory runs leave this None.
            "dynamic_obstacles": None,
            "runtime_geometry_probe": None,
        }

        executors = _build_executors(session_context, run, state, run_state, dirs, args, scenario, instruction)
        attached = attach_stage_executors(registry, executors)
        result["attached_executors"] = list(attached)

        requirement_mode = bool(
            planner_adapter_result is not None and planner_source == "LIVE"
        )
        requirement_result = None
        requirement_plan_record = None
        planner_graph_result = None
        if planner_adapter_result is not None:
            ego_pose = live_ego_start(ego, captured_at_utc=_utc_now())
            if not ego_pose.stopped:
                raise RuntimeError(
                    "planner-driven graph requires the ego to be stopped; "
                    f"speed={ego_pose.speed_mps:.3f} m/s"
                )
            vehicle_snapshot = VehicleSnapshot(
                stopped=True,
                speed_mps=ego_pose.speed_mps,
                collision_count=0,
            )
            if planner_source == "REPLAY":
                replay_consistency = _replay_consistency_record(
                    planner_adapter_result,
                    scenario,
                    session,
                    ego,
                    measured_target,
                )
                result["replay_consistency"] = replay_consistency
                _write_json(
                    dirs["graph"] / "replay_consistency.json",
                    replay_consistency,
                )
            if not requirement_mode:
                planner_graph_result = compose_planner_graph(
                    planner_adapter_result,
                    registry,
                    vehicle=vehicle_snapshot,
                    constraints=TaskConstraints(require_refinement=True),
                    execution_profile="production",
                    session_available=True,
                    replay_consistency=replay_consistency,
                )
                result["planner_graph"] = planner_graph_result.to_metadata()
                _write_json(
                    dirs["graph"] / "planner_graph.json",
                    planner_graph_result.to_metadata(),
                )
                if (
                    planner_source == "REPLAY"
                    and planner_graph_result.graph_validated
                ):
                    result["joint_handoff"] = _joint_handoff_record(
                        planner_adapter_result,
                        planner_graph_result,
                    )
                    _write_json(
                        dirs["graph"] / "joint_handoff.json",
                        result["joint_handoff"],
                    )
                    if not result["joint_handoff"]["trajectory_preserved"]:
                        result["status"] = "JOINT_HANDOFF_NOT_PRESERVED"
                        result["error"] = (
                            "the production graph did not preserve the archived "
                            "joint connector trajectory"
                        )
                        _write_json(output / "result.json", result)
                        return 3
                if not planner_graph_result.graph_validated:
                    result["status"] = (
                        f"PLANNER_GRAPH_{planner_graph_result.status}"
                    )
                    result["error"] = "; ".join(
                        planner_graph_result.blocking_reasons
                    )
                    _write_json(output / "result.json", result)
                    return 3
                composition = planner_graph_result.composition
                validation = planner_graph_result.validation
                session_context["composition"] = composition
                result["composition"] = composition.to_dict()
                _write_json(
                    dirs["graph"] / "composition.json", composition.to_dict()
                )
        else:
            validation = SkillGraphValidator(
                registry,
                context_types=composition.context_types,
                facts=composition.facts,
                planning=planning_evidence,
            ).validate(composition.graph)
        if not requirement_mode:
            result["validation"] = validation.to_dict()
            result["graph"] = composition.graph.to_dict()
            _write_json(dirs["graph"] / "validation.json", validation.to_dict())
            _write_json(dirs["graph"] / "graph.json", composition.graph.to_dict())
            if not validation.ok:
                result["status"] = "GRAPH_INVALID"
                result["error"] = "; ".join(validation.error_codes())
                raise RuntimeError(result["error"])
        if requirement_mode and args.live_pipeline:
            # The target profile is resolved from the *live grounding selection*
            # (which the live branch has already checked against the session
            # scenario and measured geometry). No bay id is hardcoded here.
            live_profile = resolve_target_profile(
                live_grounding.selected_bay_id,
                live_grounding.selected_slot_node_id,
            )
            if live_profile is None:
                result["status"] = "LIVE_PIPELINE_PROFILE_MISSING"
                result["error"] = (
                    "no measured production target profile for the live "
                    f"grounded target {live_grounding.selected_bay_id}/"
                    f"{live_grounding.selected_slot_node_id}"
                )
                _write_json(output / "result.json", result)
                return 3
            pipeline_outcome = _run_live_pipeline_production_path(
                planner_adapter_result=planner_adapter_result,
                profile=live_profile,
                target=live_target_geometry,
                start=live_ego,
                cells=live_capture.grid,
                obstacle_points=tuple(live._load_obstacles(live.GEOMETRY_PROBE)),
                executors=executors,
                session_context=session_context,
                registry=registry,
                link=link,
                output=output,
                dirs=dirs,
                scenario=scenario,
                instruction=instruction,
                args=args,
                run=run,
                state=state,
                run_state=run_state,
                observation={
                    "source": (
                        "carla:live_scene_snapshot+live_occupancy_capture"
                    ),
                    "runtime_scene_id": runtime_scene_id,
                    "scene_snapshot_path": str(
                        output / "live_scene_snapshot.json"
                    ),
                    "occupancy": live_capture.to_dict(),
                    "wp2_r2_planning": live_wp2_r2_summary,
                },
                grounding={
                    "source": (
                        "vln.carla.automatic_target_grounding:ground_targets"
                    ),
                    "grounding_status": live_grounding.grounding_status,
                    "planning_readiness": live_grounding.planning_readiness,
                    "selected_candidate_key": (
                        live_grounding.selected_candidate_key
                    ),
                    "selected_bay_id": live_grounding.selected_bay_id,
                    "selected_slot_node_id": (
                        live_grounding.selected_slot_node_id
                    ),
                    "occupancy_counts": dict(
                        live_grounding.occupancy_counts
                    ),
                    "blocking_reasons": list(
                        live_grounding.blocking_reasons
                    ),
                },
                wp2_r2_planning=live_wp2_r2,
                live_task=live_task,
                live_grounding=live_grounding,
                scene_id=runtime_scene_id,
            )
            requirement_plan_record = pipeline_outcome.get("plan")
            if requirement_plan_record is not None:
                result["requirement_plan"] = requirement_plan_record
            result["live_pipeline"] = (
                None
                if pipeline_outcome.get("pipeline") is None
                else pipeline_outcome["pipeline"].to_metadata()
            )
            result["live_pipeline_driver_evidence"] = pipeline_outcome.get(
                "driver_evidence"
            )
            if pipeline_outcome.get("wp2_skill_graph_evidence") is not None:
                result["wp2_skill_graph_evidence"] = pipeline_outcome[
                    "wp2_skill_graph_evidence"
                ]
            if pipeline_outcome.get("failed"):
                result["status"] = pipeline_outcome["status"]
                result["error"] = pipeline_outcome.get("error")
                if pipeline_outcome.get("requirement") is not None:
                    result["requirement"] = pipeline_outcome[
                        "requirement"
                    ].to_metadata()
                blocked_episode = {
                    "schema": "vln.skill.graph_episode.v1",
                    "episode_id": "sgp-live-"
                    + hashlib.sha256(
                        (
                            f"{args.session_id}|{pipeline_outcome['status']}|"
                            f"{pipeline_outcome.get('error')}"
                        ).encode("utf-8")
                    ).hexdigest()[:24],
                    "task_id": TASK_ID,
                    "scene_id": runtime_scene_id,
                    "session_id": args.session_id,
                    "created_at": _utc_now(),
                    "status": pipeline_outcome["status"],
                    "error": pipeline_outcome.get("error"),
                    "parking_completed": False,
                    "plan": pipeline_outcome.get("plan"),
                    "driver_evidence": pipeline_outcome.get(
                        "driver_evidence"
                    ),
                    "live_pipeline_events": [
                        event.to_dict()
                        for event in (pipeline_outcome.get("events") or ())
                    ],
                    "scene": {
                        "scenario_id": scenario.scenario_id,
                        "start_node": scenario.start_node,
                        "runtime_scene_id": runtime_scene_id,
                        "initial_state": result.get("initial_state"),
                    },
                }
                _write_json(output / "episode.json", blocked_episode)
                result["episode"] = {
                    "episode_id": blocked_episode["episode_id"],
                    "path": str(output / "episode.json"),
                }
                _write_json(output / "result.json", result)
                return 3
            pipeline = pipeline_outcome["pipeline"]
            requirement_result = pipeline_outcome["requirement"]
            composition = pipeline_outcome["composition"]
            validation = pipeline_outcome["validation"]
            result["status"] = pipeline.status
            result["parking_completed"] = bool(pipeline.parking_completed)
            result["requirement"] = (
                None
                if requirement_result is None
                else requirement_result.to_metadata()
            )
            result["validation"] = (
                None if validation is None else validation.to_dict()
            )
            result["graph"] = (
                None
                if composition is None or composition.graph is None
                else composition.graph.to_dict()
            )
            result["execution_plan"] = None
            result["final"] = {
                "final_verification": pipeline.final_verification,
                "completion_gate": pipeline.completion_gate,
            }
            result["kernel_authorizations"] = run["kernel_records"]
            result["runtime_observations"] = {
                "baseline": run.get("runtime_observation_baseline"),
                "after_approach": run.get(
                    "runtime_observation_after_approach"
                ),
            }
            result["post_approach_obstacle"] = run.get(
                "post_approach_obstacle"
            )
            result["dynamic_obstacles"] = run.get("dynamic_obstacles")
            result["refinement"] = {
                key: run["refinement"].get(key)
                for key in ("status", "decision")
                if isinstance(run.get("refinement"), dict)
            }
            result["state"] = state
            result["stage_revisions"] = run_state["revisions"]
            if composition is not None:
                _write_json(
                    dirs["graph"] / "validation.json",
                    None if validation is None else validation.to_dict(),
                )
                _write_json(
                    dirs["graph"] / "graph.json",
                    None
                    if composition.graph is None
                    else composition.graph.to_dict(),
                )
                _write_json(
                    dirs["graph"] / "composition.json",
                    composition.to_metadata(),
                )
            episode_payload = {
                "schema": "vln.skill.graph_episode.v1",
                "episode_id": "sgp-live-"
                + hashlib.sha256(
                    (
                        f"{pipeline.digest}|{pipeline.task_id}|"
                        f"{pipeline.status}|{pipeline.parking_completed}"
                    ).encode("utf-8")
                ).hexdigest()[:24],
                "task_id": pipeline.task_id,
                "scene_id": (
                    None if pipeline.scene is None else pipeline.scene.scene_id
                ),
                "session_id": args.session_id,
                "created_at": _utc_now(),
                "graph_id": (
                    None
                    if composition is None or composition.graph is None
                    else composition.graph.graph_id
                ),
                "graph_sha256": (
                    None
                    if composition is None or composition.graph is None
                    else composition.graph.fingerprint()
                ),
                "graph": (
                    None
                    if composition is None or composition.graph is None
                    else composition.graph.to_dict()
                ),
                "composition_status": (
                    None if composition is None else composition.status
                ),
                "validation": (
                    None if validation is None else validation.to_dict()
                ),
                "target_identity": dict(pipeline.identity),
                "plan_digest": pipeline.digest,
                "live_pipeline": pipeline.to_metadata(),
                "live_pipeline_driver_evidence": pipeline_outcome.get(
                    "driver_evidence"
                ),
                "live_pipeline_events": [
                    event.to_dict() for event in pipeline.events
                ],
                "requirement_execution": (
                    None
                    if requirement_result is None
                    else requirement_result.to_metadata()
                ),
                "task_outcome": (
                    "SUCCESS" if pipeline.parking_completed else "UNKNOWN"
                ),
                "parking_completed": bool(pipeline.parking_completed),
                "kernel_request_ids": [
                    record["request_id"] for record in run["kernel_records"]
                ],
                "runtime_observation_policy": args.runtime_observation,
                "runtime_observations": result["runtime_observations"],
                "mid_segment_obstacles": list(
                    run.get("mid_segment_obstacles") or ()
                ),
                "post_approach_obstacle": run.get("post_approach_obstacle"),
                "dynamic_obstacles": run.get("dynamic_obstacles"),
                "final_verification": pipeline.final_verification,
                "completion_gate": pipeline.completion_gate,
                "scene": {
                    "scenario_id": scenario.scenario_id,
                    "start_node": scenario.start_node,
                    "runtime_scene_id": runtime_scene_id,
                    "initial_state": result.get("initial_state"),
                },
            }
            _write_json(output / "episode.json", episode_payload)
            result["episode"] = {
                "episode_id": episode_payload["episode_id"],
                "path": str(output / "episode.json"),
                "graph_id": episode_payload["graph_id"],
                "graph_sha256": episode_payload["graph_sha256"],
            }
            _write_json(output / "result.json", result)
            return 0 if result["parking_completed"] else 3

        if requirement_mode:
            profile = resolve_target_profile(
                scenario.target_bay, scenario.target_slot_node
            )
            if profile is None:
                result["status"] = "REQUIREMENT_PROFILE_MISSING"
                result["error"] = (
                    "no measured production target profile for "
                    f"{scenario.target_bay}/{scenario.target_slot_node}"
                )
                _write_json(output / "result.json", result)
                return 3
            requirement_outcome = _run_requirement_production_path(
                planner_adapter_result=planner_adapter_result,
                profile=profile,
                target=measured_target,
                start=live_ego,
                cells=live_capture.grid,
                obstacle_points=tuple(live._load_obstacles(live.GEOMETRY_PROBE)),
                executors=executors,
                session_context=session_context,
                registry=registry,
                link=link,
                output=output,
                dirs=dirs,
                scenario=scenario,
                instruction=instruction,
                args=args,
                run=run,
                state=state,
                run_state=run_state,
            )
            requirement_plan_record = requirement_outcome.get("plan")
            if requirement_plan_record is not None:
                result["requirement_plan"] = requirement_plan_record
            if requirement_outcome.get("failed"):
                result["status"] = requirement_outcome["status"]
                result["error"] = requirement_outcome.get("error")
                if requirement_outcome.get("requirement") is not None:
                    result["requirement"] = requirement_outcome["requirement"]
                _write_json(output / "result.json", result)
                return 3
            requirement_result = requirement_outcome["requirement"]
            composition = requirement_outcome["composition"]
            validation = requirement_outcome["validation"]
            run_result = requirement_outcome["run_state"]
            report_payloads = requirement_report_payloads(
                composition, validation
            )
            result["requirement"] = requirement_result.to_metadata()
            result["validation"] = report_payloads["validation"]
            result["graph"] = report_payloads["graph"]
            result["execution_plan"] = None
            session_context["composition"] = composition
            _write_json(
                dirs["graph"] / "validation.json",
                report_payloads["validation"],
            )
            _write_json(
                dirs["graph"] / "graph.json", report_payloads["graph"]
            )
            _write_json(
                dirs["graph"] / "composition.json",
                report_payloads["composition"],
            )

            # Assemble the same production record the legacy graph path writes,
            # then leave through the shared finally (session close + cleanup +
            # result.json). The legacy compose_planner_graph path is not used.
            result["run_state"] = run_result.to_dict()
            result["status"] = (
                "PASS"
                if run_result.parking_completed
                else run_result.status
            )
            result["parking_completed"] = bool(run_result.parking_completed)
            result["task_outcome"] = run_result.task_outcome
            result["kernel_authorizations"] = run["kernel_records"]
            result["graph_updates"] = list(run["graph_updates"])
            result["runtime_observations"] = {
                "baseline": run.get("runtime_observation_baseline"),
                "after_approach": run.get(
                    "runtime_observation_after_approach"
                ),
            }
            result["mid_obstacle"] = {
                "trigger": run.get("mid_obstacle_trigger"),
                "actors": list(run.get("mid_segment_obstacles") or ()),
            }
            result["post_approach_obstacle"] = run.get(
                "post_approach_obstacle"
            )
            result["dynamic_obstacles"] = run.get("dynamic_obstacles")
            result["final"] = run.get("final")
            result["refinement"] = {
                key: run["refinement"].get(key)
                for key in ("status", "decision")
                if isinstance(run.get("refinement"), dict)
            }
            result["state"] = state
            result["stage_revisions"] = run_state["revisions"]
            report_graph = (
                None if composition is None else composition.graph
            )
            report_fingerprint = (
                None if report_graph is None else report_graph.fingerprint()
            )
            episode_payload = {
                "schema": "vln.skill.graph_episode.v1",
                "episode_id": "sgp-"
                + hashlib.sha256(
                    (
                        f"{report_fingerprint}|"
                        f"{None if validation is None else validation.graph_id}|"
                        f"{run_result.task_outcome}|"
                        f"{result['parking_completed']}"
                    ).encode("utf-8")
                ).hexdigest()[:24],
                "task_id": (
                    None if report_graph is None else report_graph.task_id
                ),
                "scene_id": (
                    None if report_graph is None else report_graph.scene_id
                ),
                "session_id": args.session_id,
                "created_at": _utc_now(),
                "graph_id": (
                    None if report_graph is None else report_graph.graph_id
                ),
                "graph_sha256": report_fingerprint,
                "graph": (
                    None if report_graph is None else report_graph.to_dict()
                ),
                "composition_status": (
                    None if composition is None else composition.status
                ),
                "validation": (
                    None if validation is None else validation.to_dict()
                ),
                "requirement_execution": requirement_result.to_metadata(),
                "graph_run_state": run_result.to_dict(),
                "task_outcome": run_result.task_outcome,
                "parking_completed": bool(result["parking_completed"]),
                "kernel_request_ids": [
                    record["request_id"]
                    for record in run["kernel_records"]
                ],
                "runtime_observation_policy": args.runtime_observation,
                "runtime_observations": result["runtime_observations"],
                "mid_segment_obstacles": list(
                    run.get("mid_segment_obstacles") or ()
                ),
                "mid_obstacle_trigger": run.get("mid_obstacle_trigger"),
                "post_approach_obstacle": run.get(
                    "post_approach_obstacle"
                ),
                "dynamic_obstacles": run.get("dynamic_obstacles"),
                "final_verification": (run.get("final") or {}).get(
                    "verifier"
                ),
                "completion_gate": (run.get("final") or {}).get("gate"),
                "scene": {
                    "scenario_id": scenario.scenario_id,
                    "start_node": scenario.start_node,
                    "initial_state": result.get("initial_state"),
                },
            }
            _write_json(output / "episode.json", episode_payload)
            result["episode"] = {
                "episode_id": episode_payload["episode_id"],
                "path": str(output / "episode.json"),
                "graph_id": episode_payload["graph_id"],
                "graph_sha256": episode_payload["graph_sha256"],
            }
            return 0 if result["parking_completed"] else 3

        from vln.skills.execution import ExistingExecutionPlanAdapter

        plan = ExistingExecutionPlanAdapter().build(
            composition.graph,
            validation,
            registry,
            session_id=args.session_id,
            expected_context_revision=link.context_revision,
        )
        result["execution_plan"] = plan.to_dict()
        _write_json(dirs["graph"] / "execution_plan.json", plan.to_dict())

        context_binding = None
        if planner_adapter_result is not None:
            selected_joint = (
                planner_adapter_result.plan.selected
                if planner_adapter_result.plan is not None
                else None
            )
            scene_context_planner = {
                **scene_context_from_evidence["scene"],
                "scene_id": composition.graph.scene_id,
                "scenario": scenario,
                # The exact candidate the graph was composed from. The graph
                # binds it; the runtime may not re-rank another endpoint.
                **(
                    {}
                    if selected_joint is None
                    else {"joint_candidate": selected_joint.to_metadata()}
                ),
                # The live reobserve sink consumes a request descriptor; the
                # executor ignores the payload and re-captures the target.
                "reobserve_request": {
                    "scene_id": composition.graph.scene_id,
                    "target_bay_id": scenario.target_bay,
                    "target_slot_node_id": scenario.target_slot_node,
                    "reason": "reobserve requested by the graph",
                },
            }
            context_binding = build_production_graph_context(
                composition.graph,
                registry,
                task_id=composition.graph.task_id,
                instruction=instruction,
                session_context=session_context,
                scene_context=scene_context_planner,
                vehicle=vehicle_snapshot,
                vehicle_source="SESSION_EGO_SNAPSHOT",
                expected_task_id=composition.graph.task_id,
                expected_scene_id=composition.graph.scene_id,
            )
            result["production_context"] = context_binding.to_dict()
            _write_json(
                dirs["graph"] / "production_context.json",
                context_binding.to_dict(),
            )
            if not context_binding.ready:
                result["status"] = "CONTEXT_BINDING_NOT_READY"
                result["error"] = "; ".join(
                    tuple(context_binding.missing)
                    + tuple(context_binding.invalid)
                )
                _write_json(output / "result.json", result)
                return 3
            context = context_binding.context
        else:
            context = {
                "run": {"session_context": session_context},
                "task": {"task_id": TASK_ID, "instruction": instruction},
                # Derived scene targets first, then the live scenario record so
                # a stage that needs the scenario still finds it.
                "scene": {
                    **scene_context_from_evidence["scene"],
                    "scenario": scenario,
                    # A pre-session joint plan (for example the
                    # --joint-corridor-capture path) is the same hand-off: the
                    # graph binds it, so the raw runner context must carry it.
                    **(
                        {}
                        if planning_evidence.joint is None
                        or not planning_evidence.joint.feasible
                        else {
                            "joint_candidate": (
                                planning_evidence.joint.to_dict()
                            )
                        }
                    ),
                },
                "vehicle": {"stopped": True, "collision_count": 0},
            }
        prior = None
        if args.resume:
            prior = GraphRunState.read(args.resume)
            result["resume_from"] = str(Path(args.resume).resolve())

        def _graph_updater(current_graph, current_state, current_context, request):
            """Runtime REPLAN -> dynamic occupancy -> validated graph update."""

            nonlocal composition, validation
            dynamic = request.get("dynamic_obstacles")
            if (
                request.get("kind") == "runtime_observation_replan"
                and (
                    not isinstance(dynamic, dict)
                    or dynamic.get("status") != "DERIVED"
                )
            ):
                reason = (
                    "dynamic_occupancy_evidence_missing"
                    if not isinstance(dynamic, dict)
                    else f"dynamic_occupancy_not_usable:{dynamic.get('status')}"
                )
                record = {
                    "schema": "vln.skills.runtime_replan.v1",
                    "status": "REJECTED",
                    "accepted": False,
                    "reasons": [reason],
                    "dynamic_obstacles": dynamic,
                }
                run["graph_updates"].append(record)
                _write_json(
                    dirs["graph"]
                    / f"graph_update_{len(run['graph_updates']):02d}.json",
                    record,
                )
                return GraphUpdateApplication(
                    accepted=False,
                    reasons=(reason,),
                    metadata=record,
                )
            outcome = replan_after_runtime_observation(
                old_graph=current_graph,
                old_state=current_state,
                registry=registry,
                context=current_context,
                request=request,
                task=task_spec,
                constraints=TaskConstraints(require_refinement=True),
                expected_identity=TargetIdentity(
                    task_spec.target_id, task_spec.slot_node_id
                ),
                session_id=args.session_id,
                context_revision=link.context_revision,
            )
            record = outcome.to_metadata()
            record["dynamic_obstacles"] = (
                None
                if not isinstance(dynamic, dict)
                else {
                    "status": dynamic.get("status"),
                    "checkpoint_id": dynamic.get("checkpoint_id"),
                    "capture_run_id": dynamic.get("capture_run_id"),
                    "capture_frame": dynamic.get("capture_frame"),
                    "point_count": dynamic.get("point_count"),
                    "new_occupied_cells": dynamic.get("new_occupied_cells"),
                    "excluded_ego_cells": dynamic.get("excluded_ego_cells"),
                    "grid_geometry": dynamic.get("grid_geometry"),
                    "baseline_grid_digest": dynamic.get("baseline_grid_digest"),
                    "runtime_grid_digest": dynamic.get("runtime_grid_digest"),
                    "applied": bool(outcome.accepted),
                }
            )
            run["graph_updates"].append(record)
            _write_json(
                dirs["graph"]
                / f"graph_update_{len(run['graph_updates']):02d}.json",
                record,
            )
            if outcome.accepted and outcome.composition is not None:
                composition = outcome.composition
                validation = outcome.validation
                session_context["composition"] = composition
                session_context["scene_graph"] = SceneGraphResult(
                    bundle=outcome.bundle, composition=outcome.composition
                )
                session_context["dynamic_obstacles"] = {
                    **_accumulate_dynamic_evidence(
                        session_context.get("dynamic_obstacles"), dynamic
                    ),
                    "applied": True,
                }
                # A new obstacle set invalidates the merged probe written for
                # the previous replan.
                session_context["runtime_geometry_probe"] = None
                _write_json(
                    dirs["graph"] / "dynamic_obstacles.json",
                    session_context["dynamic_obstacles"],
                )
                result["dynamic_obstacles"] = session_context[
                    "dynamic_obstacles"
                ]
                run["dynamic_obstacles"] = session_context[
                    "dynamic_obstacles"
                ]
                accepted_checkpoint = (request.get("checkpoint") or {}).get(
                    "checkpoint_id"
                )
                if accepted_checkpoint:
                    session_context["runtime_baseline_checkpoint_id"] = (
                        accepted_checkpoint
                    )
                result["graph"] = composition.graph.to_dict()
                result["validation"] = validation.to_dict()
                _write_json(dirs["graph"] / "graph.json", composition.graph.to_dict())
                _write_json(dirs["graph"] / "validation.json", validation.to_dict())
                _write_json(
                    dirs["graph"] / "scene_targets_runtime.json",
                    outcome.bundle.to_metadata(),
                )
            return outcome.application

        runner = GraphSessionRunner(
            registry,
            link=link,
            state_path=output / "graph" / "graph_run_state.json",
            updater=_graph_updater,
        )
        if planner_adapter_result is not None:
            submission = submit_to_runtime(
                planner_graph_result,
                runner,
                context_binding=context_binding,
                prior_state=prior,
            )
            result["runtime_submission"] = submission.to_dict()
            if not submission.accepted or submission.run_state is None:
                result["status"] = "RUNTIME_NOT_ACCEPTED"
                result["error"] = "; ".join(submission.reasons)
                _write_json(output / "result.json", result)
                return 3
            run_result = submission.run_state
        else:
            run_result = runner.run(
                composition.graph, validation, context, prior_state=prior
            )
        result["run_state"] = run_result.to_dict()
        result["status"] = (
            "PASS"
            if run_result.parking_completed
            else run_result.status
        )
        result["parking_completed"] = bool(run_result.parking_completed)
        result["task_outcome"] = run_result.task_outcome
        result["kernel_authorizations"] = run["kernel_records"]
        result["graph_updates"] = list(run["graph_updates"])
        result["runtime_observations"] = {
            "baseline": run.get("runtime_observation_baseline"),
            "after_approach": run.get("runtime_observation_after_approach"),
        }
        result["mid_obstacle"] = {
            "trigger": run.get("mid_obstacle_trigger"),
            "actors": list(run.get("mid_segment_obstacles") or ()),
        }
        result["post_approach_obstacle"] = run.get("post_approach_obstacle")
        result["dynamic_obstacles"] = run.get("dynamic_obstacles")
        result["final"] = run.get("final")
        result["refinement"] = {
            key: run["refinement"].get(key)
            for key in ("status", "decision")
            if isinstance(run.get("refinement"), dict)
        }
        result["state"] = state
        result["stage_revisions"] = run_state["revisions"]

        episode = SkillGraphEpisode.from_artifacts(
            composition, validation, session_id=args.session_id
        )
        episode_payload = episode.to_dict()
        episode_payload["graph_run_state"] = run_result.to_dict()
        episode_payload["task_outcome"] = run_result.task_outcome
        episode_payload["parking_completed"] = bool(run_result.parking_completed)
        episode_payload["kernel_request_ids"] = [
            record["request_id"] for record in run["kernel_records"]
        ]
        episode_payload["runtime_observation_policy"] = args.runtime_observation
        episode_payload["dynamic_replan_eligible"] = (
            args.runtime_observation == "enforce"
        )
        episode_payload["runtime_observations"] = {
            "baseline": run.get("runtime_observation_baseline"),
            "after_approach": run.get("runtime_observation_after_approach"),
        }
        episode_payload["mid_segment_obstacles"] = list(
            run.get("mid_segment_obstacles") or ()
        )
        episode_payload["mid_obstacle_trigger"] = run.get("mid_obstacle_trigger")
        episode_payload["post_approach_obstacle"] = run.get("post_approach_obstacle")
        episode_payload["dynamic_obstacles"] = run.get("dynamic_obstacles")
        episode_payload["graph_updates"] = list(run["graph_updates"])
        episode_payload["final_graph"] = {
            "graph_id": composition.graph.graph_id,
            "graph_sha256": composition.graph.fingerprint(),
            "validation_execution_ready": bool(validation.execution_ready),
        }
        episode_payload["scene"] = {
            "scenario_id": scenario.scenario_id,
            "start_node": scenario.start_node,
            "initial_state": result.get("initial_state"),
        }
        episode_payload["final_verification"] = (run.get("final") or {}).get("verifier")
        episode_payload["completion_gate"] = (run.get("final") or {}).get("gate")
        _write_json(output / "episode.json", episode_payload)
        result["episode"] = {
            "episode_id": episode.episode_id,
            "path": str(output / "episode.json"),
            "graph_id": composition.graph.graph_id,
            "graph_sha256": composition.graph.fingerprint(),
        }
    except Exception as error:  # noqa: BLE001 - the run must always be recorded
        result["error"] = f"{type(error).__name__}: {error}"
        result["traceback"] = traceback.format_exc()
        result["post_approach_obstacle"] = run.get("post_approach_obstacle")
        result["dynamic_obstacles"] = run.get("dynamic_obstacles")
        if result["status"] == "NOT_RUN":
            result["status"] = "FAIL"
    finally:
        result["finished_utc"] = _utc_now()
        if host_client is not None:
            try:
                reason = determine_session_close_reason(result, state, run_state)
                closure = close_kernel_session(
                    host_client,
                    session01._session_control,
                    args.session_id,
                    TASK_ID,
                    reason,
                    run_state,
                )
                result["session"]["closure"] = closure
                result["session_close_reason"] = reason
            except Exception as error:  # noqa: BLE001
                result["session"]["closure_error"] = f"{type(error).__name__}: {error}"
            try:
                host_client.close()
            except Exception:
                pass
        if bridge is not None:
            try:
                bridge.close()
            except Exception:
                pass
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value
        if bridge_state is not None:
            try:
                live.bridge_runner._stop_planner_bridge(bridge_state)
            except Exception:
                pass
        if session is not None:
            try:
                cleanup = cleanup_session(session.world, session.actors, session.original)
                result["cleanup"] = {
                    "destroy_errors": cleanup["destroy_errors"],
                    "leftover_vln_actors": cleanup["leftover_vln_actors"],
                }
            except Exception as error:  # noqa: BLE001
                result["cleanup_error"] = f"{type(error).__name__}: {error}"
        # Mirror the existing cleanup outcome next to the injected actor so the
        # post-approach record itself proves the actor did not leak.
        if isinstance(result.get("post_approach_obstacle"), dict):
            if "cleanup" in result:
                result["post_approach_obstacle"]["cleanup"] = result["cleanup"]
            if "cleanup_error" in result:
                result["post_approach_obstacle"]["cleanup_error"] = result[
                    "cleanup_error"
                ]
        _write_json(output / "result.json", result)

    print(
        json.dumps(
            {
                "status": result["status"],
                "parking_completed": result["parking_completed"],
                "task_outcome": result.get("task_outcome"),
                "session_id": args.session_id,
                "graph_id": (composition.graph.graph_id)
                if (composition is not None and composition.graph is not None)
                else None,
                "output_dir": str(output),
                "error": result.get("error"),
            },
            indent=2,
        )
    )
    return 0 if result.get("parking_completed") else 3


# ----------------------------------------------------------------------
# Stage executors
# ----------------------------------------------------------------------


def _capture_failure_record(scene_id: str, checkpoint_id: str, timestamp: str, error: str) -> dict:
    return {
        "schema": "vln.skills.runtime_observation_checkpoint.v1",
        "scene_id": scene_id,
        "checkpoint_id": checkpoint_id,
        "captured_at_utc": timestamp,
        "capture_error": error,
        "decision": {
            "action": "SAFE_STOP",
            "reasons": [f"capture_failed:{error}"],
            "before": {},
            "after": {},
            "observation": {},
        },
        "runtime_facts": {},
        "runtime_observation": None,
    }


def _runtime_baseline_failure(checkpoint, record, args):
    """Fail-closed checks for the baseline observation; returns a reason or None."""

    if checkpoint is None or checkpoint.runtime_bundle is None:
        return "runtime baseline capture unavailable"
    bundle = checkpoint.runtime_bundle
    observation = record.get("runtime_observation") or {}
    if (
        dict(bundle.facts.facts or {}).get("target_identity_conflict")
        == "UNSATISFIED"
        or observation.get("conflict")
    ):
        return "runtime baseline target identity conflict"
    if bundle.slot is None:
        return "runtime baseline has no bound target"
    capture_error = checkpoint.capture_error or record.get("capture_error")
    if capture_error:
        if args.runtime_observation == "enforce":
            return f"runtime baseline capture failed: {capture_error}"
        return None
    if (
        args.runtime_observation == "enforce"
        and bundle.slot.occupancy_status == SLOT_OCCUPANCY_OCCUPIED
    ):
        return "runtime baseline target slot occupied"
    return None


DYNAMIC_OBSTACLE_SCHEMA = "vln.skills.dynamic_obstacles.v1"
_DYNAMIC_OBSTACLE_POINT_CAP = 4000


def _grid_geometry_tuple(grid) -> tuple[float, float, float, int, int]:
    return (
        round(float(grid.origin_x), 6),
        round(float(grid.origin_y), 6),
        round(float(grid.step_m), 6),
        int(grid.nx),
        int(grid.ny),
    )


def _grid_sha256(grid) -> str:
    return hashlib.sha256("".join(grid.statuses).encode("utf-8")).hexdigest()


def _dynamic_obstacles_from_grids(
    *,
    baseline_grid,
    runtime_grid,
    ego_pose: tuple[float, float, float],
    ego_footprint: Footprint = PARKING_FOOTPRINT,
    ego_margin_m: float = 0.2,
    checkpoint_id: str,
    capture_run_id=None,
    capture_frame=None,
) -> dict:
    """Turn newly OCCUPIED runtime cells into world-space obstacle points.

    Only a runtime ``KNOWN`` cell that was not ``KNOWN`` in the accepted
    baseline becomes an obstacle. ``KNOWN -> CLEAR`` never removes an obstacle
    (old FREE evidence may not overwrite new OCCUPIED evidence), and a runtime
    ``UNKNOWN`` cell is never treated as FREE. Cells under the ego's own stopped
    footprint are excluded so the vehicle does not plan around itself.
    """

    base = {
        "schema": DYNAMIC_OBSTACLE_SCHEMA,
        "source": "runtime_occupancy_delta",
        "checkpoint_id": checkpoint_id,
        "capture_run_id": capture_run_id,
        "capture_frame": capture_frame,
        "ego_pose": [round(float(value), 4) for value in ego_pose],
        "ego_margin_m": round(float(ego_margin_m), 3),
        "applied": False,
        "points": [],
        "point_count": 0,
        "new_occupied_cells": 0,
        "excluded_ego_cells": 0,
        "grid_geometry": None,
        "baseline_grid_digest": None,
        "runtime_grid_digest": None,
        "quality": {},
    }
    if baseline_grid is None or runtime_grid is None:
        return {**base, "status": "GRID_UNAVAILABLE"}
    if _grid_geometry_tuple(baseline_grid) != _grid_geometry_tuple(runtime_grid):
        return {
            **base,
            "status": "GRID_GEOMETRY_MISMATCH",
            "grid_geometry": list(_grid_geometry_tuple(runtime_grid)),
            "baseline_grid_digest": _grid_sha256(baseline_grid),
            "runtime_grid_digest": _grid_sha256(runtime_grid),
        }

    inflated = Footprint(
        half_length=ego_footprint.half_length + float(ego_margin_m),
        half_width=ego_footprint.half_width + float(ego_margin_m),
        front_margin=ego_footprint.front_margin,
    )
    points: list[tuple[float, float]] = []
    seen: set[tuple[float, float]] = set()
    new_occupied = 0
    excluded_ego = 0
    runtime_unknown = 0
    runtime_known = 0
    baseline_known = 0
    half_step = 0.5 * float(runtime_grid.step_m)
    for iy in range(runtime_grid.ny):
        for ix in range(runtime_grid.nx):
            index = runtime_grid.index(ix, iy)
            before = baseline_grid.statuses[index]
            after = runtime_grid.statuses[index]
            if before == STATUS_KNOWN:
                baseline_known += 1
            if after == STATUS_UNKNOWN:
                runtime_unknown += 1
            elif after == STATUS_KNOWN:
                runtime_known += 1
            if after != STATUS_KNOWN or before == STATUS_KNOWN:
                continue
            new_occupied += 1
            center_x, center_y = runtime_grid.center(ix, iy)
            corners = (
                (center_x - half_step, center_y - half_step),
                (center_x + half_step, center_y - half_step),
                (center_x + half_step, center_y + half_step),
                (center_x - half_step, center_y + half_step),
            )
            if any(
                inflated.contains(
                    ego_pose[0], ego_pose[1], ego_pose[2], px, py
                )
                for px, py in ((center_x, center_y), *corners)
            ):
                excluded_ego += 1
                continue
            for px, py in corners:
                rounded = (round(px, 3), round(py, 3))
                if rounded in seen:
                    continue
                seen.add(rounded)
                points.append(rounded)

    quality = {
        "runtime_unknown_cells": runtime_unknown,
        "runtime_known_cells": runtime_known,
        "baseline_known_cells": baseline_known,
    }
    if len(points) > _DYNAMIC_OBSTACLE_POINT_CAP:
        return {
            **base,
            "status": "DYNAMIC_OBSTACLE_POINT_OVERFLOW",
            "new_occupied_cells": new_occupied,
            "excluded_ego_cells": excluded_ego,
            "grid_geometry": list(_grid_geometry_tuple(runtime_grid)),
            "baseline_grid_digest": _grid_sha256(baseline_grid),
            "runtime_grid_digest": _grid_sha256(runtime_grid),
            "quality": quality,
        }
    return {
        **base,
        "status": "DERIVED" if points else "NO_NEW_OCCUPIED_CELLS",
        "points": [[px, py] for px, py in points],
        "point_count": len(points),
        "new_occupied_cells": new_occupied,
        "excluded_ego_cells": excluded_ego,
        "grid_geometry": list(_grid_geometry_tuple(runtime_grid)),
        "baseline_grid_digest": _grid_sha256(baseline_grid),
        "runtime_grid_digest": _grid_sha256(runtime_grid),
        "quality": quality,
    }


def _accumulate_dynamic_evidence(previous, current: dict) -> dict:
    """Keep earlier dynamic points when a later replan adds new ones."""

    if not isinstance(previous, dict) or not previous.get("points"):
        return {
            **current,
            "accumulated_point_count": len(current.get("points") or []),
        }
    points: list[list[float]] = []
    seen: set[tuple[float, float]] = set()
    for point in [*(previous.get("points") or ()), *(current.get("points") or ())]:
        rounded = (round(float(point[0]), 3), round(float(point[1]), 3))
        if rounded in seen:
            continue
        seen.add(rounded)
        points.append([rounded[0], rounded[1]])
    return {
        **current,
        "points": points,
        "point_count": len(points),
        "accumulated_point_count": len(points),
        "accumulated_from_checkpoint": previous.get("checkpoint_id"),
    }


def _merged_geometry_probe_payload(
    static_payload: dict,
    dynamic_points,
    dynamic_evidence: dict | None = None,
) -> dict:
    """Copy the static geometry probe and append the dynamic obstacle points."""

    if not isinstance(static_payload, dict):
        raise TypeError("static geometry probe payload must be a dict")
    static_points = [
        (float(point[0]), float(point[1]))
        for point in (static_payload.get("obstacle_points") or ())
    ]
    merged: list[tuple[float, float]] = []
    seen: set[tuple[float, float]] = set()
    for point in [*static_points, *dynamic_points]:
        rounded = (round(float(point[0]), 3), round(float(point[1]), 3))
        if rounded in seen:
            continue
        seen.add(rounded)
        merged.append(rounded)
    payload = dict(static_payload)
    payload["obstacle_points"] = [[px, py] for px, py in merged]
    payload["dynamic_obstacles"] = {
        "schema": DYNAMIC_OBSTACLE_SCHEMA,
        "status": None if dynamic_evidence is None else dynamic_evidence.get("status"),
        "checkpoint_id": (
            None if dynamic_evidence is None else dynamic_evidence.get("checkpoint_id")
        ),
        "capture_run_id": (
            None if dynamic_evidence is None else dynamic_evidence.get("capture_run_id")
        ),
        "point_count": len(dynamic_points),
        "baseline_grid_digest": (
            None
            if dynamic_evidence is None
            else dynamic_evidence.get("baseline_grid_digest")
        ),
        "runtime_grid_digest": (
            None
            if dynamic_evidence is None
            else dynamic_evidence.get("runtime_grid_digest")
        ),
    }
    return payload


def _require_target_descriptor(target, *, context: str):
    descriptor = resolve_target_descriptor(
        str(getattr(target, "bay_id", ""))
    )
    if descriptor is None:
        raise RuntimeError(
            "target_descriptor_unavailable:"
            f"{context}:{getattr(target, 'bay_id', None)!r}"
        )
    if str(getattr(target, "bay_id", "")) != descriptor.bay_id:
        raise RuntimeError(
            "target_descriptor_identity_mismatch:"
            f"{context}:{getattr(target, 'bay_id', None)!r}"
        )
    return descriptor


def _measured_target_evidence(
    target,
    *,
    descriptor,
    obstacle_count: int,
    unknown_cell_count: int = 0,
    occupancy_grid_available: bool,
    source: str,
):
    """Build evidence from the resolved descriptor; never default a flag.

    ``MeasuredTargetEvidence`` defaults to "boundary verified / production
    ready". That default is safe only for offline callers that pass measured
    geometry explicitly; the runtime checkpoint must copy the descriptor's
    real boundary/planning state or the graph could promote east11.
    """

    if descriptor is None:
        raise RuntimeError("target_descriptor_unavailable:evidence")
    if str(getattr(target, "bay_id", "")) != descriptor.bay_id:
        raise RuntimeError("target_descriptor_identity_mismatch:evidence")
    return MeasuredTargetEvidence(
        target=target,
        obstacle_count=int(obstacle_count),
        unknown_cell_count=int(unknown_cell_count),
        occupancy_grid_available=bool(occupancy_grid_available),
        boundary_unverified=not descriptor.boundary_verified,
        geometry_production_ready=descriptor.geometry_production_ready,
        boundary_semantics=tuple(getattr(descriptor, "boundary_semantics", ()) or ()),
        source=source,
    )


def _approach_route_points(target, scenario):
    """Measured graph route to the target's Approach node, or ``None``.

    The route is scene data (the same graph the executor drives); it is used
    only to audit endpoint reachability. A missing route leaves the endpoint
    planner in its route-free hard-gate mode instead of inventing a path.
    """

    node_id = getattr(target, "approach_node_id", None)
    start_node = getattr(scenario, "start_node", None)
    if not node_id or not start_node:
        return None
    try:
        from vln.carla.underground_carpark_parking import (
            underground_carpark_parking_graph,
        )

        graph = underground_carpark_parking_graph()
        path, _status = graph.astar(str(start_node), str(node_id))
        if path is None:
            return None
        points = tuple(graph.points(path))
    except (KeyError, TypeError, ValueError):
        return None
    return points if len(points) >= 2 else None


def _runtime_observation_record(ctx: dict, binding, args, *, checkpoint_id: str, role: str):
    """Capture the bound target region and record one runtime checkpoint.

    ``role="baseline"`` records the first real observation without a decision
    and without a replanned graph. ``role="decision"`` compares against the
    bundle carried by ``ctx["scene_graph"]`` at call time — the latest accepted
    runtime observation.

    Returns ``(metadata, checkpoint, evidence)``: the JSON record, the live
    checkpoint (with its derived bundle and real grid) and the evidence a graph
    update needs.
    """

    scenario = ctx["scenario"]
    scene_graph = ctx["scene_graph"]
    baseline_bundle = scene_graph.bundle
    scene_id = baseline_bundle.scene_id
    timestamp = _utc_now()
    run_id = f"{TASK_ID}-rt-{checkpoint_id}-{int(time.time() * 1000)}"
    target = resolve_measured_alignment_target(
        binding.bay_id, binding.slot_node_id, task_id=TASK_ID
    )
    if target is None:
        failure = _capture_failure_record(
            scene_id,
            checkpoint_id,
            timestamp,
            "measured_target_geometry_unavailable",
        )
        return failure, None, None
    try:
        descriptor = _require_target_descriptor(
            target, context=f"runtime_checkpoint:{checkpoint_id}"
        )
    except RuntimeError as error:
        failure = _capture_failure_record(
            scene_id,
            checkpoint_id,
            timestamp,
            str(error),
        )
        return failure, None, None
    ego = ctx["ego"]
    bbox = ego.bounding_box
    transform = ego.get_transform()
    bottom = transform.location.z + bbox.location.z - bbox.extent.z
    top = transform.location.z + bbox.location.z + bbox.extent.z
    spec = build_target_region_spec(
        target.bay_polygon,
        scene_id=scene_id,
        ground_top_m=bottom,
        body_bottom_m=bottom,
        body_top_m=top,
        footprint=target.footprint,
    )
    capture_error = None
    snapshot = None
    try:
        capture = capture_target_region(
            spec,
            ctx["session"].world,
            carla,
            run_id=run_id,
            timestamp_utc=timestamp,
            max_cells=int(args.runtime_observation_max_cells),
        )
        snapshot = snapshot_from_capture_result(
            capture, scene_id=scene_id, template=spec.grid_template()
        )
    except Exception as error:  # noqa: BLE001 - capture failure is evidence
        capture_error = f"{type(error).__name__}: {error}"
    if snapshot is None:
        # Fail closed: no observation means every target-region cell is UNKNOWN.
        snapshot = snapshot_from_cell_grid(
            spec.grid_template(),
            scene_id=scene_id,
            view=ObservationView(
                observation_id=run_id,
                source="capture_failed",
                timestamp_utc=timestamp,
                coverage_bounds_m=spec.bounds_m(),
                cell_count=0,
            ),
            source_run_id=run_id,
            captured_at_utc=timestamp,
        )
    evidence = RuntimeObservationEvidence(
        base=_measured_target_evidence(
            target,
            descriptor=descriptor,
            obstacle_count=1 if scenario.parked_obstacle_bay else 0,
            occupancy_grid_available=True,
            source=(
                "vln.carla.cap130102_graph_parking:"
                "runtime_observation_checkpoint"
            ),
        ),
        snapshot=snapshot,
        bound_bay_id=binding.bay_id,
        bound_slot_node_id=binding.slot_node_id,
    )
    checkpoint = run_runtime_observation_checkpoint(
        scene_id=scene_id,
        evidence=evidence,
        baseline_bundle=baseline_bundle,
        registry=ctx["registry"],
        task=ctx["task_spec"],
        constraints=TaskConstraints(require_refinement=True),
        checkpoint_id=checkpoint_id,
        captured_at_utc=timestamp,
        baseline_graph_fingerprint=(
            None
            if ctx["composition"].graph is None
            else ctx["composition"].graph.fingerprint()
        ),
        capture_error=capture_error,
        role=role,
    )
    metadata = checkpoint.to_metadata()
    metadata["capture_plan"] = spec.to_metadata()
    metadata["capture_run_id"] = run_id
    try:
        metadata["capture_frame"] = int(ctx["session"].world.get_snapshot().frame)
    except Exception:  # noqa: BLE001 - frame evidence is best-effort
        metadata["capture_frame"] = None
    metadata["baseline_checkpoint_id"] = (
        ctx.get("runtime_baseline_checkpoint_id") if role == "decision" else None
    )
    baseline_grid = occupancy_grid_of(baseline_bundle)
    metadata["baseline_grid"] = (
        None if baseline_grid is None else baseline_grid.to_metadata()
    )
    metadata["baseline_grid_digest"] = (
        None
        if baseline_grid is None
        else hashlib.sha256(
            "".join(baseline_grid.statuses).encode("utf-8")
        ).hexdigest()
    )
    return metadata, checkpoint, evidence


def _post_approach_injection_gating(
    state: dict,
    approach_result,
    ego_speed_mps,
) -> tuple[bool, str | None]:
    """Allow the post-approach injection only on a really stopped vehicle.

    The obstacle must appear after the Approach motion has finished; spawning
    it next to a still-moving vehicle (or without the stage's own completion
    evidence) is refused. ``ego_speed_mps`` is compared against the production
    ``PARKING_STOP_SPEED_MPS`` threshold, not a local one.
    """

    stage_ok = (
        ((state or {}).get("stage_results") or {}).get("APPROACH") or {}
    ).get("ok")
    if not stage_ok:
        return False, "approach_not_completed"
    if "APPROACH" not in list((state or {}).get("completed_stages") or []):
        return False, "approach_not_in_completed_stages"
    if not approach_result:
        return False, "approach_result_unavailable"
    if ego_speed_mps is None or not math.isfinite(float(ego_speed_mps)):
        return False, "vehicle_speed_unavailable"
    if float(ego_speed_mps) > PARKING_STOP_SPEED_MPS:
        return False, f"vehicle_not_stopped:{float(ego_speed_mps):.3f}"
    return True, None


#: Minimum Entry-clearance reduction the pre-run audit requires before it
#: accepts an obstacle as a real (not incidental) candidate influence.
_POST_APPROACH_MIN_IMPACT_M = 0.05


def _post_approach_outline(
    x: float,
    y: float,
    yaw_deg: float,
    half_length_m: float,
    half_width_m: float,
) -> tuple[tuple[float, float], ...]:
    yaw = math.radians(yaw_deg)
    cos, sin = math.cos(yaw), math.sin(yaw)
    return tuple(
        (
            x + lx * cos - ly * sin,
            y + lx * sin + ly * cos,
        )
        for lx, ly in (
            (half_length_m, half_width_m),
            (half_length_m, -half_width_m),
            (-half_length_m, -half_width_m),
            (-half_length_m, half_width_m),
        )
    )


def _convex_polygons_overlap(first, second) -> bool:
    """Separating-axis test; touching outlines count as overlap."""

    for polygon in (first, second):
        for index in range(len(polygon)):
            ax, ay = polygon[index]
            bx, by = polygon[(index + 1) % len(polygon)]
            nx, ny = -(by - ay), bx - ax
            first_projection = [nx * px + ny * py for px, py in first]
            second_projection = [nx * px + ny * py for px, py in second]
            if max(first_projection) < min(second_projection) - 1e-9:
                return False
            if max(second_projection) < min(first_projection) - 1e-9:
                return False
    return True


def _post_approach_position_problems(
    *,
    bay_id: str,
    slot_node_id: str,
    x: float,
    y: float,
    yaw_deg: float,
    half_length_m: float,
    half_width_m: float,
) -> list[str]:
    """Pre-run production-geometry audit of one configured obstacle pose.

    Uses only measured bay-03 geometry and the production approach/Entry
    planners. Returns human-readable problems; an empty list means the pose is
    inside the runtime observation region, outside the target footprint, keeps
    the only Entry route feasible, reduces at least one unexecuted candidate's
    Entry clearance by ``_POST_APPROACH_MIN_IMPACT_M``, and leaves a feasible
    approach/alignment/Entry candidate to continue with.
    """

    target = resolve_measured_alignment_target(
        bay_id, slot_node_id, task_id=TASK_ID
    )
    if target is None:
        return ["measured_target_geometry_unavailable"]
    outline = _post_approach_outline(
        x, y, yaw_deg, half_length_m, half_width_m
    )
    problems: list[str] = []

    spec = build_target_region_spec(
        target.bay_polygon,
        scene_id=f"{TASK_ID}-post-approach-audit",
        ground_top_m=0.0,
        body_bottom_m=0.1,
        body_top_m=1.6,
        footprint=target.footprint,
    )
    x_min, x_max, y_min, y_max = spec.bounds_m()
    if any(
        not (
            x_min - 1e-9 <= px <= x_max + 1e-9
            and y_min - 1e-9 <= py <= y_max + 1e-9
        )
        for px, py in outline
    ):
        problems.append("obstacle_outside_observation_region")

    footprint_corners = PARKING_FOOTPRINT.corners(
        PARKING_SLOT_XY[0], PARKING_SLOT_XY[1], PARKING_SLOT_HEADING_RAD
    )
    footprint_gap = footprint_clearance(
        PARKING_SLOT_XY[0],
        PARKING_SLOT_XY[1],
        PARKING_SLOT_HEADING_RAD,
        PARKING_FOOTPRINT,
        outline,
    )["min_clearance_m"]
    if (
        footprint_gap is None
        or footprint_gap <= 0.0
        or _convex_polygons_overlap(footprint_corners, outline)
    ):
        problems.append("obstacle_overlaps_target_footprint")

    static = live._load_obstacles(live.GEOMETRY_PROBE)
    actual_pose = (
        float(target.reference_xy[0]),
        float(target.reference_xy[1]),
        float(target.reference_heading_rad),
    )
    guard = float(EntryTolerances().obstacle_clearance_m)
    _, baseline_audit = build_bay03_entry_route(
        task_id=TASK_ID,
        actual_pose=actual_pose,
        obstacle_points=static,
    )
    _, entry_audit = build_bay03_entry_route(
        task_id=TASK_ID,
        actual_pose=actual_pose,
        obstacle_points=tuple(static) + outline,
    )
    baseline_clearance = baseline_audit.get("min_obstacle_clearance_m")
    entry_clearance = entry_audit.get("min_obstacle_clearance_m")
    if not entry_audit.get("ok") or entry_clearance is None:
        problems.append(
            "obstacle_blocks_the_only_entry_path:"
            f"{entry_clearance}:{','.join(entry_audit.get('reasons') or ())}"
        )
    elif float(entry_clearance) < guard:
        problems.append(
            f"obstacle_blocks_the_only_entry_path:{entry_clearance}<{guard}"
        )
    impact_m = (
        None
        if baseline_clearance is None or entry_clearance is None
        else float(baseline_clearance) - float(entry_clearance)
    )
    if impact_m is None or impact_m < _POST_APPROACH_MIN_IMPACT_M:
        problems.append("obstacle_does_not_affect_an_unexecuted_candidate")

    candidate_target = replace(
        target, obstacle_points=tuple(static) + outline
    )
    plan = plan_approach_endpoint(
        task_id=TASK_ID, target=candidate_target, max_alignment_rounds=4
    )
    feasible = [item for item in plan.evaluations if item.ok]
    if plan.status != ApproachPlanStatus.SELECTED or not feasible:
        problems.append(f"no_safe_follow_up_candidate:{plan.status}")
    return problems


def _compose_development_graph(
    planner_adapter_result,
    development_registry,
    task_spec,
    *,
    speed_mps: float,
):
    """Compose the offline development-planning graph (planned-only)."""

    return compose_planner_graph(
        planner_adapter_result,
        development_registry,
        task=task_spec,
        constraints=TaskConstraints(require_refinement=True),
        vehicle=VehicleSnapshot(
            stopped=True,
            speed_mps=float(speed_mps),
            collision_count=0,
        ),
        execution_profile="offline",
        session_available=False,
    )


def _compose_simulation_graph(
    planner_adapter_result,
    registry,
    task_spec,
    vehicle_snapshot,
):
    """Compose the live staged SkillGraph for an explicit simulation run."""

    return compose_planner_graph(
        planner_adapter_result,
        registry,
        task=task_spec,
        constraints=TaskConstraints(require_refinement=True),
        vehicle=vehicle_snapshot,
        execution_profile="simulation_development",
        session_available=True,
        extra_facts={"carla_session": "SATISFIED"},
    )


def _build_executors(
    ctx: dict,
    run: dict,
    state: dict,
    run_state: dict,
    dirs: dict,
    args,
    scenario,
    instruction: str,
) -> dict:
    session = ctx["session"]
    ego = ctx["ego"]
    host_client = ctx["host_client"]
    bridge = ctx["bridge"]
    link = ctx["link"]
    set_stage = ctx["set_stage"]

    def _finish_session_get() -> None:
        try:
            record = live._session_get(host_client, ctx["session_id"], f"{TASK_ID}-session-get")
            revision = record.get("context_revision")
            if isinstance(revision, int):
                link.context_revision = revision
        except Exception:
            pass

    def _record_kernel(payload: dict, node: str) -> None:
        records = _kernel_records(payload)
        for record in records:
            record["node_id"] = node
        run["kernel_records"].extend(records)

    def _runtime_geometry_probe_path() -> str:
        """Static probe plus the latest accepted dynamic occupancy points.

        The Alignment/Entry production stages already accept ``--geometry-probe``
        and treat every ``obstacle_points`` entry as a real planar obstacle; no
        second planner or map is introduced.
        """

        dynamic = ctx.get("dynamic_obstacles") or {}
        points = dynamic.get("points") or []
        if not points:
            return str(live.GEOMETRY_PROBE)
        cached = ctx.get("runtime_geometry_probe") or {}
        digest = hashlib.sha256(
            json.dumps(
                {
                    "checkpoint_id": dynamic.get("checkpoint_id"),
                    "runtime_grid_digest": dynamic.get("runtime_grid_digest"),
                    "points": points,
                },
                sort_keys=True,
            ).encode("utf-8")
        ).hexdigest()[:16]
        if cached.get("digest") == digest and Path(
            cached.get("path", "")
        ).is_file():
            return str(cached["path"])
        static_payload = json.loads(
            live.GEOMETRY_PROBE.read_text(encoding="utf-8")
        )
        merged = _merged_geometry_probe_payload(
            static_payload, points, dynamic
        )
        path = (
            dirs["target_verification"]
            / f"runtime_geometry_probe_{digest}.json"
        )
        session01._write_json(path, merged)
        ctx["runtime_geometry_probe"] = {"path": str(path), "digest": digest}
        return str(path)

    def task_understanding(inputs):
        set_stage("GOAL_UNDERSTANDING", status="running", request_id=f"{TASK_ID}-stage-task")
        task = live._run_task_understanding(
            session=session,
            ego=ego,
            host_client=host_client,
            session_id=ctx["session_id"],
            state=state,
            out_dir=dirs["goal_understanding"],
            instruction=instruction,
            fast_path_enabled=True,
            supported_explicit_bay_ids=frozenset({scenario.target_bay}),
        )
        binding_instruction = task.pop("_binding_instruction", None)
        session01._write_json(dirs["goal_understanding"] / "result.json", task)
        run_state["stages"]["task"] = task
        if not task.get("ok"):
            reason = "task understanding did not start: " + ", ".join(
                task.get("reasons") or ()
            )
            set_stage(
                "GOAL_UNDERSTANDING", status="blocked", request_id=f"{TASK_ID}-stage-task-blocked"
            )
            return {"outcome": "BLOCKED", "failure_reason": reason, "summary": task}
        if not binding_instruction:
            set_stage(
                "GOAL_UNDERSTANDING", status="blocked", request_id=f"{TASK_ID}-stage-task-noinstr"
            )
            return {
                "outcome": "BLOCKED",
                "failure_reason": task.get("binding_instruction_error")
                or "binding_instruction_unavailable",
                "summary": task,
            }
        state["goal_understanding"] = task.get("understanding")
        state["stage_results"]["GOAL_UNDERSTANDING"] = {"ok": True}
        set_stage(
            "GOAL_UNDERSTANDING",
            status="completed",
            completed=["GOAL_UNDERSTANDING"],
            request_id=f"{TASK_ID}-stage-task-done",
        )
        return {
            "outcome": "OK",
            "task_understanding": task.get("understanding"),
            "binding_instruction": binding_instruction,
            "summary": {"ok": True, "source": task.get("source")},
            "artifact_refs": [str(dirs["goal_understanding"] / "result.json")],
        }

    def bind_target(inputs):
        set_stage("TARGET_BINDING", status="running", request_id=f"{TASK_ID}-stage-binding")
        if args.prebound_binding_json:
            source_path = Path(args.prebound_binding_json)
            binding = load_binding_artifact(str(source_path))
            assert_binding_matches_target(
                binding,
                target_bay_id=scenario.target_bay,
                target_slot_node_id=scenario.target_slot_node,
            )
            target_path = dirs["target_binding"] / "binding.json"
            target_path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source_path, target_path)
            binding_metadata = binding.to_metadata()
            evidence_block = binding_metadata.get("evidence")
            assessment = (
                evidence_block.get("assessment")
                if isinstance(evidence_block, dict)
                else None
            )
            binding_run = {
                "ok": True,
                "binding": binding,
                "binding_path": str(target_path),
                "binding_metadata": binding_metadata,
                "occupancy_evidence": (),
                "identity_observations": (),
                "attempts": [],
                "record": None,
                "recovery": None,
                "recovery_context": None,
                "assessment": assessment,
                "assessment_summary": assessment,
                "normal_assessment": assessment,
                "normal_assessment_summary": assessment,
                "diagnostics": None,
                "reason": (
                    "prebound real binding artifact; live target verification "
                    "is still required"
                ),
            }
        else:
            binding_run = live._run_binding(
                session=session,
                ego=ego,
                out_dir=dirs["target_binding"],
                parsed_instruction=inputs["binding_instruction"],
                target_bay_id=scenario.target_bay,
                target_slot_node_id=scenario.target_slot_node,
                recovery_max_views=args.binding_recovery_max_views,
                recovery_min_vacant=args.binding_recovery_min_vacant,
            )
        run_state["stages"]["binding"] = binding_run
        state["binding_recovery"] = binding_run.get("recovery_context") or binding_run.get("recovery")
        state["target_occupancy_assessment"] = binding_run.get("assessment_summary")
        if not binding_run.get("ok"):
            reason = binding_run.get("reason") or "binding did not select the target"
            set_stage(
                "TARGET_BINDING", status="blocked", request_id=f"{TASK_ID}-stage-binding-blocked"
            )
            # An unverified/ambiguous occupancy stays UNKNOWN; a refusal stops.
            outcome = (
                "UNKNOWN"
                if "unknown" in str(reason).lower() or "ambiguous" in str(reason).lower()
                else "SAFE_STOP"
            )
            return {
                "outcome": outcome,
                "failure_reason": reason,
                "summary": {"reason": reason},
                "artifact_refs": [str(dirs["target_binding"])],
            }
        binding = binding_run["binding"]
        assert_binding_matches_target(
            binding,
            target_bay_id=scenario.target_bay,
            target_slot_node_id=scenario.target_slot_node,
        )
        run["binding"] = binding
        run["binding_path"] = binding_run["binding_path"]
        state["target"] = {
            "bay_id": binding.bay_id,
            "slot_node_id": binding.slot_node_id,
            "target_id": binding.bay_id,
            "approach_node_id": approach_node_for_slot(binding.slot_node_id),
        }
        state["target_binding"] = binding_run["binding_metadata"]
        if args.runtime_observation != "off":
            # M2: the first real observation only establishes the baseline.
            # It never emits a graph update request and never consumes the
            # REPLAN budget; identity/evidence integrity still fails closed.
            baseline_record, baseline_checkpoint, _ = _runtime_observation_record(
                ctx,
                binding,
                args,
                checkpoint_id="after_binding",
                role="baseline",
            )
            state["runtime_observation_baseline"] = baseline_record
            run["runtime_observation_baseline"] = baseline_record
            session01._write_json(
                dirs["target_binding"] / "runtime_observation_baseline.json",
                baseline_record,
            )
            failure = _runtime_baseline_failure(
                baseline_checkpoint, baseline_record, args
            )
            if failure is not None:
                set_stage(
                    "TARGET_BINDING",
                    status="blocked",
                    request_id=f"{TASK_ID}-stage-binding-runtime-baseline",
                )
                return {
                    "outcome": "SAFE_STOP",
                    "failure_reason": failure,
                    "summary": baseline_record,
                    "artifact_refs": [
                        str(
                            dirs["target_binding"]
                            / "runtime_observation_baseline.json"
                        )
                    ],
                }
            ctx["scene_graph"] = SceneGraphResult(
                bundle=baseline_checkpoint.runtime_bundle,
                composition=ctx["composition"],
            )
            ctx["runtime_baseline_checkpoint_id"] = "after_binding"
        state["stage_results"]["TARGET_BINDING"] = {"ok": True}
        set_stage(
            "TARGET_BINDING",
            status="completed",
            completed=["GOAL_UNDERSTANDING", "TARGET_BINDING"],
            request_id=f"{TASK_ID}-stage-binding-done",
        )
        return {
            "outcome": "OK",
            "binding": binding,
            "binding_path": str(binding_run["binding_path"]),
            "binding_metadata": binding_run["binding_metadata"],
            "summary": {
                "bay_id": binding.bay_id,
                "slot_node_id": binding.slot_node_id,
                "status": binding.status,
                "recovery_used": binding_run.get("recovery") is not None,
            },
            "artifact_refs": [str(binding_run["binding_path"])],
        }

    def plan_approach(inputs):
        binding = inputs["binding"]
        joint_candidate = inputs.get("joint_candidate")
        plan_path = dirs["approach"] / "approach_endpoint_plan.json"
        joint_path = dirs["approach"] / "joint_execution_plan.json"
        if joint_candidate is not None:
            # The AB-02 joint planner already audited this endpoint against the
            # production Alignment/Entry code. Use its staging pose and exact
            # connector verbatim; ranking a new endpoint here would replace the
            # selected plan after composition.
            set_stage(
                "APPROACH_PLANNING",
                status="running",
                request_id=f"{TASK_ID}-stage-approach-plan",
            )
            if (
                binding.bay_id != scenario.target_bay
                or binding.slot_node_id != scenario.target_slot_node
            ):
                set_stage(
                    "APPROACH_PLANNING",
                    status="blocked",
                    request_id=f"{TASK_ID}-stage-approach-plan-identity",
                )
                return {
                    "outcome": "INFEASIBLE",
                    "failure_reason": (
                        "joint candidate target mismatch: binding "
                        f"{binding.bay_id}/{binding.slot_node_id}, scenario "
                        f"{scenario.target_bay}/{scenario.target_slot_node}"
                    ),
                    "summary": {"source": "joint_candidate"},
                    "artifact_refs": [],
                }
            try:
                execution = joint_connector_plan_from_candidate(joint_candidate)
            except (TypeError, ValueError) as error:
                set_stage(
                    "APPROACH_PLANNING",
                    status="blocked",
                    request_id=f"{TASK_ID}-stage-approach-plan-invalid",
                )
                return {
                    "outcome": "INFEASIBLE",
                    "failure_reason": (
                        "the selected joint candidate is not executable: "
                        f"{type(error).__name__}: {error}"
                    ),
                    "summary": {"source": "joint_candidate"},
                    "artifact_refs": [],
                }
            execution_metadata = execution.to_metadata()
            session01._write_json(joint_path, execution_metadata)
            session01._write_json(
                plan_path,
                {
                    "schema": "vln.carla.approach_feasibility.v1",
                    "status": "selected",
                    "selected": {
                        "endpoint": {
                            "endpoint_id": execution.endpoint_id,
                            "x": execution.staging_pose[0],
                            "y": execution.staging_pose[1],
                            "yaw_rad": execution.staging_pose[2],
                            "source": "joint_candidate",
                        },
                        "ok": True,
                        "metrics": {},
                    },
                    "evaluations": [],
                    "reason": (
                        "endpoint fixed by the selected AB-02 joint candidate"
                    ),
                },
            )
            run["approach_plan"] = execution_metadata
            state["stage_results"]["APPROACH_PLANNING"] = {
                "ok": True,
                "source": "selected joint candidate (AB-02)",
            }
            set_stage(
                "APPROACH_PLANNING",
                status="completed",
                request_id=f"{TASK_ID}-stage-approach-plan-done",
            )
            return {
                "outcome": "OK",
                "approach_plan": execution_metadata,
                "endpoint_plan_path": str(plan_path),
                "joint_execution_plan_path": str(joint_path),
                "joint_execution_plan": execution_metadata,
                "summary": {
                    "status": "selected",
                    "source": "selected joint candidate (AB-02)",
                    "candidate_id": execution.candidate_id,
                },
                "artifact_refs": [str(plan_path), str(joint_path)],
            }
        obstacles = live._load_obstacles(
            Path(_runtime_geometry_probe_path())
        )
        target = resolve_measured_alignment_target(
            binding.bay_id,
            binding.slot_node_id,
            task_id=TASK_ID,
            obstacle_points=obstacles,
        )
        provenance = "measured target geometry table"
        if target is None:
            target = live._plan_target_staging(scenario=scenario, binding=binding)
            provenance = "production staging planner"
        set_stage("APPROACH_PLANNING", status="running", request_id=f"{TASK_ID}-stage-approach-plan")
        if hasattr(target, "status"):
            # _plan_target_staging returns a plan object, not an AlignmentTarget
            plan = target
        else:
            ego_transform = ego.get_transform()
            plan = plan_approach_endpoint(
                task_id=TASK_ID,
                target=target,
                max_alignment_rounds=4,
                route_points=_approach_route_points(target, scenario),
                start_pose=(
                    float(ego_transform.location.x),
                    float(ego_transform.location.y),
                    math.radians(float(ego_transform.rotation.yaw)),
                ),
                footprint=getattr(target, "footprint", None),
                obstacle_points=getattr(target, "obstacle_points", ()),
            )
        run["approach_plan"] = plan
        session01._write_json(plan_path, plan.to_metadata())
        if plan.status != ApproachPlanStatus.SELECTED:
            set_stage(
                "APPROACH_PLANNING", status="blocked", request_id=f"{TASK_ID}-stage-approach-plan-failed"
            )
            return {
                "outcome": "INFEASIBLE",
                "failure_reason": f"no entry-feasible approach endpoint: {plan.reason}",
                "summary": plan.to_metadata(),
                "artifact_refs": [str(plan_path)],
            }
        state["stage_results"]["APPROACH_PLANNING"] = {"ok": True, "source": provenance}
        return {
            "outcome": "OK",
            "approach_plan": plan.to_metadata(),
            "endpoint_plan_path": str(plan_path),
            "joint_execution_plan_path": "",
            "joint_execution_plan": None,
            "summary": {"status": plan.status, "source": provenance},
            "artifact_refs": [str(plan_path)],
        }

    def execute_approach(inputs):
        set_stage(
            "APPROACH",
            status="running",
            completed=["GOAL_UNDERSTANDING", "TARGET_BINDING", "APPROACH_PLANNING"],
            request_id=f"{TASK_ID}-stage-approach",
        )
        nav01e.PARKING_CONTEXT = session01._context_payload(state)
        joint_plan_path = inputs.get("joint_execution_plan_path") or None
        # The single-stage coarse joint connector cannot meet the production
        # 0.10 m Approach gate (it stops ~0.18 m past the endpoint at ~0.4 m/s).
        # A joint connector must therefore hand the endpoint to the validated
        # two-stage terminal stage; the explicit CLI flag only forces it on for
        # callers without a joint plan.
        joint_terminal_fine = bool(
            args.joint_terminal_fine_approach
        ) or joint_terminal_stage_required(
            joint_connector_present=bool(joint_plan_path)
        )
        approach_run = live._run_approach(
            session=session,
            ego=ego,
            host_client=host_client,
            bridge=bridge,
            session_id=ctx["session_id"],
            binding_path=inputs["binding_path"],
            endpoint_plan_path=(
                None if joint_plan_path else inputs["endpoint_plan_path"]
            ),
            joint_connector_plan_path=joint_plan_path,
            out_dir=dirs["approach"],
            scenario=scenario,
            instruction=instruction,
            approach_continuation=args.approach_continuation,
            joint_terminal_fine_approach=joint_terminal_fine,
            joint_terminal_staging_offset_m=float(
                args.joint_terminal_staging_offset_m
            ),
            target_id=run["binding"].bay_id,
            mid_obstacle_round=args.mid_obstacle_round,
            mid_obstacle_edge=args.mid_obstacle_edge,
            mid_obstacle_edge_s=args.mid_obstacle_edge_s,
            mid_obstacle_trigger_edge_s=args.mid_obstacle_trigger_edge_s,
            mid_obstacle_blueprint=args.mid_obstacle_blueprint,
            mid_obstacle_z=args.mid_obstacle_z,
            mid_obstacle_yaw_offset_deg=args.mid_obstacle_yaw_offset_deg,
            simulation_motion=ctx.get("simulation_motion"),
        )
        _finish_session_get()
        run["approach_run"] = approach_run
        result_payload = approach_run.get("result") or {}
        trigger = result_payload.get("mid_obstacle_trigger")
        if trigger:
            run["mid_obstacle_trigger"] = trigger
        run["mid_segment_obstacles"] = [
            *list(run.get("mid_segment_obstacles") or ()),
            *list(result_payload.get("mid_segment_obstacles") or ()),
        ]
        _record_kernel(result_payload, "execute_approach")
        run_state["stages"]["approach"] = approach_run
        state["approach"] = {
            "ok": bool(approach_run.get("ok")),
            "result_path": approach_run.get("path"),
        }
        if not approach_run.get("ok"):
            set_stage("APPROACH", status="safe_stop", request_id=f"{TASK_ID}-stage-approach-failed")
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": approach_run.get("failure_reason")
                or result_payload.get("terminal_failure_code")
                or "approach did not reach the selected endpoint",
                "motion_result": result_payload,
                "approach_result": result_payload,
                "approach_result_path": str(approach_run.get("path")),
                "summary": {"ok": False, "code": approach_run.get("code")},
                "artifact_refs": [str(approach_run.get("path"))],
            }
        state["stage_results"]["APPROACH"] = {"ok": True}
        state["last_execution"] = {
            "stage": "APPROACH",
            "final_state": result_payload.get("final_state"),
            "kernel_correlations": _kernel_records(result_payload),
        }
        set_stage(
            "APPROACH",
            status="completed",
            completed=["GOAL_UNDERSTANDING", "TARGET_BINDING", "APPROACH_PLANNING", "APPROACH"],
            request_id=f"{TASK_ID}-stage-approach-done",
        )
        return {
            "outcome": "OK",
            "motion_result": result_payload,
            "approach_result": result_payload,
            "approach_result_path": str(approach_run.get("path")),
            "summary": {
                "ok": True,
                "task_status": result_payload.get("task_status"),
                "rounds": len(result_payload.get("rounds") or ()),
            },
            "kernel_executions": _kernel_records(result_payload),
            "artifact_refs": [str(approach_run.get("path"))],
        }

    def _inject_post_approach_obstacle(inputs) -> dict | None:
        """Spawn the requested dynamic obstacle once, before the decision.

        Returns ``None`` when no injection was requested. Otherwise the record
        (with ``blocked=True`` + ``failure_reason`` on refusal) is written to
        ``run["post_approach_obstacle"]`` and to the target-verification
        directory before any observation runs, so the evidence survives even
        an exception right after the call. The actor itself is created by the
        existing ``carla_vln_navigate._spawn_demo_obstacle`` and therefore
        enters ``session.actors``: the session cleanup destroys it on every
        exit path, including exceptions.
        """

        if args.post_approach_obstacle_x is None or args.post_approach_obstacle_y is None:
            return None
        # A retried/replotted verification must not spawn a second actor.
        existing = run.get("post_approach_obstacle")
        if existing is not None:
            if existing.get("injection_status") == "injected":
                return existing
            return {**existing, "blocked": True}
        velocity = ego.get_velocity()
        speed = math.hypot(velocity.x, velocity.y, velocity.z)
        allowed, reason = _post_approach_injection_gating(
            state, inputs.get("approach_result"), speed
        )
        record: dict = {
            "label": "post_approach",
            "phase": "post_approach",
            "blueprint": str(args.post_approach_obstacle_blueprint),
            "x": float(args.post_approach_obstacle_x),
            "y": float(args.post_approach_obstacle_y),
            "z": float(args.post_approach_obstacle_z),
            "yaw_deg": float(args.post_approach_obstacle_yaw_deg),
            "requested": True,
            "vehicle_speed_mps": round(float(speed), 4),
            "approach_completed": (
                ((state or {}).get("stage_results") or {}).get("APPROACH") or {}
            ).get("ok"),
            "injected": False,
            "injection_status": "refused",
        }
        if not allowed:
            record["blocked_reason"] = reason
            record["failure_reason"] = (
                f"post-approach obstacle injection refused: {reason}"
            )
            run["post_approach_obstacle"] = record
            session01._write_json(
                dirs["target_verification"] / "post_approach_obstacle.json",
                record,
            )
            return {**record, "blocked": True}
        try:
            spawn = nav01e._spawn_demo_obstacle(
                session,
                session.world,
                str(args.post_approach_obstacle_blueprint),
                float(args.post_approach_obstacle_x),
                float(args.post_approach_obstacle_y),
                float(args.post_approach_obstacle_z),
                float(args.post_approach_obstacle_yaw_deg),
                "post_approach",
                phase="post_approach",
            )
        except Exception as error:  # noqa: BLE001 - evidence, then fail closed
            record["injection_status"] = "spawn_failed"
            record["injection_error"] = f"{type(error).__name__}: {error}"
            record["failure_reason"] = (
                f"post-approach obstacle spawn failed: {type(error).__name__}: {error}"
            )
            run["post_approach_obstacle"] = record
            session01._write_json(
                dirs["target_verification"] / "post_approach_obstacle.json",
                record,
            )
            return {**record, "blocked": True}
        spawn.update(
            {
                "requested": True,
                "vehicle_speed_mps": round(float(speed), 4),
                "approach_completed": record["approach_completed"],
                "injected": False,
                "injection_status": "spawned",
            }
        )
        # Record the spawned actor before any further world/planning query so a
        # later exception still leaves the actor identity in result.json.
        run["post_approach_obstacle"] = spawn
        session01._write_json(
            dirs["target_verification"] / "post_approach_obstacle.json", spawn
        )
        # Fail closed on the *measured* actor outline and the real stop pose:
        # the pre-run audit used the declared outline, so a larger real bbox
        # must not silently narrow or block the only Entry path.
        actual_outline = tuple(
            (float(point[0]), float(point[1]))
            for point in (spawn.get("obstacle_points") or ())
        )
        if actual_outline:
            actual = _state(session, ego)
            target = resolve_measured_alignment_target(
                inputs["binding"].bay_id,
                inputs["binding"].slot_node_id,
                task_id=TASK_ID,
            )
            if target is None:
                spawn["injection_status"] = "unsafe_outline"
                spawn["failure_reason"] = (
                    "post-approach obstacle runtime check found no measured "
                    "target geometry"
                )
                session01._write_json(
                    dirs["target_verification"] / "post_approach_obstacle.json",
                    spawn,
                )
                return {**spawn, "blocked": True}
            spec = build_target_region_spec(
                target.bay_polygon,
                scene_id=f"{TASK_ID}-post-approach-runtime",
                ground_top_m=0.0,
                body_bottom_m=0.1,
                body_top_m=1.6,
                footprint=target.footprint,
            )
            x_min, x_max, y_min, y_max = spec.bounds_m()
            region_ok = all(
                x_min - 1e-9 <= px <= x_max + 1e-9
                and y_min - 1e-9 <= py <= y_max + 1e-9
                for px, py in actual_outline
            )
            footprint_gap = footprint_clearance(
                PARKING_SLOT_XY[0],
                PARKING_SLOT_XY[1],
                PARKING_SLOT_HEADING_RAD,
                PARKING_FOOTPRINT,
                actual_outline,
            )["min_clearance_m"]
            footprint_ok = (
                footprint_gap is not None
                and footprint_gap > 0.0
                and not _convex_polygons_overlap(
                    PARKING_FOOTPRINT.corners(
                        PARKING_SLOT_XY[0],
                        PARKING_SLOT_XY[1],
                        PARKING_SLOT_HEADING_RAD,
                    ),
                    actual_outline,
                )
            )
            static = live._load_obstacles(
                Path(_runtime_geometry_probe_path())
            )
            _, entry_audit = build_bay03_entry_route(
                task_id=TASK_ID,
                actual_pose=(
                    float(actual["x"]),
                    float(actual["y"]),
                    float(actual["yaw_rad"]),
                ),
                obstacle_points=tuple(static) + actual_outline,
            )
            entry_clearance = entry_audit.get("min_obstacle_clearance_m")
            entry_ok = (
                bool(entry_audit.get("ok"))
                and entry_clearance is not None
                and float(entry_clearance)
                >= float(EntryTolerances().obstacle_clearance_m)
            )
            if not (region_ok and footprint_ok and entry_ok):
                spawn["injection_status"] = "unsafe_outline"
                spawn["failure_reason"] = (
                    "post-approach obstacle outline failed the runtime geometry "
                    f"check: region_ok={region_ok}, footprint_ok={footprint_ok}, "
                    f"entry_ok={entry_ok}, entry_clearance={entry_clearance}"
                )
                run["post_approach_obstacle"] = spawn
                session01._write_json(
                    dirs["target_verification"] / "post_approach_obstacle.json",
                    spawn,
                )
                return {**spawn, "blocked": True}
        # Let the new actor exist in a settled frame before any observation
        # queries the world; the vehicle is already stopped, so ticks are safe.
        try:
            session.tick(2)
            spawn["injected"] = True
            spawn["injection_status"] = "injected"
        except Exception as error:  # noqa: BLE001 - evidence, then fail closed
            spawn["injection_error"] = f"{type(error).__name__}: {error}"
            spawn["failure_reason"] = (
                "post-approach obstacle spawned but the scene did not settle: "
                f"{type(error).__name__}: {error}"
            )
            session01._write_json(
                dirs["target_verification"] / "post_approach_obstacle.json", spawn
            )
            return {**spawn, "blocked": True}
        session01._write_json(
            dirs["target_verification"] / "post_approach_obstacle.json", spawn
        )
        return spawn

    def verify_target(inputs):
        set_stage("TARGET_VERIFICATION", status="running", request_id=f"{TASK_ID}-stage-verification")
        injection = _inject_post_approach_obstacle(inputs)
        if injection is not None and injection.get("blocked"):
            set_stage(
                "TARGET_VERIFICATION",
                status="blocked",
                request_id=f"{TASK_ID}-stage-verification-obstacle",
            )
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": injection.get("failure_reason"),
                "post_approach_obstacle": injection,
                "summary": {
                    "injection_status": injection.get("injection_status"),
                    "blocked_reason": injection.get("blocked_reason"),
                },
                "artifact_refs": [
                    str(dirs["target_verification"] / "post_approach_obstacle.json")
                ],
            }
        if args.runtime_observation != "off":
            # M3: the second real observation happens after the approach motion
            # and compares against the latest accepted runtime bundle.
            observation_record, checkpoint, runtime_evidence = (
                _runtime_observation_record(
                    ctx,
                    inputs["binding"],
                    args,
                    checkpoint_id="after_approach",
                    role="decision",
                )
            )
            state["runtime_observation_after_approach"] = observation_record
            run["runtime_observation_after_approach"] = observation_record
            session01._write_json(
                dirs["target_verification"]
                / "runtime_observation_after_approach.json",
                observation_record,
            )
            action = None
            blocked = False
            if checkpoint is not None and checkpoint.decision is not None:
                action = checkpoint.decision.action
                blocked = decision_blocks_execution(
                    args.runtime_observation, action
                )
            elif args.runtime_observation == "enforce":
                action = DECISION_SAFE_STOP
                blocked = True
            dynamic_obstacles = None
            if action == DECISION_REPLAN:
                actual_state = _state(session, ego)
                dynamic_obstacles = _dynamic_obstacles_from_grids(
                    baseline_grid=occupancy_grid_of(ctx["scene_graph"].bundle),
                    runtime_grid=(
                        None
                        if checkpoint is None
                        or checkpoint.runtime_bundle is None
                        else checkpoint.runtime_bundle.occupancy_grid
                    ),
                    ego_pose=(
                        actual_state["x"],
                        actual_state["y"],
                        actual_state["yaw_rad"],
                    ),
                    ego_footprint=PARKING_FOOTPRINT,
                    checkpoint_id="after_approach",
                    capture_run_id=observation_record.get("capture_run_id"),
                    capture_frame=observation_record.get("capture_frame"),
                )
                observation_record["dynamic_obstacles"] = dynamic_obstacles
                run["dynamic_obstacles"] = dynamic_obstacles
                state["dynamic_obstacles"] = dynamic_obstacles
                # Rewrite the checkpoint with the derived evidence; the raw
                # grid itself stays in the checkpoint's runtime bundle.
                session01._write_json(
                    dirs["target_verification"]
                    / "runtime_observation_after_approach.json",
                    observation_record,
                )
                session01._write_json(
                    dirs["target_verification"] / "dynamic_obstacles.json",
                    dynamic_obstacles,
                )
            if blocked:
                reasons = (
                    ", ".join(checkpoint.decision.reasons)
                    if checkpoint is not None and checkpoint.decision is not None
                    else "runtime observation unavailable"
                )
                set_stage(
                    "TARGET_VERIFICATION",
                    status="blocked",
                    request_id=f"{TASK_ID}-stage-verification-runtime-observation",
                )
                payload = {
                    "outcome": decision_node_outcome(action),
                    "failure_reason": f"runtime observation {action}: {reasons}",
                    "summary": observation_record,
                    "artifact_refs": [
                        str(
                            dirs["target_verification"]
                            / "runtime_observation_after_approach.json"
                        )
                    ],
                }
                if (
                    action == DECISION_REPLAN
                    and checkpoint is not None
                    and runtime_evidence is not None
                ):
                    update_request = runtime_replan_request(
                        scene_id=observation_record["scene_id"],
                        evidence=runtime_evidence,
                        baseline_bundle=ctx["scene_graph"].bundle,
                        checkpoint=observation_record,
                    )
                    update_request["dynamic_obstacles"] = dynamic_obstacles
                    payload["graph_update_request"] = update_request
                return payload
        approach_state = approach_state_from_result(inputs["approach_result"])
        approach_live = replace(
            approach_state,
            task_id="cap07b-02",
            source="live approach in the current session",
        )
        nav01e.PARKING_CONTEXT = session01._context_payload(state)
        verification = session01._run_verification_attempts(
            session=session,
            ego=ego,
            out_dir=dirs["target_verification"],
            binding=inputs["binding"],
            approach_live=approach_live,
            host_client=host_client,
            session_id=ctx["session_id"],
            state=state,
            collision_count=len(
                (inputs["approach_result"] or {}).get("collision_events") or ()
            ),
            model_client_factory=ctx.get("verification_model_client_factory"),
        )
        result_object = verification.pop("result_object", None)
        run["verification"] = verification
        session01._write_json(dirs["target_verification"] / "result.json", verification)
        state["target_verification"] = verification.get("verification")
        state["recovery_state"]["used"] = bool(verification.get("recovery_used"))
        state["recovery_state"]["attempts"] = len(verification.get("attempts") or [])
        if not verification.get("ok") or result_object is None:
            set_stage(
                "TARGET_VERIFICATION", status="safe_stop", request_id=f"{TASK_ID}-stage-verification-failed"
            )
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": verification.get("reason")
                or "live target verification failed",
                "verification": verification.get("verification"),
                "summary": {"stage": verification.get("stage")},
                "artifact_refs": [str(dirs["target_verification"])],
            }
        authorization = authorize_entry(result_object, stopped=True, collision_count=0)
        if authorization.decision != "ENTRY_AUTHORIZED":
            set_stage(
                "TARGET_VERIFICATION", status="safe_stop", request_id=f"{TASK_ID}-stage-authorization-failed"
            )
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": f"verification did not issue ENTRY_AUTHORIZED: {authorization.reason}",
                "verification": result_object.to_metadata(),
                "summary": {"decision": authorization.decision},
            }
        verification_path = dirs["target_verification"] / "verification.json"
        authorization_path = dirs["target_verification"] / "entry_authorization.json"
        session01._write_json(verification_path, result_object.to_metadata())
        session01._write_json(authorization_path, authorization.to_metadata())
        run["verification_path"] = str(verification_path)
        run["entry_authorization_path"] = str(authorization_path)
        state["stage_results"]["TARGET_VERIFICATION"] = {"ok": True}
        set_stage(
            "TARGET_VERIFICATION",
            status="completed",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH_PLANNING",
                "APPROACH",
                "TARGET_VERIFICATION",
            ],
            request_id=f"{TASK_ID}-stage-verification-done",
        )
        return {
            "outcome": "OK",
            "verification": result_object.to_metadata(),
            "verification_path": str(verification_path),
            "entry_authorization": authorization.to_metadata(),
            "entry_authorization_path": str(authorization_path),
            "summary": {
                "stage": result_object.stage,
                "decision": authorization.decision,
                "recovery_used": verification.get("recovery_used"),
            },
            "artifact_refs": [str(verification_path), str(authorization_path)],
        }

    def align_vehicle(inputs):
        align03.PARKING_CONTEXT = session01._context_payload(state)
        align03.SESSION_ID = ctx["session_id"]
        align03.CONTEXT_REVISION = entry04.CONTEXT_REVISION
        set_stage("ALIGNMENT", status="running", request_id=f"{TASK_ID}-stage-alignment")
        joint_execution = inputs.get("joint_execution_plan") or {}
        terminal_kind = joint_execution.get("terminal_kind")
        alignment_policy = {}
        if terminal_kind in ("LINE", "ARC"):
            # The evaluated connector terminal decides the live Alignment
            # region margin. A missing/unknown kind is left to the production
            # default (fail-closed), never guessed here.
            alignment_policy = {
                "terminal_kind": terminal_kind,
                "region_margin_m": alignment_region_margin_for_terminal(
                    terminal_kind
                ),
                "max_lateral_worsening_m": MAX_LATERAL_WORSENING_M,
            }
        alignment_run = live._run_alignment(
            session=session,
            ego=ego,
            host_client=host_client,
            bridge=bridge,
            session_id=ctx["session_id"],
            binding_path=inputs["binding_path"],
            approach_result_path=inputs["approach_result_path"],
            entry_authorization_path=inputs["entry_authorization_path"],
            verification_path=inputs["verification_path"],
            out_dir=dirs["alignment"],
            geometry_probe=_runtime_geometry_probe_path(),
            **alignment_policy,
        )
        _finish_session_get()
        run["alignment_run"] = alignment_run
        _record_kernel(alignment_run.get("result") or {}, "align_vehicle")
        run_state["stages"]["alignment"] = alignment_run
        if not alignment_run.get("ok"):
            set_stage("ALIGNMENT", status="safe_stop", request_id=f"{TASK_ID}-stage-alignment-failed")
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": (alignment_run.get("result") or {}).get("decision")
                or "live alignment did not complete",
                "motion_result": alignment_run.get("result"),
                "alignment_result": alignment_run.get("result"),
                "alignment_result_path": str(alignment_run.get("result_path")),
                "alignment_authorization_path": str(alignment_run.get("authorization_path")),
                "summary": {"ok": False},
                "artifact_refs": [str(alignment_run.get("result_path"))],
            }
        state["alignment"] = {
            "result_path": alignment_run["result_path"],
            "authorization_path": alignment_run["authorization_path"],
            "decision": (alignment_run["result"] or {}).get("decision"),
            "final_state": (alignment_run["result"] or {}).get("final_state"),
        }
        reposition_record = (
            (alignment_run.get("result") or {}).get("reposition") or {}
        )
        if reposition_record.get("executed"):
            # CAP-18.03-08-05: the vehicle changed station after Reposition, so
            # the bound target is observed again from the new pose before the
            # Entry authorization/precondition is consumed by the Entry stage.
            set_stage(
                "REPOSITION",
                status="running",
                request_id=f"{TASK_ID}-stage-reposition",
            )
            reobserved = reobserve({})
            run["post_reposition_reobservation"] = reobserved
            run_state["stages"]["reposition"] = {
                "executed": True,
                "record": reposition_record,
                "staging_pose": (
                    reposition_record.get("selected_staging") or {}
                ).get("pose"),
                "post_reobservation_outcome": reobserved.get("outcome"),
            }
            state["reposition"] = {
                "executed": True,
                "record": reposition_record,
                "post_reobservation": reobserved.get("summary"),
            }
            if reobserved.get("outcome") != "OK":
                set_stage(
                    "ALIGNMENT",
                    status="safe_stop",
                    request_id=f"{TASK_ID}-stage-reposition-reobserve-failed",
                )
                return {
                    "outcome": "SAFE_STOP",
                    "failure_reason": (
                        "post-reposition re-observation failed: "
                        + str(reobserved.get("failure_reason"))
                    ),
                    "motion_result": alignment_run.get("result"),
                    "alignment_result": alignment_run.get("result"),
                    "alignment_result_path": str(alignment_run.get("result_path")),
                    "alignment_authorization_path": str(
                        alignment_run.get("authorization_path")
                    ),
                    "summary": {
                        "ok": False,
                        "reposition": reposition_record.get("endpoint"),
                        "reobservation": reobserved.get("summary"),
                    },
                    "artifact_refs": [
                        str(alignment_run.get("result_path")),
                        str(dirs["target_binding"] / "reobserve"),
                    ],
                }
            set_stage(
                "REPOSITION",
                status="completed",
                completed=[
                    "GOAL_UNDERSTANDING",
                    "TARGET_BINDING",
                    "APPROACH_PLANNING",
                    "APPROACH",
                    "TARGET_VERIFICATION",
                    "REPOSITION",
                ],
                request_id=f"{TASK_ID}-stage-reposition-done",
            )
        state["stage_results"]["ALIGNMENT"] = {"ok": True}
        state["last_execution"] = {
            "stage": "ALIGNMENT",
            "final_state": (alignment_run["result"] or {}).get("final_state"),
            "kernel_correlations": _kernel_records(alignment_run.get("result") or {}),
        }
        set_stage(
            "ALIGNMENT",
            status="completed",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH_PLANNING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
            ],
            request_id=f"{TASK_ID}-stage-alignment-done",
        )
        return {
            "outcome": "OK",
            "motion_result": alignment_run.get("result"),
            "alignment_result": alignment_run.get("result"),
            "alignment_result_path": str(alignment_run["result_path"]),
            "alignment_authorization_path": str(alignment_run["authorization_path"]),
            "summary": {
                "decision": (alignment_run.get("result") or {}).get("decision"),
                "authorization": (alignment_run.get("authorization") or {}).get("decision"),
            },
            "kernel_executions": _kernel_records(alignment_run.get("result") or {}),
            "artifact_refs": [str(alignment_run["result_path"])],
        }

    def verify_alignment(inputs):
        payload = inputs["alignment_result"] or {}
        decision = payload.get("decision")
        ok = decision == "ALIGNMENT_COMPLETED"
        return {
            "outcome": "OK" if ok else "SAFE_STOP",
            "failure_reason": None if ok else f"alignment decision {decision!r}",
            "verification": payload,
            "summary": {"decision": decision, "final_state": payload.get("final_state")},
        }

    def enter_bay(inputs):
        # The Kernel is the authority on the current revision; align03's global
        # is stale once _run_alignment has refreshed the session afterwards.
        _finish_session_get()
        align03.CONTEXT_REVISION = entry04.CONTEXT_REVISION
        entry04.PARKING_CONTEXT = session01._context_payload(state)
        entry04.SESSION_ID = ctx["session_id"]
        set_stage("ENTRY", status="running", request_id=f"{TASK_ID}-stage-entry")

        def after_entry(**kwargs):
            run["entry_after_kwargs"] = kwargs
            final_verification = kwargs["final_verification"]
            entry_kernel = tuple(
                {
                    "request_id": (record.get("kernel") or {}).get("request_id"),
                    "intent_id": (record.get("kernel") or {}).get("intent_id"),
                    "execution_status": (record.get("kernel") or {}).get("execution_status"),
                    "session_id": (record.get("kernel") or {}).get("session_id"),
                    "context_revision": (record.get("kernel") or {}).get("context_revision"),
                }
                for record in kwargs.get("round_records") or ()
                if (record.get("kernel") or {}).get("request_id")
            )
            bound = run.get("binding")
            scene_bundle = ctx.get("scene_graph")
            scene_bundle = getattr(scene_bundle, "bundle", scene_bundle)
            target_identity = {
                "bay_id": getattr(bound, "bay_id", scenario.target_bay),
                "slot_node_id": getattr(bound, "slot_node_id", scenario.target_slot_node),
            }
            scene_id = (
                getattr(scene_bundle, "scene_id", None)
                or f"{scenario.scenario_id}:{scenario.start_node}"
            )
            occupancy = (
                dict(getattr(scene_bundle, "occupancy", {}) or {})
                if scene_bundle is not None
                else {}
            )
            if not occupancy.get("status"):
                occupancy = {
                    "status": "UNKNOWN",
                    "source": "runtime scene bundle has no occupancy mapping",
                }
            bundle = build_after_entry_bundle(
                task_id=TASK_ID,
                target_identity=target_identity,
                scene_id=scene_id,
                session_id=ctx.get("session_id"),
                final_state=kwargs["final_state"],
                final_measurement=kwargs["final_measurement"],
                final_verification=final_verification,
                round_records=kwargs.get("round_records") or (),
                occupancy={
                    **occupancy,
                    "observation_timing": "runtime scene bundle before/at Entry",
                    "note": (
                        "the after-entry bundle carries the real runtime occupancy "
                        "association; a fresh post-entry occupancy is produced by "
                        "the reobservation skill"
                    ),
                },
                geometry_probe=_runtime_geometry_probe_path(),
                entry_result_path=str(dirs["entry"] / "result.json"),
                captured_at_utc=_utc_now(),
                entry_candidate_binding=(
                    kwargs.get("entry_candidate_binding").to_metadata()
                    if kwargs.get("entry_candidate_binding") is not None
                    and hasattr(
                        kwargs.get("entry_candidate_binding"), "to_metadata"
                    )
                    else kwargs.get("entry_candidate_binding")
                ),
            )
            run["entry_after_bundle"] = bundle
            run_state["stages"]["entry"] = {
                "decision": final_verification.stage,
                "completed": final_verification.completed,
                "final_state": kwargs["final_state"],
                "final_measurement": kwargs["final_measurement"].to_metadata(),
                "final_verification": final_verification.to_metadata(),
                "kernel_correlations": list(entry_kernel),
                "after_entry_bundle_id": bundle["bundle_id"],
            }
            run["entry_kernel"] = list(entry_kernel)

        entry_args = [
            "--host", args.host,
            "--port", str(args.port),
            "--kernel-host", str(args.kernel_host),
            "--output-dir", str(dirs["entry"]),
            "--alignment-result", inputs["alignment_result_path"],
            "--alignment-authorization", inputs["alignment_authorization_path"],
            "--binding-json", inputs["binding_path"],
            "--geometry-probe", _runtime_geometry_probe_path(),
            "--kernel-exec-timeout-ms", str(args.kernel_exec_timeout_ms),
            "--ttl-s", "1800",
            # The graph continues after Entry (refinement, final verification,
            # completion gate), so Entry must hand the vehicle over instead of
            # destroying it. This is the production handoff flag; the graph
            # runner's own cleanup destroys the actor at the end of the session.
            "--keep-vehicle",
        ]
        code = entry04.main(
            entry_args,
            runtime={
                "session": session,
                "ego": ego,
                "host_client": host_client,
                "bridge": bridge,
                **(
                    {
                        "entry_candidate_binding": inputs.get(
                            "entry_candidate_binding"
                        )
                    }
                    if inputs.get("entry_candidate_binding") is not None
                    else {}
                ),
            },
            after_entry=after_entry,
        )
        _finish_session_get()
        entry_result = (
            json.loads((dirs["entry"] / "result.json").read_text(encoding="utf-8"))
            if (dirs["entry"] / "result.json").is_file()
            else {}
        )
        run["entry_result"] = entry_result
        for record in run.get("entry_kernel") or []:
            record["node_id"] = "enter_bay"
            run["kernel_records"].append(record)
        run_state["stages"]["entry_exit_code"] = code
        completed = bool((run_state["stages"].get("entry") or {}).get("completed"))
        if code != 0 or not completed:
            set_stage("ENTRY", status="safe_stop", request_id=f"{TASK_ID}-stage-entry-failed")
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": (run_state["stages"].get("entry") or {}).get("decision")
                or f"entry stage exit code {code}",
                "motion_result": entry_result,
                "entry_result": entry_result,
                "entry_result_path": str(dirs["entry"] / "result.json"),
                "after_entry_bundle": run.get("entry_after_bundle"),
                "summary": {"exit_code": code, "completed": completed},
                "artifact_refs": [str(dirs["entry"] / "result.json")],
            }
        state["stage_results"]["ENTRY"] = {"ok": True}
        state["last_execution"] = {
            "stage": "ENTRY",
            "final_state": (run_state["stages"]["entry"] or {}).get("final_state"),
            "kernel_correlations": run.get("entry_kernel") or [],
        }
        set_stage(
            "ENTRY",
            status="completed",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH_PLANNING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
            ],
            request_id=f"{TASK_ID}-stage-entry-done",
        )
        return {
            "outcome": "OK",
            "motion_result": entry_result,
            "entry_result": entry_result,
            "entry_result_path": str(dirs["entry"] / "result.json"),
            "after_entry_bundle": run.get("entry_after_bundle"),
            "summary": {"exit_code": code, "completed": completed},
            "kernel_executions": run.get("entry_kernel") or [],
            "artifact_refs": [str(dirs["entry"] / "result.json")],
        }

    def verify_entry(inputs):
        payload = inputs["entry_result"] or {}
        entry_stage = run_state["stages"].get("entry") or {}
        ok = bool(entry_stage.get("completed"))
        verification = entry_stage.get("final_verification") or {}
        return {
            "outcome": "OK" if ok else "SAFE_STOP",
            "failure_reason": None if ok else entry_stage.get("decision") or "entry not completed",
            "verification": verification or payload,
            "summary": {
                "stage": entry_stage.get("decision"),
                "final_state": entry_stage.get("final_state"),
            },
        }

    def refine_pose(inputs):
        bundle = inputs.get("after_entry_bundle")
        bound = run.get("binding")
        scene_bundle = ctx.get("scene_graph")
        scene_bundle = getattr(scene_bundle, "bundle", scene_bundle)
        target_identity = {
            "bay_id": getattr(bound, "bay_id", scenario.target_bay),
            "slot_node_id": getattr(bound, "slot_node_id", scenario.target_slot_node),
        }
        scene_id = (
            getattr(scene_bundle, "scene_id", None)
            or f"{scenario.scenario_id}:{scenario.start_node}"
        )
        valid, reasons = validate_after_entry_bundle(
            bundle,
            target_identity=target_identity,
            scene_id=scene_id,
            max_age_s=900.0,
        )
        if not valid or run.get("entry_after_bundle") is None or (
            bundle.get("bundle_id") != run.get("entry_after_bundle", {}).get("bundle_id")
        ):
            return {
                "outcome": "BLOCKED",
                "failure_reason": (
                    "the after-entry evidence bundle is missing, stale or not the "
                    "bundle produced by this Entry execution: "
                    + ", ".join(reasons or ("BUNDLE_ID_MISMATCH",))
                ),
            }
        kwargs = run.get("entry_after_kwargs")
        if not kwargs:
            return {
                "outcome": "BLOCKED",
                "failure_reason": "the Entry stage produced no after-entry runtime context",
            }
        set_stage("POSE_REFINEMENT", status="running", request_id=f"{TASK_ID}-stage-refinement")
        refine_kwargs = dict(kwargs)
        refine_kwargs.pop("out_dir", None)
        refine_kwargs["geometry_probe"] = _runtime_geometry_probe_path()
        outcome = refine05._callback(out_dir=dirs["refinement"], **refine_kwargs)
        _finish_session_get()
        run["refinement"] = outcome
        refine_result = outcome.get("result") or {}
        _record_kernel(refine_result, "refine_pose")
        run_state["stages"]["refinement"] = outcome
        ok = bool(
            outcome.get("status") == "PASS" and refine_result.get("parking_pose_ready") is True
        )
        if not ok:
            set_stage(
                "POSE_REFINEMENT",
                status="safe_stop" if outcome.get("decision") == "SAFE_STOP" else "failed",
                request_id=f"{TASK_ID}-stage-refinement-failed",
            )
            return {
                "outcome": "SAFE_STOP" if outcome.get("decision") == "SAFE_STOP" else "EXECUTION_FAILED",
                "failure_reason": f"refinement did not reach PARKING_POSE_READY ({outcome.get('status')})",
                "motion_result": refine_result,
                "refinement_result": refine_result,
                "summary": {"status": outcome.get("status"), "decision": outcome.get("decision")},
                "kernel_executions": _kernel_records(refine_result),
                "artifact_refs": [str(dirs["refinement"] / "result.json")],
            }
        state["stage_results"]["POSE_REFINEMENT"] = {"ok": True}
        state["last_execution"] = {
            "stage": "POSE_REFINEMENT",
            "final_state": refine_result.get("final_state"),
            "kernel_correlations": _kernel_records(refine_result),
        }
        set_stage(
            "POSE_REFINEMENT",
            status="completed",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH_PLANNING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
                "POSE_REFINEMENT",
            ],
            request_id=f"{TASK_ID}-stage-refinement-done",
        )
        return {
            "outcome": "OK",
            "motion_result": refine_result,
            "refinement_result": refine_result,
            "summary": {
                "status": outcome.get("status"),
                "decision": outcome.get("decision"),
                "parking_pose_ready": refine_result.get("parking_pose_ready"),
            },
            "kernel_executions": _kernel_records(refine_result),
            "artifact_refs": [str(dirs["refinement"] / "result.json")],
        }

    def verify_final(inputs):
        bundle = inputs.get("after_entry_bundle")
        bound = run.get("binding")
        scene_bundle = ctx.get("scene_graph")
        scene_bundle = getattr(scene_bundle, "bundle", scene_bundle)
        target_identity = {
            "bay_id": getattr(bound, "bay_id", scenario.target_bay),
            "slot_node_id": getattr(bound, "slot_node_id", scenario.target_slot_node),
        }
        scene_id = (
            getattr(scene_bundle, "scene_id", None)
            or f"{scenario.scenario_id}:{scenario.start_node}"
        )
        valid, reasons = validate_after_entry_bundle(
            bundle,
            target_identity=target_identity,
            scene_id=scene_id,
            max_age_s=1800.0,
        )
        if not valid or run.get("entry_after_bundle") is None or (
            bundle.get("bundle_id") != run.get("entry_after_bundle", {}).get("bundle_id")
        ):
            return {
                "outcome": "BLOCKED",
                "failure_reason": (
                    "final verification has no valid after-entry bundle: "
                    + ", ".join(reasons or ("BUNDLE_ID_MISMATCH",))
                ),
            }
        kwargs = run.get("entry_after_kwargs")
        outcome = run.get("refinement")
        if not kwargs or not outcome:
            return {
                "outcome": "BLOCKED",
                "failure_reason": "final verification needs the entry runtime context and the refinement result",
            }
        set_stage("FINAL_VERIFICATION", status="running", request_id=f"{TASK_ID}-stage-final")
        final = final06._run_final_verification(
            kwargs,
            outcome,
            dirs["final"],
            simulation_motion=bool(ctx.get("simulation_motion")),
        )
        run["final"] = final
        session01._write_json(dirs["final"] / "session_final.json", final)
        verifier = final.get("verifier") or {}
        checks = verifier.get("checks") or {}
        state["final_verification"] = {
            "decision": verifier.get("decision"),
            "verification_passed": verifier.get("verification_passed"),
            "checks_passed": sum(1 for value in checks.values() if value is True),
            "checks_total": len(checks),
            "reasons": verifier.get("reasons"),
        }
        state["stage_results"]["FINAL_VERIFICATION"] = {
            "ok": bool(final.get("final_parking_verified")),
            "verifier": state["final_verification"],
        }
        run_state["stages"]["final"] = final
        if not final.get("final_parking_verified"):
            set_stage(
                "FINAL_VERIFICATION", status="safe_stop", request_id=f"{TASK_ID}-stage-final-failed"
            )
            return {
                "outcome": "SAFE_STOP",
                "failure_reason": verifier.get("reasons") or "final verification did not pass",
                "final_verification": verifier,
                "summary": state["final_verification"],
                "artifact_refs": [str(dirs["final"])],
            }
        set_stage(
            "FINAL_VERIFICATION",
            status="completed",
            completed=[
                "GOAL_UNDERSTANDING",
                "TARGET_BINDING",
                "APPROACH_PLANNING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
                "POSE_REFINEMENT",
                "FINAL_VERIFICATION",
            ],
            request_id=f"{TASK_ID}-stage-final-done",
        )
        return {
            "outcome": "OK",
            "final_verification": verifier,
            "summary": state["final_verification"],
            "artifact_refs": [
                str(dirs["final"] / "final_verification_result.json"),
                str(
                    dirs["final"]
                    / (
                        "simulation_completion_gate.json"
                        if ctx.get("simulation_motion") is not None
                        else "completion_gate_decision.json"
                    )
                ),
            ],
        }

    def completion_gate(inputs):
        final = run.get("final") or {}
        gate = final.get("gate") or {}
        verifier = inputs.get("final_verification") or {}
        if ctx.get("simulation_motion") is not None:
            simulated_ok = bool(
                final.get("final_parking_verified") is True
                and final.get("simulation_parking_completed") is True
                and final.get("parking_completed") is False
                and gate.get("parking_completed") is False
                and gate.get("production_completion_emitted") is False
                and final.get("production_completion_emitted") is False
            )
            simulation_gate = {
                "schema": "vln.simulation.completion_gate.v1",
                "runtime_mode": "simulation_development",
                "simulation_development": True,
                "production_evidence_allowed": False,
                "decision": (
                    "SIMULATION_PARKING_COMPLETED"
                    if simulated_ok
                    else "SIMULATION_NOT_COMPLETED"
                ),
                "parking_completed": False,
                "simulation_parking_completed": simulated_ok,
                "production_completion_emitted": False,
                "verifier_decision": verifier.get("decision"),
                "gate": gate,
                "simulation_provenance": simulation_provenance(
                    run_id=args.session_id, session_id=args.session_id
                ),
            }
            state["completion_gate"] = simulation_gate
            state["simulation_parking_completed"] = simulated_ok
            state["stage_results"]["COMPLETION"] = {
                "ok": simulated_ok,
                "gate": simulation_gate,
            }
            gate_path = dirs["final"] / "simulation_completion_gate.json"
            session01._write_json(gate_path, simulation_gate)
            if simulated_ok:
                set_stage(
                    "SIMULATION_COMPLETED",
                    status="completed",
                    completed=[
                        "GOAL_UNDERSTANDING",
                        "TARGET_BINDING",
                        "APPROACH_PLANNING",
                        "APPROACH",
                        "TARGET_VERIFICATION",
                        "ALIGNMENT",
                        "ENTRY",
                        "POSE_REFINEMENT",
                        "FINAL_VERIFICATION",
                        "SIMULATION_COMPLETION",
                    ],
                    request_id=f"{TASK_ID}-stage-simulation-completed",
                )
            return {
                "outcome": "OK",
                "decision": simulation_gate["decision"],
                "parking_completed": False,
                "simulation_parking_completed": simulated_ok,
                "summary": {
                    "gate": simulation_gate,
                    "verifier_decision": verifier.get("decision"),
                    "note": (
                        "simulation_development terminal state only; no "
                        "production PARKING_COMPLETED was issued"
                    ),
                },
                "artifact_refs": [str(gate_path)],
            }
        composite = session01._composite_completion_decision(final)
        completed = bool(
            gate.get("parking_completed") is True
            and gate.get("decision") == "PARKING_COMPLETED"
            and composite is not None
            and composite.get("parking_completed") is True
        )
        state["completion_gate"] = gate
        state["stage_results"]["COMPLETION"] = {"ok": completed, "gate": gate}
        if completed:
            set_stage(
                "COMPLETED",
                status="completed",
                completed=[
                    "GOAL_UNDERSTANDING",
                    "TARGET_BINDING",
                    "APPROACH_PLANNING",
                    "APPROACH",
                    "TARGET_VERIFICATION",
                    "ALIGNMENT",
                    "ENTRY",
                    "POSE_REFINEMENT",
                    "FINAL_VERIFICATION",
                    "COMPLETION",
                ],
                request_id=f"{TASK_ID}-stage-completed",
            )
        return {
            "outcome": "OK",
            "decision": gate.get("decision") or "NOT_COMPLETED",
            "parking_completed": completed,
            "summary": {
                "gate": gate,
                "composite": composite,
                "verifier_decision": verifier.get("decision"),
                "note": (
                    "the decision is the ParkingCompletionGate output produced by "
                    "the existing final-verification stage; this node never writes "
                    "parking_completed itself"
                ),
            },
            "artifact_refs": [str(dirs["final"] / "completion_gate_decision.json")],
        }

    def reobserve(inputs):
        # Re-observation in the live chain is the production binding-recovery
        # capture path; it never resumes planning by itself.
        binding_run = live._run_binding(
            session=session,
            ego=ego,
            out_dir=dirs["target_binding"] / "reobserve",
            parsed_instruction=instruction,
            target_bay_id=scenario.target_bay,
            target_slot_node_id=scenario.target_slot_node,
            recovery_max_views=args.binding_recovery_max_views,
            recovery_min_vacant=args.binding_recovery_min_vacant,
        )
        _finish_session_get()
        ok = bool(binding_run.get("ok"))
        attempts = list(binding_run.get("attempts") or ())
        images = tuple(
            {
                "image_id": str(item.get("view") or item.get("attempt")),
                "image_ref": item.get("image_ref"),
                "image_sha256": item.get("image_sha256"),
                "frame_id": item.get("frame_id"),
            }
            for item in attempts
            if item.get("image_sha256")
        )
        assessment = binding_run.get("assessment") or {}
        summary = binding_run.get("assessment_summary") or {}
        occupancy_status = (
            assessment.get("occupancy")
            or summary.get("occupancy")
            or "UNKNOWN"
        )
        frames = [
            int(item.get("frame_id"))
            for item in attempts
            if isinstance(item.get("frame_id"), int)
        ]
        if not frames:
            return {
                "outcome": "UNKNOWN",
                "failure_reason": "re-observation produced no frame-anchored evidence",
                "observation": None,
                "summary": {
                    "ok": False,
                    "reason": "no_frame",
                    "binding_ok": ok,
                },
                "artifact_refs": [str(dirs["target_binding"] / "reobserve")],
            }
        scene_bundle = ctx.get("scene_graph")
        scene_bundle = getattr(scene_bundle, "bundle", scene_bundle)
        scene_id = (
            getattr(scene_bundle, "scene_id", None)
            or f"{scenario.scenario_id}:{scenario.start_node}"
        )
        target_identity = {
            "bay_id": scenario.target_bay,
            "slot_node_id": scenario.target_slot_node,
        }
        current = _state(session, ego)
        observation_bundle = build_reobservation_bundle(
            task_id=TASK_ID,
            target_identity=target_identity,
            scene_id=scene_id,
            frame=max(frames),
            captured_at_utc=_utc_now(),
            images=images,
            occupancy={
                "status": occupancy_status,
                "source": "live target binding / occupancy re-observation",
                "evidence_count": len(attempts),
                "assessment": assessment,
            },
            ego_state=current,
            provenance={
                "source": "vln.binding.scene production re-observation",
                "fresh_capture": True,
                "recovery_used": binding_run.get("recovery") is not None,
                "depth_available": False,
                "limitation": "this camera-only binding path records RGB evidence; depth is not available",
            },
            depth_available=False,
        )
        prior = run.get("entry_after_bundle")
        valid, reasons = validate_reobservation_bundle(
            observation_bundle,
            target_identity=target_identity,
            scene_id=scene_id,
            prior_bundle=prior if isinstance(prior, dict) else None,
            max_age_s=300.0,
        )
        if not valid:
            return {
                "outcome": "UNKNOWN",
                "failure_reason": "re-observation evidence failed validation: "
                + ", ".join(reasons),
                "observation": observation_bundle,
                "summary": {
                    "ok": False,
                    "reason": "invalid_reobservation_evidence",
                    "reasons": list(reasons),
                },
                "artifact_refs": [str(dirs["target_binding"] / "reobserve")],
            }
        run["last_reobservation_bundle"] = observation_bundle
        return {
            "outcome": "OK" if ok else "UNKNOWN",
            "failure_reason": None if ok else binding_run.get("reason"),
            "observation": observation_bundle,
            "summary": {
                "ok": ok,
                "recovery_used": binding_run.get("recovery") is not None,
                "reason": binding_run.get("reason"),
                "observation_bundle_id": observation_bundle["bundle_id"],
                "frame": observation_bundle["frame"],
                "occupancy": occupancy_status,
            },
            "artifact_refs": [str(dirs["target_binding"] / "reobserve")],
        }

    executors = {
        "vln.task.understanding": task_understanding,
        "vln.binding.scene": bind_target,
        "vln.scene.reobserve": reobserve,
        "vln.approach.endpoint_plan": plan_approach,
        "vln.verification.live_target": verify_target,
        "vln.verification.alignment": verify_alignment,
        "vln.verification.entry": verify_entry,
        "vln.verification.final": verify_final,
        "vln.verification.completion_gate": completion_gate,
    }
    motion_stages = {
        "vln.motion.approach": (execute_approach, "approach"),
        "vln.motion.alignment": (align_vehicle, "alignment"),
        "vln.motion.entry": (enter_bay, "entry"),
        "vln.motion.refinement": (refine_pose, "refinement"),
    }
    simulation_motion = ctx.get("simulation_motion")
    for skill_id, (stage, name) in motion_stages.items():
        if simulation_motion is not None:
            executors[skill_id] = SimulationMotionDelegate(
                stage,
                stage_name=name,
                link=ctx.get("link"),
            )
        else:
            executors[skill_id] = KernelMotionDelegate(link, stage, stage_name=name)
    return executors


if __name__ == "__main__":
    sys.exit(main())
