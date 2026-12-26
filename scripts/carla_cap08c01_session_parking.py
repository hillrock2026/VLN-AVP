#!/usr/bin/env python3
"""M1-VLN-AVP-CAP-08C-01: Session-centric end-to-end parking.

One Agent-Kernel Session is the only task lifecycle. This script is a session
driver, not a second runtime:

    user instruction + one Kernel Session
      -> real Taichu goal understanding through planner.plan
      -> parking-domain state written to the Kernel Context
      -> real Taichu target verification
      -> existing Entry / Pose Refinement / Final Verification / Completion Gate
      -> PARKING_COMPLETED

Parking-domain progress is carried in Context (``domain.parking``) and updated
through ``session.context.update`` (stage transitions), ``planner.plan`` and
``parking.move`` domain snapshots. There is no separate task lifecycle
object, task ID or second runtime.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_cap07b04_entry as entry04  # noqa: E402
import carla_cap07b05_refine as refine05  # noqa: E402
import carla_cap07b06_final_verify as final06  # noqa: E402
import carla_cap08b01_planner_navigation as bridge_runner  # noqa: E402
import carla_vln_bind_target as binder  # noqa: E402
import carla_vln_navigate as nav01e  # noqa: E402
from vln.carla.goal import GoalSpec, evaluate_goal  # noqa: E402
from vln.carla.ground_plane_region import (  # noqa: E402
    GroundPlaneRegion,
    project_ground_plane_region,
    write_ground_plane_model_overlay,
)
from vln.carla.image_annotate import (  # noqa: E402
    draw_polygon,
    draw_polyline,
)
from vln.carla.observation import write_rgb_png  # noqa: E402
from vln.carla.occlusion_geometry import REGION_CRITICAL, convex_hull  # noqa: E402
from vln.carla.parking_entities import (  # noqa: E402
    CameraPose,
    EgoPose2D,
    bay_entity,
    polygon_area,
    project_bay,
    project_point,
)
from vln.carla.parking_verdict import BAY03_ID  # noqa: E402
from vln.carla.target_view_selection import (  # noqa: E402
    CapturedView,
    captured_view_is_independent,
    select_verification_views_from_ego,
)
from vln.ipc.envelope import Request  # noqa: E402
from vln.nav.binding_runtime import load_binding_artifact  # noqa: E402
from vln.observability.trace import span  # noqa: E402
from vln.parking.autonomous import (  # noqa: E402
    ApproachState,
    AutonomousParkingStage,
    REQUEST_FAILED,
    REQUEST_SKIPPED,
    REQUEST_SUCCESS,
    VerificationObservation,
    approach_state_from_result,
    observations_still_needed,
    verification_continuation_decision,
    verify_target,
)
from vln.parking.session_decision import (  # noqa: E402
    GoalUnderstandingAction,
    GoalUnderstandingParseError,
    SessionDecisionParseError,
    build_goal_understanding_prompt,
    build_session_decision_prompt,
    evaluate_goal_understanding,
    evaluate_session_decision,
    parse_goal_understanding,
    parse_session_decision,
)
from vln.vlm.host_planner_client import (  # noqa: E402
    HostPlannerError,
    HostPlannerModelClient,
)
from vln.vlm.image_provenance import summarize_image_provenance  # noqa: E402

TASK_ID = "cap08c-01"
OUTPUT = REPO_ROOT / "docs/evidence/vln-carla-cap-08c-01"
KERNEL_HOST = Path(
    "/home/gaosong/workspace/Agentic_Program/m1-cap08b02-build/kernel_host"
)
BINDING_JSON = REPO_ROOT / "docs/evidence/cap07a/A/binding.json"
APPROACH_RESULT = REPO_ROOT / "docs/evidence/cap07b-01-w4-4096/result.json"
VERIFICATION_JSON = (
    REPO_ROOT / "docs/evidence/vln-carla-cap-07b-02/verification.json"
)
ENTRY_AUTHORIZATION = (
    REPO_ROOT / "docs/evidence/vln-carla-cap-07b-02/entry_authorization.json"
)
ALIGNMENT_RESULT = (
    REPO_ROOT / "docs/evidence/vln-carla-cap-07b-03/result.json"
)
ALIGNMENT_AUTHORIZATION = (
    REPO_ROOT / "docs/evidence/vln-carla-cap-07b-03/alignment_authorization.json"
)
GEOMETRY_PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"

DEFAULT_VIEWS = (
    ("view_a", (-5.0, -1.0, 1.6), -12.0, -25.0, 110.0),
    ("view_b", (-5.0, -0.2, 2.0), -20.0, -55.0, 110.0),
)
GOAL_VIEWS = (
    ("goal_a", (0.0, 0.0, 2.0), -5.0, 0.0, 100.0),
    ("goal_b", (-4.0, 0.0, 2.0), -10.0, -20.0, 100.0),
)
MAX_VERIFICATION_ATTEMPTS = 2
STOP_SPEED_MPS = 0.25
# Covers the measured 1.504 px r3 view_b clip without accepting view_c's
# 1500+ px miss; the raw polygon and per-corner clip distances are preserved.
VERIFICATION_EDGE_MARGIN_PX = 2.0
VERIFICATION_CRITICAL_OCCLUSION_MAX = 0.10
#: Bay-mouth views are a verification-only escalation: they place the camera
#: near the open end of the row so a vehicle parked in a neighbouring row does
#: not project into the target's visual region. Every view still passes the
#: same projection, occlusion, independence and occupancy gates.
VERIFICATION_ALLOW_MOUTH_VIEWS = True
# Bounded spare candidates per attempt for the case where a selected synthetic
# pose is rejected by the measured camera pose. Captures stay bounded by the
# attempt budget and this reserve.
VERIFICATION_CANDIDATE_RESERVE = 2
NO_INDEPENDENT_ACTUAL_VIEW = "no_independent_actual_view"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _json_clean(value):
    return json.loads(json.dumps(value, ensure_ascii=False, default=list))


def _context_payload(state: dict) -> dict:
    """Compact parking-domain state for Kernel Context (not raw evidence)."""

    stage_status = {}
    for name, result in (state.get("stage_results") or {}).items():
        if isinstance(result, dict):
            stage_status[name] = {
                "ok": bool(result.get("ok")),
                "reason": result.get("reason") or result.get("source"),
            }
    goal = state.get("goal_understanding") or {}
    verification = state.get("target_verification") or {}
    final = state.get("final_verification") or {}
    gate = state.get("completion_gate") or {}
    last = state.get("last_execution") or {}
    last_state = last.get("final_state") or {}
    payload = {
        "session_id": state.get("session_id"),
        "instruction": state.get("instruction"),
        "target": state.get("target"),
        "current_stage": state.get("current_stage"),
        "completed_stages": list(state.get("completed_stages") or ()),
        "stage_status": stage_status,
        "goal_understanding": {
            key: goal.get(key)
            for key in ("task_type", "target", "identity_clear", "decision")
            if key in goal
        },
        "target_verification": {
            key: verification.get(key)
            for key in (
                "stage",
                "identity_verified",
                "occupancy_verified",
                "evidence_sufficient",
                "target_confirmed",
                "conflict",
                "reasons",
                "evidence_summary",
            )
            if key in verification
        },
        "recovery_state": state.get("recovery_state"),
        "last_execution": {
            "stage": last.get("stage"),
            "final_state": {
                key: last_state.get(key)
                for key in ("x", "y", "yaw_deg", "yaw_rad", "speed")
                if key in last_state
            },
            "kernel_correlation_count": len(
                last.get("kernel_correlations") or ()
            ),
        },
        "final_verification": (
            {
                key: final.get(key)
                for key in (
                    "decision",
                    "verification_passed",
                    "checks_passed",
                    "checks_total",
                    "reasons",
                )
                if key in final
            }
            or None
        ),
        "completion_gate": (
            {
                key: gate.get(key)
                for key in (
                    "decision",
                    "gate_decision",
                    "parking_completed",
                    "decision_id",
                    "verifier_result_sha256",
                )
                if key in gate
            }
            or None
        ),
    }
    historical = state.get("historical_experience")
    if isinstance(historical, dict):
        payload["historical_experience"] = historical
    binding_recovery = state.get("binding_recovery")
    if isinstance(binding_recovery, dict):
        payload["binding_recovery"] = binding_recovery
    assessment = state.get("target_occupancy_assessment")
    if isinstance(assessment, dict):
        payload["target_occupancy_assessment"] = assessment
    return payload


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _sha256_file(path: str | Path) -> str:
    import hashlib

    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _host_evidence(path: Path) -> dict:
    return {
        "path": str(path),
        "sha256": _sha256_file(path),
        "size": path.stat().st_size,
        "mtime": datetime.fromtimestamp(
            path.stat().st_mtime, tz=timezone.utc
        ).isoformat(),
        "build_dir": str(path.parent),
    }


def _project_occluder_hulls(
    local, camera_pose, fov: float, width: int, height: int
) -> list[dict]:
    hulls: list[dict] = []
    for box in local.occluders:
        points = []
        for x, y, z in box.corners:
            projected = project_point(
                camera_pose,
                (x, y, z),
                fov_deg=fov,
                width=width,
                height=height,
            )
            if projected is not None:
                points.append((projected[0], projected[1]))
        hull = convex_hull(points)
        if len(hull) >= 3:
            hulls.append(
                {
                    "actor_id": box.actor_id,
                    "role_name": box.role_name,
                    "type_id": box.type_id,
                    "hull": hull,
                }
            )
    return hulls


def _target_intrusion_metrics(entity, local, projected, camera_pose, fov):
    intrusions = binder._project_vehicle_intrusions(
        local.occluders,
        camera_pose,
        fov,
        entity=entity,
        target_bbox=projected.bbox,
    )
    bay_area = polygon_area(entity.polygon)
    max_intrusion = 0.0
    max_visual = 0.0
    actor_ids: list[int] = []
    for item in intrusions:
        intrusion = float(item.get("intrusion_3d_ratio") or 0.0)
        visual = float(item.get("visual_overlap_2d_ratio") or 0.0)
        max_intrusion = max(max_intrusion, intrusion)
        max_visual = max(max_visual, visual)
        if intrusion >= 0.10:
            actor_ids.append(int(item["actor_id"]))
    return {
        "target_intrusion_ratio": round(max_intrusion, 6),
        "visual_overlap_2d_ratio": round(max_visual, 6),
        "intrusion_actor_ids": tuple(actor_ids),
        "bay_area_m2": round(bay_area, 6),
    }


def _critical_image_quality(occlusion_meta: dict) -> tuple[str, tuple[str, ...], dict | None]:
    region = (occlusion_meta.get("regions") or {}).get(REGION_CRITICAL) or {}
    quality = region.get("image_quality")
    if not isinstance(quality, dict):
        return "FAIL", ("ROI_TOO_SMALL",), None
    return (
        str(quality.get("status") or "FAIL"),
        tuple(str(item) for item in (quality.get("reason_codes") or ())),
        quality,
    )


def _draw_occluder_hulls(buffer, width, height, hulls) -> None:
    for item in hulls:
        draw_polyline(
            buffer,
            width,
            height,
            item["hull"],
            (150, 150, 150),
            thickness=1,
        )


def _write_diagnostic_overlay(
    frame,
    out_dir: Path,
    observation_id: str,
    projected,
    ground_region: GroundPlaneRegion,
    occluder_hulls,
    label: str,
) -> tuple[str, str]:
    buffer = bytearray(frame.rgb)
    if all(
        math.isfinite(float(value))
        for corner in projected.corners
        for value in corner
    ):
        draw_polygon(
            buffer,
            frame.width,
            frame.height,
            projected.corners,
            (0, 140, 190),
            fill_alpha=0,
            thickness=1,
        )
    _draw_occluder_hulls(buffer, frame.width, frame.height, occluder_hulls)
    if ground_region.valid:
        draw_polygon(
            buffer,
            frame.width,
            frame.height,
            ground_region.polygon,
            (0, 210, 255),
            fill_alpha=24,
            thickness=2,
        )
    path = out_dir / f"{observation_id}_diagnostic_{frame.frame_id}.png"
    write_rgb_png(str(path), bytes(buffer), frame.width, frame.height)
    return str(path), _sha256_file(path)


def _write_model_overlay(
    frame,
    out_dir: Path,
    observation_id: str,
    ground_region: GroundPlaneRegion,
    occluder_hulls,
    label: str,
) -> tuple[str | None, str | None]:
    if not ground_region.valid:
        return None, None
    path = out_dir / f"{observation_id}_overlay_{frame.frame_id}.png"
    return write_ground_plane_model_overlay(
        bytes(frame.rgb),
        frame.width,
        frame.height,
        ground_region,
        occluder_hulls,
        label,
        path,
    )


def _capture_view(
    session,
    ego,
    out_dir: Path,
    *,
    observation_id: str,
    view_name: str,
    offset: tuple[float, float, float],
    pitch: float,
    yaw: float,
    fov: float,
    overlay: bool,
    label: str = "A",
    target_bay_id: str = BAY03_ID,
    edge_margin_px: float = VERIFICATION_EDGE_MARGIN_PX,
) -> dict:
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
    with span(
        "vision.sha256",
        metadata={"purpose": "raw", "path": str(raw_path)},
    ) as sha_span:
        raw_sha256 = _sha256_file(raw_path)
        sha_span.set(bytes=os.path.getsize(raw_path))
    record = {
        "observation_id": observation_id,
        "view": view_name,
        "frame_id": frame.frame_id,
        "raw_image": raw_path,
        "raw_image_sha256": raw_sha256,
        "camera": camera_meta,
        "ego": ego_meta,
        "camera_offset": list(offset),
        "camera_pitch": pitch,
        "camera_yaw": yaw,
        "fov": fov,
        "overlay_image": None,
        "overlay_image_sha256": None,
        "diagnostic_image": None,
        "diagnostic_image_sha256": None,
        "projection": None,
        "ground_plane_region": None,
        "occlusion": None,
        "occlusion_verified": False,
        "occluder_unknown": True,
        "critical_occluded_ratio": None,
        "boundary_occluded_ratio": None,
        "surface_occluded_ratio": None,
        "upper_occluded_ratio": None,
        "target_intrusion_ratio": 0.0,
        "visual_overlap_2d_ratio": 0.0,
        "intrusion_actor_ids": (),
        "image_quality_status": "UNKNOWN",
        "image_quality_reasons": (),
        "image_quality": None,
        "request_attempted": False,
        "model_called": False,
        "request_status": "PENDING",
        "skip_reason": "",
        "reasons": [],
        "view_signature": json.dumps(
            {
                "x": round(camera_pose.x, 3),
                "y": round(camera_pose.y, 3),
                "z": round(camera_pose.z, 3),
                "yaw": round(camera_pose.yaw_deg, 3),
                "pitch": round(camera_pose.pitch_deg, 3),
                "offset": list(offset),
            },
            sort_keys=True,
        ),
    }
    if not overlay:
        return record

    entity = bay_entity(target_bay_id)
    with span(
        "vision.overlay",
        metadata={
            "observation_id": observation_id,
            "view": view_name,
            "width": frame.width,
            "height": frame.height,
            "fov": fov,
            "edge_margin_px": edge_margin_px,
        },
    ) as overlay_span:
        projected = project_bay(
            entity,
            camera_pose,
            fov_deg=fov,
            width=binder.CAM_W,
            height=binder.CAM_H,
            floor_z=binder.FLOOR_Z,
            ego=ego_pose,
            edge_margin_px=edge_margin_px,
        )
        record["projection"] = {
            "bay_id": projected.entity.bay_id,
            "slot_node_id": projected.entity.slot_node_id,
            "all_in_frame": projected.all_in_frame,
            "visible_corners": projected.visible_corners,
            "edge_margin_px": projected.edge_margin_px,
            "edge_clip_px": [
                round(value, 3) if math.isfinite(value) else None
                for value in projected.edge_clip_px
            ],
            "in_frame_ratio": round(projected.in_frame_ratio, 6),
            "corners": [
                [
                    round(float(u), 3) if math.isfinite(float(u)) else None,
                    round(float(v), 3) if math.isfinite(float(v)) else None,
                ]
                for u, v in projected.corners
            ],
        }
        overlay_span.set(
            all_in_frame=projected.all_in_frame,
            visible_corners=projected.visible_corners,
            in_frame_ratio=round(projected.in_frame_ratio, 6),
            max_edge_clip_px=round(
                max(
                    (value for value in projected.edge_clip_px if math.isfinite(value)),
                    default=0.0,
                ),
                3,
            ),
        )

        ground_region = project_ground_plane_region(
            entity.polygon,
            camera_pose,
            fov_deg=fov,
            width=frame.width,
            height=frame.height,
            floor_z=binder.FLOOR_Z,
        )
        record["ground_plane_region"] = ground_region.metadata()
        overlay_span.set(
            ground_plane_region_status=(
                "VALID" if ground_region.valid else "INVALID"
            ),
            ground_plane_region_reason=ground_region.reason,
            ground_plane_region_area_px=round(ground_region.area_px, 3),
            ground_plane_region_all_vertices_in_frame=(
                ground_region.all_vertices_in_frame
            ),
        )

        local = None
        occluder_hulls: list[dict] = []
        try:
            local, occlusion_meta, occluder_unknown = (
                binder._measure_local_occlusion(
                    session,
                    ego,
                    frame,
                    camera_pose,
                    entity,
                    fov,
                    include_ego=True,
                )
            )
            record["occlusion"] = occlusion_meta
            record["occlusion_verified"] = bool(local.verified)
            record["occluder_unknown"] = bool(occluder_unknown)
            record["critical_occluded_ratio"] = local.critical_occluded_ratio
            record["boundary_occluded_ratio"] = local.boundary_occluded_ratio
            record["surface_occluded_ratio"] = local.surface_occluded_ratio
            record["upper_occluded_ratio"] = local.upper_occluded_ratio
            record.update(
                _target_intrusion_metrics(
                    entity, local, projected, camera_pose, fov
                )
            )
            quality_status, quality_reasons, quality = _critical_image_quality(
                occlusion_meta
            )
            record["image_quality_status"] = quality_status
            record["image_quality_reasons"] = quality_reasons
            record["image_quality"] = quality
            occluder_hulls = _project_occluder_hulls(
                local, camera_pose, fov, frame.width, frame.height
            )
            record["occluder_hulls"] = [
                {
                    "actor_id": item["actor_id"],
                    "role_name": item["role_name"],
                    "type_id": item["type_id"],
                    "hull": [
                        [round(point[0], 2), round(point[1], 2)]
                        for point in item["hull"]
                    ],
                }
                for item in occluder_hulls
            ]
            diagnostic_path, diagnostic_sha = _write_diagnostic_overlay(
                frame,
                out_dir,
                observation_id,
                projected,
                ground_region,
                occluder_hulls,
                label,
            )
            record["diagnostic_image"] = diagnostic_path
            record["diagnostic_image_sha256"] = diagnostic_sha
        except Exception as error:
            record["occlusion_error"] = f"{type(error).__name__}: {error}"
            record["occlusion_verified"] = False
            record["occluder_unknown"] = True
            record["image_quality_status"] = "FAIL"
            record["image_quality_reasons"] = (
                f"occlusion_measurement_error:{type(error).__name__}",
            )
            record["image_quality"] = {"status": "FAIL", "reason_codes": list(record["image_quality_reasons"])}

        skip_reason = None
        if not projected.all_in_frame:
            skip_reason = "target_not_fully_visible"
        elif local is None or not local.verified:
            skip_reason = "occlusion_unverified"
        elif local.critical_occluded_ratio >= VERIFICATION_CRITICAL_OCCLUSION_MAX:
            skip_reason = "target_region_occluded"
        elif record["image_quality_status"] != "PASS":
            skip_reason = "image_quality_failed"
        elif not ground_region.valid:
            skip_reason = f"ground_plane_region_invalid:{ground_region.reason}"
        elif not ground_region.all_vertices_in_frame:
            skip_reason = "ground_plane_region_partially_clipped"

        if skip_reason is not None:
            record["reasons"] = [skip_reason]
            record["skip_reason"] = skip_reason
            record["request_status"] = REQUEST_SKIPPED
            record["request_attempted"] = False
            record["model_called"] = False
            overlay_span.set_status("incomplete")
            return record

        overlay_path, overlay_sha = _write_model_overlay(
            frame,
            out_dir,
            observation_id,
            ground_region,
            occluder_hulls,
            label,
        )
        if overlay_path is None:
            record["reasons"] = ["target_not_visible"]
            record["skip_reason"] = "target_not_visible"
            record["request_status"] = REQUEST_SKIPPED
            record["request_attempted"] = False
            record["model_called"] = False
            overlay_span.set_status("error")
            return record
        record["overlay_image"] = overlay_path
        record["overlay_image_sha256"] = overlay_sha
        try:
            record["overlay_provenance"] = {
                "schema": "vln.carla.overlay_provenance.v1",
                "observation_id": observation_id,
                "view": view_name,
                "frame_id": int(frame.frame_id),
                "target_bay_id": target_bay_id,
                "camera_actor_id": camera_meta.get("actor_id"),
                "camera_role_name": camera_meta.get("role_name"),
                "camera_pose": dict(camera_meta.get("world_transform") or {}),
                "camera_fov": fov,
                "image_width": int(frame.width),
                "image_height": int(frame.height),
                "ground_plane_polygon_world": [
                    [round(float(x), 4), round(float(y), 4)]
                    for x, y in entity.polygon
                ],
                "ground_plane_region": record["ground_plane_region"],
                "overlay_path": overlay_path,
                "overlay_encoding": "image/png",
                "overlay_file_sha256": overlay_sha,
                "overlay_file_bytes": os.path.getsize(overlay_path),
                "source_raw_image": record["raw_image"],
                "source_raw_image_sha256": record["raw_image_sha256"],
            }
        except Exception as error:  # evidence must not block the model request
            record["overlay_provenance"] = {
                "provenance_status": "UNAVAILABLE",
                "error": f"{type(error).__name__}: {error}",
            }
        record["reasons"] = []
        record["skip_reason"] = ""
        overlay_span.set(
            overlay_bytes=os.path.getsize(overlay_path),
            overlay_sha256=overlay_sha,
        )
    return record


def _verification_observation(
    record: dict,
    *,
    binding,
    decision=None,
    parse_ok: bool,
    request_ok: bool,
    model_request_id: str,
    server_response_id: str | None,
    model_text: str,
    reasons: tuple[str, ...] = (),
    label: str = "A",
) -> VerificationObservation:
    verification = None if decision is None else decision.verification
    projection = record.get("projection") or {}
    entity_bay_id = projection.get("bay_id") or binding.bay_id
    selected_label = (
        "" if verification is None else verification.selected
    )
    return VerificationObservation(
        observation_id=record["observation_id"],
        entity_bay_id=entity_bay_id,
        image_path=record["overlay_image"] or record["raw_image"],
        image_sha256=(
            record["overlay_image_sha256"] or record["raw_image_sha256"]
        ),
        raw_image_path=record["raw_image"],
        raw_image_sha256=record["raw_image_sha256"],
        frame_id=int(record["frame_id"]),
        captured_at=_utc_now(),
        pose={
            "x": float(record["ego"]["x"]),
            "y": float(record["ego"]["y"]),
            "yaw": float(record["ego"]["yaw"]),
        },
        camera={
            "x": float(record["camera"]["world_transform"]["x"]),
            "y": float(record["camera"]["world_transform"]["y"]),
            "z": float(record["camera"]["world_transform"]["z"]),
            "yaw": float(record["camera"]["world_transform"]["yaw"]),
            "pitch": float(record["camera"]["world_transform"]["pitch"]),
        },
        view_signature=record["view_signature"],
        view_name=str(record.get("view") or ""),
        model_request_id=model_request_id,
        server_response_id=server_response_id,
        model_text=model_text,
        selected_label=selected_label,
        occupancy=(
            "unknown" if verification is None else verification.occupancy
        ),
        boundary_clear=bool(
            verification is not None and verification.boundary_clear
        ),
        occluded=bool(verification is not None and verification.occluded),
        evidence_sufficient=bool(
            verification is not None and verification.evidence_sufficient
        ),
        identity_verified=bool(
            request_ok
            and parse_ok
            and selected_label == label
            and entity_bay_id == binding.bay_id
            and projection.get("all_in_frame")
        ),
        identity_mismatch=bool(
            projection.get("all_in_frame")
            and entity_bay_id != binding.bay_id
        ),
        parse_ok=parse_ok,
        request_ok=request_ok,
        request_status=str(record.get("request_status") or ""),
        request_attempted=bool(record.get("request_attempted", False)),
        model_called=bool(record.get("model_called", False)),
        skip_reason=str(record.get("skip_reason") or ""),
        all_corners_in_frame=bool(projection.get("all_in_frame", False)),
        in_frame_ratio=float(projection.get("in_frame_ratio", 0.0)),
        edge_clip_px=tuple(
            float(value)
            for value in (projection.get("edge_clip_px") or ())
            if value is not None
        ),
        image_quality_status=str(
            record.get("image_quality_status") or "UNKNOWN"
        ),
        image_quality_reasons=tuple(
            record.get("image_quality_reasons") or ()
        ),
        occlusion_verified=bool(record.get("occlusion_verified", False)),
        occluder_unknown=bool(record.get("occluder_unknown", True)),
        critical_occluded_ratio=record.get("critical_occluded_ratio"),
        boundary_occluded_ratio=record.get("boundary_occluded_ratio"),
        surface_occluded_ratio=record.get("surface_occluded_ratio"),
        upper_occluded_ratio=record.get("upper_occluded_ratio"),
        occlusion_method=str(
            (record.get("occlusion") or {}).get("method") or ""
        ),
        occlusion_notes=tuple(
            (record.get("occlusion") or {}).get("notes") or ()
        ),
        target_intrusion_ratio=float(
            record.get("target_intrusion_ratio") or 0.0
        ),
        visual_overlap_2d_ratio=float(
            record.get("visual_overlap_2d_ratio") or 0.0
        ),
        intrusion_actor_ids=tuple(
            int(value) for value in (record.get("intrusion_actor_ids") or ())
        ),
        occlusion_metrics=dict(record.get("occlusion") or {}),
        reasons=tuple(reasons),
    )


def _prior_view_evidence(observations, requests) -> list[dict]:
    """Project already-captured verification views into prompt evidence.

    Every view stays a separate entry with its own source, time, quality and
    exclusion reasons. Nothing is merged or overwritten here; the prompt
    renderer reports conflicts between these entries.
    """

    evidence: list[dict] = []
    for index, observation in enumerate(observations):
        request = requests[index] if index < len(requests) else {}
        evidence.append(
            {
                "view": request.get("view"),
                "observation_id": observation.observation_id,
                "frame_id": observation.frame_id,
                "captured_at": observation.captured_at,
                "image_sha256": observation.image_sha256,
                "visible": bool(request.get("visible", True)),
                "pose": dict(observation.pose),
                "camera": dict(observation.camera),
                "view_signature": observation.view_signature,
                "occupancy": observation.occupancy,
                "boundary_clear": observation.boundary_clear,
                "occluded": observation.occluded,
                "evidence_sufficient": observation.evidence_sufficient,
                "identity_verified": observation.identity_verified,
                "identity_mismatch": observation.identity_mismatch,
                "request_status": observation.request_status,
                "evidence_status": observation.evidence_status,
                "skip_reason": observation.skip_reason,
                "selected_label": observation.selected_label,
                "image_quality_status": observation.image_quality_status,
                "target_visibility": observation.target_visibility,
                "occlusion_verified": observation.occlusion_verified,
                "critical_occluded_ratio": observation.critical_occluded_ratio,
                "target_intrusion_ratio": observation.target_intrusion_ratio,
                "evidence_reasons": list(observation.evidence_reasons),
                "model_request_id": observation.model_request_id,
                "server_response_id": observation.server_response_id,
                "context_revision": request.get("context_revision"),
                "status": "accepted" if observation.valid else "excluded",
                "reasons": list(observation.reasons or ()),
                "raw_output_preview": (observation.model_text or "")[:240],
            }
        )
    return evidence


def _session_control(
    host_client,
    capability: str,
    payload: dict,
    request_id: str,
    *,
    session_id: str | None = None,
    expected_revision: int | None = None,
    payload_text: str | None = None,
) -> dict:
    text = (
        payload_text
        if payload_text is not None
        else json.dumps(payload, separators=(",", ":"))
    )
    response = host_client.send(
        Request(
            request_id=request_id,
            capability_id=capability,
            payload=text,
            session_id=session_id,
            expected_context_revision=expected_revision,
        )
    )
    output = None
    if isinstance(response.output, str):
        try:
            output = json.loads(response.output)
        except json.JSONDecodeError:
            output = None
    return {
        "request_id": request_id,
        "capability_id": capability,
        "payload_chars": len(text),
        "payload_bytes": len(text.encode("utf-8")),
        "accepted": response.accepted,
        "submission_status": response.submission_status,
        "observation_status": response.observation_status,
        "session_id": response.session_id,
        "session_state": response.session_state,
        "context_revision": response.context_revision,
        "turn": response.turn,
        "context_before": response.context_before,
        "context_after": response.context_after,
        "error": None if response.error is None else dict(response.error),
        "output": output,
    }


def _write_context_state(
    host_client,
    session_id: str,
    state: dict,
    *,
    status: str,
    request_id: str,
) -> dict:
    """Write the parking-domain snapshot to Context with a revision guard."""

    with span(
        "context.build",
        session_id=session_id,
        metadata={
            "stage": state.get("current_stage"),
            "status": status,
            "completed_stages": list(state.get("completed_stages") or ()),
        },
    ) as build_span:
        raw_payload = _context_payload(state)
        parking_payload = _json_clean(raw_payload)
        parking_text = json.dumps(
            parking_payload, ensure_ascii=False, separators=(",", ":")
        )
        build_span.set(
            parking_chars=len(parking_text),
            parking_bytes=len(parking_text.encode("utf-8")),
            parking_fields=len(parking_payload),
        )
    update_payload = {
        "parking": parking_payload,
        "kind": "stage_transition",
        "status": status,
    }
    payload_text = json.dumps(update_payload, separators=(",", ":"))
    with span(
        "context.update",
        session_id=session_id,
        metadata={
            "stage": state.get("current_stage"),
            "status": status,
            "expected_revision": entry04.CONTEXT_REVISION,
            "payload_chars": len(payload_text),
            "payload_bytes": len(payload_text.encode("utf-8")),
            "parking_chars": len(parking_text),
        },
    ) as update_span:
        response = _session_control(
            host_client,
            "session.context.update",
            update_payload,
            request_id,
            session_id=session_id,
            expected_revision=entry04.CONTEXT_REVISION,
            payload_text=payload_text,
        )
        update_span.set(
            accepted=response.get("accepted"),
            observation_status=response.get("observation_status"),
            context_revision=response.get("context_revision"),
            turn=response.get("turn"),
            error=response.get("error"),
        )
        update_span.set_status(
            "ok"
            if response.get("accepted")
            and response.get("observation_status") == "success"
            else "error"
        )
    if (
        not response["accepted"]
        or response["observation_status"] != "success"
    ):
        raise RuntimeError(
            "session.context.update failed: "
            f"{response.get('error')}"
        )
    context_after = response.get("context_after") or {}
    parked = ((context_after.get("domain") or {}).get("parking"))
    with span(
        "context.verify",
        session_id=session_id,
        metadata={"stage": state.get("current_stage")},
    ) as verify_span:
        expected_parking = _json_clean(parking_payload)
        if (
            "historical_experience" not in expected_parking
            and isinstance(parked, dict)
            and isinstance(parked.get("historical_experience"), dict)
        ):
            # The Kernel preserves a previously injected experience block on
            # ordinary stage updates; tolerate it in the equality check.
            expected_parking["historical_experience"] = parked[
                "historical_experience"
            ]
        actual_parking = _json_clean(parked)
        verify_span.set(
            expected_chars=len(
                json.dumps(
                    expected_parking, ensure_ascii=False, separators=(",", ":")
                )
            ),
            actual_chars=len(
                json.dumps(
                    actual_parking, ensure_ascii=False, separators=(",", ":")
                )
            ),
            matches=actual_parking == expected_parking,
        )
        if actual_parking != expected_parking:
            verify_span.set_status("error")
            raise RuntimeError(
                "Context parking state does not match the written domain state"
            )
    if isinstance(response.get("context_revision"), int):
        entry04.CONTEXT_REVISION = response["context_revision"]
    return response


def _run_goal_understanding(
    *,
    session,
    ego,
    out_dir: Path,
    host_client,
    session_id: str,
    binding,
    vehicle_state: str,
    state: dict,
) -> dict:
    """Real Taichu goal understanding, before any vehicle motion."""

    out_dir.mkdir(parents=True, exist_ok=True)
    attempts = []
    for attempt_index, (name, offset, pitch, yaw, fov) in enumerate(
        GOAL_VIEWS, start=1
    ):
        observation_id = f"goal_{attempt_index:02d}_{name}"
        record = _capture_view(
            session,
            ego,
            out_dir,
            observation_id=observation_id,
            view_name=name,
            offset=offset,
            pitch=pitch,
            yaw=yaw,
            fov=fov,
            overlay=False,
        )
        prompt = build_goal_understanding_prompt(
            instruction=binding.instruction,
            target_bay=binding.bay_id,
            target_slot=binding.slot_node_id,
            binding_status=binding.status,
            vehicle_state=vehicle_state,
            stage=state["current_stage"],
        )
        client = HostPlannerModelClient(
            host_client,
            session_id=session_id,
            context_revision=entry04.CONTEXT_REVISION,
            request_id_prefix=f"cap08c-goal-a{attempt_index}",
            domain={
                "capability": "planner.plan",
                "stage": state["current_stage"],
                "skill": "vln.parking.goal_understanding",
                "attempt": attempt_index,
                "observation_id": observation_id,
                "target": binding.bay_id,
                "target_kind": "车位",
                "route_goal_node_id": binding.slot_node_id,
                "frame_id": record["frame_id"],
                "image_sha256": record["raw_image_sha256"],
                "view": name,
                "parking": _json_clean(_context_payload(state)),
            },
        )
        request_record = {
            "observation_id": observation_id,
            "prompt": prompt,
            "raw_image": record["raw_image"],
            "raw_image_sha256": record["raw_image_sha256"],
            "attempt": attempt_index,
        }
        try:
            raw = client.generate(record["raw_image"], prompt)
            understanding = parse_goal_understanding(raw)
            evaluated = evaluate_goal_understanding(
                understanding,
                expected_bay=binding.bay_id,
                expected_slot=binding.slot_node_id,
            )
            if isinstance(client.context_revision_after, int):
                entry04.CONTEXT_REVISION = client.context_revision_after
            exchange = client.last_exchange
            if exchange is not None:
                output = exchange.output or {}
                server = output.get("server_response") or {}
                request_record.update(
                    {
                        "request_id": exchange.request_id,
                        "planner_request_id": exchange.planner_request_id,
                        "planning_artifact_id": exchange.planning_artifact_id,
                        "context_revision": exchange.context_revision,
                        "final_prompt": output.get("prompt"),
                        "final_prompt_sha256": output.get("prompt_sha256"),
                        "context_selection": output.get("context_selection"),
                        "server_response": server,
                        "model": output.get("model"),
                    }
                )
                server_response_id = server.get("server_response_id")
            else:
                server_response_id = None
            attempt = {
                "attempt": attempt_index,
                "observation": record,
                "request": request_record,
                "raw_output": raw,
                "server_response_id": server_response_id,
                "parsed": understanding.to_metadata(),
                "evaluated": evaluated,
            }
            attempts.append(attempt)
            if evaluated.get("start_session"):
                return {
                    "ok": True,
                    "understanding": understanding.to_metadata(),
                    "evaluated": evaluated,
                    "attempts": attempts,
                    "server_response_id": server_response_id,
                }
            if evaluated.get("safe_stop"):
                return {
                    "ok": False,
                    "safe_stop": True,
                    "understanding": understanding.to_metadata(),
                    "evaluated": evaluated,
                    "attempts": attempts,
                    "reasons": ["goal_understanding_safe_stop"],
                }
            # REQUEST_OBSERVATION: try the next view once.
        except GoalUnderstandingParseError as error:
            request_record["parse_error"] = str(error)
            attempts.append(
                {
                    "attempt": attempt_index,
                    "observation": record,
                    "request": request_record,
                    "error": f"GoalUnderstandingParseError: {error}",
                }
            )
        except HostPlannerError as error:
            request_record["model_error"] = str(error)
            attempts.append(
                {
                    "attempt": attempt_index,
                    "observation": record,
                    "request": request_record,
                    "error": f"HostPlannerError: {error}",
                }
            )
        except Exception as error:
            request_record["error"] = (
                f"{type(error).__name__}: {error}"
            )
            attempts.append(
                {
                    "attempt": attempt_index,
                    "observation": record,
                    "request": request_record,
                    "error": request_record["error"],
                    "traceback": traceback.format_exc(),
                }
            )
    return {
        "ok": False,
        "understanding": None,
        "evaluated": None,
        "attempts": attempts,
        "reasons": ["goal_understanding_not_started"],
    }


def _select_recovery_capture_views(
    session,
    ego,
    binding,
    prior_observations,
    *,
    max_views: int = 2,
    required_observations: int | None = None,
) -> tuple[tuple, dict]:
    entity = bay_entity(binding.bay_id)
    transform = ego.get_transform()
    ego_pose = EgoPose2D(
        transform.location.x,
        transform.location.y,
        transform.rotation.yaw,
    )
    prior_poses = []
    for observation in prior_observations:
        camera = observation.camera
        try:
            prior_poses.append(
                CameraPose(
                    float(camera["x"]),
                    float(camera["y"]),
                    float(camera["z"]),
                    float(camera["yaw"]),
                    float(camera.get("pitch", 0.0)),
                )
            )
        except (KeyError, TypeError, ValueError):
            continue
    try:
        occluders, occluder_unknown = binder._occluder_boxes(
            session, ego, entity, include_ego=True
        )
    except Exception as error:
        return (), {
            "decision": "NO_VALID_VIEW",
            "reason": f"occluder_measurement_error:{type(error).__name__}:{error}",
            "candidate_count": 0,
            "selected": [],
        }
    selected, evaluations, coverage = select_verification_views_from_ego(
        ego=ego_pose,
        entity=entity,
        ego_z=float(transform.location.z),
        floor_z=binder.FLOOR_Z,
        width=binder.CAM_W,
        height=binder.CAM_H,
        occluders=occluders,
        ego_pitch=float(transform.rotation.pitch),
        ego_roll=float(transform.rotation.roll),
        prior_camera_poses=prior_poses,
        max_views=max_views,
        edge_margin_px=VERIFICATION_EDGE_MARGIN_PX,
        critical_limit=VERIFICATION_CRITICAL_OCCLUSION_MAX,
        allow_mouth_views=VERIFICATION_ALLOW_MOUTH_VIEWS,
    )
    views = tuple(
        (
            item.candidate.name,
            item.candidate.offset,
            item.candidate.pitch,
            item.candidate.yaw,
            item.candidate.fov,
        )
        for item in selected
    )
    rejected = sorted(
        (item for item in evaluations if not item.eligible),
        key=lambda item: item.score,
        reverse=True,
    )[:8]
    metadata = {
        "decision": "SELECTED" if selected else "NO_VALID_VIEW",
        "occluder_unknown": bool(occluder_unknown),
        "occluder_count": len(occluders),
        "candidate_count": len(evaluations),
        "selected": [item.to_metadata() for item in selected],
        "rejected_top": [item.to_metadata() for item in rejected],
        "observations_needed": int(
            max_views if required_observations is None else required_observations
        ),
        "candidate_pool_size": len(views),
        "coverage_pass": coverage,
    }
    return views, metadata


def _captured_view_from_record(record: dict) -> CapturedView | None:
    camera = ((record.get("camera") or {}).get("world_transform") or {})
    try:
        camera_pose = CameraPose(
            float(camera["x"]),
            float(camera["y"]),
            float(camera["z"]),
            float(camera["yaw"]),
            float(camera.get("pitch", 0.0)),
        )
        frame_id = int(record["frame_id"])
    except (KeyError, TypeError, ValueError):
        return None
    return CapturedView(
        frame_id=frame_id,
        image_sha256=record.get("overlay_image_sha256")
        or record.get("raw_image_sha256"),
        view_signature=record.get("view_signature"),
        camera=camera_pose,
    )


def _captured_view_from_observation(
    observation: VerificationObservation,
) -> CapturedView | None:
    camera = observation.camera or {}
    try:
        camera_pose = CameraPose(
            float(camera["x"]),
            float(camera["y"]),
            float(camera["z"]),
            float(camera["yaw"]),
            float(camera.get("pitch", 0.0)),
        )
    except (KeyError, TypeError, ValueError):
        return None
    return CapturedView(
        frame_id=observation.frame_id,
        image_sha256=observation.image_sha256,
        view_signature=observation.view_signature,
        camera=camera_pose,
    )


def _run_verification_attempts(
    *,
    session,
    ego,
    out_dir: Path,
    binding,
    approach_live: ApproachState,
    host_client,
    session_id: str,
    state: dict,
    collision_count: int,
    model_client_factory=None,
) -> dict:
    if model_client_factory is not None and not callable(model_client_factory):
        raise TypeError("model_client_factory must be callable or None")
    attempts: list[dict] = []
    last_result = None
    prior_observations: list[VerificationObservation] = []
    prior_captures = [
        view
        for view in (
            _captured_view_from_observation(item)
            for item in prior_observations
        )
        if view is not None
    ]
    independent_capture_count = 0
    for attempt_index in range(1, MAX_VERIFICATION_ATTEMPTS + 1):
        selection = None
        selection_reasons: tuple[str, ...] = ()
        needed = observations_still_needed(prior_observations)
        if attempt_index == 1:
            views = DEFAULT_VIEWS
        else:
            if needed <= 0:
                # The accumulated evidence already satisfies the two-view
                # rule; no further capture can improve the decision.
                break
            views, selection = _select_recovery_capture_views(
                session,
                ego,
                binding,
                prior_observations,
                max_views=min(
                    needed + VERIFICATION_CANDIDATE_RESERVE,
                    len(DEFAULT_VIEWS) + VERIFICATION_CANDIDATE_RESERVE,
                ),
                required_observations=needed,
            )
            if not views:
                selection_reasons = ("no_valid_recovery_view",)
        attempt_dir = out_dir / f"attempt_{attempt_index:02d}"
        attempt_dir.mkdir(parents=True, exist_ok=True)
        observations = []
        requests = []
        actions = []
        attempt_captures = list(prior_captures)
        stopped = entry04._state(session, ego)["speed"] < STOP_SPEED_MPS
        for view_index, (name, offset, pitch, yaw, fov) in enumerate(
            views, start=1
        ):
            if observations_still_needed(
                [*prior_observations, *observations]
            ) <= 0:
                break
            observation_id = f"attempt{attempt_index:02d}_{view_index:02d}_{name}"
            record = _capture_view(
                session,
                ego,
                attempt_dir,
                observation_id=observation_id,
                view_name=name,
                offset=offset,
                pitch=pitch,
                yaw=yaw,
                fov=fov,
                overlay=True,
                target_bay_id=binding.bay_id,
                edge_margin_px=VERIFICATION_EDGE_MARGIN_PX,
            )
            captured = _captured_view_from_record(record)
            if captured is not None:
                independent_actual, independence_reasons = (
                    captured_view_is_independent(captured, attempt_captures)
                )
                attempt_captures.append(captured)
            else:
                independent_actual = False
                independence_reasons = ("camera_pose_unavailable",)
            if record["overlay_image"] is not None and not independent_actual:
                record["reasons"] = [
                    *(record.get("reasons") or ()),
                    *independence_reasons,
                ]
                record["skip_reason"] = NO_INDEPENDENT_ACTUAL_VIEW
                record["request_status"] = REQUEST_SKIPPED
                record["request_attempted"] = False
                record["model_called"] = False
            elif record["overlay_image"] is not None:
                independent_capture_count += 1
            request_record = {
                "observation_id": observation_id,
                "view": name,
                "frame_id": record.get("frame_id"),
                "captured_at": _utc_now(),
                "visible": bool(
                    (record.get("projection") or {}).get("all_in_frame")
                ),
                "request_attempted": bool(
                    record.get("request_attempted", False)
                ),
                "model_called": bool(record.get("model_called", False)),
                "request_status": record.get("request_status", "PENDING"),
                "skip_reason": record.get("skip_reason", ""),
                "evidence_status": None,
                "evidence_reasons": [],
            }
            decision = None
            parse_ok = False
            request_ok = False
            model_text = ""
            server_response_id = None
            reasons: tuple[str, ...] = tuple(record.get("reasons") or ())
            prompt = None
            if record["overlay_image"] is not None and independent_actual:
                record["request_attempted"] = True
                record["model_called"] = True
                record["request_status"] = REQUEST_SUCCESS
                request_record["request_attempted"] = True
                request_record["model_called"] = True
                request_record["request_status"] = REQUEST_SUCCESS
                feedback = (
                    "goal understanding passed; no Entry motion has been "
                    "commanded yet"
                )
                # Only a capture that passed the measured-pose check and has
                # at least one earlier independent capture is described as an
                # independent view. Otherwise the prompt stays neutral.
                if independent_capture_count > 1:
                    feedback += (
                        f"；这是第 {independent_capture_count} 个独立视角，"
                        "必须只依据本帧独立判断，不得照抄上一视角的结论"
                    )
                prior_views = _prior_view_evidence(observations, requests)
                prompt = build_session_decision_prompt(
                    instruction=binding.instruction,
                    target_bay=binding.bay_id,
                    target_slot=binding.slot_node_id,
                    stage="TARGET_VERIFICATION",
                    completed_stages=tuple(
                        state.get("completed_stages") or ()
                    ),
                    recent_feedback=feedback,
                    label="A",
                    prior_views=prior_views,
                    prior_context_revision=entry04.CONTEXT_REVISION,
                )
                client_domain = {
                    "capability": "planner.plan",
                    "stage": "TARGET_VERIFICATION",
                    "skill": "vln.parking.autonomous",
                    "attempt": attempt_index,
                    "observation_id": observation_id,
                    "target": binding.bay_id,
                    "target_kind": "车位",
                    "route_goal_node_id": binding.slot_node_id,
                    "frame_id": record["frame_id"],
                    "image_sha256": record["overlay_image_sha256"],
                    "view": name,
                    "parking": _json_clean(_context_payload(state)),
                }
                if model_client_factory is not None:
                    client = model_client_factory(
                        session_id=session_id,
                        context_revision=entry04.CONTEXT_REVISION,
                        request_id_prefix=(
                            f"cap08c-verify-a{attempt_index}-o{view_index}"
                        ),
                        domain=client_domain,
                    )
                else:
                    client = HostPlannerModelClient(
                        host_client,
                        session_id=session_id,
                        context_revision=entry04.CONTEXT_REVISION,
                        request_id_prefix=(
                            f"cap08c-verify-a{attempt_index}-o{view_index}"
                        ),
                        domain=client_domain,
                    )
                try:
                    model_text = client.generate(
                        record["overlay_image"], prompt
                    )
                    request_ok = True
                    if isinstance(client.context_revision_after, int):
                        entry04.CONTEXT_REVISION = (
                            client.context_revision_after
                        )
                    exchange = client.last_exchange
                    if exchange is not None:
                        output = exchange.output or {}
                        server = output.get("server_response") or {}
                        server_response_id = server.get("server_response_id")
                        server_provenance = (
                            server.get("image_provenance")
                            if isinstance(server.get("image_provenance"), dict)
                            else None
                        )
                        bridge_sha256 = (
                            (server_provenance or {}).get("bridge_image_sha256")
                            or output.get("image_sha256")
                        )
                        provenance_check = summarize_image_provenance(
                            overlay_sha256=record.get("overlay_image_sha256"),
                            bridge_sha256=bridge_sha256,
                            backend_sha256=(server_provenance or {}).get(
                                "backend_input_sha256"
                            ),
                            serialized_sha256=(server_provenance or {}).get(
                                "serialized_image_sha256"
                            ),
                            payload_status=(server_provenance or {}).get(
                                "serialized_status"
                            ),
                            derivation=(server_provenance or {}).get(
                                "derivation"
                            ),
                        )
                        provenance_check.update(
                            episode_id=session_id,
                            observation_id=observation_id,
                            frame_id=record.get("frame_id"),
                            overlay_file_sha256=record.get(
                                "overlay_image_sha256"
                            ),
                        )
                        request_record.update(
                            {
                                "request_id": exchange.request_id,
                                "planner_request_id": exchange.planner_request_id,
                                "planning_artifact_id": exchange.planning_artifact_id,
                                "context_revision": exchange.context_revision,
                                "final_prompt": output.get("prompt"),
                                "final_prompt_sha256": output.get("prompt_sha256"),
                                "prompt_chars": output.get("prompt_chars"),
                                "context_selection": output.get(
                                    "context_selection"
                                ),
                                "projection": (
                                    (output.get("context_selection") or {}).get(
                                        "projection"
                                    )
                                    if isinstance(
                                        output.get("context_selection"), dict
                                    )
                                    else None
                                ),
                                "prior_view_count": len(prior_views),
                                "usage": server.get("usage"),
                                "usage_source": (
                                    "server_response_usage"
                                    if server.get("usage")
                                    else "unavailable"
                                ),
                                "server_response": server,
                                "model": output.get("model"),
                                "http_status": server.get("http_status"),
                                "finish_reason": server.get("finish_reason"),
                                "response_id": server.get("server_response_id"),
                                "assistant_text": model_text,
                                "image_sha256": output.get("image_sha256"),
                                "image_provenance": server_provenance,
                                "image_provenance_check": provenance_check,
                            }
                        )
                    decision = parse_session_decision(model_text, label="A")
                    parse_ok = True
                    action_eval = evaluate_session_decision(
                        decision,
                        expected_label="A",
                        expected_bay=binding.bay_id,
                        observed_bay=record["projection"]["bay_id"],
                    )
                    actions.append(action_eval)
                    record["session_action"] = action_eval
                except SessionDecisionParseError as error:
                    reasons = reasons + (f"parse_error:{error}",)
                    request_record["parse_error"] = str(error)
                    request_record["error_type"] = type(error).__name__
                    request_record["error_message"] = str(error)
                except HostPlannerError as error:
                    reasons = reasons + (f"model_call_failed:{error}",)
                    request_record["model_error"] = str(error)
                    request_record["error_type"] = type(error).__name__
                    request_record["error_message"] = str(error)
                    record["request_status"] = REQUEST_FAILED
                    request_record["request_status"] = REQUEST_FAILED
                except Exception as error:
                    reasons = reasons + (
                        f"verification_exception:{type(error).__name__}:{error}",
                    )
                    request_record["error"] = str(error)
                    request_record["error_type"] = type(error).__name__
                    request_record["error_message"] = str(error)
                    request_record["traceback"] = traceback.format_exc()
                    record["request_status"] = REQUEST_FAILED
                    request_record["request_status"] = REQUEST_FAILED
                record["model_called"] = True
                record["model_text"] = model_text
                record["server_response_id"] = server_response_id
                record["parse_ok"] = parse_ok
                record["prompt"] = prompt
            else:
                reasons = reasons or tuple(record.get("reasons") or ())
                record["request_status"] = REQUEST_SKIPPED
                record["request_attempted"] = False
                record["model_called"] = False
                request_record["request_status"] = REQUEST_SKIPPED
                request_record["request_attempted"] = False
                request_record["model_called"] = False
                request_record["skip_reason"] = record.get("skip_reason") or ""

            observation = _verification_observation(
                record,
                binding=binding,
                decision=decision,
                parse_ok=parse_ok,
                request_ok=request_ok,
                model_request_id=request_record.get("request_id")
                or observation_id,
                server_response_id=server_response_id,
                model_text=model_text or "",
                reasons=reasons,
                label="A",
            )
            record["verification"] = observation.to_metadata()
            record["evidence_status"] = observation.evidence_status
            record["evidence_reasons"] = list(observation.evidence_reasons)
            request_record["reasons"] = list(reasons)
            request_record["verification"] = observation.to_metadata()
            request_record["evidence_status"] = observation.evidence_status
            request_record["evidence_reasons"] = list(
                observation.evidence_reasons
            )
            requests.append(request_record)
            observations.append(observation)
            _write_json(attempt_dir / f"{observation_id}.json", record)

        result = verify_target(
            approach_live,
            [*prior_observations, *observations],
            binding=binding,
            stopped=stopped,
            collision_count=collision_count,
            extra_reasons=selection_reasons,
        )
        last_result = result
        prior_observations.extend(observations)
        prior_captures = attempt_captures
        continuation_ok, continuation_reason = (
            verification_continuation_decision(result, actions)
        )
        continuation = {
            "ok": bool(continuation_ok),
            "reason": continuation_reason,
            "aggregate_stage": result.stage,
            "action_count": len(actions),
            "invalid_action_count": sum(
                1 for action in actions if action.get("valid") is not True
            ),
        }
        attempt_record = {
            "attempt": attempt_index,
            "views": [item.view_name for item in observations],
            "candidate_pool": [name for name, *_ in views],
            "observations_needed": int(needed),
            "observations_still_needed_after": int(
                observations_still_needed(prior_observations)
            ),
            "independent_capture_count": int(independent_capture_count),
            "selection": selection,
            "observations": [item.to_metadata() for item in observations],
            "requests": requests,
            "actions": actions,
            "verification": result.to_metadata(),
            "continuation": continuation,
            "stopped": stopped,
        }
        attempts.append(attempt_record)
        _write_json(attempt_dir / "verification.json", attempt_record)
        if continuation_ok:
            return {
                "ok": True,
                "stage": result.stage,
                "verification": result.to_metadata(),
                "result_object": result,
                "attempts": attempts,
                "continuation": continuation,
                "recovery_used": attempt_index > 1,
            }
        if result.stage == AutonomousParkingStage.TARGET_CONFIRMED:
            # The aggregate confirmed but failed an authoritative safety
            # condition (conflict/identity/coverage/action contradiction).
            break
        if any(action.get("safe_stop") for action in actions):
            break
        if result.conflict:
            break
        if result.stage == AutonomousParkingStage.REJECTED:
            break
    return {
        "ok": False,
        "stage": None if last_result is None else last_result.stage,
        "verification": (
            None if last_result is None else last_result.to_metadata()
        ),
        "result_object": last_result,
        "attempts": attempts,
        "recovery_used": len(attempts) > 1,
    }


def _composite_completion_decision(final: dict) -> dict | None:
    verifier = final.get("verifier") or {}
    gate = final.get("gate") or {}
    if not final.get("final_parking_verified"):
        return None
    if verifier.get("decision") != "FINAL_PARKING_VERIFIED":
        return None
    if gate.get("decision") != "PARKING_COMPLETED" or not gate.get(
        "parking_completed"
    ):
        return None
    return {
        **gate,
        "source": "final_parking_verifier",
        "decision": "FINAL_PARKING_VERIFIED",
        "gate_decision": gate.get("decision"),
        "parking_completed": True,
        "verifier_result_sha256": verifier.get("result_sha256")
        or gate.get("verifier_result_sha256"),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--kernel-host", default=str(KERNEL_HOST))
    parser.add_argument("--output-dir", default=str(OUTPUT))
    parser.add_argument("--python", default=sys.executable)
    parser.add_argument("--max-new-tokens", type=int, default=4096)
    parser.add_argument("--model-timeout", type=float, default=240.0)
    parser.add_argument("--enable-thinking", action="store_true", default=True)
    parser.add_argument("--kernel-exec-timeout-ms", type=int, default=180000)
    parser.add_argument(
        "--session-id", default=f"{TASK_ID}-s1-{int(time.time())}"
    )
    args = parser.parse_args(argv)

    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    entry_dir = output / "entry"
    refine_dir = output / "refinement"
    final_dir = output / "final"
    goal_dir = output / "goal_understanding"
    verification_dir = output / "target_verification"
    for path in (entry_dir, refine_dir, final_dir, goal_dir, verification_dir):
        path.mkdir(parents=True, exist_ok=True)
    started = _utc_now()
    host_exe = Path(args.kernel_host).resolve()
    if not (host_exe.is_file() and os.access(host_exe, os.X_OK)):
        raise SystemExit(f"--kernel-host is not executable: {host_exe}")

    result: dict = {
        "schema": "vln.cap08c01.session_parking.v1",
        "task_id": TASK_ID,
        "session_id": args.session_id,
        "started_utc": started,
        "git": entry04._git_state(),
        "host": _host_evidence(host_exe),
        "user_instruction": None,
        "status": "FAIL",
        "parking_completed": False,
        "completion_level": [],
        "stage_revisions": [],
        "error": None,
    }

    try:
        binding = load_binding_artifact(str(BINDING_JSON))
        if binding.bay_id != "bay03" or binding.slot_node_id != "park_slot":
            raise ValueError(
                f"binding identity is {binding.bay_id}/{binding.slot_node_id}, "
                "expected bay03/park_slot"
            )
        approach_result = json.loads(APPROACH_RESULT.read_text(encoding="utf-8"))
        approach_historical = approach_state_from_result(approach_result)
        if not approach_historical.matches_binding(binding):
            raise ValueError("accepted approach identity does not match binding")
        if approach_result.get("goal_spec", {}).get("node_id") != "park_entry":
            raise ValueError("accepted approach goal is not park_entry")
        alignment_result = json.loads(
            ALIGNMENT_RESULT.read_text(encoding="utf-8")
        )
        alignment_auth = json.loads(
            ALIGNMENT_AUTHORIZATION.read_text(encoding="utf-8")
        )
        if (
            alignment_result.get("status") != "PASS"
            or alignment_result.get("decision") != "ALIGNMENT_COMPLETED"
        ):
            raise ValueError("accepted alignment is not ALIGNMENT_COMPLETED")
        if alignment_auth.get("decision") != "ALIGNMENT_AUTHORIZED":
            raise ValueError("accepted alignment authorization is not valid")
    except Exception as error:
        result["status"] = "BLOCKED"
        result["error"] = f"preconditions: {type(error).__name__}: {error}"
        result["finished_utc"] = _utc_now()
        _write_json(output / "result.json", result)
        print(json.dumps(result, ensure_ascii=False, indent=2)[:5000])
        return 2

    result["user_instruction"] = binding.instruction
    result["binding"] = binding.to_metadata()
    result["approach_source"] = {
        "path": str(APPROACH_RESULT),
        "sha256": _sha256_file(APPROACH_RESULT),
        "approach": approach_historical.to_metadata(),
    }
    result["alignment_source"] = {
        "result_path": str(ALIGNMENT_RESULT),
        "result_sha256": _sha256_file(ALIGNMENT_RESULT),
        "authorization_path": str(ALIGNMENT_AUTHORIZATION),
        "authorization_sha256": _sha256_file(ALIGNMENT_AUTHORIZATION),
        "decision": alignment_result.get("decision"),
    }

    state: dict = {
        "session_id": args.session_id,
        "instruction": binding.instruction,
        "target": {
            "bay_id": binding.bay_id,
            "slot_node_id": binding.slot_node_id,
            "target_id": "bay03",
            "approach_node_id": "park_entry",
        },
        "current_stage": "TARGET_BINDING",
        "completed_stages": [],
        "stage_results": {},
        "goal_understanding": None,
        "target_verification": None,
        "recovery_state": {
            "attempts": 0,
            "max_attempts": MAX_VERIFICATION_ATTEMPTS,
            "used": False,
        },
        "last_execution": None,
        "final_verification": None,
        "completion_gate": None,
    }
    entry04.PARKING_CONTEXT = _context_payload(state)
    entry04.SESSION_ID = args.session_id
    entry04.CONTEXT_REVISION = None
    run_state: dict = {
        "goal": None,
        "verification": None,
        "entry": None,
        "refinement": None,
        "final": None,
        "session": {},
        "failure": None,
        "revisions": [],
    }

    def _set_stage(
        stage: str,
        *,
        completed: list[str] | None = None,
        status: str = "running",
        request_id: str,
        host_client,
    ) -> None:
        state["current_stage"] = stage
        if completed is not None:
            state["completed_stages"] = list(completed)
        entry04.PARKING_CONTEXT = _context_payload(state)
        response = _write_context_state(
            host_client,
            args.session_id,
            state,
            status=status,
            request_id=request_id,
        )
        run_state["revisions"].append(
            {
                "stage": stage,
                "status": status,
                "context_revision": response.get("context_revision"),
                "turn": response.get("turn"),
                "request_id": request_id,
            }
        )

    def _before_entry(**kwargs):
        session = kwargs["session"]
        ego = kwargs["ego"]
        initial_state = kwargs["initial_state"]
        collision_events = kwargs["collision_events"]
        host_client = kwargs["host_client"]

        live_gate = evaluate_goal(
            GoalSpec(
                node_id="park_entry",
                x=float(approach_result["goal_spec"]["x"]),
                y=float(approach_result["goal_spec"]["y"]),
                heading_rad=float(approach_result["goal_spec"]["heading_rad"]),
                distance_tolerance_m=1.5,
                heading_tolerance_rad=math.radians(30.0),
                stop_speed_mps=STOP_SPEED_MPS,
            ),
            nav01e.VehiclePose(
                x=float(initial_state["x"]),
                y=float(initial_state["y"]),
                heading=float(initial_state["yaw_rad"]),
            ),
            speed_mps=float(initial_state["speed"]),
            stopped=float(initial_state["speed"]) < STOP_SPEED_MPS,
        )
        if not live_gate.ok:
            run_state["failure"] = (
                "live pose is not at the accepted approach: "
                + ", ".join(live_gate.reasons)
            )
            _set_stage(
                "TARGET_VERIFICATION",
                status="safe_stop",
                request_id=f"{TASK_ID}-verification-approach-gate",
                host_client=host_client,
            )
            return {
                "ok": False,
                "decision": entry04.EntryStage.SAFE_STOP,
                "reasons": [run_state["failure"]],
            }

        vehicle_state = (
            f"x={initial_state['x']:.3f}, y={initial_state['y']:.3f}, "
            f"yaw={initial_state['yaw_deg']:.3f} deg, "
            f"speed={initial_state['speed']:.3f} m/s, stopped=true"
        )
        goal = _run_goal_understanding(
            session=session,
            ego=ego,
            out_dir=goal_dir,
            host_client=host_client,
            session_id=args.session_id,
            binding=binding,
            vehicle_state=vehicle_state,
            state=state,
        )
        run_state["goal"] = goal
        _write_json(goal_dir / "result.json", goal)
        if not goal.get("ok"):
            run_state["failure"] = (
                "goal understanding did not start the session: "
                + ", ".join(goal.get("reasons") or ())
            )
            state["stage_results"]["TARGET_BINDING"] = {
                "ok": False,
                "reason": run_state["failure"],
            }
            _set_stage(
                "TARGET_BINDING",
                status="blocked",
                request_id=f"{TASK_ID}-goal-understanding-blocked",
                host_client=host_client,
            )
            _session_control(
                host_client,
                "session.close",
                {"session_id": args.session_id},
                f"{TASK_ID}-session-close-goal-blocked",
            )
            return {
                "ok": False,
                "decision": entry04.EntryStage.SAFE_STOP,
                "reasons": [run_state["failure"]],
            }

        state["goal_understanding"] = goal.get("understanding")
        state["stage_results"]["TARGET_BINDING"] = {
            "ok": True,
            "source": "accepted CAP-07A binding",
            "evidence": binding.to_metadata(),
        }
        state["stage_results"]["APPROACH"] = {
            "ok": True,
            "source": "accepted CAP-07B-01 approach",
            "live_pose_gate": live_gate.to_metadata(),
        }
        _set_stage(
            "TARGET_VERIFICATION",
            completed=["TARGET_BINDING", "APPROACH"],
            status="running",
            request_id=f"{TASK_ID}-stage-target-verification",
            host_client=host_client,
        )

        live_pose = {
            "x": round(float(initial_state["x"]), 4),
            "y": round(float(initial_state["y"]), 4),
            "yaw": round(float(initial_state["yaw_deg"]), 4),
        }
        approach_live = replace(
            approach_historical,
            pose=live_pose,
            speed_mps=round(float(initial_state["speed"]), 4),
            source="live verification at restored approach pose",
        )
        verification = _run_verification_attempts(
            session=session,
            ego=ego,
            out_dir=verification_dir,
            binding=binding,
            approach_live=approach_live,
            host_client=host_client,
            session_id=args.session_id,
            state=state,
            collision_count=len(collision_events),
        )
        verification.pop("result_object", None)
        run_state["verification"] = verification
        _write_json(verification_dir / "result.json", verification)
        state["target_verification"] = verification.get("verification")
        state["recovery_state"]["used"] = bool(
            verification.get("recovery_used")
        )
        state["recovery_state"]["attempts"] = len(
            verification.get("attempts") or []
        )
        if verification.get("ok"):
            state["stage_results"]["TARGET_VERIFICATION"] = {
                "ok": True,
                "verification": verification.get("verification"),
                "recovery_used": verification.get("recovery_used"),
            }
            state["stage_results"]["ALIGNMENT"] = {
                "ok": True,
                "source": "accepted CAP-07B-03 alignment",
                "decision": alignment_result.get("decision"),
            }
            _set_stage(
                "ENTRY",
                completed=[
                    "TARGET_BINDING",
                    "APPROACH",
                    "TARGET_VERIFICATION",
                    "ALIGNMENT",
                ],
                status="running",
                request_id=f"{TASK_ID}-stage-entry",
                host_client=host_client,
            )
            return {
                "ok": True,
                "verification": verification.get("verification"),
                "recovery_used": verification.get("recovery_used"),
            }

        run_state["failure"] = "target verification failed"
        state["stage_results"]["TARGET_VERIFICATION"] = {
            "ok": False,
            "verification": verification.get("verification"),
            "attempts": verification.get("attempts"),
        }
        _set_stage(
            "TARGET_VERIFICATION",
            status="safe_stop",
            request_id=f"{TASK_ID}-stage-target-verification-failed",
            host_client=host_client,
        )
        _session_control(
            host_client,
            "session.close",
            {"session_id": args.session_id},
            f"{TASK_ID}-session-close-verification-failed",
        )
        return {
            "ok": False,
            "decision": entry04.EntryStage.SAFE_STOP,
            "reasons": [run_state["failure"]],
        }

    def _after_entry(**kwargs):
        session = kwargs["session"]
        ego = kwargs["ego"]
        host_client = kwargs["host_client"]
        final_verification = kwargs["final_verification"]
        collision_events = kwargs["collision_events"]
        entry_kernel = tuple(
            {
                "request_id": (record.get("kernel") or {}).get("request_id"),
                "intent_id": (record.get("kernel") or {}).get("intent_id"),
                "execution_status": (record.get("kernel") or {}).get(
                    "execution_status"
                ),
                "session_id": (record.get("kernel") or {}).get("session_id"),
                "context_revision": (record.get("kernel") or {}).get(
                    "context_revision"
                ),
            }
            for record in kwargs.get("round_records") or ()
            if (record.get("kernel") or {}).get("request_id")
        )
        run_state["entry"] = {
            "decision": final_verification.stage,
            "completed": final_verification.completed,
            "final_state": kwargs["final_state"],
            "final_measurement": kwargs["final_measurement"].to_metadata(),
            "final_verification": final_verification.to_metadata(),
            "kernel_correlations": list(entry_kernel),
        }
        if not final_verification.completed:
            run_state["failure"] = "Entry did not complete"
            state["stage_results"]["ENTRY"] = {
                "ok": False,
                "verification": final_verification.to_metadata(),
            }
            _set_stage(
                "ENTRY",
                status="safe_stop",
                request_id=f"{TASK_ID}-stage-entry-failed",
                host_client=host_client,
            )
            return
        state["stage_results"]["ENTRY"] = {
            "ok": True,
            "final_state": kwargs["final_state"],
            "final_measurement": kwargs["final_measurement"].to_metadata(),
            "kernel_correlations": list(entry_kernel),
        }
        state["last_execution"] = {
            "stage": "ENTRY",
            "final_state": kwargs["final_state"],
            "kernel_correlations": list(entry_kernel),
        }
        _set_stage(
            "POSE_REFINEMENT",
            completed=[
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-pose-refinement",
            host_client=host_client,
        )

        refine_kwargs = dict(kwargs)
        refine_kwargs.pop("out_dir", None)
        refine_kwargs["geometry_probe"] = str(GEOMETRY_PROBE)
        outcome = refine05._callback(out_dir=refine_dir, **refine_kwargs)
        refine_result = outcome.get("result") or {}
        run_state["refinement"] = outcome
        refine_ok = bool(
            outcome.get("status") == "PASS"
            and refine_result.get("parking_pose_ready") is True
        )
        state["stage_results"]["POSE_REFINEMENT"] = {
            "ok": refine_ok,
            "decision": outcome.get("decision"),
            "status": outcome.get("status"),
            "final_measurement": refine_result.get("final_measurement"),
            "rounds": refine_result.get("rounds"),
        }
        if not refine_ok:
            run_state["failure"] = "refinement did not reach PARKING_POSE_READY"
            _set_stage(
                "POSE_REFINEMENT",
                status="failed",
                request_id=f"{TASK_ID}-stage-pose-refinement-failed",
                host_client=host_client,
            )
            return
        state["last_execution"] = {
            "stage": "POSE_REFINEMENT",
            "final_state": refine_result.get("final_state"),
            "rounds": refine_result.get("rounds"),
        }
        _set_stage(
            "FINAL_VERIFICATION",
            completed=[
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
                "POSE_REFINEMENT",
            ],
            status="running",
            request_id=f"{TASK_ID}-stage-final-verification",
            host_client=host_client,
        )

        final = final06._run_final_verification(kwargs, outcome, final_dir)
        run_state["final"] = final
        _write_json(final_dir / "session_final.json", final)
        verifier = final.get("verifier") or {}
        verifier_checks = verifier.get("checks") or {}
        state["final_verification"] = {
            "decision": verifier.get("decision"),
            "verification_passed": verifier.get("verification_passed"),
            "checks_passed": sum(
                1 for value in verifier_checks.values() if value is True
            ),
            "checks_total": len(verifier_checks),
            "reasons": verifier.get("reasons"),
        }
        state["stage_results"]["FINAL_VERIFICATION"] = {
            "ok": bool(final.get("final_parking_verified")),
            "verifier": final.get("verifier"),
        }
        composite = _composite_completion_decision(final)
        state["completion_gate"] = composite
        state["stage_results"]["COMPLETION"] = {
            "ok": composite is not None,
            "gate": final.get("gate"),
        }
        if composite is not None:
            state["completed_stages"] = [
                "TARGET_BINDING",
                "APPROACH",
                "TARGET_VERIFICATION",
                "ALIGNMENT",
                "ENTRY",
                "POSE_REFINEMENT",
                "FINAL_VERIFICATION",
                "COMPLETION",
            ]
            state["current_stage"] = "COMPLETED"
            _set_stage(
                "COMPLETED",
                completed=state["completed_stages"],
                status="completed",
                request_id=f"{TASK_ID}-stage-completed",
                host_client=host_client,
            )
        else:
            run_state["failure"] = (
                "final verification or completion gate did not complete"
            )
            _set_stage(
                "FINAL_VERIFICATION",
                status="failed",
                request_id=f"{TASK_ID}-stage-final-verification-failed",
                host_client=host_client,
            )

        run_state["session"]["get"] = _session_control(
            host_client,
            "session.get",
            {"session_id": args.session_id},
            f"{TASK_ID}-session-get",
        )
        run_state["session"]["close"] = _session_control(
            host_client,
            "session.close",
            {"session_id": args.session_id},
            f"{TASK_ID}-session-close",
        )
        run_state["session"]["get_after_close"] = _session_control(
            host_client,
            "session.get",
            {"session_id": args.session_id},
            f"{TASK_ID}-session-get-after-close",
        )

    bridge_state = None
    bridge_stopped = None
    old_env = {}
    try:
        bridge_state = bridge_runner._start_planner_bridge(
            args.python,
            max_new_tokens=args.max_new_tokens,
            model_timeout=args.model_timeout,
            enable_thinking=bool(args.enable_thinking),
            log_path=output / "planner_bridge_stderr.log",
            cwd=REPO_ROOT,
        )
        result["planner_bridge"] = {
            "endpoint": bridge_state["endpoint"],
            "ready": bridge_state["ready"],
            "command_without_token": bridge_state["command_without_token"],
            "token_recorded": False,
            "stderr_log": bridge_state["log_path"],
        }
        env = bridge_runner._planner_env(bridge_state)
        old_env = {
            key: os.environ.get(key)
            for key in (
                "VLN_TAICHU_PLANNER_BRIDGE",
                "VLN_TAICHU_PLANNER_TOKEN",
                "VLN_TAICHU_PLANNER_TIMEOUT_MS",
                "PYTHONPATH",
            )
        }
        os.environ.update(env)

        entry_args = [
            "--host",
            args.host,
            "--port",
            str(args.port),
            "--kernel-host",
            str(host_exe),
            "--output-dir",
            str(entry_dir),
            "--alignment-result",
            str(ALIGNMENT_RESULT),
            "--alignment-authorization",
            str(ALIGNMENT_AUTHORIZATION),
            "--binding-json",
            str(BINDING_JSON),
            "--geometry-probe",
            str(GEOMETRY_PROBE),
            "--kernel-exec-timeout-ms",
            str(args.kernel_exec_timeout_ms),
            "--ttl-s",
            "1800",
        ]
        entry_code = entry04.main(
            entry_args, before_entry=_before_entry, after_entry=_after_entry
        )
        result["entry_exit_code"] = entry_code
        result["entry_result"] = (
            json.loads((entry_dir / "result.json").read_text(encoding="utf-8"))
            if (entry_dir / "result.json").is_file()
            else None
        )
    except Exception as error:
        result["error"] = f"{type(error).__name__}: {error}"
        result["traceback"] = traceback.format_exc()
    finally:
        bridge_stopped = bridge_runner._stop_planner_bridge(bridge_state)
        for key, value in old_env.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value

    result["goal_understanding"] = run_state.get("goal")
    result["verification"] = run_state.get("verification")
    result["entry"] = run_state.get("entry")
    result["refinement"] = run_state.get("refinement")
    result["final"] = run_state.get("final")
    result["session"] = run_state.get("session")
    result["parking_state"] = state
    result["stage_revisions"] = run_state.get("revisions")
    result["planner_bridge_stopped"] = bridge_stopped
    result["parking_completed"] = bool(
        state.get("current_stage") == "COMPLETED"
        and (state.get("completion_gate") or {}).get("parking_completed") is True
    )
    result["status"] = (
        "PASS"
        if result["parking_completed"]
        else "SAFE_STOP"
        if (state.get("current_stage") or "").endswith("STOP")
        else "FAIL"
    )
    if result["parking_completed"]:
        result["completion_level"] = [
            "IMPLEMENTED",
            "UNIT_TESTED",
            "INTEGRATED",
            "REAL_MODEL_VALIDATED",
            "CARLA_TASK_COMPLETED",
        ]
        if (run_state.get("verification") or {}).get("recovery_used"):
            result["completion_level"].append("RECOVERY_VALIDATED")
    result["error"] = result.get("error") or run_state.get("failure")
    result["finished_utc"] = _utc_now()
    _write_json(output / "result.json", result)
    print(
        json.dumps(
            {
                "status": result["status"],
                "session_id": args.session_id,
                "parking_completed": result["parking_completed"],
                "current_stage": state.get("current_stage"),
                "completed_stages": state.get("completed_stages"),
                "goal_understanding": (
                    (run_state.get("goal") or {}).get("evaluated")
                ),
                "verification_stage": (
                    (run_state.get("verification") or {}).get("stage")
                ),
                "final": {
                    "verifier": (
                        (run_state.get("final") or {}).get("verifier") or {}
                    ).get("decision"),
                    "gate": (
                        (run_state.get("final") or {}).get("gate") or {}
                    ).get("decision"),
                },
                "session": {
                    "close": (
                        (run_state.get("session") or {}).get("close") or {}
                    ).get("session_state"),
                    "revision": (
                        (run_state.get("session") or {}).get("get") or {}
                    ).get("context_revision"),
                },
                "error": result["error"],
            },
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0 if result["parking_completed"] else 3


if __name__ == "__main__":
    sys.exit(main())
