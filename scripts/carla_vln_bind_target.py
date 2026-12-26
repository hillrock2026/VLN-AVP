#!/usr/bin/env python3
"""Bind a natural-language parking target to a real scene bay.

One round does exactly this:

    real ego pose + fresh front RGB frame
      -> project the known bay polygons (scene geometry, no model numbers)
      -> overlay neutral candidate regions/letters on the real frame
      -> one real ZDTaichu image request (occupancy per letter + one letter)
      -> strict parse -> system-side visibility/side/vacancy constraints
      -> TargetBinding (bound / ambiguous / not visible / invalidated / refused)

The model never receives a bay id, a coordinate or a ground-truth occupancy. The
only thing it may return is a temporary letter painted on the frame; the letter
is mapped back to ``bay_id``/``slot_node_id`` by the system.

The script is also importable: :func:`run_binding_round` is used by the CAP-07A
experiment orchestrator, which keeps one CARLA session open for multi-round
scenarios. The CLI path spawns its own ego (and optionally one parked car), and
always restores the world settings and destroys its own actors.

Exit codes: 0 bound, 2 non-executable binding, 3 model call failure, 4 setup.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_parking_nav as nav01b  # noqa: E402
from vln.carla import CameraFrame, write_rgb_png  # noqa: E402
from vln.carla.image_annotate import (  # noqa: E402
    annotate_candidates,
    draw_badge,
    draw_line,
)
from vln.carla.parking_entities import (  # noqa: E402
    BAY_ENTITIES,
    CameraPose,
    EgoPose2D,
    bbox_intersection_ratio,
    bay_entity,
    polygon_area,
    polygon_intersection_area,
    project_bay,
    project_bay_volume,
    project_point,
    visible_candidates,
)
from vln.carla.occlusion_geometry import (  # noqa: E402
    OCCLUSION_METHOD_GEOMETRIC_LOS,
    OccluderBox,
    assess_local_occlusion,
)
from vln.carla.parking_verdict import BAY03_CENTER, BAY11_CENTER  # noqa: E402
from vln.carla.parking_geometry import point_in_polygon  # noqa: E402
from vln.carla.parking_scenarios import parked_obstacle_footprint_corners  # noqa: E402
from vln.carla.session import leftover_actors  # noqa: E402
from vln.nav.parking_request import ParkingInstruction, parse_parking_instruction  # noqa: E402
from vln.observability.trace import span  # noqa: E402
from vln.nav.target_binding import (  # noqa: E402
    BindingStatus,
    CandidateObservation,
    TargetBinding,
    parse_binding_artifact,
    parse_binding_decision,
    resolve_target_binding,
)
from vln.nav.binding_recovery import (  # noqa: E402
    EVIDENCE_SOURCE_NORMAL,
    EVIDENCE_SOURCE_RECOVERY,
    EVIDENCE_SOURCES,
    IDENTITY_CONFIRMED,
    IDENTITY_UNKNOWN,
    VISIBILITY_NOT_VISIBLE,
    VISIBILITY_VISIBLE,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
    assess_evidence_acceptance,
)
from vln.nav.image_quality import (  # noqa: E402
    IMAGE_QUALITY_FAIL,
    IMAGE_QUALITY_PASS,
    REASON_ROI_TOO_SMALL,
    analyze_image_quality,
    evaluate_image_quality,
)
from vln.vlm.binding_prompt import (  # noqa: E402
    build_binding_prompt,
    build_target_occupancy_prompt,
)
from vln.vlm.model_client import ModelCallError  # noqa: E402
from vln.vlm.server_client import ZDTaichuServerBackend  # noqa: E402

MAP_NAME = "UndergroundCarPark"
FLOOR_Z = 5.78
CAM_W, CAM_H = 1280, 720
EGO_ROLE = "vln_cap07a_ego"
CAM_ROLE = "vln_cap07a_bind_cam"
PARKED_ROLE_PREFIX = "vln_cap07a_parked_"

DEFAULT_SPAWN = (-5.1, -9.9, 6.7, -75.0)
DEFAULT_CAMERA_OFFSET = (2.4, 0.0, 1.6)
DEFAULT_CAMERA_PITCH = -12.0
DEFAULT_CAMERA_YAW = -40.0
DEFAULT_FOV = 110.0

TARGET_ROI_MARGIN = 10
FULL_IMAGE_SAMPLE_STEP = 3
TARGET_VOLUME_HEIGHT_M = 2.2
MAX_OCCLUDER_DISTANCE_M = 20.0
OCCLUDER_SEARCH_RADIUS_M = 40.0
OCCLUSION_IMAGE_SAMPLE_STEP = 2

BAY_CENTERS = {"bay03": BAY03_CENTER, "bay11": BAY11_CENTER}


class BindingRoundError(RuntimeError):
    """A binding round could not produce a model-backed decision."""

    exit_code = 4


class BindingModelError(BindingRoundError):
    """The real model request failed; no binding was produced."""

    exit_code = 3


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def _sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _finite_or_none(value: float):
    return round(float(value), 3) if math.isfinite(value) else None


def _projection_payload(projected, label: str = "") -> dict:
    corners = [
        [_finite_or_none(u), _finite_or_none(v)] for u, v in projected.corners
    ]
    return {
        "bay_id": projected.entity.bay_id,
        "slot_node_id": projected.entity.slot_node_id,
        "label": label,
        "visible_corners": projected.visible_corners,
        "all_in_frame": projected.all_in_frame,
        "side": projected.side,
        "bearing_deg": round(projected.bearing_deg, 3),
        "distance_m": round(projected.distance_m, 3),
        "corners": corners,
        "center_image": [
            _finite_or_none(projected.center_image[0]),
            _finite_or_none(projected.center_image[1]),
        ],
    }


def _finite_float(value, default: float = 0.0) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


def _optional_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _expand_bbox(
    bbox: tuple[float, float, float, float],
    margin: int,
    width: int,
    height: int,
) -> tuple[float, float, float, float]:
    return (
        max(0.0, bbox[0] - margin),
        max(0.0, bbox[1] - margin),
        min(float(width), bbox[2] + margin),
        min(float(height), bbox[3] + margin),
    )


def _actor_occluder_box(actor, entity) -> OccluderBox | None:
    """Measured vehicle/walker cuboid in world coordinates, or None."""

    transform = actor.get_transform()
    bounding = actor.bounding_box
    half = (
        float(bounding.extent.x),
        float(bounding.extent.y),
        float(bounding.extent.z),
    )
    if not all(math.isfinite(value) and value > 0.0 for value in half):
        return None
    center_location = transform.transform(bounding.location)
    distance = math.hypot(
        center_location.x - entity.center[0],
        center_location.y - entity.center[1],
    )
    return OccluderBox.from_pose(
        actor_id=int(actor.id),
        role_name=str(actor.attributes.get("role_name", "")),
        type_id=str(actor.type_id),
        center=(
            center_location.x,
            center_location.y,
            center_location.z,
        ),
        yaw_deg=float(transform.rotation.yaw),
        pitch_deg=float(transform.rotation.pitch),
        roll_deg=float(transform.rotation.roll),
        half_extents=half,
        distance_m=distance,
    )


def _occluder_boxes(session, ego, entity, *, include_ego: bool = False):
    """Collect every nearby measured dynamic actor that could occlude the bay.

    Only vehicles and walkers are considered; static props and sensors are not
    occluders we can drive into. An unreadable nearby geometry keeps the
    conservative UNKNOWN semantics instead of assuming the view is clear.
    ``include_ego`` is opt-in because the binding camera is normally mounted
    on the ego and the binding path historically excluded it; target
    verification uses it to detect self-occlusion.
    """

    boxes: list[OccluderBox] = []
    occluder_unknown = False
    for actor in session.world.get_actors():
        if actor.id == getattr(ego, "id", None):
            continue
        type_id = str(getattr(actor, "type_id", ""))
        if not (
            type_id.startswith("vehicle.") or type_id.startswith("walker.")
        ):
            continue
        try:
            transform = actor.get_transform()
            distance = math.hypot(
                transform.location.x - entity.center[0],
                transform.location.y - entity.center[1],
            )
        except (RuntimeError, AttributeError, TypeError):
            occluder_unknown = True
            continue
        if distance > OCCLUDER_SEARCH_RADIUS_M:
            continue
        try:
            box = _actor_occluder_box(actor, entity)
        except (RuntimeError, AttributeError, TypeError, ValueError):
            box = None
        if box is None:
            if distance <= MAX_OCCLUDER_DISTANCE_M:
                occluder_unknown = True
            continue
        boxes.append(box)
    if include_ego:
        try:
            ego_box = _actor_occluder_box(ego, entity)
        except (RuntimeError, AttributeError, TypeError, ValueError):
            ego_box = None
        if ego_box is None:
            occluder_unknown = True
        else:
            boxes.append(ego_box)
    boxes.sort(key=lambda item: item.distance_m)
    return boxes, occluder_unknown


def _project_vehicle_intrusions(
    boxes,
    camera_pose: CameraPose,
    fov: float,
    *,
    entity,
    target_bbox: tuple[float, float, float, float],
):
    if not all(math.isfinite(value) for value in target_bbox):
        return []
    bay_area = polygon_area(entity.polygon)
    results = []
    for box in boxes:
        z_overlap = (
            box.z_min < FLOOR_Z + TARGET_VOLUME_HEIGHT_M
            and box.z_max > FLOOR_Z
        )
        intrusion_ratio = 0.0
        if z_overlap and bay_area > 0.0:
            intrusion_ratio = (
                polygon_intersection_area(entity.polygon, box.footprint)
                / bay_area
            )
        projected = []
        for x, y, z in box.corners:
            point = project_point(
                camera_pose,
                (x, y, z),
                fov_deg=fov,
                width=CAM_W,
                height=CAM_H,
            )
            if point is not None:
                projected.append(point)
        projection_ok = len(projected) >= 4
        overlap_ratio = 0.0
        image_bbox = None
        if projection_ok:
            us = [point[0] for point in projected]
            vs = [point[1] for point in projected]
            image_bbox = (min(us), min(vs), max(us), max(vs))
            overlap_ratio = bbox_intersection_ratio(target_bbox, image_bbox)
        if (
            box.distance_m < MAX_OCCLUDER_DISTANCE_M
            or intrusion_ratio > 0.0
            or overlap_ratio >= 0.01
        ):
            results.append(
                {
                    "actor_id": box.actor_id,
                    "type_id": box.type_id,
                    "role_name": box.role_name,
                    "distance_m": round(box.distance_m, 3),
                    "z_overlap": z_overlap,
                    "intrusion_3d_ratio": round(intrusion_ratio, 6),
                    "visual_overlap_2d_ratio": round(overlap_ratio, 6),
                    "image_bbox": (
                        [round(value, 2) for value in image_bbox]
                        if image_bbox is not None
                        else None
                    ),
                    "projection_ok": projection_ok,
                }
            )
    results.sort(
        key=lambda item: (
            -max(
                item["intrusion_3d_ratio"],
                item["visual_overlap_2d_ratio"],
            ),
            item["distance_m"],
        )
    )
    return results


def _region_image_quality(frame, region) -> dict | None:
    """Image-quality decision restricted to one projected region mask."""

    hull = region.image_hull
    bbox = region.image_bbox
    if len(hull) < 3 or bbox is None:
        return None
    roi = (bbox[0] - 2.0, bbox[1] - 2.0, bbox[2] + 2.0, bbox[3] + 2.0)
    try:
        metrics = analyze_image_quality(
            frame.rgb,
            frame.width,
            frame.height,
            roi=roi,
            sample_step=OCCLUSION_IMAGE_SAMPLE_STEP,
            mask_polygons=[hull],
        )
        decision = evaluate_image_quality(metrics, profile="target")
    except ValueError:
        return None
    return {
        "status": decision.status,
        "reason_codes": list(decision.reason_codes),
        "score": round(decision.score, 4),
        "metrics": metrics.to_metadata(),
    }


def _attach_region_image_quality(occlusion_meta: dict, local, frame) -> dict:
    for name, region in local.regions.items():
        occlusion_meta["regions"][name]["image_quality"] = (
            _region_image_quality(frame, region)
        )
    return occlusion_meta


def _measure_local_occlusion(
    session, ego, frame, camera_pose, entity, fov, *, include_ego: bool = False
):
    boxes, occluder_unknown = _occluder_boxes(
        session, ego, entity, include_ego=include_ego
    )
    local = assess_local_occlusion(
        camera_pose=camera_pose,
        polygon=entity.polygon,
        floor_z=FLOOR_Z,
        fov_deg=fov,
        width=frame.width,
        height=frame.height,
        occluders=boxes,
        volume_height_m=TARGET_VOLUME_HEIGHT_M,
        occluder_unknown=occluder_unknown,
    )
    metadata = _attach_region_image_quality(local.to_metadata(), local, frame)
    return local, metadata, occluder_unknown


def _candidate_quality(
    frame,
    *,
    bbox: tuple[float, float, float, float],
    session,
    ego,
    camera_pose: CameraPose,
    fov: float,
    entity,
) -> dict:
    roi = _expand_bbox(bbox, TARGET_ROI_MARGIN, frame.width, frame.height)
    try:
        target_metrics = analyze_image_quality(
            frame.rgb,
            frame.width,
            frame.height,
            roi=roi,
            sample_step=1,
        )
        target_quality = evaluate_image_quality(target_metrics, profile="target")
    except ValueError:
        target_metrics = None
        target_quality = None
    full_metrics = analyze_image_quality(
        frame.rgb,
        frame.width,
        frame.height,
        roi=None,
        sample_step=FULL_IMAGE_SAMPLE_STEP,
    )
    full_quality = evaluate_image_quality(full_metrics, profile="full")
    boxes, _ = _occluder_boxes(session, ego, entity)
    intrusions = _project_vehicle_intrusions(
        boxes,
        camera_pose,
        fov,
        entity=entity,
        target_bbox=bbox,
    )
    local, occlusion_meta, occluder_unknown = _measure_local_occlusion(
        session, ego, frame, camera_pose, entity, fov
    )
    quality_reasons = list(
        target_quality.reason_codes if target_quality is not None else ()
    )
    if target_quality is None:
        quality_reasons.append(REASON_ROI_TOO_SMALL)
    quality_reasons.extend(full_quality.reason_codes)
    status = (
        IMAGE_QUALITY_PASS
        if target_quality is not None
        and target_quality.status == IMAGE_QUALITY_PASS
        and full_quality.status == IMAGE_QUALITY_PASS
        else IMAGE_QUALITY_FAIL
    )
    score = (
        min(target_quality.score, full_quality.score)
        if target_quality is not None
        else 0.0
    )
    return {
        "roi_bbox": list(roi),
        "target_quality": (
            target_quality.to_metadata() if target_quality is not None else None
        ),
        "full_quality": full_quality.to_metadata(),
        "quality_status": status,
        "quality_reasons": list(dict.fromkeys(quality_reasons)),
        "quality_score": round(score, 4),
        "intrusions": intrusions,
        "intrusion_3d_ratio": max(
            (item["intrusion_3d_ratio"] for item in intrusions), default=0.0
        ),
        "visual_overlap_2d_ratio": max(
            (item["visual_overlap_2d_ratio"] for item in intrusions),
            default=0.0,
        ),
        "occluder_unknown": occluder_unknown,
        "occlusion": occlusion_meta,
        "occlusion_verified": local.verified,
        "occlusion_method": OCCLUSION_METHOD_GEOMETRIC_LOS,
        "critical_occluded_ratio": local.critical_occluded_ratio,
        "boundary_occluded_ratio": local.boundary_occluded_ratio,
        "surface_occluded_ratio": local.surface_occluded_ratio,
        "upper_occluded_ratio": local.upper_occluded_ratio,
    }


def _model_line_for_label(model_text: str, label: str) -> str:
    if not model_text:
        return ""
    for line in model_text.splitlines():
        stripped = line.strip()
        if stripped.startswith(f"{label}:") or stripped.startswith(f"{label}："):
            return stripped
    return model_text


def build_normal_binding_evidence(
    record: dict,
    *,
    attempt_index: int,
    view: str,
    target_bay_id: str,
    target_slot_node_id: str,
):
    """Convert one ordinary multi-bay binding round into unified evidence.

    Identity comes from the map projection, occupancy from the real model
    answer. Both the model input (overlay) and the raw CARLA frame are kept.
    """

    projected = next(
        (
            item
            for item in record.get("projected") or []
            if item.get("bay_id") == target_bay_id
        ),
        None,
    )
    if projected is None:
        return None
    binding = record.get("binding") or {}
    candidate = next(
        (
            item
            for item in binding.get("candidates") or []
            if item.get("bay_id") == target_bay_id
        ),
        None,
    )
    label = (
        (candidate or {}).get("label")
        or projected.get("label")
        or ""
    )
    if not label:
        return None
    occupancy = (candidate or {}).get("occupancy")
    if occupancy is None:
        occupancy = (
            (record.get("parse") or {}).get("occupancies", {}).get(
                label, "unknown"
            )
        )
    all_in_frame = bool(projected.get("all_in_frame"))
    visible = bool((candidate or {}).get("visible", all_in_frame))
    identity_status = (
        IDENTITY_CONFIRMED if all_in_frame and visible else IDENTITY_UNKNOWN
    )
    quality = (record.get("candidate_quality") or {}).get(target_bay_id) or {}
    acceptance = assess_evidence_acceptance(
        occupancy=occupancy,
        identity_status=identity_status,
        all_corners_in_frame=all_in_frame,
        image_quality_status=quality.get("quality_status", "UNKNOWN"),
        image_quality_reasons=quality.get("quality_reasons", ()),
        intrusion_3d_ratio=_finite_float(quality.get("intrusion_3d_ratio")),
        visual_overlap_2d_ratio=_finite_float(
            quality.get("visual_overlap_2d_ratio")
        ),
        occluder_unknown=bool(quality.get("occluder_unknown")),
        occlusion_verified=bool(quality.get("occlusion_verified")),
        critical_occluded_ratio=_optional_float(
            quality.get("critical_occluded_ratio")
        ),
        boundary_occluded_ratio=_optional_float(
            quality.get("boundary_occluded_ratio")
        ),
        surface_occluded_ratio=_optional_float(
            quality.get("surface_occluded_ratio")
        ),
        upper_occluded_ratio=_optional_float(
            quality.get("upper_occluded_ratio")
        ),
        occlusion_method=str(quality.get("occlusion_method") or ""),
    )
    camera = record.get("camera") or {}
    frame_id = int(camera.get("image_frame", -1))
    overlay_ref = record.get("overlay_png") or camera.get("raw_png")
    overlay_sha = record.get("overlay_png_sha256") or camera.get(
        "raw_png_sha256"
    )
    raw_ref = camera.get("raw_png") or ""
    raw_sha = camera.get("raw_png_sha256") or ""
    if frame_id < 0 or not overlay_ref or not overlay_sha:
        return None
    timestamp = record.get("timestamp") or _now_iso()
    model_text = record.get("model_text") or ""
    evidence_id = f"normal_{attempt_index:02d}_{view}_{frame_id}"
    image_bbox = (candidate or {}).get("image_bbox")
    if image_bbox is not None:
        image_bbox = tuple(_finite_float(value) for value in image_bbox)
    evidence = TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame_id,
        timestamp=timestamp,
        parking_bay_id=target_bay_id,
        slot_node_id=target_slot_node_id,
        label=label,
        viewpoint=view,
        camera_pose=dict(camera.get("world_transform") or {}),
        image_ref=overlay_ref,
        image_sha256=overlay_sha,
        visibility=acceptance.target_visibility,
        occupancy=occupancy,
        supporting_text=_model_line_for_label(model_text, label),
        model_text=model_text,
        quality_score=_finite_float(quality.get("quality_score")),
        evidence_source=EVIDENCE_SOURCE_NORMAL,
        evidence_id=evidence_id,
        observed_at=timestamp,
        raw_model_output=model_text,
        identity_status=identity_status,
        image_quality_metrics={
            "target_roi": (quality.get("target_quality") or {}).get("metrics"),
            "full": (quality.get("full_quality") or {}).get("metrics"),
        },
        image_quality_status=quality.get("quality_status", "UNKNOWN"),
        target_visibility=acceptance.target_visibility,
        occupancy_observability=acceptance.occupancy_observability,
        acceptance_status=acceptance.acceptance_status,
        exclusion_reasons=acceptance.exclusion_reasons,
        occlusion_metrics=quality.get("occlusion"),
        raw_image_ref=raw_ref,
        raw_image_sha256=raw_sha,
    )
    identity = TargetIdentityObservation(
        parking_bay_id=target_bay_id,
        slot_node_id=target_slot_node_id,
        label=label,
        frame_id=frame_id,
        image_sha256=overlay_sha,
        viewpoint=view,
        identity_status=identity_status,
        all_corners_in_frame=all_in_frame,
        image_bbox=image_bbox,
        side=(candidate or {}).get("side") or projected.get("side") or "",
        bearing_deg=_finite_float(
            (candidate or {}).get("bearing_deg", projected.get("bearing_deg"))
        ),
        distance_m=_finite_float(
            (candidate or {}).get("distance_m", projected.get("distance_m"))
        ),
    )
    return evidence, identity


def capture_binding_frame(
    session,
    ego,
    out_dir: Path,
    *,
    name: str,
    fov: float = DEFAULT_FOV,
    camera_offset: tuple[float, float, float] = DEFAULT_CAMERA_OFFSET,
    camera_pitch: float = DEFAULT_CAMERA_PITCH,
    camera_yaw: float = DEFAULT_CAMERA_YAW,
):
    """Capture one fresh real RGB frame from the binding camera."""

    capture_span = span(
        "vision.capture",
        metadata={
            "view": name,
            "fov": fov,
            "camera_offset": list(camera_offset),
            "camera_pitch": camera_pitch,
            "camera_yaw": camera_yaw,
        },
    )
    world = session.world
    camera_bp = world.get_blueprint_library().find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", str(CAM_W))
    camera_bp.set_attribute("image_size_y", str(CAM_H))
    camera_bp.set_attribute("fov", str(fov))
    camera_bp.set_attribute("sensor_tick", "0.0")
    camera_bp.set_attribute("role_name", CAM_ROLE)
    local_transform = carla.Transform(
        carla.Location(
            x=camera_offset[0], y=camera_offset[1], z=camera_offset[2]
        ),
        carla.Rotation(pitch=camera_pitch, yaw=camera_yaw),
    )
    camera = world.spawn_actor(camera_bp, local_transform, attach_to=ego)
    session.actors.append(camera)
    latest = nav01b.LatestImage()
    camera.listen(latest)
    try:
        session.tick(25)
        image = None
        for _ in range(30):
            snapshot = world.get_snapshot()
            candidate = latest.image
            if candidate is not None and 0 <= snapshot.frame - candidate.frame <= 2:
                image = candidate
                break
            session.tick()
        if image is None:
            raise BindingRoundError("camera produced no fresh frame within 30 ticks")
        if image.width != CAM_W or image.height != CAM_H:
            raise BindingRoundError(
                f"camera frame is {image.width}x{image.height}, expected {CAM_W}x{CAM_H}"
            )
        if len(image.raw_data) != CAM_W * CAM_H * 4:
            raise BindingRoundError(
                f"camera buffer is {len(image.raw_data)} bytes, expected "
                f"{CAM_W * CAM_H * 4}"
            )
        with span(
            "vision.frame_convert",
            metadata={
                "frame_id": image.frame,
                "width": image.width,
                "height": image.height,
                "raw_bgra_bytes": len(image.raw_data),
            },
        ) as convert_span:
            frame = CameraFrame.from_bgra(
                frame_id=image.frame,
                timestamp=image.timestamp,
                width=image.width,
                height=image.height,
                raw_bgra=bytes(image.raw_data),
            )
            convert_span.set(rgb_bytes=len(frame.rgb))
        raw_path = out_dir / f"{name}_raw_{image.frame}.png"
        with span(
            "vision.png_write",
            metadata={
                "path": str(raw_path),
                "width": frame.width,
                "height": frame.height,
            },
        ) as png_span:
            write_rgb_png(str(raw_path), frame.rgb, frame.width, frame.height)
            png_span.set(png_bytes=os.path.getsize(raw_path))
        transform = camera.get_transform()
        rotation = transform.rotation
        camera_pose = CameraPose(
            transform.location.x,
            transform.location.y,
            transform.location.z,
            rotation.yaw,
            rotation.pitch,
            rotation.roll,
        )
        ego_transform = ego.get_transform()
        ego_pose = EgoPose2D(
            ego_transform.location.x,
            ego_transform.location.y,
            ego_transform.rotation.yaw,
        )
        camera_meta = {
            "actor_id": camera.id,
            "role_name": CAM_ROLE,
            "fov": fov,
            "width": CAM_W,
            "height": CAM_H,
            "image_frame": image.frame,
            "local_offset": list(camera_offset),
            "local_pitch": camera_pitch,
            "local_yaw": camera_yaw,
            "world_transform": {
                "x": round(transform.location.x, 4),
                "y": round(transform.location.y, 4),
                "z": round(transform.location.z, 4),
                "pitch": round(rotation.pitch, 4),
                "yaw": round(rotation.yaw, 4),
                "roll": round(rotation.roll, 4),
            },
            "raw_png": str(raw_path),
            "raw_png_sha256": _sha256_file(raw_path),
        }
        capture_span.set(
            frame_id=image.frame,
            sim_time=image.timestamp,
            width=image.width,
            height=image.height,
            raw_png_bytes=os.path.getsize(raw_path),
            camera_actor_id=camera.id,
        )
        ego_meta = {
            "x": round(ego_transform.location.x, 4),
            "y": round(ego_transform.location.y, 4),
            "z": round(ego_transform.location.z, 4),
            "yaw": round(ego_transform.rotation.yaw, 4),
            "pitch": round(ego_transform.rotation.pitch, 4),
            "roll": round(ego_transform.rotation.roll, 4),
        }
        return frame, str(raw_path), camera_meta, ego_meta, camera_pose, ego_pose
    except Exception as error:
        capture_span.set(error=f"{type(error).__name__}: {error}")
        capture_span.set_status("error")
        raise
    finally:
        camera.stop()
        camera.destroy()
        if camera in session.actors:
            session.actors.remove(camera)
        capture_span.finish()


def _observations(
    projected_all,
    labelled,
    decision,
) -> tuple[CandidateObservation, ...]:
    labels = {item.entity.bay_id: item.label for item in labelled}
    observations = []
    for projected in projected_all:
        label = labels.get(projected.entity.bay_id, "")
        if label:
            occupancy = decision.occupancies[label]
            visible = True
        else:
            occupancy = "unknown"
            visible = False
        observations.append(
            CandidateObservation(
                label=label,
                bay_id=projected.entity.bay_id,
                slot_node_id=projected.entity.slot_node_id,
                occupancy=occupancy,
                visible=visible,
                side=projected.side,
                bearing_deg=projected.bearing_deg,
                distance_m=projected.distance_m,
                image_bbox=projected.bbox if projected.all_in_frame else None,
            )
        )
    return tuple(observations)


def _write_json(path: Path, payload: dict) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def run_binding_round(
    session,
    ego,
    *,
    request: ParkingInstruction,
    round_index: int,
    prior: TargetBinding | None,
    backend: ZDTaichuServerBackend,
    out_dir: Path,
    fov: float = DEFAULT_FOV,
    camera_offset: tuple[float, float, float] = DEFAULT_CAMERA_OFFSET,
    camera_pitch: float = DEFAULT_CAMERA_PITCH,
    camera_yaw: float = DEFAULT_CAMERA_YAW,
    label_order: str = "near_to_far",
    name: str = "round",
) -> tuple[TargetBinding, dict]:
    """Run one binding round and persist its full evidence."""

    out_dir.mkdir(parents=True, exist_ok=True)
    (
        frame,
        raw_path,
        camera_meta,
        ego_meta,
        camera_pose,
        ego_pose,
    ) = capture_binding_frame(
        session,
        ego,
        out_dir,
        name=name,
        fov=fov,
        camera_offset=camera_offset,
        camera_pitch=camera_pitch,
        camera_yaw=camera_yaw,
    )
    projected_all = [
        project_bay(
            entity,
            camera_pose,
            fov_deg=fov,
            width=CAM_W,
            height=CAM_H,
            floor_z=FLOOR_Z,
            ego=ego_pose,
        )
        for entity in BAY_ENTITIES
    ]
    labelled = list(
        visible_candidates(
            camera_pose,
            ego_pose,
            fov_deg=fov,
            width=CAM_W,
            height=CAM_H,
            floor_z=FLOOR_Z,
            order=label_order,
        )
    )
    labels = tuple(item.label for item in labelled)
    label_by_bay = {item.entity.bay_id: item.label for item in labelled}
    record = {
        "round_index": round_index,
        "timestamp": _now_iso(),
        "instruction": request.raw,
        "request": request.to_metadata(),
        "camera": camera_meta,
        "ego_pose": ego_meta,
        "label_order": label_order,
        "projected": [
            _projection_payload(item, label_by_bay.get(item.entity.bay_id, ""))
            for item in projected_all
        ],
        "visible_labels": list(labels),
        "overlay_png": None,
        "overlay_png_sha256": None,
        "prompt": None,
        "model_text": None,
        "parse": None,
        "binding": None,
        "model_error": None,
        "candidate_quality": {},
    }

    with span(
        "vision.candidate_quality",
        metadata={
            "view": name,
            "candidate_count": len(labelled),
            "width": frame.width,
            "height": frame.height,
        },
    ) as quality_span:
        for projected in labelled:
            if not projected.label:
                continue
            if not all(math.isfinite(value) for value in projected.bbox):
                continue
            record["candidate_quality"][projected.entity.bay_id] = _candidate_quality(
                frame,
                bbox=projected.bbox,
                session=session,
                ego=ego,
                camera_pose=camera_pose,
                fov=fov,
                entity=projected.entity,
            )
        quality_span.set(measured=len(record["candidate_quality"]))

    overlay_path = None
    with span(
        "vision.overlay",
        metadata={
            "view": name,
            "usable": bool(labelled),
            "width": frame.width,
            "height": frame.height,
        },
    ) as overlay_span:
        if labelled:
            buffer = bytearray(frame.rgb)
            annotate_candidates(buffer, frame.width, frame.height, labelled)
            overlay_path = out_dir / f"{name}_overlay_{frame.frame_id}.png"
            write_rgb_png(str(overlay_path), bytes(buffer), frame.width, frame.height)
            record["overlay_png"] = str(overlay_path)
            record["overlay_png_sha256"] = _sha256_file(overlay_path)
            overlay_span.set(
                overlay_bytes=os.path.getsize(overlay_path),
                labels=[item.label for item in labelled],
            )

    decision = None
    model_error = None
    parse_error = None
    if labelled:
        prompt = build_binding_prompt(labels, request.raw)
        record["prompt"] = prompt
        with span(
            "binding.model_call",
            metadata={
                "view": name,
                "labels": list(labels),
                "prompt_chars": len(prompt),
                "image_path": str(overlay_path),
            },
        ) as model_span:
            try:
                raw_text = backend.generate_image(str(overlay_path), prompt)
            except ModelCallError as error:
                model_error = str(error)
                model_span.set(error=model_error)
                model_span.set_status("error")
            else:
                record["model_text"] = raw_text
                model_span.set(raw_output_chars=len(raw_text))
                try:
                    decision = parse_binding_decision(raw_text, labels)
                except ValueError as error:
                    parse_error = str(error)
                    model_span.set(parse_error=parse_error)
                    model_span.set_status("error")
                else:
                    record["parse"] = {
                        "ok": True,
                        "occupancies": dict(decision.occupancies),
                        "selected": decision.selected,
                    }
                    model_span.set(
                        parse_ok=True,
                        occupancies=dict(decision.occupancies),
                        selected=decision.selected,
                    )
                if parse_error is not None:
                    record["parse"] = {"ok": False, "error": parse_error}
    else:
        record["parse"] = {
            "ok": True,
            "skipped": "no candidate is fully visible; no model request",
        }

    if model_error is not None:
        record["model_error"] = model_error
        record["binding"] = None
        _write_json(out_dir / f"{name}.json", record)
        raise BindingModelError(model_error)

    if parse_error is not None:
        observations = tuple(
            CandidateObservation(
                label="",
                bay_id=projected.entity.bay_id,
                slot_node_id=projected.entity.slot_node_id,
                occupancy="unknown",
                visible=False,
                side=projected.side,
                bearing_deg=projected.bearing_deg,
                distance_m=projected.distance_m,
            )
            for projected in projected_all
        )
        binding = TargetBinding(
            status=BindingStatus.REFUSED,
            instruction=request.raw,
            round_index=round_index,
            bay_id=None,
            slot_node_id=None,
            selected_label=None,
            reason=f"model output not parseable: {parse_error}",
            candidates=observations,
            prior_bay_id=None if prior is None else prior.bay_id,
            evidence={
                "request": request.to_metadata(),
                "parse_error": parse_error,
                "raw_model_text": record["model_text"],
            },
        )
    else:
        observations = _observations(projected_all, labelled, decision)
        binding = resolve_target_binding(
            request,
            observations,
            decision,
            prior=prior,
            round_index=round_index,
        )

    record["binding"] = binding.to_metadata()
    _write_json(out_dir / f"{name}.json", record)
    return binding, record


def _crop_rgb(
    rgb: bytes,
    width: int,
    height: int,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
):
    left = max(0, int(x0))
    top = max(0, int(y0))
    right = min(width, int(x1))
    bottom = min(height, int(y1))
    crop_w = right - left
    crop_h = bottom - top
    if crop_w < 2 or crop_h < 2:
        raise BindingRoundError("target volume crop is too small")
    out = bytearray(crop_w * crop_h * 3)
    for row in range(crop_h):
        source = 3 * ((top + row) * width + left)
        target = 3 * (row * crop_w)
        out[target : target + 3 * crop_w] = rgb[source : source + 3 * crop_w]
    return out, crop_w, crop_h, left, top


def _draw_volume(buf, width, height, points, label: str) -> None:
    floor = points[:4]
    top = points[4:]
    color = (0, 210, 255)
    for index in range(4):
        nxt = (index + 1) % 4
        draw_line(
            buf, width, height,
            floor[index][0], floor[index][1],
            floor[nxt][0], floor[nxt][1], color, 3,
        )
        draw_line(
            buf, width, height,
            top[index][0], top[index][1],
            top[nxt][0], top[nxt][1], color, 2,
        )
        draw_line(
            buf, width, height,
            floor[index][0], floor[index][1],
            top[index][0], top[index][1], color, 2,
        )
    draw_badge(
        buf, width, height,
        sum(point[0] for point in floor) / 4.0,
        sum(point[1] for point in floor) / 4.0,
        label,
        color,
        scale=5,
    )


def run_target_occupancy_observation(
    session,
    ego,
    *,
    target_bay_id: str,
    request: ParkingInstruction,
    backend: ZDTaichuServerBackend,
    out_dir: Path,
    name: str,
    viewpoint: str,
    fov: float = DEFAULT_FOV,
    camera_offset: tuple[float, float, float] = DEFAULT_CAMERA_OFFSET,
    camera_pitch: float = DEFAULT_CAMERA_PITCH,
    camera_yaw: float = DEFAULT_CAMERA_YAW,
    margin: int = 80,
    evidence_source: str = EVIDENCE_SOURCE_RECOVERY,
) -> tuple[TargetOccupancyEvidence, TargetIdentityObservation, dict]:
    """Capture and query one target-only 3D-volume occupancy view.

    No vehicle motion is performed. The target bay identity is fixed by map
    projection; the image labels the single target volume as ``A``.
    ``evidence_source`` is recorded on the evidence and in the per-view JSON so
    a directed active observation is not reported as an ordinary recovery view.
    """

    if evidence_source not in EVIDENCE_SOURCES:
        raise ValueError(f"unknown evidence_source {evidence_source!r}")

    out_dir.mkdir(parents=True, exist_ok=True)
    entity = bay_entity(target_bay_id)
    (
        frame,
        raw_path,
        camera_meta,
        ego_meta,
        camera_pose,
        ego_pose,
    ) = capture_binding_frame(
        session,
        ego,
        out_dir,
        name=name,
        fov=fov,
        camera_offset=camera_offset,
        camera_pitch=camera_pitch,
        camera_yaw=camera_yaw,
    )
    projected = project_bay(
        entity,
        camera_pose,
        fov_deg=fov,
        width=CAM_W,
        height=CAM_H,
        floor_z=FLOOR_Z,
        ego=ego_pose,
    )
    volume = project_bay_volume(
        camera_pose,
        entity,
        fov_deg=fov,
        width=CAM_W,
        height=CAM_H,
        floor_z=FLOOR_Z,
        height_m=2.2,
    )
    all_in_frame = bool(
        volume is not None
        and projected.all_in_frame
        and all(
            0.0 <= u < CAM_W and 0.0 <= v < CAM_H for u, v, _depth in volume
        )
    )
    volume_bbox = None
    if volume is not None:
        us = [point[0] for point in volume]
        vs = [point[1] for point in volume]
        volume_bbox = (min(us), min(vs), max(us), max(vs))
    intrusions = []
    boxes, occluder_unknown = _occluder_boxes(session, ego, entity)
    local_occlusion = None
    occlusion_meta = None
    if volume_bbox is not None:
        intrusions = _project_vehicle_intrusions(
            boxes,
            camera_pose,
            fov,
            entity=entity,
            target_bbox=volume_bbox,
        )
        if all_in_frame:
            local_occlusion, occlusion_meta, occluder_unknown = (
                _measure_local_occlusion(
                    session, ego, frame, camera_pose, entity, fov
                )
            )
        occluder_unknown = occluder_unknown or not all_in_frame
    else:
        occluder_unknown = True
    intrusion_3d_ratio = max(
        (item["intrusion_3d_ratio"] for item in intrusions), default=0.0
    )
    visual_overlap_2d_ratio = max(
        (item["visual_overlap_2d_ratio"] for item in intrusions), default=0.0
    )
    occlusion_verified = bool(
        local_occlusion is not None and local_occlusion.verified
    )

    record = {
        "name": name,
        "target_bay_id": target_bay_id,
        "target_slot_node_id": entity.slot_node_id,
        "viewpoint": viewpoint,
        "camera": camera_meta,
        "ego_pose": ego_meta,
        "projected": _projection_payload(projected, "A"),
        "volume_points": None if volume is None else [
            [round(point[0], 2), round(point[1], 2), round(point[2], 3)]
            for point in volume
        ],
        "volume_bbox": (
            [round(value, 2) for value in volume_bbox]
            if volume_bbox is not None
            else None
        ),
        "all_corners_in_frame": all_in_frame,
        "intrusions": intrusions,
        "intrusion_3d_ratio": round(intrusion_3d_ratio, 6),
        "visual_overlap_2d_ratio": round(visual_overlap_2d_ratio, 6),
        "occluder_unknown": bool(occluder_unknown),
        "occlusion": occlusion_meta,
        "occlusion_verified": bool(occlusion_verified),
        "prompt": None,
        "model_text": None,
        "parse": None,
        "occupancy": "unknown",
        "visibility": VISIBILITY_NOT_VISIBLE if not all_in_frame else VISIBILITY_VISIBLE,
        "image_ref": None,
        "image_sha256": None,
        "image_quality": None,
        "image_quality_status": "UNKNOWN",
        "image_quality_reasons": (
            ["TARGET_NOT_IN_FRAME"] if not all_in_frame else []
        ),
        "quality_score": 0.0,
        "acceptance": None,
        "evidence_source": evidence_source,
        "raw_image_ref": raw_path,
        "raw_image_sha256": camera_meta["raw_png_sha256"],
    }
    image_ref = None
    image_sha = None
    occupancy = "unknown"
    model_text = ""
    quality_metrics = None
    quality_status = str(record["image_quality_status"])
    quality_reasons = list(record["image_quality_reasons"])
    quality_score = 0.0
    if all_in_frame and volume is not None:
        points = [(point[0], point[1]) for point in volume]
        left = min(point[0] for point in points) - margin
        top = min(point[1] for point in points) - margin
        right = max(point[0] for point in points) + margin
        bottom = max(point[1] for point in points) + margin
        with span(
            "vision.roi_analysis",
            metadata={
                "view": name,
                "viewpoint": viewpoint,
                "volume_points": len(volume),
            },
        ) as roi_span:
            buf, crop_w, crop_h, ox, oy = _crop_rgb(
                frame.rgb, CAM_W, CAM_H, left, top, right, bottom
            )
            roi = (
                min(point[0] for point in points) - ox,
                min(point[1] for point in points) - oy,
                max(point[0] for point in points) - ox,
                max(point[1] for point in points) - oy,
            )
            try:
                metrics = analyze_image_quality(
                    bytes(buf),
                    crop_w,
                    crop_h,
                    roi=roi,
                    sample_step=1,
                )
                quality = evaluate_image_quality(metrics, profile="target")
                quality_metrics = metrics.to_metadata()
                quality_status = quality.status
                quality_reasons = list(quality.reason_codes)
                quality_score = quality.score
            except ValueError:
                quality_metrics = None
                quality_status = IMAGE_QUALITY_FAIL
                quality_reasons = [REASON_ROI_TOO_SMALL]
                quality_score = 0.0
            roi_span.set(
                crop_width=crop_w,
                crop_height=crop_h,
                quality_status=quality_status,
                quality_score=quality_score,
            )
        shifted = [
            (point[0] - ox, point[1] - oy) for point in points
        ]
        with span(
            "vision.roi_overlay",
            metadata={
                "view": name,
                "crop_width": crop_w,
                "crop_height": crop_h,
            },
        ) as overlay_span:
            _draw_volume(buf, crop_w, crop_h, shifted, "A")
            image_path = out_dir / f"{name}_volume_{frame.frame_id}.png"
            write_rgb_png(str(image_path), bytes(buf), crop_w, crop_h)
            image_ref = str(image_path)
            image_sha = _sha256_file(image_path)
            overlay_span.set(image_bytes=os.path.getsize(image_path))
        prompt = build_target_occupancy_prompt("A", request.raw)
        record["prompt"] = prompt
        with span(
            "occupancy.model_call",
            metadata={
                "view": name,
                "viewpoint": viewpoint,
                "prompt_chars": len(prompt),
                "image_path": str(image_path),
            },
        ) as model_span:
            try:
                model_text = backend.generate_image(str(image_path), prompt)
            except ModelCallError as error:
                record["model_error"] = str(error)
                model_span.set(error=str(error))
                model_span.set_status("error")
            else:
                record["model_text"] = model_text
                model_span.set(raw_output_chars=len(model_text))
                try:
                    decision = parse_binding_decision(model_text, ("A",))
                except ValueError as error:
                    record["parse"] = {"ok": False, "error": str(error)}
                    model_span.set(error=str(error))
                    model_span.set_status("error")
                else:
                    occupancy = decision.occupancies["A"]
                    record["parse"] = {
                        "ok": True,
                        "occupancies": dict(decision.occupancies),
                        "selected": decision.selected,
                    }
                    model_span.set(
                        occupancy=occupancy,
                        selected=decision.selected,
                    )

    identity_status = (
        IDENTITY_CONFIRMED if all_in_frame else IDENTITY_UNKNOWN
    )
    acceptance = assess_evidence_acceptance(
        occupancy=occupancy,
        identity_status=identity_status,
        all_corners_in_frame=all_in_frame,
        image_quality_status=quality_status,
        image_quality_reasons=quality_reasons,
        intrusion_3d_ratio=intrusion_3d_ratio,
        visual_overlap_2d_ratio=visual_overlap_2d_ratio,
        occluder_unknown=occluder_unknown,
        occlusion_verified=occlusion_verified,
        critical_occluded_ratio=(
            local_occlusion.critical_occluded_ratio
            if local_occlusion is not None
            else None
        ),
        boundary_occluded_ratio=(
            local_occlusion.boundary_occluded_ratio
            if local_occlusion is not None
            else None
        ),
        surface_occluded_ratio=(
            local_occlusion.surface_occluded_ratio
            if local_occlusion is not None
            else None
        ),
        upper_occluded_ratio=(
            local_occlusion.upper_occluded_ratio
            if local_occlusion is not None
            else None
        ),
        occlusion_method=(
            OCCLUSION_METHOD_GEOMETRIC_LOS if occlusion_verified else ""
        ),
    )
    record["occlusion"] = occlusion_meta
    record["occlusion_verified"] = occlusion_verified
    record["occupancy"] = occupancy
    record["image_ref"] = image_ref
    record["image_sha256"] = image_sha
    record["visibility"] = acceptance.target_visibility
    record["image_quality"] = quality_metrics
    record["image_quality_status"] = quality_status
    record["image_quality_reasons"] = list(quality_reasons)
    record["quality_score"] = round(quality_score, 4)
    record["acceptance"] = acceptance.to_metadata()
    _write_json(out_dir / f"{name}.json", record)

    observed_at = _now_iso()
    evidence_id = f"{name}_{frame.frame_id}"
    identity = TargetIdentityObservation(
        parking_bay_id=target_bay_id,
        slot_node_id=entity.slot_node_id,
        label="A",
        frame_id=frame.frame_id,
        image_sha256=image_sha or camera_meta["raw_png_sha256"],
        viewpoint=viewpoint,
        identity_status=identity_status,
        all_corners_in_frame=all_in_frame,
        image_bbox=projected.bbox if projected.all_in_frame else None,
        side=projected.side,
        bearing_deg=projected.bearing_deg,
        distance_m=projected.distance_m,
    )
    evidence = TargetOccupancyEvidence(
        observation_id=evidence_id,
        frame_id=frame.frame_id,
        timestamp=observed_at,
        parking_bay_id=target_bay_id,
        slot_node_id=entity.slot_node_id,
        label="A",
        viewpoint=viewpoint,
        camera_pose=dict(camera_meta["world_transform"]),
        image_ref=image_ref or raw_path,
        image_sha256=image_sha or camera_meta["raw_png_sha256"],
        visibility=acceptance.target_visibility,
        occupancy=occupancy,
        supporting_text=model_text,
        model_text=model_text,
        quality_score=quality_score,
        evidence_source=evidence_source,
        evidence_id=evidence_id,
        observed_at=observed_at,
        raw_model_output=model_text,
        identity_status=identity_status,
        image_quality_metrics=quality_metrics,
        image_quality_status=quality_status,
        target_visibility=acceptance.target_visibility,
        occupancy_observability=acceptance.occupancy_observability,
        acceptance_status=acceptance.acceptance_status,
        exclusion_reasons=acceptance.exclusion_reasons,
        occlusion_metrics=occlusion_meta,
        raw_image_ref=raw_path,
        raw_image_sha256=camera_meta["raw_png_sha256"],
    )
    return evidence, identity, record


def _explicit_obstacle_offset(
    offset_m: object,
) -> tuple[float, float] | None:
    if offset_m is None:
        return None
    if not isinstance(offset_m, (list, tuple)) or len(offset_m) != 2:
        raise ValueError(
            "parked-obstacle offset must be a two-value (x, y) tuple in metres"
        )
    if type(offset_m[0]) not in (int, float) or type(offset_m[1]) not in (
        int,
        float,
    ):
        raise ValueError("parked-obstacle offset values must be numbers")
    x = float(offset_m[0])
    y = float(offset_m[1])
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError("parked-obstacle offset values must be finite")
    return (x, y)


def _actor_ground_footprint_corners(vehicle) -> tuple[tuple[float, float], ...]:
    """XY footprint of the actor bounding-box bottom face under its real yaw."""

    transform = vehicle.get_transform()
    bbox = vehicle.bounding_box
    yaw = math.radians(float(transform.rotation.yaw))
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    origin_x = float(transform.location.x)
    origin_y = float(transform.location.y)
    local_center = bbox.location
    half_extent = bbox.extent
    corners: list[tuple[float, float]] = []
    for step_x in (-1.0, 1.0):
        for step_y in (-1.0, 1.0):
            local_x = float(local_center.x) + step_x * float(half_extent.x)
            local_y = float(local_center.y) + step_y * float(half_extent.y)
            corners.append(
                (
                    origin_x + cos_yaw * local_x - sin_yaw * local_y,
                    origin_y + sin_yaw * local_x + cos_yaw * local_y,
                )
            )
    return tuple(corners)


def _footprint_outside_bay(
    corners: tuple[tuple[float, float], ...], bay_id: str
) -> list[tuple[float, float]]:
    polygon = bay_entity(bay_id).polygon
    return [
        (round(x, 6), round(y, 6))
        for x, y in corners
        if not point_in_polygon(x, y, polygon)
    ]


def spawn_parked_vehicle(
    session, bay_id: str, *, offset_m: tuple[float, float] | None = None
) -> object:
    """Spawn one real vehicle inside a known bay for occupancy experiments.

    The exact bay centre can overlap a structural pillar in this map, and the
    ceiling above bay03 is lower than above bay11, so by default a few points
    along the bay's long axis and a few spawn heights are tried in a fixed
    order. Every point is inside the declared polygon; the choice is reported
    by the vehicle's real transform in the evidence.

    When ``offset_m`` is provided it is an explicit world-coordinate (x, y)
    displacement from the bay centre. That exact placement is the only one
    attempted; a failed or unsafe spawn raises instead of falling back.
    """

    if bay_id not in BAY_CENTERS:
        raise ValueError(f"unknown bay {bay_id!r}")
    requested_offset = _explicit_obstacle_offset(offset_m)
    if requested_offset is not None:
        outside = _footprint_outside_bay(
            parked_obstacle_footprint_corners(bay_id, requested_offset), bay_id
        )
        if outside:
            raise BindingRoundError(
                f"parked-obstacle offset {requested_offset} places the "
                f"footprint outside {bay_id}: {outside}"
            )
    center_x, center_y = BAY_CENTERS[bay_id]
    blueprint = session.world.get_blueprint_library().find(nav01b.VEHICLE_BP)
    blueprint.set_attribute("role_name", f"{PARKED_ROLE_PREFIX}{bay_id}")
    if blueprint.has_attribute("color"):
        blueprint.set_attribute("color", "235,235,235")
    if requested_offset is None:
        x_offsets = (0.0, 2.0, -2.0, 1.0, -1.0)
        y_offset = 0.0
    else:
        x_offsets = (requested_offset[0],)
        y_offset = requested_offset[1]
    errors = []
    for offset_x in x_offsets:
        for z in (6.7, 6.3, 6.0):
            vehicle = session.world.try_spawn_actor(
                blueprint,
                carla.Transform(
                    carla.Location(
                        x=center_x + offset_x, y=center_y + y_offset, z=z
                    ),
                    carla.Rotation(yaw=180.0),
                ),
            )
            if vehicle is not None:
                session.actors.append(vehicle)
                session.tick(10)
                if requested_offset is not None:
                    outside = _footprint_outside_bay(
                        _actor_ground_footprint_corners(vehicle), bay_id
                    )
                    if outside:
                        destroy_actor(session, vehicle)
                        raise BindingRoundError(
                            f"explicit parked-obstacle placement "
                            f"{requested_offset} spawned with a footprint "
                            f"outside {bay_id}: {outside}"
                        )
                return vehicle
            errors.append((offset_x, y_offset, z))
    raise BindingRoundError(
        f"could not spawn a parked vehicle in {bay_id}"
        + (
            f" at the explicit offset {requested_offset}; no fallback was tried"
            if requested_offset is not None
            else f"; tried (x offset, y offset, z) {errors}"
        )
    )


def destroy_actor(session, actor) -> None:
    try:
        if actor.is_alive:
            actor.destroy()
    finally:
        if actor in session.actors:
            session.actors.remove(actor)
    session.tick(3)


def _parse_offset(text: str) -> tuple[float, float, float]:
    parts = [part.strip() for part in text.split(",")]
    if len(parts) != 3:
        raise argparse.ArgumentTypeError("camera offset must be x,y,z")
    try:
        return tuple(float(part) for part in parts)  # type: ignore[return-value]
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output-dir", default=None)
    parser.add_argument("--round-index", type=int, default=0)
    parser.add_argument("--instruction", required=True)
    parser.add_argument("--prior-binding-json", default=None)
    parser.add_argument("--spawn-x", type=float, default=DEFAULT_SPAWN[0])
    parser.add_argument("--spawn-y", type=float, default=DEFAULT_SPAWN[1])
    parser.add_argument("--spawn-z", type=float, default=DEFAULT_SPAWN[2])
    parser.add_argument("--spawn-yaw", type=float, default=DEFAULT_SPAWN[3])
    parser.add_argument("--camera-offset", type=_parse_offset, default=DEFAULT_CAMERA_OFFSET)
    parser.add_argument("--camera-pitch", type=float, default=DEFAULT_CAMERA_PITCH)
    parser.add_argument("--camera-yaw", type=float, default=DEFAULT_CAMERA_YAW)
    parser.add_argument("--fov", type=float, default=DEFAULT_FOV)
    parser.add_argument(
        "--label-order",
        choices=("near_to_far", "far_to_near", "bay_id"),
        default="near_to_far",
    )
    parser.add_argument("--parked-bay", default=None, choices=tuple(BAY_CENTERS))
    parser.add_argument("--max-new-tokens", type=int, default=512)
    parser.add_argument("--timeout", type=float, default=300.0)
    parser.add_argument(
        "--enable-thinking",
        action=argparse.BooleanOptionalAction,
        default=False,
    )
    parser.add_argument("--allow-existing-actors", action="store_true")
    args = parser.parse_args(argv)

    try:
        request = parse_parking_instruction(args.instruction)
    except ValueError as error:
        parser.error(str(error))
    if args.round_index < 0:
        parser.error("--round-index must be non-negative")
    if not 0.0 < args.fov < 180.0:
        parser.error("--fov must be in (0, 180)")

    out_dir = (
        Path(args.output_dir)
        if args.output_dir
        else REPO_ROOT / "docs" / "evidence" / "cap07a-bind"
    )
    out_dir.mkdir(parents=True, exist_ok=True)
    prior = None
    if args.prior_binding_json:
        try:
            prior = parse_binding_artifact(
                json.loads(Path(args.prior_binding_json).read_text(encoding="utf-8"))
            )
        except (OSError, ValueError) as error:
            parser.error(f"invalid --prior-binding-json: {error}")

    session = None
    try:
        session = nav01b.Session(args.host, args.port, str(out_dir), map_name=MAP_NAME)
        leftovers = leftover_actors(session.world)
        if leftovers and not args.allow_existing_actors:
            types = sorted(
                {str(actor.attributes.get("role_name", "")) for actor in leftovers}
            )
            raise BindingRoundError(
                "world already contains vln_ actors: "
                + ", ".join(types)
                + "; pass --allow-existing-actors only for a scene you own"
            )
        ego = session.spawn_vehicle(
            EGO_ROLE, args.spawn_x, args.spawn_y, args.spawn_z, args.spawn_yaw
        )
        session.tick(30)
        parked = None
        if args.parked_bay:
            parked = spawn_parked_vehicle(session, args.parked_bay)
        backend = ZDTaichuServerBackend(
            max_new_tokens=args.max_new_tokens,
            timeout=args.timeout,
            enable_thinking=bool(args.enable_thinking),
        )
        binding, record = run_binding_round(
            session,
            ego,
            request=request,
            round_index=args.round_index,
            prior=prior,
            backend=backend,
            out_dir=out_dir,
            fov=args.fov,
            camera_offset=tuple(args.camera_offset),
            camera_pitch=args.camera_pitch,
            camera_yaw=args.camera_yaw,
            label_order=args.label_order,
            name=f"round_{args.round_index:02d}",
        )
        binding_path = out_dir / "binding.json"
        _write_json(binding_path, binding.to_metadata())
        print(
            json.dumps(
                {
                    "binding_json": str(binding_path),
                    "round_json": str(out_dir / f"round_{args.round_index:02d}.json"),
                    "status": binding.status,
                    "bay_id": binding.bay_id,
                    "slot_node_id": binding.slot_node_id,
                    "selected_label": binding.selected_label,
                    "reason": binding.reason,
                    "executable": binding.executable,
                    "model_text": record.get("model_text"),
                },
                ensure_ascii=False,
                indent=2,
            )
        )
        return 0 if binding.executable else 2
    except BindingModelError as error:
        print(f"MODEL ERROR: {error}", file=sys.stderr)
        return 3
    except (BindingRoundError, RuntimeError) as error:
        print(f"SETUP/ROUND ERROR: {error}", file=sys.stderr)
        return 4
    finally:
        if session is not None:
            try:
                session.close()
            finally:
                remaining = leftover_actors(session.world)
                if remaining:
                    print(
                        "WARNING: leftover vln_ actors after cleanup: "
                        + ", ".join(str(actor.id) for actor in remaining),
                        file=sys.stderr,
                    )


if __name__ == "__main__":
    sys.exit(main())
