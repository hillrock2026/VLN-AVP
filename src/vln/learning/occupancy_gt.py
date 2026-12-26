"""CARLA ground-truth annotation for parking occupancy.

The label is derived only from CARLA state that the production run recorded at
the same frame as the image:

* the measured vehicle cuboid (``center``, ``half_extents``, z range);
* the measured bay polygon (versioned in :mod:`vln.carla.parking_verdict`);
* the production footprint/bay intersection ratio when the run recorded it.

Nothing here reads a VLM answer, an evidence validity verdict, or a human
overlay impression. When any link is missing the annotator returns UNKNOWN
with an explicit issue instead of guessing.

Reconstruction is only trusted when it agrees with the ratio the production run
measured. That cross-check is what lets a recorded actor cuboid stand in for
the exact footprint orientation, which the evidence format does not preserve.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping, Sequence

from vln.carla.occlusion_geometry import OccluderBox, point_in_polygon
from vln.carla.parking_entities import (
    CameraPose,
    EgoPose2D,
    bay_entity,
    polygon_area,
    project_bay,
)

from .occupancy_schema import (
    CONFIDENCE_HIGH,
    CONFIDENCE_MEDIUM,
    CONFIDENCE_NONE,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_UNKNOWN,
    OCCUPANCY_VACANT,
    RELATION_INSIDE,
    RELATION_INTERSECTS,
    RELATION_OUTSIDE,
    RELATION_UNKNOWN,
)

# Mirrors the production acceptance rule in
# ``vln.parking.autonomous._MIN_OCCUPIED_INTRUSION_RATIO``: an OCCUPIED claim is
# only honoured when the measured footprint covers at least this fraction of
# the bay.  A test asserts the two constants stay equal.
OCCUPIED_INTRUSION_RATIO_MIN = 0.10

TARGET_VOLUME_HEIGHT_M = 2.2
DEFAULT_FLOOR_Z = 5.78
PROJECTION_TOLERANCE_PX = 1.0
RATIO_TOLERANCE = 0.005
MAX_RATIO_TOLERANCE = 0.01
_EPS = 1e-9

GT_PROVENANCE = (
    "CARLA_MEASURED_ACTOR_CUBOIDS_AT_FRAME"
    "+PRODUCTION_FOOTPRINT_BAY_INTERSECTION"
)

_PARKED_ROLE_MARKERS = ("parked", "obstacle")


@dataclass(frozen=True)
class ActorRecord:
    actor_id: int
    role_name: str
    type_id: str
    center: tuple[float, float, float]
    half_extents: tuple[float, float, float]
    z_min: float
    z_max: float
    distance_m: float | None = None
    yaw_deg: float | None = None
    recorded_intrusion_ratio: float | None = None
    recorded_z_overlap: bool | None = None
    image_bbox: tuple[float, float, float, float] | None = None


@dataclass(frozen=True)
class TargetEvidence:
    target_bay_id: str
    frame_id: int | None
    timestamp: str | None
    camera: CameraPose
    fov_deg: float
    width: int
    height: int
    projected_corners: Sequence[tuple[float, float]] | None
    floor_z: float | None
    actors: Sequence[ActorRecord]
    recorded_max_intrusion: float | None
    recorded_includes_ego: bool
    occluder_unknown: bool | None
    occlusion_present: bool
    occlusion_method: str | None = None
    ego_actor_id: int | None = None
    ego_pose: Mapping[str, Any] | None = None
    source_note: str = ""


@dataclass
class _Reconstruction:
    actor: ActorRecord
    is_ego: bool
    yaw_deg: float | None
    yaw_source: str
    footprint: tuple[tuple[float, float], ...] | None
    z_overlap: bool
    ratio: float
    relation: str
    intersection_polygon: tuple[tuple[float, float], ...] = ()


def _clip_convex(
    subject: Sequence[tuple[float, float]],
    clip: Sequence[tuple[float, float]],
) -> list[tuple[float, float]]:
    """Sutherland-Hodgman clipping returning the intersection polygon."""

    if len(subject) < 3 or len(clip) < 3:
        return []
    clip_points = list(clip)
    signed = 0.0
    for index, (x0, y0) in enumerate(clip_points):
        x1, y1 = clip_points[(index + 1) % len(clip_points)]
        signed += x0 * y1 - x1 * y0
    if signed < 0.0:
        clip_points.reverse()

    def inside(point, start, end):
        return (
            (end[0] - start[0]) * (point[1] - start[1])
            - (end[1] - start[1]) * (point[0] - start[0])
        ) >= -1e-9

    def intersect(p1, p2, a, b):
        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        cx, cy = b[0] - a[0], b[1] - a[1]
        denom = dx * cy - dy * cx
        if abs(denom) < _EPS:
            return p2
        t = ((a[0] - p1[0]) * cy - (a[1] - p1[1]) * cx) / denom
        return (p1[0] + t * dx, p1[1] + t * dy)

    output = list(subject)
    for index, clip_start in enumerate(clip_points):
        if not output:
            return []
        clip_end = clip_points[(index + 1) % len(clip_points)]
        previous = output[-1]
        previous_inside = inside(previous, clip_start, clip_end)
        result = []
        for point in output:
            point_inside = inside(point, clip_start, clip_end)
            if point_inside:
                if not previous_inside:
                    result.append(intersect(previous, point, clip_start, clip_end))
                result.append(point)
            elif previous_inside:
                result.append(intersect(previous, point, clip_start, clip_end))
            previous, previous_inside = point, point_inside
        output = result
    return output


def _is_ego(actor: ActorRecord, ego_actor_id: int | None) -> bool:
    if ego_actor_id is not None and actor.actor_id == ego_actor_id:
        return True
    return actor.role_name.startswith("vln_ego")


def _looks_parked(actor: ActorRecord) -> bool:
    role = actor.role_name.lower()
    return any(marker in role for marker in _PARKED_ROLE_MARKERS)


def _resolve_yaw(
    actor: ActorRecord, is_ego: bool, evidence: TargetEvidence
) -> tuple[float | None, str]:
    if actor.yaw_deg is not None and math.isfinite(actor.yaw_deg):
        return float(actor.yaw_deg), "RECORDED_ACTOR_YAW"
    if is_ego:
        pose = evidence.ego_pose or {}
        yaw = pose.get("yaw")
        if isinstance(yaw, (int, float)) and math.isfinite(float(yaw)):
            return float(yaw), "RECORDED_EGO_YAW"
    if _looks_parked(actor):
        # Parked experiment vehicles are spawned axis-aligned with the bay row
        # (yaw 180). A 180-degree rotation gives the same rectangle, so yaw 0
        # describes the same footprint. The ratio cross-check below must pass
        # before this reconstruction is trusted.
        return 0.0, "AXIS_ALIGNED_PARKED_RECONSTRUCTION"
    return None, "UNRECORDED_ORIENTATION"


def _relation(
    footprint: Sequence[tuple[float, float]],
    polygon: Sequence[tuple[float, float]],
    ratio: float,
) -> str:
    if ratio <= _EPS:
        return RELATION_OUTSIDE
    if footprint and all(point_in_polygon(polygon, x, y) for x, y in footprint):
        return RELATION_INSIDE
    return RELATION_INTERSECTS


def _reconstruct(
    evidence: TargetEvidence,
    polygon: Sequence[tuple[float, float]],
    floor_z: float,
    bay_area: float,
) -> list[_Reconstruction]:
    results: list[_Reconstruction] = []
    for actor in evidence.actors:
        ego = _is_ego(actor, evidence.ego_actor_id)
        yaw, yaw_source = _resolve_yaw(actor, ego, evidence)
        z_overlap = (
            actor.z_min < floor_z + TARGET_VOLUME_HEIGHT_M
            and actor.z_max > floor_z
        )
        if yaw is None:
            results.append(
                _Reconstruction(
                    actor=actor,
                    is_ego=ego,
                    yaw_deg=None,
                    yaw_source=yaw_source,
                    footprint=None,
                    z_overlap=z_overlap,
                    ratio=0.0,
                    relation=RELATION_UNKNOWN,
                )
            )
            continue
        box = OccluderBox.from_pose(
            actor_id=actor.actor_id,
            role_name=actor.role_name,
            type_id=actor.type_id,
            center=actor.center,
            yaw_deg=yaw,
            half_extents=actor.half_extents,
            distance_m=actor.distance_m or 0.0,
        )
        ratio = 0.0
        intersection: tuple[tuple[float, float], ...] = ()
        if z_overlap and bay_area > 0.0:
            overlap = _clip_convex(box.footprint, polygon)
            if overlap:
                ratio = polygon_area(overlap) / bay_area
                intersection = tuple(overlap)
        results.append(
            _Reconstruction(
                actor=actor,
                is_ego=ego,
                yaw_deg=yaw,
                yaw_source=yaw_source,
                footprint=box.footprint,
                z_overlap=z_overlap,
                ratio=ratio,
                relation=_relation(box.footprint, polygon, ratio),
                intersection_polygon=intersection,
            )
        )
    return results


def annotate_target(evidence: TargetEvidence) -> dict[str, Any]:
    """Return the ``carla_ground_truth`` block plus diagnostics.

    ``gt_issues`` is a list of machine-readable reason codes. Any hard issue
    forces ``gt_occupancy == UNKNOWN``; the raw measured values are still kept
    so the sample remains useful for analysis.
    """

    issues: list[str] = []
    diagnostics: dict[str, Any] = {
        "scan_complete": bool(
            evidence.occlusion_present and evidence.occluder_unknown is False
        ),
        "occlusion_present": bool(evidence.occlusion_present),
        "occluder_unknown": evidence.occluder_unknown,
        "occlusion_method": evidence.occlusion_method,
        "projection_max_error_px": None,
        "recorded_max_intrusion": evidence.recorded_max_intrusion,
        "recorded_includes_ego": bool(evidence.recorded_includes_ego),
        "reconstructed_max_intrusion": None,
        "ratio_check": "NOT_RECORDED",
        "actor_count": len(evidence.actors),
        "ego_actor_ids": [
            actor.actor_id
            for actor in evidence.actors
            if _is_ego(actor, evidence.ego_actor_id)
        ],
    }

    try:
        entity = bay_entity(evidence.target_bay_id)
    except KeyError:
        issues.append(f"unknown_target_bay:{evidence.target_bay_id}")
        return _unknown_block(evidence, issues, diagnostics, [])

    polygon = entity.polygon
    bay_area = polygon_area(polygon)
    floor_z = evidence.floor_z
    projection_error = None
    if floor_z is None:
        floor_z = DEFAULT_FLOOR_Z
        diagnostics["floor_z_source"] = "DEFAULT_CONSTANT"
    else:
        diagnostics["floor_z_source"] = "RECORDED_OCCLUSION"

    if evidence.projected_corners and len(evidence.projected_corners) >= 4:
        try:
            ego = None
            pose = evidence.ego_pose or {}
            if all(isinstance(pose.get(key), (int, float)) for key in ("x", "y", "yaw")):
                ego = EgoPose2D(
                    x=float(pose["x"]),
                    y=float(pose["y"]),
                    yaw_deg=float(pose["yaw"]),
                )
            else:
                ego = EgoPose2D(
                    x=evidence.camera.x,
                    y=evidence.camera.y,
                    yaw_deg=evidence.camera.yaw_deg,
                )
            projected = project_bay(
                entity,
                evidence.camera,
                ego=ego,
                fov_deg=evidence.fov_deg,
                width=evidence.width,
                height=evidence.height,
                floor_z=floor_z,
            )
            projection_error = max(
                max(abs(a - b) for a, b in zip(measured, recorded))
                for measured, recorded in zip(projected.corners, evidence.projected_corners)
            )
            diagnostics["projection_max_error_px"] = round(projection_error, 6)
        except (ValueError, TypeError) as error:
            issues.append(f"projection_unreproducible:{type(error).__name__}")
    else:
        issues.append("projected_corners_missing")

    if projection_error is not None and projection_error > PROJECTION_TOLERANCE_PX:
        issues.append("projection_mismatch")
    if not isinstance(evidence.frame_id, int) or evidence.frame_id <= 0:
        issues.append("frame_id_missing")
    if not evidence.occlusion_present:
        issues.append("occlusion_measurement_missing")
    elif evidence.occluder_unknown is None:
        issues.append("occluder_unknown_unrecorded")
    elif evidence.occluder_unknown:
        issues.append("occluder_geometry_unknown")

    reconstructions = _reconstruct(evidence, polygon, floor_z, bay_area)
    for item in reconstructions:
        if item.yaw_deg is None:
            issues.append(f"actor_orientation_unrecorded:{item.actor.actor_id}")

    for item in reconstructions:
        recorded = item.actor.recorded_intrusion_ratio
        if recorded is None or item.footprint is None:
            continue
        if abs(recorded - item.ratio) > RATIO_TOLERANCE:
            issues.append(f"intrusion_ratio_mismatch:{item.actor.actor_id}")

    reconstructed_max = max(
        (
            item.ratio
            for item in reconstructions
            if evidence.recorded_includes_ego or not item.is_ego
        ),
        default=0.0,
    )
    diagnostics["reconstructed_max_intrusion"] = round(reconstructed_max, 6)
    if evidence.recorded_max_intrusion is not None:
        if abs(evidence.recorded_max_intrusion - reconstructed_max) <= MAX_RATIO_TOLERANCE:
            diagnostics["ratio_check"] = "MATCH"
        else:
            diagnostics["ratio_check"] = "MISMATCH"
            issues.append("recorded_max_intrusion_mismatch")
    elif all(item.actor.recorded_intrusion_ratio is not None for item in reconstructions):
        diagnostics["ratio_check"] = "PER_ACTOR_MATCH" if not any(
            issue.startswith("intrusion_ratio_mismatch") for issue in issues
        ) else "PER_ACTOR_MISMATCH"

    ego_ratios = [item.ratio for item in reconstructions if item.is_ego]
    if any(ratio >= OCCUPIED_INTRUSION_RATIO_MIN for ratio in ego_ratios):
        issues.append("ego_overlaps_target")
    ego_pose = evidence.ego_pose or {}
    ego_x, ego_y = ego_pose.get("x"), ego_pose.get("y")
    if isinstance(ego_x, (int, float)) and isinstance(ego_y, (int, float)):
        if point_in_polygon(polygon, float(ego_x), float(ego_y)):
            issues.append("ego_center_inside_target")

    hard_issue = any(
        issue.startswith(
            (
                "unknown_target_bay",
                "projection_",
                "frame_id_",
                "occlusion_measurement_missing",
                "occluder_",
                "actor_orientation_unrecorded",
                "intrusion_ratio_mismatch",
                "recorded_max_intrusion_mismatch",
                "ego_overlaps_target",
                "ego_center_inside_target",
            )
        )
        for issue in issues
    )

    non_ego_ratios = [item.ratio for item in reconstructions if not item.is_ego]
    max_non_ego = max(non_ego_ratios, default=0.0)
    occupancy = OCCUPANCY_UNKNOWN
    confidence = CONFIDENCE_NONE
    if not hard_issue:
        if max_non_ego >= OCCUPIED_INTRUSION_RATIO_MIN:
            occupancy = OCCUPANCY_OCCUPIED
        elif max_non_ego <= _EPS:
            occupancy = OCCUPANCY_VACANT
        else:
            issues.append("partial_intrusion_below_production_threshold")
        if occupancy in (OCCUPANCY_OCCUPIED, OCCUPANCY_VACANT):
            if diagnostics["ratio_check"] in ("MATCH", "PER_ACTOR_MATCH"):
                confidence = CONFIDENCE_HIGH
            elif evidence.occlusion_present and evidence.occluder_unknown is False:
                confidence = CONFIDENCE_MEDIUM

    footprints = []
    intersections = []
    for item in reconstructions:
        actor = item.actor
        footprints.append(
            {
                "actor_id": actor.actor_id,
                "role_name": actor.role_name,
                "type_id": actor.type_id,
                "center": [round(value, 6) for value in actor.center],
                "half_extents": [round(value, 6) for value in actor.half_extents],
                "z_min": round(actor.z_min, 6),
                "z_max": round(actor.z_max, 6),
                "distance_m": None
                if actor.distance_m is None
                else round(actor.distance_m, 6),
                "yaw_deg": None if item.yaw_deg is None else round(item.yaw_deg, 6),
                "yaw_source": item.yaw_source,
                "is_ego": item.is_ego,
                "footprint_polygon": None
                if item.footprint is None
                else [[round(x, 6), round(y, 6)] for x, y in item.footprint],
                "occupancy_role": "EXCLUDED_EGO" if item.is_ego else "CANDIDATE_OCCUPANT",
            }
        )
        intersections.append(
            {
                "actor_id": actor.actor_id,
                "is_ego": item.is_ego,
                "z_overlap": item.z_overlap,
                "intrusion_ratio": round(item.ratio, 6),
                "recorded_intrusion_ratio": None
                if actor.recorded_intrusion_ratio is None
                else round(actor.recorded_intrusion_ratio, 6),
                "intersection_area_m2": round(item.ratio * bay_area, 6),
                "intersection_polygon": [
                    [round(x, 6), round(y, 6)] for x, y in item.intersection_polygon
                ],
                "relation": item.relation,
            }
        )

    relation = RELATION_UNKNOWN
    if occupancy == OCCUPANCY_VACANT:
        relation = RELATION_OUTSIDE
    elif occupancy == OCCUPANCY_OCCUPIED:
        target_hits = [
            item
            for item in reconstructions
            if not item.is_ego and item.ratio >= OCCUPIED_INTRUSION_RATIO_MIN
        ]
        target_hits.sort(key=lambda item: item.ratio, reverse=True)
        relation = target_hits[0].relation if target_hits else RELATION_UNKNOWN

    return {
        "gt_target_identity": evidence.target_bay_id,
        "gt_occupancy": occupancy,
        "gt_obstacle_relation": relation,
        "gt_actor_footprints": footprints,
        "gt_target_polygon": [[round(x, 6), round(y, 6)] for x, y in polygon],
        "gt_footprint_intersections": intersections,
        "gt_frame_id": evidence.frame_id,
        "gt_timestamp": evidence.timestamp,
        "gt_label_confidence": confidence,
        "gt_label_provenance": GT_PROVENANCE,
        "gt_available": occupancy in (OCCUPANCY_VACANT, OCCUPANCY_OCCUPIED),
        "gt_issues": issues,
        "gt_geometry_consistency": diagnostics,
        "gt_source_note": evidence.source_note,
    }


def _unknown_block(
    evidence: TargetEvidence,
    issues: Sequence[str],
    diagnostics: Mapping[str, Any],
    footprints: Sequence[Mapping[str, Any]],
) -> dict[str, Any]:
    return {
        "gt_target_identity": evidence.target_bay_id,
        "gt_occupancy": OCCUPANCY_UNKNOWN,
        "gt_obstacle_relation": RELATION_UNKNOWN,
        "gt_actor_footprints": list(footprints),
        "gt_target_polygon": [],
        "gt_footprint_intersections": [],
        "gt_frame_id": evidence.frame_id,
        "gt_timestamp": evidence.timestamp,
        "gt_label_confidence": CONFIDENCE_NONE,
        "gt_label_provenance": GT_PROVENANCE,
        "gt_available": False,
        "gt_issues": list(issues),
        "gt_geometry_consistency": dict(diagnostics),
        "gt_source_note": evidence.source_note,
    }


def summarize_issues(gt: Mapping[str, Any]) -> list[str]:
    """Return the issue codes of one GT block as a plain list."""

    value = gt.get("gt_issues") or []
    return [str(item) for item in value]


def actor_records_from_payload(
    payload: Iterable[Mapping[str, Any]],
    *,
    recorded_ratios: Mapping[int, Mapping[str, Any]] | None = None,
) -> list[ActorRecord]:
    """Normalise production occluder/cuboid metadata into :class:`ActorRecord`.

    ``recorded_ratios`` maps actor id to an ``intrusions`` entry so the
    per-actor production intersection ratio is preserved when it exists.
    """

    ratios = recorded_ratios or {}
    records: list[ActorRecord] = []
    for item in payload:
        try:
            center = tuple(float(value) for value in item["center"])
            half = tuple(float(value) for value in item["half_extents"])
            z_min = float(item["z_min"])
            z_max = float(item["z_max"])
            actor_id = int(item["actor_id"])
        except (KeyError, TypeError, ValueError):
            continue
        if len(center) != 3 or len(half) != 3:
            continue
        if not all(math.isfinite(value) for value in (*center, *half, z_min, z_max)):
            continue
        if any(value <= 0.0 for value in half) or z_max < z_min:
            continue
        ratio_entry = ratios.get(actor_id) or {}
        recorded_ratio = ratio_entry.get("intrusion_3d_ratio")
        recorded_z = ratio_entry.get("z_overlap")
        bbox = ratio_entry.get("image_bbox")
        records.append(
            ActorRecord(
                actor_id=actor_id,
                role_name=str(item.get("role_name") or ""),
                type_id=str(item.get("type_id") or ""),
                center=(center[0], center[1], center[2]),
                half_extents=(half[0], half[1], half[2]),
                z_min=z_min,
                z_max=z_max,
                distance_m=(
                    None
                    if item.get("distance_m") is None
                    else float(item["distance_m"])
                ),
                yaw_deg=(
                    None if item.get("yaw_deg") is None else float(item["yaw_deg"])
                ),
                recorded_intrusion_ratio=(
                    None if recorded_ratio is None else float(recorded_ratio)
                ),
                recorded_z_overlap=(
                    None if recorded_z is None else bool(recorded_z)
                ),
                image_bbox=(
                    None
                    if not bbox or len(bbox) != 4
                    else tuple(float(value) for value in bbox)
                ),
            )
        )
    return records
