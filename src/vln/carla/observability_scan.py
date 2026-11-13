"""Bounded geometric observability scan for one parking bay.

This module answers a geometry question only: from which measured camera poses
is the occupancy-critical interior of a bay visible when a neighbouring bay is
occupied? It never calls a model, never moves a vehicle and never produces an
occupancy verdict. A ``GEOMETRICALLY_FEASIBLE`` result is a statement about
line of sight and projection, not about image quality, model recognition or
safe deployment.

The bay is sampled exactly like the production Target Binding evidence gate:

* the occupancy-critical interior is the painted polygon sampled at
  ``DEFAULT_CRITICAL_Z_OFFSETS`` and inset by ``DEFAULT_BOUNDARY_DEPTH_M``;
* dynamic occlusion is the exact segment/cuboid test against measured vehicle
  cuboids from :mod:`vln.carla.occlusion_geometry`;
* the acceptance threshold is the production
  ``CRITICAL_OCCLUSION_EXCLUDE_RATIO``, not a scan-specific number.

Static geometry (walls, pillars, low obstacles) is not part of the production
LOS model, which only measures drivable vehicles. A scan that searches
arbitrary free-space camera positions must include it, otherwise a camera
behind a wall would look "clear". Static hits are measured with CARLA rays by
the runner and passed in separately, so this module stays dependency-free and
the two occlusion sources stay distinguishable.

Pure Python, like the other ``vln.carla`` geometry helpers.
"""

from __future__ import annotations

import csv
import io
import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping, Optional, Sequence

from .occlusion_geometry import (
    DEFAULT_BOUNDARY_DEPTH_M,
    DEFAULT_CRITICAL_Z_OFFSETS,
    DEFAULT_SAMPLE_SPACING_M,
    OccluderBox,
    convex_hull,
    distance_to_polygon_boundary,
    sample_polygon_grid,
    segment_intersects_box,
)
from .parking_entities import CameraPose
from ..nav.binding_recovery import (
    CRITICAL_OCCLUSION_EXCLUDE_RATIO,
    CRITICAL_OCCLUSION_OCCLUDED_RATIO,
)

__all__ = [
    "SCAN_METHOD",
    "SCAN_SCHEMA",
    "COMBINED_OCCLUSION_METHOD",
    "CLASS_GEOMETRICALLY_OCCLUDED",
    "CLASS_OUT_OF_FOV",
    "CLASS_INSUFFICIENT_PROJECTION",
    "CLASS_CAMERA_COLLISION",
    "CLASS_INVALID_CAMERA_POSE",
    "CLASS_GEOMETRICALLY_FEASIBLE",
    "CLASS_UNKNOWN",
    "CLASSIFICATIONS",
    "STATIC_NONE",
    "STATIC_SCREEN",
    "STATIC_FULL",
    "ScanConfig",
    "PoseMetrics",
    "critical_region_samples",
    "project_points",
    "aim_pose",
    "orientation_candidates",
    "choose_scan_pose",
    "measure_pose",
    "classify_pose",
    "stratified_indices",
    "ring_positions",
    "local_mount_positions",
    "compose_camera_pose",
    "world_to_local_camera_pose",
    "poses_are_related",
    "group_related_poses",
    "candidate_row",
    "results_to_csv",
]

SCAN_SCHEMA = "vln.post0401.geo01.observability_scan.v1"
SCAN_METHOD = "bounded_geometric_observability_scan_v1"
COMBINED_OCCLUSION_METHOD = "dynamic_cuboid_plus_static_raycast_v1"

CLASS_GEOMETRICALLY_OCCLUDED = "GEOMETRICALLY_OCCLUDED"
CLASS_OUT_OF_FOV = "OUT_OF_FOV"
CLASS_INSUFFICIENT_PROJECTION = "INSUFFICIENT_PROJECTION"
CLASS_CAMERA_COLLISION = "CAMERA_COLLISION"
CLASS_INVALID_CAMERA_POSE = "INVALID_CAMERA_POSE"
CLASS_GEOMETRICALLY_FEASIBLE = "GEOMETRICALLY_FEASIBLE"
CLASS_UNKNOWN = "UNKNOWN"

CLASSIFICATIONS = (
    CLASS_GEOMETRICALLY_OCCLUDED,
    CLASS_OUT_OF_FOV,
    CLASS_INSUFFICIENT_PROJECTION,
    CLASS_CAMERA_COLLISION,
    CLASS_INVALID_CAMERA_POSE,
    CLASS_GEOMETRICALLY_FEASIBLE,
    CLASS_UNKNOWN,
)

STATIC_NONE = "none"
STATIC_SCREEN = "screen"
STATIC_FULL = "full"

#: The existing production hard gate for a projected ROI, from
#: ``vln.nav.image_quality``. The scan reuses it rather than inventing a
#: projection-quality threshold of its own.
MIN_PROJECTION_SIDE_PX = 8

_EPS = 1e-9


def _finite(value: float, name: str) -> float:
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must be finite")
    return result


def _polygon_area(points: Sequence[tuple[float, float]]) -> float:
    if len(points) < 3:
        return 0.0
    area = 0.0
    for index, (x0, y0) in enumerate(points):
        x1, y1 = points[(index + 1) % len(points)]
        area += x0 * y1 - x1 * y0
    return abs(area) / 2.0


@dataclass(frozen=True)
class ScanConfig:
    """A finite, reproducible scan space and measurement configuration."""

    radii_m: tuple[float, ...] = tuple(1.5 + 0.5 * index for index in range(22))
    azimuth_step_deg: float = 5.0
    heights_m: tuple[float, ...] = (1.0, 1.5, 2.0, 2.5, 3.0, 3.5)
    fov_deg: float = 110.0
    width: int = 1280
    height: int = 720
    sample_spacing_m: float = DEFAULT_SAMPLE_SPACING_M
    boundary_depth_m: float = DEFAULT_BOUNDARY_DEPTH_M
    critical_z_offsets: tuple[float, ...] = DEFAULT_CRITICAL_Z_OFFSETS
    aim_height_m: float = 0.45
    yaw_offsets_deg: tuple[float, ...] = (0.0, -8.0, 8.0)
    pitch_offsets_deg: tuple[float, ...] = (0.0, -8.0, 8.0)
    static_screen_samples: int = 96
    static_full_samples: int = 960
    ray_clearance_m: float = 0.30
    static_hit_endpoint_tolerance_m: float = 0.12

    def __post_init__(self) -> None:
        if not self.radii_m or any(not math.isfinite(r) or r <= 0.0 for r in self.radii_m):
            raise ValueError("radii_m must be positive and finite")
        if not math.isfinite(self.azimuth_step_deg) or not 0.0 < self.azimuth_step_deg <= 90.0:
            raise ValueError("azimuth_step_deg must be in (0, 90]")
        if not self.heights_m or any(not math.isfinite(h) or h <= 0.0 for h in self.heights_m):
            raise ValueError("heights_m must be positive and finite")
        if not math.isfinite(self.fov_deg) or not 0.0 < self.fov_deg < 180.0:
            raise ValueError("fov_deg must be in (0, 180)")
        if type(self.width) is not int or type(self.height) is not int:
            raise ValueError("width and height must be integers")
        if self.width < 1 or self.height < 1:
            raise ValueError("width and height must be positive")
        if not math.isfinite(self.sample_spacing_m) or self.sample_spacing_m <= 0.0:
            raise ValueError("sample_spacing_m must be positive and finite")
        if not math.isfinite(self.boundary_depth_m) or self.boundary_depth_m <= 0.0:
            raise ValueError("boundary_depth_m must be positive and finite")
        if not self.critical_z_offsets:
            raise ValueError("critical_z_offsets must not be empty")
        if not math.isfinite(self.aim_height_m):
            raise ValueError("aim_height_m must be finite")
        if type(self.static_screen_samples) is not int or self.static_screen_samples < 1:
            raise ValueError("static_screen_samples must be a positive integer")
        if type(self.static_full_samples) is not int or self.static_full_samples < 1:
            raise ValueError("static_full_samples must be a positive integer")
        if not math.isfinite(self.ray_clearance_m) or self.ray_clearance_m <= 0.0:
            raise ValueError("ray_clearance_m must be positive and finite")
        if (
            not math.isfinite(self.static_hit_endpoint_tolerance_m)
            or self.static_hit_endpoint_tolerance_m < 0.0
        ):
            raise ValueError("static_hit_endpoint_tolerance_m must be non-negative")

    @property
    def azimuths_deg(self) -> tuple[float, ...]:
        count = int(round(360.0 / self.azimuth_step_deg))
        if abs(count * self.azimuth_step_deg - 360.0) > 1e-6:
            raise ValueError("azimuth_step_deg must divide 360 exactly")
        return tuple(index * self.azimuth_step_deg for index in range(count))

    def to_metadata(self) -> dict:
        return {
            "radii_m": list(self.radii_m),
            "azimuth_step_deg": self.azimuth_step_deg,
            "heights_m": list(self.heights_m),
            "fov_deg": self.fov_deg,
            "width": self.width,
            "height": self.height,
            "sample_spacing_m": self.sample_spacing_m,
            "boundary_depth_m": self.boundary_depth_m,
            "critical_z_offsets": list(self.critical_z_offsets),
            "aim_height_m": self.aim_height_m,
            "yaw_offsets_deg": list(self.yaw_offsets_deg),
            "pitch_offsets_deg": list(self.pitch_offsets_deg),
            "static_screen_samples": self.static_screen_samples,
            "static_full_samples": self.static_full_samples,
            "ray_clearance_m": self.ray_clearance_m,
            "static_hit_endpoint_tolerance_m": self.static_hit_endpoint_tolerance_m,
            "acceptance_thresholds": {
                "critical_occlusion_exclude_ratio": CRITICAL_OCCLUSION_EXCLUDE_RATIO,
                "critical_occlusion_occluded_ratio": CRITICAL_OCCLUSION_OCCLUDED_RATIO,
                "source": "vln.nav.binding_recovery",
            },
            "min_projection_side_px": MIN_PROJECTION_SIDE_PX,
            "min_projection_source": "vln.nav.image_quality._MIN_ROI_SIDE",
        }


def critical_region_samples(
    polygon: Sequence[tuple[float, float]],
    *,
    floor_z: float,
    config: ScanConfig,
) -> tuple[tuple[float, float, float], ...]:
    """The production occupancy-critical samples, in the same order."""

    samples: list[tuple[float, float, float]] = []
    for offset in config.critical_z_offsets:
        for sample in sample_polygon_grid(
            polygon, z=float(floor_z) + float(offset), spacing_m=config.sample_spacing_m
        ):
            if (
                distance_to_polygon_boundary(polygon, sample[0], sample[1])
                > config.boundary_depth_m
            ):
                samples.append(sample)
    return tuple(samples)


def project_points(
    pose: CameraPose,
    points: Sequence[tuple[float, float, float]],
    *,
    fov_deg: float,
    width: int,
    height: int,
) -> tuple[Optional[tuple[float, float, float]], ...]:
    """Pinhole projection with the camera basis computed once.

    Same equations as :func:`vln.carla.parking_entities.project_point`, which
    calls ``pose.basis()`` per point; this variant exists so a dense scan does
    not recompute trigonometry hundreds of times per pose.
    """

    forward, right, up = pose.basis()
    focal = (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
    result: list[Optional[tuple[float, float, float]]] = []
    for point in points:
        dx = point[0] - pose.x
        dy = point[1] - pose.y
        dz = point[2] - pose.z
        depth = dx * forward[0] + dy * forward[1] + dz * forward[2]
        if depth <= 0.05:
            result.append(None)
            continue
        lateral = dx * right[0] + dy * right[1] + dz * right[2]
        vertical = dx * up[0] + dy * up[1] + dz * up[2]
        result.append(
            (
                width / 2.0 + focal * lateral / depth,
                height / 2.0 - focal * vertical / depth,
                depth,
            )
        )
    return tuple(result)


def aim_pose(
    position: tuple[float, float, float],
    aim_point: tuple[float, float, float],
) -> CameraPose:
    """Level (zero-roll) pose at ``position`` looking at ``aim_point``."""

    dx = aim_point[0] - position[0]
    dy = aim_point[1] - position[1]
    dz = aim_point[2] - position[2]
    horizontal = math.hypot(dx, dy)
    yaw = math.degrees(math.atan2(dy, dx)) if horizontal > _EPS else 0.0
    pitch = math.degrees(math.atan2(dz, horizontal)) if horizontal > _EPS else -90.0
    return CameraPose(float(position[0]), float(position[1]), float(position[2]), yaw, pitch, 0.0)


def orientation_candidates(
    position: tuple[float, float, float],
    aim_point: tuple[float, float, float],
    config: ScanConfig,
) -> tuple[CameraPose, ...]:
    """The fixed orientation family applied at every scan position."""

    base = aim_pose(position, aim_point)
    poses: list[CameraPose] = []
    for yaw_offset in config.yaw_offsets_deg:
        for pitch_offset in config.pitch_offsets_deg:
            poses.append(
                CameraPose(
                    base.x,
                    base.y,
                    base.z,
                    base.yaw_deg + float(yaw_offset),
                    base.pitch_deg + float(pitch_offset),
                    0.0,
                )
            )
    return tuple(poses)


def _in_frame(
    projected: Optional[tuple[float, float, float]],
    width: int,
    height: int,
) -> bool:
    return bool(
        projected is not None
        and 0.0 <= projected[0] < width
        and 0.0 <= projected[1] < height
    )


def stratified_indices(indices: Sequence[int], count: int) -> tuple[int, ...]:
    """Evenly spaced deterministic subset, always including the first index."""

    if count < 1:
        raise ValueError("count must be positive")
    values = list(indices)
    if len(values) <= count:
        return tuple(values)
    step = len(values) / float(count)
    picked: list[int] = []
    for position in range(count):
        index = values[int(position * step)]
        if not picked or index != picked[-1]:
            picked.append(index)
    return tuple(picked)


@dataclass(frozen=True)
class PoseMetrics:
    """Measured visibility and projection of one bay from one camera pose."""

    all_corners_in_frame: bool
    corners_in_frame: int
    corner_count: int
    critical_sample_count: int
    critical_in_frame: int
    critical_out_of_frame: int
    dynamic_hit_count: int
    static_hit_count: int
    combined_hit_count: int
    visible_count: int
    dynamic_occluded_ratio: float
    static_occluded_ratio: float
    combined_occluded_ratio: float
    critical_in_frame_ratio: float
    projected_bbox: Optional[tuple[float, float, float, float]]
    projected_width_px: float
    projected_height_px: float
    projected_critical_area_px2: float
    visible_critical_area_px2: float
    image_truncated: bool
    static_measurement: str
    static_samples_measured: int
    static_samples_available: int
    static_hit_actor_ids: tuple[int, ...] = ()
    static_hit_points: tuple[tuple[float, float, float], ...] = ()
    notes: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "all_corners_in_frame": self.all_corners_in_frame,
            "corners_in_frame": self.corners_in_frame,
            "corner_count": self.corner_count,
            "critical_sample_count": self.critical_sample_count,
            "critical_in_frame": self.critical_in_frame,
            "critical_out_of_frame": self.critical_out_of_frame,
            "dynamic_hit_count": self.dynamic_hit_count,
            "static_hit_count": self.static_hit_count,
            "combined_hit_count": self.combined_hit_count,
            "visible_count": self.visible_count,
            "dynamic_occluded_ratio": round(self.dynamic_occluded_ratio, 6),
            "static_occluded_ratio": round(self.static_occluded_ratio, 6),
            "combined_occluded_ratio": round(self.combined_occluded_ratio, 6),
            "critical_in_frame_ratio": round(self.critical_in_frame_ratio, 6),
            "projected_bbox": (
                [round(value, 2) for value in self.projected_bbox]
                if self.projected_bbox is not None
                else None
            ),
            "projected_width_px": round(self.projected_width_px, 2),
            "projected_height_px": round(self.projected_height_px, 2),
            "projected_critical_area_px2": round(self.projected_critical_area_px2, 1),
            "visible_critical_area_px2": round(self.visible_critical_area_px2, 1),
            "image_truncated": self.image_truncated,
            "static_measurement": self.static_measurement,
            "static_samples_measured": self.static_samples_measured,
            "static_samples_available": self.static_samples_available,
            "static_hit_actor_ids": list(self.static_hit_actor_ids),
            "static_hit_points": [
                [round(value, 3) for value in point] for point in self.static_hit_points
            ],
            "notes": list(self.notes),
        }


def measure_pose(
    *,
    pose: CameraPose,
    polygon: Sequence[tuple[float, float]],
    floor_z: float,
    critical_samples: Sequence[tuple[float, float, float]],
    occluders: Sequence[OccluderBox] = (),
    config: Optional[ScanConfig] = None,
    static_hits: Optional[Mapping[int, bool]] = None,
    static_measurement: str = STATIC_NONE,
    static_hit_actor_ids: Sequence[int] = (),
    static_hit_points: Sequence[tuple[float, float, float]] = (),
) -> PoseMetrics:
    """Measure one pose against the production critical-region definition.

    ``static_hits`` maps an index in ``critical_samples`` to a measured static
    occlusion. Only in-frame samples are ever part of the ratio, exactly like
    the production LOS measurement.
    """

    config = config or ScanConfig()
    corners = [(x, y, float(floor_z)) for x, y in polygon]
    corner_projections = project_points(
        pose, corners, fov_deg=config.fov_deg, width=config.width, height=config.height
    )
    corners_in_frame = sum(
        1 for point in corner_projections if _in_frame(point, config.width, config.height)
    )
    all_corners_in_frame = corners_in_frame == len(corners)

    projections = project_points(
        pose,
        critical_samples,
        fov_deg=config.fov_deg,
        width=config.width,
        height=config.height,
    )
    in_frame_indices = [
        index
        for index, point in enumerate(projections)
        if _in_frame(point, config.width, config.height)
    ]
    dynamic_hits: list[int] = []
    static_hits_confirmed: list[int] = []
    sampled_indices: list[int] = []
    if in_frame_indices:
        for index in in_frame_indices:
            sample = critical_samples[index]
            if any(
                segment_intersects_box((pose.x, pose.y, pose.z), sample, box)
                for box in occluders
            ):
                dynamic_hits.append(index)
        if static_hits is not None:
            sampled_indices = [
                index for index in in_frame_indices if index in static_hits
            ]
            static_hits_confirmed = [
                index for index in sampled_indices if static_hits.get(index, False)
            ]
    combined = sorted(set(dynamic_hits) | set(static_hits_confirmed))
    in_frame_count = len(in_frame_indices)
    dynamic_denominator = in_frame_count if in_frame_count else 1
    dynamic_ratio = len(dynamic_hits) / dynamic_denominator if in_frame_count else 1.0
    if static_hits is None:
        static_ratio = 0.0
        combined_ratio = dynamic_ratio
    elif sampled_indices:
        dynamic_in_sample = [
            index for index in sampled_indices if index in set(dynamic_hits)
        ]
        combined_in_sample = sorted(
            set(dynamic_in_sample) | set(static_hits_confirmed)
        )
        static_ratio = len(static_hits_confirmed) / len(sampled_indices)
        combined_ratio = len(combined_in_sample) / len(sampled_indices)
    else:
        static_ratio = 1.0
        combined_ratio = 1.0

    visible_points = [
        (projections[index][0], projections[index][1])  # type: ignore[index]
        for index in in_frame_indices
        if index not in set(combined)
    ]
    all_points = [
        (projections[index][0], projections[index][1])  # type: ignore[index]
        for index in in_frame_indices
    ]
    bbox = None
    width_px = height_px = 0.0
    if all_points:
        xs = [point[0] for point in all_points]
        ys = [point[1] for point in all_points]
        bbox = (min(xs), min(ys), max(xs), max(ys))
        width_px = bbox[2] - bbox[0]
        height_px = bbox[3] - bbox[1]
    projected_area = _polygon_area(convex_hull(all_points)) if len(all_points) >= 3 else 0.0
    visible_area = (
        _polygon_area(convex_hull(visible_points)) if len(visible_points) >= 3 else 0.0
    )
    truncated = corners_in_frame != len(corners) or in_frame_count != len(critical_samples)

    measured = len(sampled_indices)
    notes: list[str] = []
    if in_frame_count == 0:
        notes.append("no critical sample is in frame; ratio set to 1.0")
    if static_measurement == STATIC_NONE:
        notes.append("static geometry not measured for this pose")
    elif len(sampled_indices) < in_frame_count:
        notes.append(
            "combined ratio is measured on a stratified static subset; "
            "dynamic ratio uses every in-frame sample"
        )

    return PoseMetrics(
        all_corners_in_frame=all_corners_in_frame,
        corners_in_frame=corners_in_frame,
        corner_count=len(corners),
        critical_sample_count=len(critical_samples),
        critical_in_frame=in_frame_count,
        critical_out_of_frame=len(critical_samples) - in_frame_count,
        dynamic_hit_count=len(dynamic_hits),
        static_hit_count=len(static_hits_confirmed),
        combined_hit_count=len(combined),
        visible_count=in_frame_count - len(combined),
        dynamic_occluded_ratio=dynamic_ratio,
        static_occluded_ratio=static_ratio,
        combined_occluded_ratio=combined_ratio,
        critical_in_frame_ratio=in_frame_count / len(critical_samples)
        if critical_samples
        else 0.0,
        projected_bbox=bbox,
        projected_width_px=width_px,
        projected_height_px=height_px,
        projected_critical_area_px2=projected_area,
        visible_critical_area_px2=visible_area,
        image_truncated=truncated,
        static_measurement=static_measurement,
        static_samples_measured=measured,
        static_samples_available=in_frame_count,
        static_hit_actor_ids=tuple(static_hit_actor_ids),
        static_hit_points=tuple(static_hit_points),
        notes=tuple(notes),
    )


def choose_scan_pose(
    *,
    position: tuple[float, float, float],
    aim_point: tuple[float, float, float],
    polygon: Sequence[tuple[float, float]],
    floor_z: float,
    critical_samples: Sequence[tuple[float, float, float]],
    occluders: Sequence[OccluderBox] = (),
    config: Optional[ScanConfig] = None,
    coarse_stride: int = 8,
) -> tuple[Optional[CameraPose], dict]:
    """Choose the best of the fixed orientation family for one position.

    The orientation does not change line of sight, only which samples are
    inside the frame, so the coarse pass scores framing and uses a stratified
    subset of critical samples; the winner is then measured on all samples by
    the caller. Selection is deterministic: lowest coarse occlusion ratio,
    then most in-frame samples, then the first candidate in the fixed order.
    """

    config = config or ScanConfig()
    corners = [(x, y, float(floor_z)) for x, y in polygon]
    stride = max(1, int(coarse_stride))
    coarse_indices = list(range(0, len(critical_samples), stride))
    coarse_samples = [critical_samples[index] for index in coarse_indices]
    best: Optional[tuple[tuple[float, int], CameraPose, dict]] = None
    evaluated = []
    for pose in orientation_candidates(position, aim_point, config):
        corners_projected = project_points(
            pose, corners, fov_deg=config.fov_deg, width=config.width, height=config.height
        )
        corners_visible = sum(
            1
            for point in corners_projected
            if _in_frame(point, config.width, config.height)
        )
        if corners_visible != len(corners):
            evaluated.append(
                {
                    "yaw_deg": round(pose.yaw_deg, 4),
                    "pitch_deg": round(pose.pitch_deg, 4),
                    "corners_in_frame": corners_visible,
                    "rejected": "corners_out_of_frame",
                }
            )
            continue
        projected = project_points(
            pose,
            coarse_samples,
            fov_deg=config.fov_deg,
            width=config.width,
            height=config.height,
        )
        in_frame = [
            index
            for index, point in enumerate(projected)
            if _in_frame(point, config.width, config.height)
        ]
        if not in_frame:
            evaluated.append(
                {
                    "yaw_deg": round(pose.yaw_deg, 4),
                    "pitch_deg": round(pose.pitch_deg, 4),
                    "corners_in_frame": corners_visible,
                    "rejected": "no_critical_sample_in_frame",
                }
            )
            continue
        hits = 0
        for index in in_frame:
            sample = coarse_samples[index]
            if any(
                segment_intersects_box((pose.x, pose.y, pose.z), sample, box)
                for box in occluders
            ):
                hits += 1
        ratio = hits / len(in_frame)
        evaluated.append(
            {
                "yaw_deg": round(pose.yaw_deg, 4),
                "pitch_deg": round(pose.pitch_deg, 4),
                "corners_in_frame": corners_visible,
                "coarse_in_frame": len(in_frame),
                "coarse_occluded": hits,
                "coarse_ratio": round(ratio, 6),
            }
        )
        score = (ratio, -len(in_frame))
        if best is None or score < best[0]:
            best = (score, pose, evaluated[-1])
    if best is None:
        return None, {
            "reason": "no_orientation_frames_all_bay_corners",
            "orientations": evaluated,
        }
    return best[1], {
        "selection": "lowest_coarse_occlusion_then_most_in_frame",
        "coarse_stride": stride,
        "coarse_sample_count": len(coarse_samples),
        "chosen": best[2],
        "orientations": evaluated,
    }


def classify_pose(
    metrics: PoseMetrics,
    *,
    invalid_reason: Optional[str] = None,
    collision_reason: Optional[str] = None,
    intrusion_3d_ratio: float = 0.0,
) -> tuple[str, tuple[str, ...]]:
    """Map measured metrics to one of the pre-declared scan classes.

    Order: pose validity, collision, field of view, projection size, physical
    intrusion, combined occlusion. ``GEOMETRICALLY_FEASIBLE`` requires the
    production VACANT-eligibility geometry: whole bay in frame, no volume
    intrusion, and combined critical occlusion below the production exclusion
    ratio. Image quality and model behaviour are outside this classification.
    """

    reasons: list[str] = []
    if invalid_reason:
        return CLASS_INVALID_CAMERA_POSE, (invalid_reason,)
    if collision_reason:
        return CLASS_CAMERA_COLLISION, (collision_reason,)
    if metrics.corner_count == 0:
        return CLASS_UNKNOWN, ("no_bay_corners",)
    if not metrics.all_corners_in_frame or metrics.critical_in_frame == 0:
        reasons.append(
            "bay_corners_out_of_frame"
            if not metrics.all_corners_in_frame
            else "critical_region_out_of_frame"
        )
        return CLASS_OUT_OF_FOV, tuple(reasons)
    if (
        metrics.projected_width_px < MIN_PROJECTION_SIDE_PX
        or metrics.projected_height_px < MIN_PROJECTION_SIDE_PX
    ):
        return CLASS_INSUFFICIENT_PROJECTION, ("projected_roi_below_min_side",)
    if metrics.static_measurement == STATIC_NONE:
        return CLASS_UNKNOWN, ("static_geometry_not_measured",)
    if intrusion_3d_ratio >= 0.10:
        return CLASS_GEOMETRICALLY_OCCLUDED, ("target_volume_intrusion",)
    if metrics.combined_occluded_ratio >= CRITICAL_OCCLUSION_EXCLUDE_RATIO:
        return CLASS_GEOMETRICALLY_OCCLUDED, ("critical_region_occluded",)
    return CLASS_GEOMETRICALLY_FEASIBLE, ()


def ring_positions(
    *,
    center: tuple[float, float],
    floor_z: float,
    config: ScanConfig,
) -> tuple[dict, ...]:
    """Deterministic cylindrical sample around the bay centre.

    The position list is a pure function of the configuration; it is generated
    before any measurement and is never expanded in response to results.
    """

    positions: list[dict] = []
    index = 0
    for radius in config.radii_m:
        for azimuth in config.azimuths_deg:
            radians = math.radians(azimuth)
            x = center[0] + radius * math.cos(radians)
            y = center[1] + radius * math.sin(radians)
            for height in config.heights_m:
                positions.append(
                    {
                        "index": index,
                        "stratum": "ring",
                        "radius_m": float(radius),
                        "azimuth_deg": float(azimuth),
                        "height_above_floor_m": float(height),
                        "position": (float(x), float(y), float(floor_z) + float(height)),
                    }
                )
                index += 1
    return tuple(positions)


def local_mount_positions(
    *,
    ego_pose: CameraPose,
    offsets: Sequence[tuple[float, float, float]],
) -> tuple[dict, ...]:
    """Camera positions in the ego body frame, using the production transform."""

    positions: list[dict] = []
    for index, offset in enumerate(offsets):
        world = compose_camera_pose(
            ego_pose, offset, local_pitch_deg=0.0, local_yaw_deg=0.0, local_roll_deg=0.0
        )
        positions.append(
            {
                "index": index,
                "stratum": "ego_mount",
                "local_offset": tuple(float(value) for value in offset),
                "position": (world.x, world.y, world.z),
            }
        )
    return tuple(positions)


def _rotation_matrix(pose: CameraPose) -> tuple[tuple[float, ...], ...]:
    forward, right, up = pose.basis()
    return (
        (forward[0], right[0], up[0]),
        (forward[1], right[1], up[1]),
        (forward[2], right[2], up[2]),
    )


def _matmul(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> tuple[tuple[float, ...], ...]:
    return tuple(
        tuple(sum(first[row][k] * second[k][column] for k in range(3)) for column in range(3))
        for row in range(3)
    )


def _matvec(
    matrix: Sequence[Sequence[float]], vector: Sequence[float]
) -> tuple[float, float, float]:
    return tuple(
        sum(matrix[row][k] * vector[k] for k in range(3)) for row in range(3)
    )  # type: ignore[return-value]


def _euler_from_matrix(
    matrix: Sequence[Sequence[float]],
) -> tuple[float, float, float]:
    forward = (matrix[0][0], matrix[1][0], matrix[2][0])
    right = (matrix[0][1], matrix[1][1], matrix[2][1])
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, forward[2]))))
    yaw = math.degrees(math.atan2(forward[1], forward[0]))
    cos_yaw, sin_yaw = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    level_right = (-sin_yaw, cos_yaw, 0.0)
    level_up = (
        forward[1] * level_right[2] - forward[2] * level_right[1],
        forward[2] * level_right[0] - forward[0] * level_right[2],
        forward[0] * level_right[1] - forward[1] * level_right[0],
    )
    # CameraPose.basis() rotates ``right`` towards its own ``up`` by +roll. CARLA
    # records the opposite sign, so negate to reproduce the composed basis.
    roll = -math.degrees(
        math.atan2(
            sum(right[i] * level_up[i] for i in range(3)),
            sum(right[i] * level_right[i] for i in range(3)),
        )
    )
    return yaw, pitch, roll


def compose_camera_pose(
    ego_pose: CameraPose,
    offset: tuple[float, float, float],
    *,
    local_pitch_deg: float,
    local_yaw_deg: float,
    local_roll_deg: float = 0.0,
) -> CameraPose:
    """World pose of a camera mounted at ``offset`` in the ego body frame.

    Reproduces CARLA's child-transform composition, validated against the eight
    recorded POST-04-01-REAL-01 camera transforms.
    """

    ego_rotation = _rotation_matrix(ego_pose)
    local_pose = CameraPose(
        0.0, 0.0, 0.0, float(local_yaw_deg), float(local_pitch_deg), float(local_roll_deg)
    )
    world_rotation = _matmul(ego_rotation, _rotation_matrix(local_pose))
    translated = _matvec(ego_rotation, offset)
    yaw, pitch, roll = _euler_from_matrix(world_rotation)
    return CameraPose(
        ego_pose.x + translated[0],
        ego_pose.y + translated[1],
        ego_pose.z + translated[2],
        yaw,
        pitch,
        roll,
    )


def world_to_local_camera_pose(
    ego_pose: CameraPose,
    camera_pose: CameraPose,
) -> CameraPose:
    """Inverse of :func:`compose_camera_pose` for a world camera pose.

    Returns a pose whose translation is the ego-frame offset and whose Euler
    angles are the local pitch/yaw/roll. ``capture_binding_frame`` accepts the
    offset/pitch/yaw but not roll; the residual roll is the only difference
    between the requested world pose and the attached-camera pose.
    """

    ego_rotation = _rotation_matrix(ego_pose)
    inverse = tuple(
        tuple(ego_rotation[column][row] for column in range(3))
        for row in range(3)
    )
    translation = _matvec(
        inverse,
        (
            camera_pose.x - ego_pose.x,
            camera_pose.y - ego_pose.y,
            camera_pose.z - ego_pose.z,
        ),
    )
    local_rotation = _matmul(inverse, _rotation_matrix(camera_pose))
    yaw, pitch, roll = _euler_from_matrix(local_rotation)
    return CameraPose(
        translation[0], translation[1], translation[2], yaw, pitch, roll
    )


def poses_are_related(first: CameraPose, second: CameraPose) -> bool:
    """The production view-correlation rule (0.5 m, 8 deg yaw, 8 deg pitch)."""

    distance = math.sqrt(
        (first.x - second.x) ** 2
        + (first.y - second.y) ** 2
        + (first.z - second.z) ** 2
    )
    yaw_delta = abs((first.yaw_deg - second.yaw_deg + 180.0) % 360.0 - 180.0)
    return (
        distance <= 0.5
        and yaw_delta <= 8.0
        and abs(first.pitch_deg - second.pitch_deg) <= 8.0
    )


def group_related_poses(
    poses: Sequence[CameraPose],
) -> tuple[tuple[int, ...], ...]:
    """Group poses with the production correlation rule, preserving order."""

    groups: list[list[int]] = []
    for index, pose in enumerate(poses):
        for group in groups:
            if poses_are_related(pose, poses[group[0]]):
                group.append(index)
                break
        else:
            groups.append([index])
    return tuple(tuple(group) for group in groups)


def candidate_row(record: Mapping[str, Any]) -> dict:
    """One flat CSV row derived from a candidate result record."""

    pose = record.get("pose") or {}
    metrics = record.get("metrics") or {}
    static_geometry = record.get("static_geometry") or {}
    return {
        "index": record.get("index"),
        "stratum": record.get("stratum"),
        "classification": record.get("classification"),
        "reasons": "|".join(record.get("reasons") or ()),
        "x": _round(pose.get("x")),
        "y": _round(pose.get("y")),
        "z": _round(pose.get("z")),
        "yaw_deg": _round(pose.get("yaw_deg"), 3),
        "pitch_deg": _round(pose.get("pitch_deg"), 3),
        "radius_m": _round(record.get("radius_m")),
        "azimuth_deg": _round(record.get("azimuth_deg")),
        "height_above_floor_m": _round(record.get("height_above_floor_m")),
        "distance_to_bay_center_m": _round(record.get("distance_to_bay_center_m")),
        "distance_to_ego_m": _round(record.get("horizontal_distance_to_ego_m")),
        "within_historical_mount_envelope": record.get("within_historical_mount_envelope"),
        "all_corners_in_frame": metrics.get("all_corners_in_frame"),
        "critical_in_frame": metrics.get("critical_in_frame"),
        "critical_sample_count": metrics.get("critical_sample_count"),
        "dynamic_occluded_ratio": metrics.get("dynamic_occluded_ratio"),
        "static_occluded_ratio": metrics.get("static_occluded_ratio"),
        "combined_occluded_ratio": metrics.get("combined_occluded_ratio"),
        "static_measurement": metrics.get("static_measurement"),
        "projected_width_px": metrics.get("projected_width_px"),
        "projected_height_px": metrics.get("projected_height_px"),
        "projected_critical_area_px2": metrics.get("projected_critical_area_px2"),
        "camera_collision": static_geometry.get("camera_collision"),
        "floor_z": _round(static_geometry.get("floor_z"), 3),
        "ceiling_z": _round(static_geometry.get("ceiling_z"), 3),
    }


def _round(value: Any, digits: int = 4) -> Any:
    if value is None:
        return None
    try:
        return round(float(value), digits)
    except (TypeError, ValueError):
        return value


def results_to_csv(records: Iterable[Mapping[str, Any]]) -> str:
    """Stable CSV serialization of candidate result records."""

    buffer = io.StringIO()
    rows = [candidate_row(record) for record in records]
    fieldnames = list(
        rows[0].keys()
        if rows
        else [
            "index",
            "stratum",
            "classification",
            "reasons",
            "x",
            "y",
            "z",
            "yaw_deg",
            "pitch_deg",
            "radius_m",
            "azimuth_deg",
            "height_above_floor_m",
            "distance_to_bay_center_m",
            "distance_to_ego_m",
            "within_historical_mount_envelope",
            "all_corners_in_frame",
            "critical_in_frame",
            "critical_sample_count",
            "dynamic_occluded_ratio",
            "static_occluded_ratio",
            "combined_occluded_ratio",
            "static_measurement",
            "projected_width_px",
            "projected_height_px",
            "projected_critical_area_px2",
            "camera_collision",
            "floor_z",
            "ceiling_z",
        ]
    )
    writer = csv.DictWriter(buffer, fieldnames=fieldnames, extrasaction="ignore")
    writer.writeheader()
    for row in rows:
        writer.writerow(row)
    return buffer.getvalue()
