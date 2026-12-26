"""Ground-plane occupancy region for the model input overlay.

The older verification overlay used ``REGION_CRITICAL.image_hull``: a convex
hull of visible samples at several heights. That hull expands outside the bay's
painted floor polygon and can cover an adjacent parked car. This module builds
the model-facing region from the bay's real ground polygon instead.

It is deliberately fail-closed: behind-camera vertices, non-finite projections,
empty/outside-frame polygons and degenerate areas produce an invalid region
with a reason code. Callers must not draw an overlay in that case.
"""

from __future__ import annotations

import hashlib
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence

from .image_annotate import draw_badge, draw_polygon, draw_polyline
from .observation import write_rgb_png
from .parking_entities import (
    CameraPose,
    polygon_area,
    project_point,
)

__all__ = [
    "GroundPlaneRegion",
    "project_ground_plane_region",
    "clip_polygon_to_frame",
    "polygon_centroid",
    "render_ground_plane_overlay",
    "write_ground_plane_model_overlay",
]

_EPS = 1e-9
DEFAULT_MIN_AREA_PX = 4.0


@dataclass(frozen=True)
class GroundPlaneRegion:
    valid: bool
    reason: str | None
    polygon: tuple[tuple[float, float], ...]
    projected_corners: tuple[tuple[float, float], ...]
    depths: tuple[float, ...]
    all_vertices_in_frame: bool
    clipped: bool
    area_px: float
    in_frame_ratio: float
    width: int
    height: int
    floor_z: float

    def metadata(self) -> dict[str, Any]:
        return {
            "valid": self.valid,
            "reason": self.reason,
            "status": "VALID" if self.valid else "INVALID",
            "polygon": [[round(u, 3), round(v, 3)] for u, v in self.polygon],
            "projected_corners": [
                [round(u, 3), round(v, 3)] for u, v in self.projected_corners
            ],
            "depths": [round(d, 6) for d in self.depths],
            "all_vertices_in_frame": self.all_vertices_in_frame,
            "clipped": self.clipped,
            "area_px": round(self.area_px, 3),
            "in_frame_ratio": round(self.in_frame_ratio, 6),
            "width": self.width,
            "height": self.height,
            "floor_z": round(self.floor_z, 6),
            "source": "ground_polygon_world_projection",
        }


def _inside_rect(u: float, v: float, width: int, height: int) -> bool:
    return 0.0 <= u < float(width) and 0.0 <= v < float(height)


def _clip_edge(
    points: Sequence[tuple[float, float]],
    inside,
    intersect,
) -> list[tuple[float, float]]:
    if not points:
        return []
    output: list[tuple[float, float]] = []
    previous = points[-1]
    previous_inside = inside(previous)
    for point in points:
        point_inside = inside(point)
        if point_inside:
            if not previous_inside:
                output.append(intersect(previous, point))
            output.append(point)
        elif previous_inside:
            output.append(intersect(previous, point))
        previous = point
        previous_inside = point_inside
    return output


def _dedupe(points: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    cleaned: list[tuple[float, float]] = []
    for point in points:
        if not cleaned or (
            abs(point[0] - cleaned[-1][0]) > _EPS
            or abs(point[1] - cleaned[-1][1]) > _EPS
        ):
            cleaned.append(point)
    if len(cleaned) > 2 and (
        abs(cleaned[0][0] - cleaned[-1][0]) <= _EPS
        and abs(cleaned[0][1] - cleaned[-1][1]) <= _EPS
    ):
        cleaned.pop()
    return cleaned


def clip_polygon_to_frame(
    points: Sequence[tuple[float, float]],
    *,
    width: int,
    height: int,
) -> tuple[tuple[float, float], ...]:
    """Sutherland-Hodgman clip of a ground polygon to the image rectangle.

    The subject polygon may be concave; the clip rectangle is convex. Vertex
    order is preserved. No convex hull is constructed.
    """

    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        raise ValueError("width and height must be positive integers")
    if len(points) < 3:
        raise ValueError("polygon must contain at least three points")
    clipped = list(points)

    def clip_axis(value_index: int, bound: float, keep_greater: bool):
        def inside(point):
            return (
                point[value_index] >= bound - _EPS
                if keep_greater
                else point[value_index] <= bound + _EPS
            )

        def intersect(p0, p1):
            a = p0[value_index]
            b = p1[value_index]
            denom = b - a
            t = 0.0 if abs(denom) <= _EPS else (bound - a) / denom
            return (
                p0[0] + t * (p1[0] - p0[0]),
                p0[1] + t * (p1[1] - p0[1]),
            )

        return inside, intersect

    for value_index, bound, keep_greater in (
        (0, 0.0, True),
        (0, float(width), False),
        (1, 0.0, True),
        (1, float(height), False),
    ):
        inside, intersect = clip_axis(value_index, bound, keep_greater)
        clipped = _clip_edge(clipped, inside, intersect)
        if not clipped:
            return ()
    return tuple(_dedupe(clipped))


def polygon_centroid(
    polygon: Sequence[tuple[float, float]],
) -> tuple[float, float]:
    if len(polygon) < 3:
        raise ValueError("polygon must contain at least three points")
    signed_area = 0.0
    cx = 0.0
    cy = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        cross = x0 * y1 - x1 * y0
        signed_area += cross
        cx += (x0 + x1) * cross
        cy += (y0 + y1) * cross
    signed_area *= 0.5
    if abs(signed_area) <= _EPS:
        return (
            sum(point[0] for point in polygon) / len(polygon),
            sum(point[1] for point in polygon) / len(polygon),
        )
    return cx / (6.0 * signed_area), cy / (6.0 * signed_area)


def project_ground_plane_region(
    polygon_world: Sequence[tuple[float, float]],
    camera_pose: CameraPose,
    *,
    fov_deg: float,
    width: int,
    height: int,
    floor_z: float,
    min_area_px: float = DEFAULT_MIN_AREA_PX,
) -> GroundPlaneRegion:
    """Project and frame-clip a real bay ground polygon.

    All vertices must project in front of the camera. The returned region is
    valid only when the clipped polygon has real area; otherwise callers must
    fail closed and must not call the model.
    """

    def invalid(reason: str, corners=(), depths=()) -> GroundPlaneRegion:
        return GroundPlaneRegion(
            valid=False,
            reason=reason,
            polygon=(),
            projected_corners=tuple(corners),
            depths=tuple(depths),
            all_vertices_in_frame=False,
            clipped=False,
            area_px=0.0,
            in_frame_ratio=0.0,
            width=width if isinstance(width, int) else 0,
            height=height if isinstance(height, int) else 0,
            floor_z=floor_z if isinstance(floor_z, (int, float)) else 0.0,
        )

    if not math.isfinite(fov_deg) or not 0.0 < fov_deg < 180.0:
        return invalid("invalid_fov")
    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        return invalid("invalid_image_size")
    if not math.isfinite(floor_z):
        return invalid("invalid_floor_z")
    if len(polygon_world) < 3:
        return invalid("invalid_polygon")
    if not math.isfinite(min_area_px) or min_area_px <= 0.0:
        return invalid("invalid_min_area")

    projected: list[tuple[float, float]] = []
    depths: list[float] = []
    for x, y in polygon_world:
        if not (math.isfinite(float(x)) and math.isfinite(float(y))):
            return invalid("invalid_polygon")
        try:
            point = project_point(
                camera_pose,
                (float(x), float(y), float(floor_z)),
                fov_deg=fov_deg,
                width=width,
                height=height,
            )
        except (TypeError, ValueError):
            return invalid("projection_error")
        if point is None:
            return invalid("vertex_behind_camera")
        u, v, depth = point
        if not (math.isfinite(u) and math.isfinite(v) and math.isfinite(depth)):
            return invalid("projection_error")
        projected.append((u, v))
        depths.append(depth)

    raw_area = polygon_area(projected)
    if raw_area <= _EPS:
        return invalid("degenerate_projection", projected, depths)

    try:
        clipped = clip_polygon_to_frame(projected, width=width, height=height)
    except ValueError:
        return invalid("clip_error", projected, depths)
    if len(clipped) < 3:
        return invalid("outside_frame", projected, depths)
    clipped_area = polygon_area(clipped)
    if clipped_area < min_area_px:
        return invalid("degenerate_region", projected, depths)

    all_inside = all(_inside_rect(u, v, width, height) for u, v in projected)
    return GroundPlaneRegion(
        valid=True,
        reason=None,
        polygon=clipped,
        projected_corners=tuple(projected),
        depths=tuple(depths),
        all_vertices_in_frame=all_inside,
        clipped=not all_inside,
        area_px=clipped_area,
        in_frame_ratio=max(0.0, min(1.0, clipped_area / raw_area)),
        width=width,
        height=height,
        floor_z=float(floor_z),
    )


def render_ground_plane_overlay(
    buffer: bytearray,
    width: int,
    height: int,
    region: GroundPlaneRegion,
    occluder_hulls: Sequence[Mapping[str, Any]],
    label: str,
    *,
    color: tuple[int, int, int] = (0, 210, 255),
    fill_alpha: int = 36,
    thickness: int = 3,
) -> None:
    """Draw the ground region and measured occluder outlines on the frame."""

    if not region.valid:
        raise ValueError("cannot render an invalid ground-plane region")
    for item in occluder_hulls:
        hull = item.get("hull") or ()
        if len(hull) >= 2:
            draw_polyline(
                buffer,
                width,
                height,
                hull,
                (150, 150, 150),
                thickness=1,
            )
    draw_polygon(
        buffer,
        width,
        height,
        region.polygon,
        color,
        fill_alpha=fill_alpha,
        thickness=thickness,
    )
    center_x, center_y = polygon_centroid(region.polygon)
    draw_badge(
        buffer,
        width,
        height,
        center_x,
        center_y,
        label,
        color,
        scale=4,
    )


def write_ground_plane_model_overlay(
    frame_rgb: bytes,
    width: int,
    height: int,
    region: GroundPlaneRegion,
    occluder_hulls: Sequence[Mapping[str, Any]],
    label: str,
    path: str | Path,
    *,
    color: tuple[int, int, int] = (0, 210, 255),
    fill_alpha: int = 36,
    thickness: int = 3,
) -> tuple[str | None, str | None]:
    """Write the model input overlay, or fail closed for an invalid region."""

    if not region.valid:
        return None, None
    buffer = bytearray(frame_rgb)
    render_ground_plane_overlay(
        buffer,
        width,
        height,
        region,
        occluder_hulls,
        label,
        color=color,
        fill_alpha=fill_alpha,
        thickness=thickness,
    )
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    write_rgb_png(str(target), bytes(buffer), width, height)
    return str(target), hashlib.sha256(target.read_bytes()).hexdigest()
