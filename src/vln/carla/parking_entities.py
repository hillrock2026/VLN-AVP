"""Scene-geometry candidate generation for parking-target binding.

The VLM never supplies a coordinate and never supplies a bay id. It may only
name a temporary candidate label that this module painted on the real frame.
Everything here is derived from the measured bay geometry and the real camera
pose:

* :class:`BayEntity` - the known bay polygons/slot nodes from
  :mod:`vln.carla.parking_verdict`;
* :func:`project_bay` - a pin-hole projection of those polygons with the
  horizontal-FOV intrinsics used by the real ``sensor.camera.rgb`` frames;
* :func:`visible_candidates` - only bays whose whole polygon is inside the
  frame, ordered and labelled deterministically;
* :func:`classify_side` - the bay's left/right/ahead relation to the real ego
  heading, used as a system-side filter for a natural-language side request.

This module deliberately does not import ``carla``: the runnable script reads
``camera.get_transform()`` and constructs :class:`CameraPose` from it. The
projection formula is regression-tested against real camera corners measured
in the CARLA map (``tests/vln/test_parking_entities.py``).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

from .parking_target_descriptor import PARKING_TARGET_DESCRIPTORS

__all__ = [
    "BayEntity",
    "BAY_ENTITIES",
    "bay_entity",
    "entity_for_slot_node",
    "CameraPose",
    "ProjectedBay",
    "EgoPose2D",
    "SIDE_BEHIND",
    "SIDE_LEFT",
    "SIDE_RIGHT",
    "SIDE_AHEAD",
    "LABELS",
    "project_point",
    "project_bay",
    "project_bay_volume",
    "project_cuboid",
    "polygon_area",
    "polygon_centroid",
    "polygon_intersection",
    "polygon_intersection_area",
    "polygon_frame_ratio",
    "corner_frame_clip_px",
    "bbox_intersection_ratio",
    "visible_candidates",
    "assign_labels",
    "classify_side",
    "CANDIDATE_ORDER_NEAR_TO_FAR",
    "CANDIDATE_ORDER_FAR_TO_NEAR",
    "CANDIDATE_ORDER_BAY_ID",
]


@dataclass(frozen=True)
class BayEntity:
    """One known parking bay, independent of any camera or model output."""

    bay_id: str
    slot_node_id: str
    polygon: tuple[tuple[float, float], ...]
    center: tuple[float, float]


#: Registered production targets come from the shared descriptor registry.
#: Iteration order preserves bay03, bay11 first so existing candidate labels
#: and regression fixtures do not change.
BAY_ENTITIES = tuple(
    BayEntity(
        descriptor.bay_id,
        descriptor.slot_node_id,
        descriptor.bay_geometry.slot_polygon,
        descriptor.bay_geometry.center_xy,
    )
    for descriptor in PARKING_TARGET_DESCRIPTORS.values()
)

_BY_ID = {entity.bay_id: entity for entity in BAY_ENTITIES}
_BY_SLOT = {entity.slot_node_id: entity for entity in BAY_ENTITIES}

#: Bay ids that only exist through the static descriptor registry; a dynamic
#: bridge may never claim one of these identities.
STATIC_BAY_ENTITY_IDS = frozenset(entity.bay_id for entity in BAY_ENTITIES)


def register_dynamic_bay_entity(entity: BayEntity) -> BayEntity:
    """Register one runtime-built bay entity for the current process.

    Fail-closed: rejects blank/duplicate ids and static identity collisions.
    ``BAY_ENTITIES`` is rebound here and in every already-imported module
    that holds the same tuple identity, so call-time readers (including the
    production binder) see the addition; code that sliced or copied the tuple
    keeps its snapshot. Nothing is persisted.
    """

    global BAY_ENTITIES
    import sys

    if entity.bay_id in STATIC_BAY_ENTITY_IDS:
        raise ValueError(
            f"dynamic bay entity {entity.bay_id!r} collides with a static bay"
        )
    if entity.bay_id in _BY_ID or entity.slot_node_id in _BY_SLOT:
        raise ValueError(
            f"dynamic bay entity {entity.bay_id!r} is already registered"
        )
    previous = BAY_ENTITIES
    BAY_ENTITIES = previous + (entity,)
    _BY_ID[entity.bay_id] = entity
    _BY_SLOT[entity.slot_node_id] = entity
    for module in list(sys.modules.values()):
        if module is None:
            continue
        binding = module.__dict__.get("BAY_ENTITIES")
        if binding is previous:
            module.BAY_ENTITIES = BAY_ENTITIES
    return entity


def bay_entity(bay_id: str) -> BayEntity:
    try:
        return _BY_ID[bay_id]
    except KeyError:
        raise KeyError(f"unknown bay id {bay_id!r}") from None


def entity_for_slot_node(slot_node_id: str) -> BayEntity:
    try:
        return _BY_SLOT[slot_node_id]
    except KeyError:
        raise KeyError(f"no bay entity for slot node {slot_node_id!r}") from None


@dataclass(frozen=True)
class CameraPose:
    """A real camera pose in CARLA world coordinates (UE basis)."""

    x: float
    y: float
    z: float
    yaw_deg: float
    pitch_deg: float = 0.0
    roll_deg: float = 0.0

    def __post_init__(self) -> None:
        values = (self.x, self.y, self.z, self.yaw_deg, self.pitch_deg, self.roll_deg)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("camera pose values must be finite")

    def basis(self) -> tuple[tuple[float, float, float], ...]:
        yaw = math.radians(self.yaw_deg)
        pitch = math.radians(self.pitch_deg)
        roll = math.radians(self.roll_deg)
        cy, sy = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        forward = (cp * cy, cp * sy, sp)
        right = (-sy, cy, 0.0)
        up = _cross(forward, right)
        if roll:
            right, up = _rotate_about(right, forward, roll), _rotate_about(
                up, forward, roll
            )
        return forward, right, up


@dataclass(frozen=True)
class EgoPose2D:
    """The real ego pose used for the left/right filter."""

    x: float
    y: float
    yaw_deg: float

    def __post_init__(self) -> None:
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw_deg)):
            raise ValueError("ego pose values must be finite")


SIDE_LEFT = "LEFT"
SIDE_RIGHT = "RIGHT"
SIDE_AHEAD = "AHEAD"
SIDE_BEHIND = "BEHIND"

LABELS = "ABCDEFGH"

CANDIDATE_ORDER_NEAR_TO_FAR = "near_to_far"
CANDIDATE_ORDER_FAR_TO_NEAR = "far_to_near"
CANDIDATE_ORDER_BAY_ID = "bay_id"
_CANDIDATE_ORDERS = frozenset(
    {
        CANDIDATE_ORDER_NEAR_TO_FAR,
        CANDIDATE_ORDER_FAR_TO_NEAR,
        CANDIDATE_ORDER_BAY_ID,
    }
)


@dataclass(frozen=True)
class ProjectedBay:
    """One bay projected into the current real frame."""

    entity: BayEntity
    corners: tuple[tuple[float, float], ...]
    depths: tuple[float, ...]
    visible_corners: int
    all_in_frame: bool
    bbox: tuple[float, float, float, float]
    center_image: tuple[float, float]
    distance_m: float
    side: str
    bearing_deg: float
    label: str = ""
    edge_margin_px: float = 0.0
    edge_clip_px: tuple[float, ...] = ()
    in_frame_ratio: float = 0.0


def _cross(
    a: tuple[float, float, float], b: tuple[float, float, float]
) -> tuple[float, float, float]:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _rotate_about(
    vector: tuple[float, float, float],
    axis: tuple[float, float, float],
    angle: float,
) -> tuple[float, float, float]:
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    cross = _cross(axis, vector)
    dot = sum(a * b for a, b in zip(axis, vector))
    return tuple(
        vector[i] * cos_a + cross[i] * sin_a + axis[i] * dot * (1.0 - cos_a)
        for i in range(3)
    )


def project_point(
    pose: CameraPose,
    point: tuple[float, float, float],
    *,
    fov_deg: float,
    width: int,
    height: int,
) -> Optional[tuple[float, float, float]]:
    """Project one world point; return ``(u, v, depth)`` or ``None``."""

    if not math.isfinite(fov_deg) or not 0.0 < fov_deg < 180.0:
        raise ValueError("fov_deg must be finite and in (0, 180)")
    if type(width) is not int or type(height) is not int or width < 1 or height < 1:
        raise ValueError("width and height must be positive integers")
    if len(point) != 3 or not all(math.isfinite(v) for v in point):
        raise ValueError("point must be a finite 3-tuple")
    forward, right, up = pose.basis()
    delta = (point[0] - pose.x, point[1] - pose.y, point[2] - pose.z)
    depth = sum(a * b for a, b in zip(delta, forward))
    if depth <= 0.05:
        return None
    lateral = sum(a * b for a, b in zip(delta, right))
    vertical = sum(a * b for a, b in zip(delta, up))
    focal = (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
    return (
        width / 2.0 + focal * lateral / depth,
        height / 2.0 - focal * vertical / depth,
        depth,
    )


def classify_side(
    entity: BayEntity, ego: EgoPose2D, *, ahead_half_angle_deg: float = 30.0
) -> tuple[str, float, float]:
    """Classify a bay centre relative to the real ego heading.

    Returns ``(side, bearing_deg, distance_m)``. A bearing within
    ``±ahead_half_angle_deg`` is AHEAD; beyond that the sign of the lateral
    component decides LEFT/RIGHT. A bay behind the ego is BEHIND regardless of
    its lateral offset.
    """

    if not math.isfinite(ahead_half_angle_deg) or not (
        0.0 < ahead_half_angle_deg < 90.0
    ):
        raise ValueError("ahead_half_angle_deg must be in (0, 90)")
    yaw = math.radians(ego.yaw_deg)
    forward = (math.cos(yaw), math.sin(yaw))
    right = (-math.sin(yaw), math.cos(yaw))
    dx = entity.center[0] - ego.x
    dy = entity.center[1] - ego.y
    forward_component = dx * forward[0] + dy * forward[1]
    lateral_component = dx * right[0] + dy * right[1]
    distance = math.hypot(dx, dy)
    bearing = math.degrees(math.atan2(lateral_component, forward_component))
    if forward_component <= 0.0:
        side = SIDE_BEHIND
    elif abs(bearing) <= ahead_half_angle_deg:
        side = SIDE_AHEAD
    elif bearing > 0.0:
        side = SIDE_RIGHT
    else:
        side = SIDE_LEFT
    return side, bearing, distance


def project_bay_volume(
    pose: CameraPose,
    entity: BayEntity,
    *,
    fov_deg: float,
    width: int,
    height: int,
    floor_z: float,
    height_m: float = 2.2,
) -> Optional[tuple[tuple[float, float, float], ...]]:
    """Project the eight corners of a bay's vertical volume.

    The floor polygon alone is a poor occupancy region from a low camera:
    a parked car's body projects above/behind the painted floor. The volume
    keeps the map-defined bay identity while giving the model the actual
    vertical space a car occupies. Returns ``None`` if any corner is behind
    the camera or otherwise not projectable.
    """

    if not math.isfinite(floor_z):
        raise ValueError("floor_z must be finite")
    if not math.isfinite(height_m) or height_m <= 0.0:
        raise ValueError("height_m must be positive and finite")
    points: list[tuple[float, float, float]] = []
    for z in (float(floor_z), float(floor_z) + float(height_m)):
        for x, y in entity.polygon:
            projected = project_point(
                pose,
                (float(x), float(y), z),
                fov_deg=fov_deg,
                width=width,
                height=height,
            )
            if projected is None:
                return None
            points.append(projected)
    return tuple(points)


def project_cuboid(
    pose: CameraPose,
    corners: tuple[tuple[float, float, float], ...],
    *,
    fov_deg: float,
    width: int,
    height: int,
) -> Optional[tuple[tuple[float, float, float], ...]]:
    """Project every corner of a world-space cuboid; ``None`` if any is behind."""

    projected = []
    for corner in corners:
        item = project_point(
            pose, corner, fov_deg=fov_deg, width=width, height=height
        )
        if item is None:
            return None
        projected.append(item)
    return tuple(projected)


def polygon_area(polygon: Sequence[tuple[float, float]]) -> float:
    """Absolute area of a simple 2D polygon."""

    if len(polygon) < 3:
        return 0.0
    total = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        total += x0 * y1 - x1 * y0
    return abs(total) * 0.5


def _ensure_ccw(
    polygon: Sequence[tuple[float, float]],
) -> list[tuple[float, float]]:
    signed = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        signed += x0 * y1 - x1 * y0
    points = list(polygon)
    if signed < 0.0:
        points.reverse()
    return points


def _inside_clip_edge(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> bool:
    return (
        (end[0] - start[0]) * (point[1] - start[1])
        - (end[1] - start[1]) * (point[0] - start[0])
    ) >= -1e-9


def _segment_line_intersection(
    start: tuple[float, float],
    end: tuple[float, float],
    clip_start: tuple[float, float],
    clip_end: tuple[float, float],
) -> tuple[float, float]:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    cx = clip_end[0] - clip_start[0]
    cy = clip_end[1] - clip_start[1]
    denominator = dx * cy - dy * cx
    if abs(denominator) < 1e-12:
        return end
    t = (
        (clip_start[0] - start[0]) * cy
        - (clip_start[1] - start[1]) * cx
    ) / denominator
    return (start[0] + t * dx, start[1] + t * dy)


def polygon_intersection(
    subject: Sequence[tuple[float, float]],
    clip: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    """Vertices of the area shared by two convex polygons (Sutherland-Hodgman).

    ``clip`` must be convex; ``subject`` may be any simple polygon. Returns an
    empty tuple when the polygons do not overlap.
    """

    if len(subject) < 3 or len(clip) < 3:
        return ()
    output = list(subject)
    clip_polygon = _ensure_ccw(clip)
    for index, clip_start in enumerate(clip_polygon):
        clip_end = clip_polygon[(index + 1) % len(clip_polygon)]
        if not output:
            break
        input_list = output
        output = []
        previous = input_list[-1]
        previous_inside = _inside_clip_edge(previous, clip_start, clip_end)
        for point in input_list:
            point_inside = _inside_clip_edge(point, clip_start, clip_end)
            if point_inside:
                if not previous_inside:
                    output.append(
                        _segment_line_intersection(
                            previous, point, clip_start, clip_end
                        )
                    )
                output.append(point)
            elif previous_inside:
                output.append(
                    _segment_line_intersection(
                        previous, point, clip_start, clip_end
                    )
                )
            previous = point
            previous_inside = point_inside
    if len(output) < 3:
        return ()
    return tuple(output)


def polygon_intersection_area(
    subject: Sequence[tuple[float, float]],
    clip: Sequence[tuple[float, float]],
) -> float:
    """Area shared by two convex polygons (Sutherland-Hodgman clipping)."""

    return polygon_area(polygon_intersection(subject, clip))


def polygon_centroid(
    polygon: Sequence[tuple[float, float]],
) -> Optional[tuple[float, float]]:
    """Area centroid of a simple polygon, or ``None`` when it is degenerate."""

    if len(polygon) < 3:
        return None
    twice_area = 0.0
    cx = 0.0
    cy = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        cross = x0 * y1 - x1 * y0
        twice_area += cross
        cx += (x0 + x1) * cross
        cy += (y0 + y1) * cross
    if abs(twice_area) < 1e-12:
        return None
    return (cx / (3.0 * twice_area), cy / (3.0 * twice_area))


def corner_frame_clip_px(
    u: float,
    v: float,
    *,
    width: int,
    height: int,
) -> float:
    """Distance a projected point lies outside the half-open image rectangle.

    The rectangle convention matches CARLA frames: ``0 <= u < width`` and
    ``0 <= v < height``. A point exactly on the right/bottom edge is therefore
    already outside, while its numeric clip distance is zero.
    """

    if not (math.isfinite(u) and math.isfinite(v)):
        return float("inf")
    return max(0.0, -float(u), float(u) - float(width), -float(v), float(v) - float(height))


def polygon_frame_ratio(
    corners: Sequence[tuple[float, float]],
    *,
    width: int,
    height: int,
) -> float:
    """Fraction of a projected polygon's area that is inside the frame."""

    finite = [
        (float(u), float(v))
        for u, v in corners
        if math.isfinite(float(u)) and math.isfinite(float(v))
    ]
    if len(finite) < 3:
        return 0.0
    total = polygon_area(finite)
    if total <= 0.0:
        return 0.0
    frame = ((0.0, 0.0), (float(width), 0.0), (float(width), float(height)), (0.0, float(height)))
    inside = polygon_intersection_area(finite, frame)
    return max(0.0, min(1.0, inside / total))


def _inside_frame(
    u: float,
    v: float,
    *,
    width: int,
    height: int,
    edge_margin_px: float,
) -> bool:
    if not (math.isfinite(u) and math.isfinite(v)):
        return False
    if edge_margin_px == 0.0:
        return 0.0 <= u < width and 0.0 <= v < height
    return (
        -edge_margin_px <= u < width + edge_margin_px
        and -edge_margin_px <= v < height + edge_margin_px
    )


def bbox_intersection_ratio(
    target_bbox: tuple[float, float, float, float],
    other_bbox: tuple[float, float, float, float],
) -> float:
    """Intersection area divided by the target bbox area."""

    target_width = target_bbox[2] - target_bbox[0]
    target_height = target_bbox[3] - target_bbox[1]
    if target_width <= 0.0 or target_height <= 0.0:
        return 0.0
    width = min(target_bbox[2], other_bbox[2]) - max(target_bbox[0], other_bbox[0])
    height = min(target_bbox[3], other_bbox[3]) - max(target_bbox[1], other_bbox[1])
    if width <= 0.0 or height <= 0.0:
        return 0.0
    return (width * height) / (target_width * target_height)


def project_bay(
    entity: BayEntity,
    pose: CameraPose,
    *,
    fov_deg: float,
    width: int,
    height: int,
    floor_z: float,
    ego: EgoPose2D,
    edge_margin_px: float = 0.0,
) -> ProjectedBay:
    """Project the whole bay polygon and measure how much is inside the frame.

    ``edge_margin_px`` is an opt-in tolerance for sub-pixel projection noise.
    It never changes the bay polygon or its geometry; it only changes the
    half-open image test and records the per-corner clip distance.
    """

    if not math.isfinite(floor_z):
        raise ValueError("floor_z must be finite")
    if not math.isfinite(edge_margin_px) or edge_margin_px < 0.0:
        raise ValueError("edge_margin_px must be non-negative and finite")
    if len(entity.polygon) < 3:
        raise ValueError("bay polygon must contain at least three points")
    corners = []
    depths = []
    clips = []
    visible = 0
    for x, y in entity.polygon:
        projected = project_point(
            pose, (x, y, floor_z), fov_deg=fov_deg, width=width, height=height
        )
        if projected is None:
            depths.append(-1.0)
            corners.append((float("nan"), float("nan")))
            clips.append(float("inf"))
            continue
        u, v, depth = projected
        depths.append(depth)
        corners.append((u, v))
        clip = corner_frame_clip_px(u, v, width=width, height=height)
        clips.append(clip)
        if _inside_frame(
            u,
            v,
            width=width,
            height=height,
            edge_margin_px=edge_margin_px,
        ):
            visible += 1
    if visible:
        inside = [corner for corner in corners if math.isfinite(corner[0])]
    else:
        inside = []
    if inside:
        us = [corner[0] for corner in inside]
        vs = [corner[1] for corner in inside]
        bbox = (min(us), min(vs), max(us), max(vs))
        center_image = (sum(us) / len(us), sum(vs) / len(vs))
    else:
        bbox = (float("nan"), float("nan"), float("nan"), float("nan"))
        center_image = (float("nan"), float("nan"))
    distance = math.hypot(entity.center[0] - pose.x, entity.center[1] - pose.y)
    side, bearing, _ = classify_side(entity, ego)
    return ProjectedBay(
        entity=entity,
        corners=tuple(corners),
        depths=tuple(depths),
        visible_corners=visible,
        all_in_frame=visible == len(entity.polygon),
        bbox=bbox,
        center_image=center_image,
        distance_m=distance,
        side=side,
        bearing_deg=bearing,
        edge_margin_px=edge_margin_px,
        edge_clip_px=tuple(clips),
        in_frame_ratio=polygon_frame_ratio(corners, width=width, height=height),
    )


def visible_candidates(
    pose: CameraPose,
    ego: EgoPose2D,
    *,
    fov_deg: float,
    width: int,
    height: int,
    floor_z: float,
    entities: tuple[BayEntity, ...] | None = None,
    min_visible_corners: int = 4,
    order: str = CANDIDATE_ORDER_NEAR_TO_FAR,
) -> tuple[ProjectedBay, ...]:
    """Return fully projected, labelled candidates in a deterministic order.

    ``min_visible_corners`` defaults to the polygon vertex count, i.e. a
    candidate is usable only when its whole region is in the frame. Partial
    visibility is still available from :func:`project_bay` so a caller can
    distinguish "not visible" from "partly cut off".
    """

    if type(min_visible_corners) is not int or min_visible_corners < 3:
        raise ValueError("min_visible_corners must be an integer >= 3")
    if entities is None:
        # Late binding: a dynamic bridge may have widened BAY_ENTITIES after
        # this module was imported.
        entities = BAY_ENTITIES
    projected = [
        project_bay(
            entity,
            pose,
            fov_deg=fov_deg,
            width=width,
            height=height,
            floor_z=floor_z,
            ego=ego,
        )
        for entity in entities
    ]
    selected = [
        item
        for item in projected
        if item.visible_corners >= min(min_visible_corners, len(item.entity.polygon))
    ]
    if len(selected) > len(LABELS):
        raise ValueError(
            f"{len(selected)} candidates exceed the {len(LABELS)} labels available"
        )
    return assign_labels(selected, order=order)


def assign_labels(
    projected: list[ProjectedBay], *, order: str = CANDIDATE_ORDER_NEAR_TO_FAR
) -> tuple[ProjectedBay, ...]:
    """Assign A/B/... to projected bays.

    ``near_to_far`` is the production order. The other orders exist so tests can
    prove that identity is carried by ``bay_id`` and not by the temporary
    letter: permuting the letters must not change the bound bay.
    """

    if order not in _CANDIDATE_ORDERS:
        raise ValueError(
            f"unknown candidate order {order!r}; expected one of "
            f"{sorted(_CANDIDATE_ORDERS)}"
        )
    if order == CANDIDATE_ORDER_NEAR_TO_FAR:
        ordered = sorted(projected, key=lambda item: item.distance_m)
    elif order == CANDIDATE_ORDER_FAR_TO_NEAR:
        ordered = sorted(projected, key=lambda item: -item.distance_m)
    else:
        ordered = sorted(projected, key=lambda item: item.entity.bay_id)
    return tuple(
        ProjectedBay(
            entity=item.entity,
            corners=item.corners,
            depths=item.depths,
            visible_corners=item.visible_corners,
            all_in_frame=item.all_in_frame,
            bbox=item.bbox,
            center_image=item.center_image,
            distance_m=item.distance_m,
            side=item.side,
            bearing_deg=item.bearing_deg,
            label=LABELS[index],
            edge_margin_px=item.edge_margin_px,
            edge_clip_px=item.edge_clip_px,
            in_frame_ratio=item.in_frame_ratio,
        )
        for index, item in enumerate(ordered)
    )
