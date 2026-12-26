"""Read-only physical boundary support verification for a measured bay.

The descriptor polygon is map/paint-derived. This module asks the real CARLA
world whether each *required* edge is backed by a physical obstruction across
the vehicle body height band. A painted line that produces no horizontal
collision hit is not a verified physical boundary. Bounding-box envelopes are
never treated as collision meshes here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "BOUNDARY_VERIFIED",
    "BOUNDARY_UNVERIFIED",
    "BoundaryEdgeAssessment",
    "BoundaryProbe",
    "BoundaryVerificationResult",
    "verify_boundary_support",
]

BOUNDARY_VERIFIED = "BOUNDARY_VERIFIED"
BOUNDARY_UNVERIFIED = "BOUNDARY_UNVERIFIED"

ENTRY_OPEN = "ENTRY_OPEN"
ENTRY_BLOCKED = "ENTRY_BLOCKED"

_ROLE_ENTRY = "ENTRY"
_ROLE_REAR = "REAR"
_ROLE_SIDE = "SIDE"

_FULL_SUPPORT_FRACTION = 0.90
_MAX_UNSUPPORTED_RUN_M = 0.50
_ENTRY_BLOCKED_FRACTION = 0.50
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _point_segment_distance(
    point: tuple[float, float],
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    length_sq = dx * dx + dy * dy
    if length_sq <= _EPS:
        return math.hypot(point[0] - start[0], point[1] - start[1])
    t = (
        (point[0] - start[0]) * dx + (point[1] - start[1]) * dy
    ) / length_sq
    t = min(1.0, max(0.0, t))
    px = start[0] + t * dx
    py = start[1] + t * dy
    return math.hypot(point[0] - px, point[1] - py)


def _outward_normal(
    a: tuple[float, float],
    b: tuple[float, float],
    centroid: tuple[float, float],
) -> tuple[float, float]:
    ex = b[0] - a[0]
    ey = b[1] - a[1]
    length = math.hypot(ex, ey)
    if length <= _EPS:
        raise ValueError("boundary edge has zero length")
    ux, uy = ex / length, ey / length
    nx, ny = -uy, ux
    mid = ((a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5)
    if (mid[0] - centroid[0]) * nx + (mid[1] - centroid[1]) * ny < 0.0:
        nx, ny = -nx, -ny
    return nx, ny


@dataclass(frozen=True)
class BoundaryProbe:
    edge_id: str
    sample_index: int
    t: float
    height_m: float
    origin_xy_m: tuple[float, float]
    endpoint_xy_m: tuple[float, float]
    hit: bool
    hit_distance_from_edge_m: Optional[float]
    hit_label: Optional[str]
    query_error: Optional[str] = None
    source: str = "CARLA world.cast_ray"

    def to_metadata(self) -> dict:
        return {
            "edge_id": self.edge_id,
            "sample_index": self.sample_index,
            "t": round(self.t, 6),
            "height_m": round(self.height_m, 4),
            "origin_xy_m": [round(v, 6) for v in self.origin_xy_m],
            "endpoint_xy_m": [round(v, 6) for v in self.endpoint_xy_m],
            "hit": self.hit,
            "hit_distance_from_edge_m": (
                None
                if self.hit_distance_from_edge_m is None
                else round(self.hit_distance_from_edge_m, 4)
            ),
            "hit_label": self.hit_label,
            "query_error": self.query_error,
            "source": self.source,
        }


@dataclass(frozen=True)
class BoundaryEdgeAssessment:
    edge_id: str
    role: str
    start_xy_m: tuple[float, float]
    end_xy_m: tuple[float, float]
    length_m: float
    required: bool
    probes: tuple[BoundaryProbe, ...]
    sample_count: int
    full_support_samples: int
    any_support_samples: int
    full_support_fraction: float
    any_support_fraction: float
    max_unsupported_run_m: float
    verified: bool
    status: str
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "edge_id": self.edge_id,
            "role": self.role,
            "start_xy_m": [round(v, 6) for v in self.start_xy_m],
            "end_xy_m": [round(v, 6) for v in self.end_xy_m],
            "length_m": round(self.length_m, 4),
            "required": self.required,
            "sample_count": self.sample_count,
            "full_support_samples": self.full_support_samples,
            "any_support_samples": self.any_support_samples,
            "full_support_fraction": round(self.full_support_fraction, 6),
            "any_support_fraction": round(self.any_support_fraction, 6),
            "max_unsupported_run_m": round(self.max_unsupported_run_m, 4),
            "verified": self.verified,
            "status": self.status,
            "reasons": list(self.reasons),
            "probes": [probe.to_metadata() for probe in self.probes],
        }


@dataclass(frozen=True)
class BoundaryVerificationResult:
    bay_id: str
    target_identity: Mapping[str, str]
    polygon_xy_m: tuple[tuple[float, float], ...]
    entry_edge_id: str
    floor_z_m: float
    probe_distance_m: float
    heights_m: tuple[float, ...]
    frame: int
    timestamp_utc: str
    edges: tuple[BoundaryEdgeAssessment, ...]
    boundary_verified: bool
    entry_status: str
    status: str
    evidence: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.boundary_verification.v1",
            "bay_id": self.bay_id,
            "target_identity": dict(self.target_identity),
            "polygon_xy_m": [
                [round(v, 6) for v in point] for point in self.polygon_xy_m
            ],
            "entry_edge_id": self.entry_edge_id,
            "floor_z_m": round(self.floor_z_m, 6),
            "probe_distance_m": round(self.probe_distance_m, 4),
            "heights_m": [round(v, 4) for v in self.heights_m],
            "frame": self.frame,
            "timestamp_utc": self.timestamp_utc,
            "status": self.status,
            "boundary_verified": self.boundary_verified,
            "entry_status": self.entry_status,
            "edges": [edge.to_metadata() for edge in self.edges],
            "evidence": dict(self.evidence),
        }


def _edge_role(
    index: int,
    entry_index: int,
    edge_count: int,
    edge_mid: tuple[float, float],
    entry_mid: tuple[float, float],
) -> str:
    if index == entry_index:
        return _ROLE_ENTRY
    opposite = (entry_index + edge_count // 2) % edge_count
    if index == opposite:
        return _ROLE_REAR
    return _ROLE_SIDE


def verify_boundary_support(
    world: Any,
    carla_module: Any,
    *,
    bay_id: str,
    slot_node_id: str,
    polygon: Sequence[Sequence[float]],
    entry_xy: Sequence[float],
    floor_z_m: float,
    timestamp_utc: str,
    frame: int,
    probe_distance_m: float = 1.5,
    inside_offset_m: float = 0.20,
    heights_m: Sequence[float] = (0.30, 1.00),
    sample_spacing_m: float = 0.20,
    entry_edge_tolerance_m: Optional[float] = None,
) -> BoundaryVerificationResult:
    """Verify each non-entry edge against real horizontal CARLA ray support."""

    if type(bay_id) is not str or not bay_id.strip():
        raise ValueError("bay_id must be a non-blank string")
    if type(slot_node_id) is not str or not slot_node_id.strip():
        raise ValueError("slot_node_id must be a non-blank string")
    points = tuple(
        (_finite(point[0], "polygon.x"), _finite(point[1], "polygon.y"))
        for point in polygon
    )
    if len(points) < 3:
        raise ValueError("polygon needs at least three points")
    entry = (_finite(entry_xy[0], "entry.x"), _finite(entry_xy[1], "entry.y"))
    floor = _finite(floor_z_m, "floor_z_m")
    distance = _finite(probe_distance_m, "probe_distance_m")
    inside = _finite(inside_offset_m, "inside_offset_m")
    heights = tuple(_finite(value, "height") for value in heights_m)
    spacing = _finite(sample_spacing_m, "sample_spacing_m")
    if floor <= 0.0 or distance <= 0.0 or inside < 0.0 or spacing <= 0.0:
        raise ValueError("floor/probe/inside/spacing values are out of range")
    if not heights or any(value < 0.0 for value in heights):
        raise ValueError("heights must be non-negative")
    if type(frame) is not int or frame < 0:
        raise ValueError("frame must be a non-negative int")

    centroid = (
        sum(point[0] for point in points) / len(points),
        sum(point[1] for point in points) / len(points),
    )
    edge_distances = [
        _point_segment_distance(entry, points[i], points[(i + 1) % len(points)])
        for i in range(len(points))
    ]
    entry_index = min(range(len(points)), key=edge_distances.__getitem__)
    if (
        entry_edge_tolerance_m is not None
        and edge_distances[entry_index] > float(entry_edge_tolerance_m)
    ):
        raise ValueError(
            "entry point is not on any polygon edge within the tolerance: "
            f"{edge_distances[entry_index]:.3f} m"
        )
    entry_mid = (
        (points[entry_index][0] + points[(entry_index + 1) % len(points)][0])
        * 0.5,
        (points[entry_index][1] + points[(entry_index + 1) % len(points)][1])
        * 0.5,
    )

    edges: list[BoundaryEdgeAssessment] = []
    for index in range(len(points)):
        a = points[index]
        b = points[(index + 1) % len(points)]
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if length <= _EPS:
            raise ValueError(f"boundary edge {index} has zero length")
        normal = _outward_normal(a, b, centroid)
        role = _edge_role(
            index, entry_index, len(points), ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2), entry_mid
        )
        required = role != _ROLE_ENTRY
        edge_id = f"edge_{index}"
        count = max(3, int(math.ceil(length / spacing)))
        probes: list[BoundaryProbe] = []
        hits_by_sample: dict[int, set[float]] = {i: set() for i in range(count)}
        errors = 0
        for sample_index in range(count):
            t = (sample_index + 0.5) / count
            px = a[0] + (b[0] - a[0]) * t
            py = a[1] + (b[1] - a[1]) * t
            for height in heights:
                origin = (
                    px - normal[0] * inside,
                    py - normal[1] * inside,
                )
                endpoint = (
                    px + normal[0] * distance,
                    py + normal[1] * distance,
                )
                origin_3d = (origin[0], origin[1], floor + height)
                endpoint_3d = (endpoint[0], endpoint[1], floor + height)
                try:
                    raw_hits = world.cast_ray(
                        carla_module.Location(*origin_3d),
                        carla_module.Location(*endpoint_3d),
                    ) or []
                except Exception as error:  # noqa: BLE001 - recorded evidence
                    errors += 1
                    probes.append(
                        BoundaryProbe(
                            edge_id=edge_id,
                            sample_index=sample_index,
                            t=t,
                            height_m=height,
                            origin_xy_m=origin,
                            endpoint_xy_m=endpoint,
                            hit=False,
                            hit_distance_from_edge_m=None,
                            hit_label=None,
                            query_error=f"{type(error).__name__}: {error}",
                        )
                    )
                    continue
                nearest = None
                for hit in raw_hits:
                    location = getattr(hit, "location", None)
                    if location is None:
                        continue
                    travelled = math.dist(
                        origin_3d,
                        (location.x, location.y, location.z),
                    )
                    hit_from_edge = travelled - inside
                    if hit_from_edge < -0.05 or hit_from_edge > distance + 0.05:
                        continue
                    if nearest is None or hit_from_edge < nearest[0]:
                        nearest = (
                            hit_from_edge,
                            str(getattr(hit, "label", "NONE")).split(".")[-1],
                        )
                if nearest is not None:
                    hits_by_sample[sample_index].add(height)
                probes.append(
                    BoundaryProbe(
                        edge_id=edge_id,
                        sample_index=sample_index,
                        t=t,
                        height_m=height,
                        origin_xy_m=origin,
                        endpoint_xy_m=endpoint,
                        hit=nearest is not None,
                        hit_distance_from_edge_m=(
                            None if nearest is None else nearest[0]
                        ),
                        hit_label=None if nearest is None else nearest[1],
                    )
                )
        full_support = sum(
            1 for heights_hit in hits_by_sample.values() if len(heights_hit) == len(heights)
        )
        any_support = sum(
            1 for heights_hit in hits_by_sample.values() if heights_hit
        )
        full_fraction = full_support / count
        any_fraction = any_support / count
        runs = []
        current = 0
        for sample_index in range(count):
            if len(hits_by_sample[sample_index]) == len(heights):
                current = 0
            else:
                current += 1
                runs.append(current)
        max_run = (max(runs) if runs else 0) * (length / count)
        reasons: list[str] = []
        if errors:
            reasons.append(f"BOUNDARY_QUERY_ERRORS:{errors}")
        if role == _ROLE_ENTRY:
            blocked = any_fraction >= _ENTRY_BLOCKED_FRACTION
            if blocked:
                reasons.append("ENTRY_OPENING_BLOCKED_BY_PHYSICAL_SUPPORT")
            else:
                reasons.append("ENTRY_OPENING_NO_CONTINUOUS_SUPPORT")
            verified = not blocked
            status = ENTRY_BLOCKED if blocked else ENTRY_OPEN
        else:
            if full_fraction < _FULL_SUPPORT_FRACTION:
                reasons.append(
                    "NO_COMPLETE_PHYSICAL_SUPPORT:"
                    f"full={full_fraction:.3f}"
                )
            if max_run > _MAX_UNSUPPORTED_RUN_M:
                reasons.append(
                    f"UNSUPPORTED_BOUNDARY_RUN:{max_run:.3f}m"
                )
            verified = not reasons
            status = BOUNDARY_VERIFIED if verified else BOUNDARY_UNVERIFIED
        edges.append(
            BoundaryEdgeAssessment(
                edge_id=edge_id,
                role=role,
                start_xy_m=a,
                end_xy_m=b,
                length_m=length,
                required=required,
                probes=tuple(probes),
                sample_count=count,
                full_support_samples=full_support,
                any_support_samples=any_support,
                full_support_fraction=full_fraction,
                any_support_fraction=any_fraction,
                max_unsupported_run_m=max_run,
                verified=verified,
                status=status,
                reasons=tuple(reasons),
            )
        )

    required_edges = [edge for edge in edges if edge.required]
    entry_edge = next(edge for edge in edges if edge.role == _ROLE_ENTRY)
    verified = bool(required_edges) and all(edge.verified for edge in required_edges)
    if entry_edge.status == ENTRY_BLOCKED:
        verified = False
    return BoundaryVerificationResult(
        bay_id=bay_id,
        target_identity={"bay_id": bay_id, "slot_node_id": slot_node_id},
        polygon_xy_m=points,
        entry_edge_id=entry_edge.edge_id,
        floor_z_m=floor,
        probe_distance_m=distance,
        heights_m=heights,
        frame=frame,
        timestamp_utc=timestamp_utc,
        edges=tuple(edges),
        boundary_verified=verified,
        entry_status=entry_edge.status,
        status=BOUNDARY_VERIFIED if verified else BOUNDARY_UNVERIFIED,
        evidence={
            "method": "CARLA world.cast_ray horizontal probes from inside to outside each edge",
            "required_edge_rule": (
                "non-entry edges need >=90% samples with hits at every tested "
                "body height and no unsupported run >0.50 m"
            ),
            "painted_lines_are_not_support": True,
            "bounding_boxes_are_not_collision_meshes": True,
            "entry_edge_excluded_from_boundary_requirement": True,
        },
    )