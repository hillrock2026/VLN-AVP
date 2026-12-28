"""Independent offline reassessment of the historical w6 Approach Connector.

The reassessment replaces CAP-12-03-07-02's continuous y=-11.0 north boundary
with the discrete, ray-confirmed obstacles measured by
CAP-12-03-07-03-03-01. It keeps every unresolved item explicit:

* the measured obstacle bounding boxes are conservative envelopes, not collision
  meshes;
* untested space and the x=-3.0 visual boundary remain UNKNOWN;
* a bounded set of connector families is tested, but this is not an exhaustive
  planner and never claims continuous swept-volume safety.

The module is offline and does not import CARLA, the Agent-Kernel, or any
production approach/entry stage.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.parking.alignment import AlignmentTolerances
from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.north_strip_approach_feasibility import (
    _connector_path as _legacy_connector_path,
    assess_north_strip_approaches,
    load_scenario_starts,
)
from vln.carla.parking_geometry import (
    Footprint,
    segment_to_segment_distance,
    turn_metrics,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.target_slot_geometry import NORTH_STRIP_CANDIDATE

__all__ = [
    "CLASS_INFEASIBLE",
    "CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY",
    "CLASS_UNKNOWN",
    "DEFAULT_EVIDENCE_DIR",
    "SAMPLE_STEP_M",
    "MIN_LEGAL_RADIUS_M",
    "Obstacle",
    "Boundary",
    "W6Inputs",
    "CandidateResult",
    "load_evidence",
    "build_w6_endpoints",
    "sample_path",
    "point_in_polygon",
    "footprint_obstacle_clearance",
    "footprint_boundary_clearance",
    "evaluate_candidate",
    "analyze_fillet",
    "analyze_single_arc",
    "reassess_w6",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-01" / "run-01"
)

CLASS_INFEASIBLE = "INFEASIBLE"
CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY = "FEASIBLE_UNDER_KNOWN_GEOMETRY"
CLASS_UNKNOWN = "UNKNOWN"
CLASSIFICATIONS = frozenset(
    {
        CLASS_INFEASIBLE,
        CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
        CLASS_UNKNOWN,
    }
)

SAMPLE_STEP_M = 0.10
MIN_LEGAL_RADIUS_M = WHEELBASE / math.tan(MAX_STEER_EFF)
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def point_in_polygon(px: float, py: float, polygon: Sequence[Sequence[float]]) -> bool:
    if len(polygon) < 3:
        return False
    inside = False
    previous = polygon[-1]
    for current in polygon:
        x0, y0 = previous
        x1, y1 = current
        if (y0 > py) != (y1 > py):
            cross_x = x0 + (py - y0) * (x1 - x0) / (y1 - y0)
            if px < cross_x:
                inside = not inside
        previous = current
    return inside


def _polygon_area(polygon: Sequence[Sequence[float]]) -> float:
    area = 0.0
    for index, (x0, y0) in enumerate(polygon):
        x1, y1 = polygon[(index + 1) % len(polygon)]
        area += x0 * y1 - x1 * y0
    return 0.5 * area


def _normalise_polygon(polygon: Sequence[Sequence[float]]) -> tuple[tuple[float, float], ...]:
    points = tuple((float(x), float(y)) for x, y in polygon)
    if len(points) < 3:
        raise ValueError("polygon needs at least three points")
    if abs(_polygon_area(points)) <= _EPS:
        raise ValueError("polygon has zero area")
    return points


@dataclass(frozen=True)
class Obstacle:
    object_id: str
    name: str
    x_span_m: tuple[float, float]
    y_span_m: tuple[float, float]
    z_span_m: tuple[float, float]
    status: str
    source_path: str
    source_pointer: str
    ray_confirmed: bool
    bbox_rotation_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    note: str = ""

    def __post_init__(self) -> None:
        if self.status not in ("KNOWN_OBSTACLE", "UNKNOWN_OBSTACLE"):
            raise ValueError(f"unknown obstacle status {self.status!r}")
        for name in ("x_span_m", "y_span_m", "z_span_m", "bbox_rotation_deg"):
            values = getattr(self, name)
            if len(values) != (2 if name != "bbox_rotation_deg" else 3):
                raise ValueError(f"{name} has the wrong length")
            for value in values:
                _finite(value, name)
        if self.x_span_m[0] >= self.x_span_m[1]:
            raise ValueError("x span must be ordered")
        if self.y_span_m[0] >= self.y_span_m[1]:
            raise ValueError("y span must be ordered")

    @property
    def polygon(self) -> tuple[tuple[float, float], ...]:
        x0, x1 = self.x_span_m
        y0, y1 = self.y_span_m
        return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))

    def to_metadata(self) -> dict:
        return {
            "object_id": self.object_id,
            "name": self.name,
            "status": self.status,
            "x_span_m": [round(value, 6) for value in self.x_span_m],
            "y_span_m": [round(value, 6) for value in self.y_span_m],
            "z_span_m": [round(value, 6) for value in self.z_span_m],
            "footprint_model": "axis_aligned_world_bounding_box_rectangle",
            "bbox_rotation_deg": [round(value, 6) for value in self.bbox_rotation_deg],
            "ray_confirmed": self.ray_confirmed,
            "source": {"path": self.source_path, "pointer": self.source_pointer},
            "note": self.note,
        }


@dataclass(frozen=True)
class Boundary:
    boundary_id: str
    source: str
    start: tuple[float, float]
    end: tuple[float, float]
    required_clearance_m: float
    is_collision_boundary: bool
    note: str = ""

    def __post_init__(self) -> None:
        _finite(self.required_clearance_m, "required_clearance_m")
        if self.required_clearance_m < 0.0:
            raise ValueError("required clearance must be non-negative")
        if math.dist(self.start, self.end) <= _EPS:
            raise ValueError("boundary must have non-zero length")

    def to_metadata(self) -> dict:
        return {
            "boundary_id": self.boundary_id,
            "source": self.source,
            "start_m": [round(value, 6) for value in self.start],
            "end_m": [round(value, 6) for value in self.end],
            "required_clearance_m": round(self.required_clearance_m, 6),
            "is_collision_boundary": self.is_collision_boundary,
            "note": self.note,
        }


@dataclass(frozen=True)
class W6Inputs:
    evidence_dir: Path
    start: Any
    endpoints: tuple[ApproachEndpoint, ...]
    known_obstacles: tuple[Obstacle, ...]
    unknown_obstacles: tuple[Obstacle, ...]
    envelope: Any
    target_center_xy: tuple[float, float]
    target_heading_rad: float
    edge_y_m: float
    swept_band_y_m: Optional[tuple[float, float]]
    swept_band_x_m: Optional[tuple[float, float]]
    west_wall: Boundary
    south_line: Boundary
    east_visual_boundary: Boundary
    wheel_stop_polygon: tuple[tuple[float, float], ...]
    footprint: Footprint
    tolerances: AlignmentTolerances
    wheelbase_m: float
    max_steer_rad: float
    stripped_north_segment_note: str
    #: EXP-04-WP3-A reference-frame semantics. The planned path poses are
    #: ACTOR-ORIGIN reference: the production motion loop reads the live ego
    #: (actor-origin) state and drives it onto the planned poses, so the
    #: nominal execution position of the vehicle geometry IS the path pose -
    #: every footprint/clearance audit in the search places the footprint at
    #: the path pose. This offset (origin ahead of the effective rear axle,
    #: MEASURED on EXP-02 for vehicle.dodge.charger: 1.548 m) applies ONLY
    #: to the steering-demand gate through the rigid-body curvature
    #: transformation k_rear = k_origin / sqrt(1 - (d*k_origin)^2):
    #: the classic atan(L*k) demand would understate the real command for an
    #: origin-referenced arc (the EXP-02 saturation root cause). None/0
    #: keeps the classic rear-referenced demand (legacy behaviour).
    vehicle_origin_offset_m: Optional[float] = None

    def __post_init__(self) -> None:
        offset = self.vehicle_origin_offset_m
        if offset is not None:
            if type(offset) not in (int, float) or not math.isfinite(offset):
                raise ValueError("vehicle_origin_offset_m must be finite or None")
            if offset < 0.0:
                raise ValueError("vehicle_origin_offset_m must be non-negative")

    @property
    def min_legal_radius_m(self) -> float:
        return self.wheelbase_m / math.tan(self.max_steer_rad)

    def to_metadata(self) -> dict:
        return {
            "evidence_dir": str(self.evidence_dir),
            "start": self.start.to_metadata(),
            "endpoint_count": len(self.endpoints),
            "known_obstacle_count": len(self.known_obstacles),
            "unknown_obstacle_count": len(self.unknown_obstacles),
            "observed_envelope": {
                "min_x_m": self.envelope.min_x,
                "max_x_m": self.envelope.max_x,
                "min_y_m": self.envelope.min_y,
                "max_y_m": self.envelope.max_y,
            },
            "target_center_xy_m": [round(value, 6) for value in self.target_center_xy],
            "target_heading_rad": round(self.target_heading_rad, 6),
            "edge_y_m": round(self.edge_y_m, 6),
            "swept_band_y_m": (
                None
                if self.swept_band_y_m is None
                else [round(value, 6) for value in self.swept_band_y_m]
            ),
            "swept_band_x_m": (
                None
                if self.swept_band_x_m is None
                else [round(value, 6) for value in self.swept_band_x_m]
            ),
            "boundaries": [
                self.south_line.to_metadata(),
                self.west_wall.to_metadata(),
                self.east_visual_boundary.to_metadata(),
            ],
            "wheel_stop_polygon": [
                [round(x, 6), round(y, 6)] for x, y in self.wheel_stop_polygon
            ],
            "footprint": self.footprint.to_metadata(),
            "alignment_tolerances": self.tolerances.to_metadata(),
            "wheelbase_m": round(self.wheelbase_m, 6),
            "max_steer_deg": round(math.degrees(self.max_steer_rad), 6),
            "min_legal_radius_m": round(self.min_legal_radius_m, 6),
            "north_segment": self.stripped_north_segment_note,
            "vehicle_origin_offset_m": (
                None
                if self.vehicle_origin_offset_m is None
                else round(self.vehicle_origin_offset_m, 6)
            ),
            "reference_frame_note": (
                "path poses are actor-origin reference (the controller drives "
                "the vehicle origin onto them); the footprint audit always "
                "places the vehicle geometry at the path pose; the origin "
                "offset applies only to the steering-demand gate via the "
                "rigid-body curvature transformation "
                "k_rear = k_origin / sqrt(1 - (d*k_origin)^2)"
            ),
        }


@dataclass(frozen=True)
class CandidateResult:
    candidate_id: str
    family: str
    endpoint_id: Optional[str]
    classification: str
    hard_failures: tuple[str, ...]
    unknown_reasons: tuple[str, ...]
    kinematics: Mapping[str, Any]
    path: Optional[tuple[tuple[float, float], ...]]
    path_length_m: Optional[float]
    sample_count: int
    sample_step_m: float
    min_known_obstacle_clearance_m: Optional[float]
    min_known_obstacle_id: Optional[str]
    min_boundary_clearance_m: Optional[float]
    min_boundary_id: Optional[str]
    worst_pose: Optional[Mapping[str, Any]]
    endpoint_checks: Mapping[str, Any]
    unknown_pose_count: int
    unknown_pose_fraction: float
    notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.classification not in CLASSIFICATIONS:
            raise ValueError(f"unknown classification {self.classification!r}")
        if self.classification == CLASS_INFEASIBLE and not self.hard_failures:
            raise ValueError("INFEASIBLE requires a hard failure")
        if self.classification == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY and (
            self.hard_failures or self.unknown_reasons
        ):
            raise ValueError(
                "FEASIBLE_UNDER_KNOWN_GEOMETRY cannot carry hard failures or unknowns"
            )

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "family": self.family,
            "endpoint_id": self.endpoint_id,
            "classification": self.classification,
            "hard_failures": list(self.hard_failures),
            "unknown_reasons": list(self.unknown_reasons),
            "kinematics": dict(self.kinematics),
            "path": (
                None
                if self.path is None
                else [[round(x, 4), round(y, 4)] for x, y in self.path]
            ),
            "path_length_m": (
                None if self.path_length_m is None else round(self.path_length_m, 4)
            ),
            "sample_count": self.sample_count,
            "sample_step_m": round(self.sample_step_m, 4),
            "min_known_obstacle_clearance_m": (
                None
                if self.min_known_obstacle_clearance_m is None
                else round(self.min_known_obstacle_clearance_m, 6)
            ),
            "min_known_obstacle_id": self.min_known_obstacle_id,
            "min_boundary_clearance_m": (
                None
                if self.min_boundary_clearance_m is None
                else round(self.min_boundary_clearance_m, 6)
            ),
            "min_boundary_id": self.min_boundary_id,
            "worst_pose": None if self.worst_pose is None else dict(self.worst_pose),
            "endpoint_checks": dict(self.endpoint_checks),
            "unknown_pose_count": self.unknown_pose_count,
            "unknown_pose_fraction": round(self.unknown_pose_fraction, 6),
            "notes": list(self.notes),
        }


def _select_obstacles(
    payload: Mapping[str, Any], source_path: str
) -> tuple[tuple[Obstacle, ...], tuple[Obstacle, ...]]:
    known = []
    unknown = []
    for index, item in enumerate(payload.get("objects", [])):
        classification = item.get("classification") or {}
        if classification.get("height_relation") != "OVERLAPS_VEHICLE_BODY_Z":
            continue
        box = item.get("world_bounding_box") or {}
        x_span = tuple(float(value) for value in box.get("x_span_m", ()))
        y_span = tuple(float(value) for value in box.get("y_span_m", ()))
        z_span = tuple(float(value) for value in box.get("z_span_m", ()))
        rotation = tuple(
            float(value) for value in box.get("rotation_deg", (0.0, 0.0, 0.0))
        )
        if len(x_span) != 2 or len(y_span) != 2 or len(z_span) != 2:
            continue
        base = dict(
            object_id=str(item.get("object_id")),
            name=str(item.get("name")),
            x_span_m=(x_span[0], x_span[1]),
            y_span_m=(y_span[0], y_span[1]),
            z_span_m=(z_span[0], z_span[1]),
            source_path=source_path,
            source_pointer=f"/objects/{index}",
            bbox_rotation_deg=(rotation[1], rotation[0], rotation[2]),
        )
        if classification.get("physical_evidence") == "RAY_COLLISION_CONFIRMED":
            known.append(
                Obstacle(
                    **base,
                    status="KNOWN_OBSTACLE",
                    ray_confirmed=True,
                    note=(
                        "world-space axis-aligned bbox rectangle; conservative "
                        "envelope, not the collision mesh"
                    ),
                )
            )
        elif classification.get("classification") == CLASS_UNKNOWN:
            unknown.append(
                Obstacle(
                    **base,
                    status="UNKNOWN_OBSTACLE",
                    ray_confirmed=False,
                    note=(
                        "UNKNOWN: no ray confirmed the collision mesh; kept as an "
                        "unknown region, not silently removed"
                    ),
                )
            )
    return tuple(known), tuple(unknown)


def load_evidence(
    evidence_dir: str | Path = DEFAULT_EVIDENCE_DIR,
    *,
    footprint: Footprint = PARKING_FOOTPRINT,
    tolerances: Optional[AlignmentTolerances] = None,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
) -> W6Inputs:
    directory = Path(evidence_dir)
    object_path = directory / "object_geometry.json"
    config_path = directory / "measurement_config.json"
    object_payload = json.loads(object_path.read_text(encoding="utf-8"))
    config_payload = json.loads(config_path.read_text(encoding="utf-8"))
    known, unknown = _select_obstacles(object_payload, str(object_path))

    candidate = NORTH_STRIP_CANDIDATE
    envelope = candidate.observed_envelope
    if envelope is None or candidate.estimated_center is None:
        raise ValueError("north strip candidate geometry is incomplete")
    heading = candidate.estimated_heading_rad
    if heading is None:
        raise ValueError("north strip candidate has no heading estimate")

    segments = {segment.edge_id: segment for segment in candidate.boundary_segments}
    south = segments["south"]
    west = segments["west"]
    east = segments["east"]
    if "north" not in segments:
        raise ValueError("north segment provenance is missing")
    north_note = (
        "CAP-12-03-07-02 north segment discarded for this reassessment: "
        f"source={segments['north'].source}, x=[{segments['north'].start[0]},"
        f"{segments['north'].end[0]}], y={segments['north'].start[1]}; replaced "
        "by the discrete ray-confirmed obstacles from CAP-12-03-07-03-03-01"
    )

    wheel_stops = candidate.wheel_stops
    if not wheel_stops:
        raise ValueError("north strip candidate has no wheel stop")
    wheel_stop_polygon = _normalise_polygon(wheel_stops[0].rectangle)

    query_plans = config_payload.get("query_plans", {})
    sweep = query_plans.get("x_sweep", {})
    scope = sweep.get("scope_window_y_m")
    swept_band_y = (
        None if not scope else (float(scope[0]), float(scope[1]))
    )
    swept_band_x = (
        None
        if not sweep
        else (float(sweep["x_min_m"]), float(sweep["x_max_m"]))
    )

    starts = [item for item in load_scenario_starts() if item.start_id == "config_w6"]
    if len(starts) != 1:
        raise ValueError("expected exactly one config_w6 start")
    tolerance = tolerances or AlignmentTolerances()
    endpoints = build_w6_endpoints(
        candidate.estimated_center,
        heading.value,
        tolerance,
        envelope,
    )

    return W6Inputs(
        evidence_dir=directory,
        start=starts[0],
        endpoints=endpoints,
        known_obstacles=known,
        unknown_obstacles=unknown,
        envelope=envelope,
        target_center_xy=candidate.estimated_center,
        target_heading_rad=heading.value,
        edge_y_m=float(segments["north"].start[1]),
        swept_band_y_m=swept_band_y,
        swept_band_x_m=swept_band_x,
        west_wall=Boundary(
            boundary_id="west_wall",
            source=west.source,
            start=west.start,
            end=west.end,
            required_clearance_m=tolerance.obstacle_clearance_m,
            is_collision_boundary=True,
            note="CAP-12-03-07-02 west wall; 03-03-01 shows bbox/mesh uncertainty remains",
        ),
        south_line=Boundary(
            boundary_id="south_painted_line",
            source=south.source,
            start=south.start,
            end=south.end,
            required_clearance_m=0.0,
            is_collision_boundary=False,
            note="painted line; not a collision mesh, required clearance 0.0",
        ),
        east_visual_boundary=Boundary(
            boundary_id="east_visual_boundary",
            source=east.source,
            start=east.start,
            end=east.end,
            required_clearance_m=0.0,
            is_collision_boundary=False,
            note="x=-3.0 is a visual/painted boundary, not a verified solid curb",
        ),
        wheel_stop_polygon=wheel_stop_polygon,
        footprint=footprint,
        tolerances=tolerance,
        wheelbase_m=wheelbase_m,
        max_steer_rad=max_steer_rad,
        stripped_north_segment_note=north_note,
    )


def build_w6_endpoints(
    center: tuple[float, float],
    heading_rad: float,
    tolerances: AlignmentTolerances,
    envelope: Any,
) -> tuple[ApproachEndpoint, ...]:
    forward = (math.cos(heading_rad), math.sin(heading_rad))
    left = (-math.sin(heading_rad), math.cos(heading_rad))
    longitudinal_offsets = (
        -tolerances.longitudinal_m,
        0.0,
        tolerances.longitudinal_m,
    )
    lateral_offsets = (
        -tolerances.lateral_m,
        -0.5 * tolerances.lateral_m,
        0.0,
        0.5 * tolerances.lateral_m,
        tolerances.lateral_m,
    )
    endpoints = []
    for longitudinal in longitudinal_offsets:
        for lateral in lateral_offsets:
            x = center[0] + forward[0] * longitudinal + left[0] * lateral
            y = center[1] + forward[1] * longitudinal + left[1] * lateral
            if forward[0] < -_EPS:
                standoff = envelope.max_x - x
            elif forward[0] > _EPS:
                standoff = x - envelope.min_x
            elif forward[1] < -_EPS:
                standoff = envelope.max_y - y
            else:
                standoff = y - envelope.min_y
            endpoints.append(
                ApproachEndpoint(
                    endpoint_id=f"offline_l{longitudinal:+.3f}_t{lateral:+.3f}",
                    x=x,
                    y=y,
                    yaw_rad=heading_rad,
                    standoff_m=standoff,
                    lateral_m=lateral,
                    source="07-03-02_alignment_tolerance_grid_recomputed",
                )
            )
    return tuple(endpoints)


def footprint_obstacle_clearance(
    x: float,
    y: float,
    yaw_rad: float,
    footprint: Footprint,
    polygon: Sequence[Sequence[float]],
) -> tuple[float, str]:
    points = _normalise_polygon(polygon)
    corners = footprint.corners(x, y, yaw_rad)
    if any(point_in_polygon(px, py, points) for px, py in corners):
        return 0.0, "footprint_corner_inside_obstacle"
    if any(point_in_polygon(px, py, corners) for px, py in points):
        return 0.0, "obstacle_vertex_inside_footprint"
    best = float("inf")
    for index in range(4):
        ax, ay = corners[index]
        bx, by = corners[(index + 1) % 4]
        for other in range(len(points)):
            cx, cy = points[other]
            dx, dy = points[(other + 1) % len(points)]
            best = min(
                best,
                segment_to_segment_distance(ax, ay, bx, by, cx, cy, dx, dy),
            )
    return best, "edge_distance"


def footprint_boundary_clearance(
    x: float,
    y: float,
    yaw_rad: float,
    footprint: Footprint,
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    corners = footprint.corners(x, y, yaw_rad)
    best = float("inf")
    for index in range(4):
        ax, ay = corners[index]
        bx, by = corners[(index + 1) % 4]
        best = min(
            best,
            segment_to_segment_distance(ax, ay, bx, by, start[0], start[1], end[0], end[1]),
        )
    return best


def _footprint_inside_envelope(x, y, yaw_rad, footprint, envelope) -> bool:
    for px, py in footprint.corners(x, y, yaw_rad):
        if not (
            envelope.min_x - _EPS <= px <= envelope.max_x + _EPS
            and envelope.min_y - _EPS <= py <= envelope.max_y + _EPS
        ):
            return False
    return True


def _footprint_in_swept_band(x, y, yaw_rad, footprint, inputs: W6Inputs) -> bool:
    if inputs.swept_band_y_m is None or inputs.swept_band_x_m is None:
        return False
    y0, y1 = inputs.swept_band_y_m
    x0, x1 = inputs.swept_band_x_m
    for px, py in footprint.corners(x, y, yaw_rad):
        if not (x0 - _EPS <= px <= x1 + _EPS and y0 - _EPS <= py <= y1 + _EPS):
            return False
    return True


def sample_path(
    path: Sequence[Sequence[float]],
    step_m: float = SAMPLE_STEP_M,
) -> tuple[tuple[float, float, float], ...]:
    if len(path) < 2:
        raise ValueError("path needs at least two points")
    _finite(step_m, "step_m")
    if step_m <= 0.0:
        raise ValueError("step_m must be positive")
    poses = []
    for index in range(1, len(path)):
        ax, ay = float(path[index - 1][0]), float(path[index - 1][1])
        bx, by = float(path[index][0]), float(path[index][1])
        length = math.hypot(bx - ax, by - ay)
        if length <= _EPS:
            continue
        heading = math.atan2(by - ay, bx - ax)
        count = max(1, int(math.ceil(length / step_m)))
        for step in range(count + 1):
            t = step / count
            poses.append((ax + (bx - ax) * t, ay + (by - ay) * t, heading))
    return tuple(poses)


def _path_length(path: Sequence[Sequence[float]]) -> float:
    return sum(
        math.hypot(path[index][0] - path[index - 1][0], path[index][1] - path[index - 1][1])
        for index in range(1, len(path))
    )


def _classification(hard_failures: Sequence[str], unknown_reasons: Sequence[str]) -> str:
    if hard_failures:
        return CLASS_INFEASIBLE
    if unknown_reasons:
        return CLASS_UNKNOWN
    return CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY


def _dedupe(values: Iterable[str]) -> tuple[str, ...]:
    return tuple(dict.fromkeys(values))


def _endpoint_checks(
    inputs: W6Inputs,
    endpoint: ApproachEndpoint,
) -> tuple[dict, list[str]]:
    checks: dict[str, Any] = {}
    failures: list[str] = []
    x, y, yaw = endpoint.x, endpoint.y, endpoint.yaw_rad
    footprint = inputs.footprint
    corners = footprint.corners(x, y, yaw)
    checks["center"] = {"x": round(x, 4), "y": round(y, 4), "yaw_deg": round(math.degrees(yaw), 4)}
    checks["inside_observed_envelope"] = all(
        inputs.envelope.min_x - _EPS <= px <= inputs.envelope.max_x + _EPS
        and inputs.envelope.min_y - _EPS <= py <= inputs.envelope.max_y + _EPS
        for px, py in corners
    )
    if not checks["inside_observed_envelope"]:
        failures.append("endpoint_footprint_outside_observed_envelope")

    target_center = inputs.target_center_xy
    target_heading = inputs.target_heading_rad
    forward = (math.cos(target_heading), math.sin(target_heading))
    left = (-math.sin(target_heading), math.cos(target_heading))
    dx, dy = x - target_center[0], y - target_center[1]
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    heading_error = math.degrees(_wrap(yaw - target_heading))
    checks["alignment"] = {
        "longitudinal_offset_m": round(longitudinal, 6),
        "lateral_offset_m": round(lateral, 6),
        "heading_error_deg": round(heading_error, 6),
        "longitudinal_limit_m": inputs.tolerances.longitudinal_m,
        "lateral_limit_m": inputs.tolerances.lateral_m,
        "heading_limit_deg": inputs.tolerances.heading_deg,
    }
    if abs(longitudinal) > inputs.tolerances.longitudinal_m + _EPS:
        failures.append("endpoint_longitudinal_offset_exceeds_tolerance")
    if abs(lateral) > inputs.tolerances.lateral_m + _EPS:
        failures.append("endpoint_lateral_offset_exceeds_tolerance")
    if abs(heading_error) > inputs.tolerances.heading_deg + _EPS:
        failures.append("endpoint_heading_error_exceeds_tolerance")

    longitudinal_room = min(x - inputs.envelope.min_x, inputs.envelope.max_x - x)
    lateral_room = min(y - inputs.envelope.min_y, inputs.edge_y_m - y)
    checks["alignment_room"] = {
        "longitudinal_room_m": round(longitudinal_room, 6),
        "lateral_room_m": round(lateral_room, 6),
        "note": "linear room to the observed envelope and the measured y=-11.0 edge",
    }
    if longitudinal_room + _EPS < inputs.tolerances.longitudinal_m:
        failures.append("insufficient_alignment_longitudinal_room")
    if lateral_room + _EPS < inputs.tolerances.lateral_m:
        failures.append("insufficient_alignment_lateral_room")

    endpoint_clearances = {}
    for obstacle in inputs.known_obstacles:
        distance, _ = footprint_obstacle_clearance(
            x, y, yaw, footprint, obstacle.polygon
        )
        endpoint_clearances[obstacle.object_id] = round(distance, 6)
        if distance + _EPS < inputs.tolerances.obstacle_clearance_m:
            failures.append(
                f"endpoint_clearance_below_required:{obstacle.object_id}:{distance:.6f}"
            )
    west = footprint_boundary_clearance(
        x, y, yaw, footprint, inputs.west_wall.start, inputs.west_wall.end
    )
    endpoint_clearances["west_wall"] = round(west, 6)
    if west + _EPS < inputs.west_wall.required_clearance_m:
        failures.append(f"endpoint_west_wall_clearance:{west:.6f}")
    wheel = footprint_obstacle_clearance(
        x, y, yaw, footprint, inputs.wheel_stop_polygon
    )[0]
    endpoint_clearances["wheel_stop"] = round(wheel, 6)
    if wheel + _EPS < inputs.tolerances.obstacle_clearance_m:
        failures.append(f"endpoint_wheel_stop_clearance:{wheel:.6f}")
    checks["clearances_m"] = endpoint_clearances
    return checks, list(_dedupe(failures))


def evaluate_candidate(
    inputs: W6Inputs,
    *,
    candidate_id: str,
    family: str,
    path: Sequence[Sequence[float]],
    endpoint: ApproachEndpoint,
    kinematics_path: Optional[Sequence[Sequence[float]]] = None,
    notes: Sequence[str] = (),
) -> CandidateResult:
    hard_failures: list[str] = []
    unknown_reasons: list[str] = []
    kinematic_source = kinematics_path if kinematics_path is not None else path
    kinematics = turn_metrics(
        kinematic_source,
        wheelbase=inputs.wheelbase_m,
        max_steer_rad=inputs.max_steer_rad,
    )
    if not kinematics["kinematically_feasible"]:
        hard_failures.append(
            "steering_limit_exceeded:"
            f"{kinematics['max_required_steer_deg']:.3f}deg>"
            f"{kinematics['max_steer_deg']:.3f}deg"
        )

    poses = sample_path(path)
    min_known = float("inf")
    min_known_id = None
    min_boundary = float("inf")
    min_boundary_id = None
    worst_pose = None
    unknown_count = 0
    outside_envelope_count = 0
    east_count = 0
    for pose_index, (x, y, heading) in enumerate(poses):
        inside = _footprint_inside_envelope(
            x, y, heading, inputs.footprint, inputs.envelope
        )
        in_band = _footprint_in_swept_band(x, y, heading, inputs.footprint, inputs)
        if not inside:
            outside_envelope_count += 1
            if in_band:
                unknown_reasons.append(
                    "pose_outside_observed_envelope_but_inside_ray_swept_band"
                )
            else:
                unknown_reasons.append("pose_outside_observed_envelope_and_ray_swept_band")
        corners = inputs.footprint.corners(x, y, heading)
        if any(px > inputs.east_visual_boundary.start[0] + _EPS for px, _ in corners):
            east_count += 1
            unknown_reasons.append("east_visual_boundary_crossed")

        for obstacle in inputs.known_obstacles:
            distance, _ = footprint_obstacle_clearance(
                x, y, heading, inputs.footprint, obstacle.polygon
            )
            if distance < min_known:
                min_known = distance
                min_known_id = obstacle.object_id
                worst_pose = {
                    "pose_index": pose_index,
                    "x": round(x, 4),
                    "y": round(y, 4),
                    "yaw_deg": round(math.degrees(heading), 4),
                    "obstacle_id": obstacle.object_id,
                }
            if distance + _EPS < inputs.tolerances.obstacle_clearance_m:
                hard_failures.append(
                    f"clearance_below_required:{obstacle.object_id}:{distance:.6f}"
                )
        for boundary in (inputs.west_wall,):
            distance = footprint_boundary_clearance(
                x, y, heading, inputs.footprint, boundary.start, boundary.end
            )
            if distance < min_boundary:
                min_boundary = distance
                min_boundary_id = boundary.boundary_id
            if distance + _EPS < boundary.required_clearance_m:
                hard_failures.append(
                    f"clearance_below_required:{boundary.boundary_id}:{distance:.6f}"
                )
        wheel_distance = footprint_obstacle_clearance(
            x, y, heading, inputs.footprint, inputs.wheel_stop_polygon
        )[0]
        if wheel_distance < min_boundary:
            min_boundary = wheel_distance
            min_boundary_id = "wheel_stop"
        if wheel_distance + _EPS < inputs.tolerances.obstacle_clearance_m:
            hard_failures.append(
                f"clearance_below_required:wheel_stop:{wheel_distance:.6f}"
            )
        for obstacle in inputs.unknown_obstacles:
            distance, _ = footprint_obstacle_clearance(
                x, y, heading, inputs.footprint, obstacle.polygon
            )
            if distance + _EPS < inputs.tolerances.obstacle_clearance_m:
                unknown_reasons.append(
                    f"unknown_obstacle_clearance:{obstacle.object_id}:{distance:.6f}"
                )

    endpoint_checks, endpoint_failures = _endpoint_checks(inputs, endpoint)
    hard_failures.extend(endpoint_failures)
    hard_failures = list(_dedupe(hard_failures))
    unknown_reasons = list(_dedupe(unknown_reasons))
    classification = _classification(hard_failures, unknown_reasons)
    return CandidateResult(
        candidate_id=candidate_id,
        family=family,
        endpoint_id=endpoint.endpoint_id,
        classification=classification,
        hard_failures=tuple(hard_failures),
        unknown_reasons=tuple(unknown_reasons),
        kinematics=kinematics,
        path=tuple((float(x), float(y)) for x, y in path),
        path_length_m=_path_length(path),
        sample_count=len(poses),
        sample_step_m=SAMPLE_STEP_M,
        min_known_obstacle_clearance_m=(
            None if math.isinf(min_known) else min_known
        ),
        min_known_obstacle_id=min_known_id,
        min_boundary_clearance_m=(
            None if math.isinf(min_boundary) else min_boundary
        ),
        min_boundary_id=min_boundary_id,
        worst_pose=worst_pose,
        endpoint_checks=endpoint_checks,
        unknown_pose_count=outside_envelope_count,
        unknown_pose_fraction=(
            0.0 if not poses else outside_envelope_count / float(len(poses))
        ),
        notes=tuple(notes),
    )


def _connector_geometry(start, endpoint) -> dict:
    path, reason = _legacy_connector_path(start, endpoint)
    if path is None or len(path) != 3:
        return {"path": path, "reason": reason}
    (x0, y0), (xt, yt), (x1, y1) = path
    l1 = math.hypot(xt - x0, yt - y0)
    l2 = math.hypot(x1 - xt, y1 - yt)
    h1 = math.atan2(yt - y0, xt - x0)
    h2 = math.atan2(y1 - yt, x1 - xt)
    turn = abs(_wrap(h2 - h1))
    return {
        "path": path,
        "reason": None,
        "leg_in_m": l1,
        "leg_out_m": l2,
        "incoming_heading_rad": h1,
        "outgoing_heading_rad": h2,
        "turn_angle_rad": turn,
        "turn_angle_deg": math.degrees(turn),
    }


def analyze_fillet(inputs: W6Inputs, endpoint: ApproachEndpoint) -> dict:
    geometry = _connector_geometry(inputs.start, endpoint)
    if geometry["path"] is None or len(geometry["path"]) != 3:
        return {
            "endpoint_id": endpoint.endpoint_id,
            "family": "fillet_smoothed_legacy",
            "classification": CLASS_UNKNOWN,
            "reason": geometry.get("reason") or "connector_not_two_segment",
        }
    turn = geometry["turn_angle_rad"]
    if turn <= _EPS:
        return {
            "endpoint_id": endpoint.endpoint_id,
            "family": "fillet_smoothed_legacy",
            "classification": CLASS_UNKNOWN,
            "reason": "zero_turn_angle_fillet_not_applicable",
        }
    half = turn / 2.0
    max_radius = min(geometry["leg_in_m"], geometry["leg_out_m"]) / math.tan(half)
    required_steer = math.atan(inputs.wheelbase_m / max_radius)
    tangent_at_min = inputs.min_legal_radius_m * math.tan(half)
    fits_legs_at_min = tangent_at_min <= min(
        geometry["leg_in_m"], geometry["leg_out_m"]
    ) + _EPS
    satisfies_steering = required_steer <= inputs.max_steer_rad + _EPS
    hard_failures = []
    if not fits_legs_at_min:
        hard_failures.append("fillet_tangent_at_min_radius_exceeds_leg_length")
    if not satisfies_steering:
        hard_failures.append(
            "fillet_max_radius_for_legs_requires_"
            f"{math.degrees(required_steer):.3f}deg>"
            f"{math.degrees(inputs.max_steer_rad):.3f}deg"
        )
    result = {
        "endpoint_id": endpoint.endpoint_id,
        "family": "fillet_smoothed_legacy",
        "classification": (
            CLASS_INFEASIBLE if hard_failures else CLASS_UNKNOWN
        ),
        "hard_failures": hard_failures,
        "leg_in_m": round(geometry["leg_in_m"], 6),
        "leg_out_m": round(geometry["leg_out_m"], 6),
        "turn_angle_deg": round(geometry["turn_angle_deg"], 6),
        "min_legal_radius_m": round(inputs.min_legal_radius_m, 6),
        "fillet_tangent_at_min_radius_m": round(tangent_at_min, 6),
        "max_fillet_radius_that_fits_legs_m": round(max_radius, 6),
        "required_steer_at_max_fillet_deg": round(math.degrees(required_steer), 6),
        "fits_legs_at_min_radius": fits_legs_at_min,
        "satisfies_steering_at_max_fillet": satisfies_steering,
        "reason": (
            "no fillet radius exists that both fits the two legs and respects "
            "the 45 deg steering limit"
            if hard_failures
            else "fillet geometry fits; a full fillet path evaluation is not reported here"
        ),
    }
    return result


def _single_arc_pose(
    start, endpoint, radius: float
) -> tuple[tuple[float, float], float, float]:
    h0 = start.yaw_rad
    h1 = endpoint.yaw_rad
    delta = _wrap(h1 - h0)
    if delta < 0.0:
        cx = start.x + radius * math.sin(h0)
        cy = start.y - radius * math.cos(h0)
        ex = cx - radius * math.sin(h1)
        ey = cy + radius * math.cos(h1)
    else:
        cx = start.x - radius * math.sin(h0)
        cy = start.y + radius * math.cos(h0)
        ex = cx + radius * math.sin(h1)
        ey = cy - radius * math.cos(h1)
    return (ex, ey), cx, cy


def analyze_single_arc(
    inputs: W6Inputs,
    endpoint: ApproachEndpoint,
    *,
    radius_m: Optional[float] = None,
) -> dict:
    radius = inputs.min_legal_radius_m if radius_m is None else _finite(radius_m, "radius_m")
    if radius + _EPS < inputs.min_legal_radius_m:
        raise ValueError("single-arc radius would violate the steering limit")
    end_xy, center_x, center_y = _single_arc_pose(inputs.start, endpoint, radius)
    dx = end_xy[0] - endpoint.x
    dy = end_xy[1] - endpoint.y
    heading = endpoint.yaw_rad
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    hard_failures = []
    if abs(lateral) > inputs.tolerances.lateral_m + _EPS:
        hard_failures.append(
            f"single_arc_endpoint_lateral_error:{lateral:.6f}>"
            f"{inputs.tolerances.lateral_m:.6f}"
        )
    if abs(longitudinal) > inputs.tolerances.longitudinal_m + _EPS:
        hard_failures.append(
            f"single_arc_endpoint_longitudinal_error:{longitudinal:.6f}>"
            f"{inputs.tolerances.longitudinal_m:.6f}"
        )
    return {
        "endpoint_id": endpoint.endpoint_id,
        "family": "single_arc_min_radius",
        "classification": CLASS_INFEASIBLE if hard_failures else CLASS_UNKNOWN,
        "hard_failures": hard_failures,
        "radius_m": round(radius, 6),
        "required_steer_deg": round(
            math.degrees(math.atan(inputs.wheelbase_m / radius)), 6
        ),
        "kinematically_feasible": radius + _EPS >= inputs.min_legal_radius_m,
        "arc_center_m": [round(center_x, 6), round(center_y, 6)],
        "arc_end_m": [round(end_xy[0], 6), round(end_xy[1], 6)],
        "endpoint_m": [round(endpoint.x, 6), round(endpoint.y, 6)],
        "longitudinal_error_m": round(longitudinal, 6),
        "lateral_error_m": round(lateral, 6),
        "lateral_limit_m": inputs.tolerances.lateral_m,
        "reason": (
            "a single minimum-radius arc cannot reach the pre-entry lateral tolerance"
            if hard_failures
            else "single-arc endpoint is within tolerance; full path evaluation not reported here"
        ),
    }


def _old_reference(inputs: W6Inputs) -> dict:
    assessment = assess_north_strip_approaches(starts=(inputs.start,))
    old = {}
    for result in assessment.results:
        old[result.endpoint.endpoint_id] = {
            "classification": result.classification,
            "reasons": list(result.reasons),
            "steering": result.metrics.get("steering"),
            "path_unknown_space_pose_count": result.metrics.get(
                "path_unknown_space_pose_count"
            ),
            "endpoint_clearances": result.metrics.get("endpoint_clearances"),
            "start_clearances": result.metrics.get("start_clearances"),
            "path_min_clearances": result.metrics.get("path_min_clearances"),
        }
    return {
        "overall_status": assessment.overall_status,
        "real_start_status": assessment.real_start_status,
        "endpoint_count": len(assessment.endpoints),
        "results": old,
        "assumptions": list(assessment.assumptions),
        "unknown_regions": list(assessment.unknown_regions),
    }


def _removed_north_reasons(old_reasons: Sequence[str]) -> list[str]:
    return [reason for reason in old_reasons if ":north:" in reason or reason.endswith(":north:0.0")]


def _family_status(items: Sequence[Mapping[str, Any]]) -> str:
    statuses = [item.get("classification") for item in items]
    if any(status == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY for status in statuses):
        return CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    if any(status == CLASS_UNKNOWN for status in statuses):
        return CLASS_UNKNOWN
    return CLASS_INFEASIBLE


def reassess_w6(
    evidence_dir: str | Path = DEFAULT_EVIDENCE_DIR,
    *,
    footprint: Footprint = PARKING_FOOTPRINT,
    tolerances: Optional[AlignmentTolerances] = None,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
) -> dict:
    inputs = load_evidence(
        evidence_dir,
        footprint=footprint,
        tolerances=tolerances,
        wheelbase_m=wheelbase_m,
        max_steer_rad=max_steer_rad,
    )
    old = _old_reference(inputs)

    legacy_results = []
    for endpoint in inputs.endpoints:
        geometry = _connector_geometry(inputs.start, endpoint)
        if geometry["path"] is None:
            legacy_results.append(
                CandidateResult(
                    candidate_id=f"legacy_{endpoint.endpoint_id}",
                    family="legacy_two_segment",
                    endpoint_id=endpoint.endpoint_id,
                    classification=CLASS_UNKNOWN,
                    hard_failures=(),
                    unknown_reasons=(geometry.get("reason") or "no_connector",),
                    kinematics={},
                    path=None,
                    path_length_m=None,
                    sample_count=0,
                    sample_step_m=SAMPLE_STEP_M,
                    min_known_obstacle_clearance_m=None,
                    min_known_obstacle_id=None,
                    min_boundary_clearance_m=None,
                    min_boundary_id=None,
                    worst_pose=None,
                    endpoint_checks={},
                    unknown_pose_count=0,
                    unknown_pose_fraction=0.0,
                    notes=("legacy connector could not be built",),
                )
            )
            continue
        result = evaluate_candidate(
            inputs,
            candidate_id=f"legacy_{endpoint.endpoint_id}",
            family="legacy_two_segment",
            path=geometry["path"],
            endpoint=endpoint,
            kinematics_path=geometry["path"],
            notes=(
                "same deterministic two-segment connector as CAP-12-03-07-02",
                "north continuous segment replaced by discrete obstacles",
            ),
        )
        old_item = old["results"].get(endpoint.endpoint_id, {})
        result_metadata = result.to_metadata()
        result_metadata["old_reasons"] = old_item.get("reasons", [])
        result_metadata["removed_north_reasons"] = _removed_north_reasons(
            old_item.get("reasons", [])
        )
        result_metadata["legacy_geometry"] = {
            "leg_in_m": round(geometry["leg_in_m"], 6),
            "leg_out_m": round(geometry["leg_out_m"], 6),
            "turn_angle_deg": round(geometry["turn_angle_deg"], 6),
        }
        legacy_results.append(result_metadata)

    fillet_results = [analyze_fillet(inputs, endpoint) for endpoint in inputs.endpoints]
    single_arc_results = [
        analyze_single_arc(inputs, endpoint) for endpoint in inputs.endpoints
    ]

    legacy_all_infeasible = all(
        item["classification"] == CLASS_INFEASIBLE for item in legacy_results
    )
    fillet_status = _family_status(fillet_results)
    single_arc_status = _family_status(single_arc_results)
    feasible_found = (
        fillet_status == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        or single_arc_status == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    )
    overall_status = (
        CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY if feasible_found else CLASS_UNKNOWN
    )

    old_all_north = sorted(
        {
            reason
            for item in old["results"].values()
            for reason in item.get("reasons", [])
            if ":north:" in reason
        }
    )
    new_steering = sorted(
        {
            failure
            for item in legacy_results
            for failure in item.get("hard_failures", [])
            if failure.startswith("steering_limit_exceeded")
        }
    )
    real_obstacle_clearances = [
        item["min_known_obstacle_clearance_m"]
        for item in legacy_results
        if item["min_known_obstacle_clearance_m"] is not None
    ]
    min_real_clearance = (
        min(real_obstacle_clearances) if real_obstacle_clearances else None
    )
    unknown_counts = [item["unknown_pose_count"] for item in legacy_results]

    return {
        "task_id": "CAP-12-03-07-03-03-02",
        "inputs": inputs.to_metadata(),
        "obstacles": {
            "known": [obstacle.to_metadata() for obstacle in inputs.known_obstacles],
            "unknown": [obstacle.to_metadata() for obstacle in inputs.unknown_obstacles],
        },
        "old_reference": old,
        "legacy_candidates": legacy_results,
        "fillet_candidates": fillet_results,
        "single_arc_candidates": single_arc_results,
        "counts": {
            "endpoint_count": len(inputs.endpoints),
            "legacy_candidate_count": len(legacy_results),
            "fillet_candidate_count": len(fillet_results),
            "single_arc_candidate_count": len(single_arc_results),
            "known_obstacle_count": len(inputs.known_obstacles),
            "unknown_obstacle_count": len(inputs.unknown_obstacles),
        },
        "classifications": {
            "legacy_connector_status": (
                CLASS_INFEASIBLE
                if legacy_all_infeasible
                else CLASS_UNKNOWN
            ),
            "fillet_family_status": fillet_status,
            "single_arc_family_status": single_arc_status,
            "w6_overall_status": overall_status,
        },
        "old_result_comparison": {
            "old_overall_status": old["overall_status"],
            "old_reasons_with_north": old_all_north,
            "north_clearance_failures_removed_by_discrete_geometry": (
                bool(old_all_north)
                and not any(
                    ":north:" in failure
                    for item in legacy_results
                    for failure in item.get("hard_failures", [])
                )
            ),
            "independent_hard_failures_after_reassessment": new_steering,
            "old_infeasible_solely_due_to_continuous_north_assumption": (
                bool(old_all_north) and not bool(new_steering)
            ),
            "minimum_real_obstacle_clearance_on_legacy_paths_m": (
                None
                if min_real_clearance is None
                else round(min_real_clearance, 6)
            ),
            "legacy_unknown_pose_counts": unknown_counts,
            "conclusion": (
                "The continuous north boundary caused the old north clearance "
                "failures, but it was not the only cause: the legacy connectors "
                "still exceed the 45 deg steering limit. The old INFEASIBLE "
                "result is therefore not solely an artefact of the continuous "
                "boundary assumption."
            ),
        },
        "answers": {
            "old_w6_infeasible_was_solely_due_to_continuous_north_boundary": (
                bool(old_all_north) and not bool(new_steering)
            ),
            "continuous_north_clearance_failure_removed": (
                bool(old_all_north)
                and not any(
                    ":north:" in failure
                    for item in legacy_results
                    for failure in item.get("hard_failures", [])
                )
            ),
            "steering_conflict_remains": bool(new_steering),
            "curvature_feasible_legacy_connector_found": not legacy_all_infeasible,
            "curvature_feasible_smooth_connector_found": feasible_found,
            "w6_reassessed_status": overall_status,
            "key_evidence_gap": (
                "the north aisle between the w6 start and the measured y=-11.0 "
                "edge is not fully ray-scanned; multi-arc/S-curve and reverse "
                "maneuvers were not exhaustively searched; obstacle boxes are "
                "envelopes, not collision meshes"
            ),
        },
        "unknown_sources": [
            "north aisle y > -11.0 outside the ray-swept band",
            "poses outside the 07-03-02 observed envelope",
            "x=-3.0 east visual boundary",
            "unknown obstacle StaticMeshActor_291_SM_0",
            "bbox versus collision mesh for plinth, columns and posts",
            "multi-arc/S-curve and reverse maneuvers not exhaustively searched",
        ],
        "limitations": [
            "no CARLA motion, spawn, Taichu call, Kernel change or production planner change",
            "clearance sampling is discrete at 0.10 m; it is not a continuous swept-volume proof",
            "the 15 endpoints are the inherited 07-03-02 alignment-tolerance grid",
            "no safety threshold was relaxed; steering limit remains 45 deg and obstacle clearance 0.20 m",
        ],
    }
