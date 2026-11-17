"""Offline Approach feasibility for the North Strip static candidate.

The production approach planner in :mod:`vln.carla.approach_feasibility` is
identity-gated: ``_require_target`` accepts only ``bay03/park_slot`` and every
endpoint is audited through ``build_bay03_entry_route``. The North Strip has no
production slot identity or Entry route, so this module does **not** reuse that
planner entry point and does not fake a bay03 identity.

What is reused instead:

* the production :class:`~vln.carla.parking_geometry.Footprint` and
  ``PARKING_FOOTPRINT``;
* :func:`~vln.carla.parking_geometry.turn_metrics` for steering/curvature;
* :func:`~vln.carla.parking_geometry.segment_to_segment_distance` and
  ``footprint_polygon_clearance`` for swept-footprint clearances;
* :class:`~vln.carla.approach_feasibility.ApproachEndpoint` as the candidate
  record;
* the 01A/01B candidate and conservative usability assessment.

The connector is a deterministic two-segment forward geometry from each start
to each endpoint. It is a feasibility probe, not a replacement for a global
path planner. A connector failure is recorded with its exact reason and is not
presented as proof that no other path exists.

``overall_status`` covers every start, including synthetic fixtures;
``real_start_status`` separately summarises only the repository scenario
starts, so a synthetic in-region fixture cannot mask real-start results.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Sequence

from vln.carla.approach_feasibility import ApproachEndpoint
from vln.carla.parking_geometry import (
    Footprint,
    footprint_polygon_clearance,
    segment_to_segment_distance,
    turn_metrics,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.target_slot_geometry import (
    BOUNDARY_PAINTED_LINE,
    BOUNDARY_STRUCTURAL_COLUMN_BEAM,
    BOUNDARY_STRUCTURAL_WALL,
    BOUNDARY_UNKNOWN_PHYSICAL,
    BOUNDARY_VISUAL_UNVERIFIED,
    NORTH_STRIP_CANDIDATE,
    TargetSlotGeometryCandidate,
)
from vln.carla.target_slot_usability import (
    PHYSICAL_OBSTACLE_CLEARANCE_M,
    ConservativeUsabilityAssessment,
    assess_north_strip_usability,
)
from vln.parking.alignment import AlignmentTolerances

__all__ = [
    "FEASIBLE_UNDER_KNOWN_GEOMETRY",
    "INFEASIBLE",
    "UNKNOWN",
    "APPROACH_SAMPLE_STEP_M",
    "SCENARIO_CONFIG_PATH",
    "ApproachStart",
    "StartApproachSummary",
    "ApproachResult",
    "NorthStripApproachAssessment",
    "load_scenario_starts",
    "synthetic_starts",
    "generate_offline_approach_endpoints",
    "evaluate_offline_approach_endpoint",
    "assess_north_strip_approaches",
]

FEASIBLE_UNDER_KNOWN_GEOMETRY = "FEASIBLE_UNDER_KNOWN_GEOMETRY"
INFEASIBLE = "INFEASIBLE"
UNKNOWN = "UNKNOWN"
CLASSIFICATIONS = frozenset({FEASIBLE_UNDER_KNOWN_GEOMETRY, INFEASIBLE, UNKNOWN})

APPROACH_SAMPLE_STEP_M = 0.25
SCENARIO_CONFIG_PATH = "configs/cap10a01_scenarios.json"
_REPO_ROOT = Path(__file__).resolve().parents[3]
_EPS = 1e-9

_REAL_START_NODES = ("w4", "w5", "w6", "w7", "w8")


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _wrap_degrees(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _wrap_radians(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _cross(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


@dataclass(frozen=True)
class ApproachStart:
    start_id: str
    x: float
    y: float
    yaw_rad: float
    source: str
    description: str = ""

    def __post_init__(self) -> None:
        _nonblank(self.start_id, "start_id")
        _nonblank(self.source, "source")
        object.__setattr__(self, "x", _finite(self.x, "x"))
        object.__setattr__(self, "y", _finite(self.y, "y"))
        object.__setattr__(self, "yaw_rad", _finite(self.yaw_rad, "yaw_rad"))

    def to_metadata(self) -> dict:
        return {
            "start_id": self.start_id,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw_rad": round(self.yaw_rad, 6),
            "yaw_deg": round(_wrap_degrees(math.degrees(self.yaw_rad)), 4),
            "source": self.source,
            "description": self.description,
        }


@dataclass(frozen=True)
class StartApproachSummary:
    start_id: str
    source: str
    endpoint_count: int
    feasible_count: int
    infeasible_count: int
    unknown_count: int
    status: str

    def __post_init__(self) -> None:
        _nonblank(self.start_id, "start_id")
        _nonblank(self.source, "source")
        if self.status not in CLASSIFICATIONS:
            raise ValueError(f"unknown summary status {self.status!r}")
        for name in (
            "endpoint_count",
            "feasible_count",
            "infeasible_count",
            "unknown_count",
        ):
            value = getattr(self, name)
            if type(value) is not int or value < 0:
                raise ValueError(f"{name} must be a non-negative int")
        total = (
            self.feasible_count + self.infeasible_count + self.unknown_count
        )
        if total != self.endpoint_count:
            raise ValueError("summary counts must add up to endpoint_count")
        if self.status == FEASIBLE_UNDER_KNOWN_GEOMETRY and not self.feasible_count:
            raise ValueError("feasible summary needs a feasible endpoint")
        if self.status == INFEASIBLE and (
            self.feasible_count or self.unknown_count
        ):
            raise ValueError("infeasible summary cannot carry feasible/unknown items")
        if self.status == UNKNOWN and (
            self.feasible_count or not self.unknown_count
        ):
            raise ValueError("unknown summary needs unknown items and no feasible items")

    def to_metadata(self) -> dict:
        return {
            "start_id": self.start_id,
            "source": self.source,
            "endpoint_count": self.endpoint_count,
            "feasible_count": self.feasible_count,
            "infeasible_count": self.infeasible_count,
            "unknown_count": self.unknown_count,
            "status": self.status,
        }


@dataclass(frozen=True)
class ApproachResult:
    start: ApproachStart
    endpoint: ApproachEndpoint
    classification: str
    reasons: tuple[str, ...]
    path: Optional[tuple[tuple[float, float], ...]]
    metrics: dict
    assumptions: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.classification not in CLASSIFICATIONS:
            raise ValueError(f"unknown classification {self.classification!r}")
        if self.classification == FEASIBLE_UNDER_KNOWN_GEOMETRY and self.reasons:
            raise ValueError("a feasible result cannot carry failure reasons")
        if self.classification != FEASIBLE_UNDER_KNOWN_GEOMETRY and not self.reasons:
            raise ValueError("a non-feasible result must carry reasons")

    def to_metadata(self) -> dict:
        return {
            "start": self.start.to_metadata(),
            "endpoint": self.endpoint.to_metadata(),
            "classification": self.classification,
            "reasons": list(self.reasons),
            "path": (
                None
                if self.path is None
                else [[round(x, 4), round(y, 4)] for x, y in self.path]
            ),
            "metrics": dict(self.metrics),
            "assumptions": list(self.assumptions),
        }


@dataclass(frozen=True)
class NorthStripApproachAssessment:
    slot_id: str
    target_center_xy: tuple[float, float]
    target_heading_rad: float
    target_heading_is_estimate: bool
    endpoints: tuple[ApproachEndpoint, ...]
    results: tuple[ApproachResult, ...]
    start_summaries: tuple[StartApproachSummary, ...]
    overall_status: str
    real_start_feasible_count: int
    real_start_status: str
    assumptions: tuple[str, ...]
    unknown_regions: tuple[str, ...]
    production_ready: bool
    conservative_polygon: Optional[tuple[tuple[float, float], ...]]

    def __post_init__(self) -> None:
        _nonblank(self.slot_id, "slot_id")
        if self.overall_status not in CLASSIFICATIONS:
            raise ValueError(f"unknown overall status {self.overall_status!r}")
        if self.real_start_status not in CLASSIFICATIONS:
            raise ValueError(f"unknown real-start status {self.real_start_status!r}")
        if type(self.real_start_feasible_count) is not int or self.real_start_feasible_count < 0:
            raise ValueError("real_start_feasible_count must be a non-negative int")
        if (
            self.real_start_status == FEASIBLE_UNDER_KNOWN_GEOMETRY
            and self.real_start_feasible_count == 0
        ):
            raise ValueError("feasible real-start status needs a feasible count")
        if (
            self.real_start_status == INFEASIBLE
            and self.real_start_feasible_count > 0
        ):
            raise ValueError("infeasible real-start status cannot be feasible")
        if not self.endpoints:
            raise ValueError("an assessment must retain its endpoints")
        if not self.results:
            raise ValueError("an assessment must retain all results")
        if self.production_ready:
            raise ValueError("offline approach feasibility is never production ready")
        if self.conservative_polygon is not None:
            raise ValueError("offline approach feasibility has no conservative polygon")

    def require_production_ready(self) -> None:
        raise ValueError(
            f"slot {self.slot_id!r} has no production approach feasibility"
        )


def load_scenario_starts(
    path: str | Path = _REPO_ROOT / SCENARIO_CONFIG_PATH,
) -> tuple[ApproachStart, ...]:
    """Load the existing CAP-10A-01 start poses as offline approach starts.

    These are real repository scenario configurations, but they were written
    for bay03; they are reused here only as plausible aisle poses, not as
    measured North Strip approach data.
    """

    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    scenarios = payload.get("scenarios")
    if not isinstance(scenarios, list) or not scenarios:
        raise ValueError("scenario config has no scenarios")
    starts: list[ApproachStart] = []
    for scenario in scenarios:
        if not isinstance(scenario, dict):
            raise ValueError("scenario entries must be objects")
        start_node = scenario.get("start_node")
        if start_node not in _REAL_START_NODES:
            continue
        spawn = scenario.get("spawn")
        if not isinstance(spawn, dict):
            raise ValueError(f"scenario {start_node!r} has no spawn")
        starts.append(
            ApproachStart(
                start_id=f"config_{start_node}",
                x=float(spawn["x"]),
                y=float(spawn["y"]),
                yaw_rad=math.radians(float(spawn["yaw_deg"])),
                source="scenario_config_cap10a01",
                description=(
                    f"start_node {start_node} from {SCENARIO_CONFIG_PATH}; "
                    "bay03 scenario reused as an offline aisle pose"
                ),
            )
        )
    if not starts:
        raise ValueError("no w5/w6/w7/w8 scenario starts found")
    unique: dict[str, ApproachStart] = {}
    for start in starts:
        unique.setdefault(start.start_id, start)
    return tuple(unique.values())


def synthetic_starts(
    candidate: TargetSlotGeometryCandidate,
    usability: ConservativeUsabilityAssessment,
) -> tuple[ApproachStart, ...]:
    """Deterministic test fixtures, never presented as CARLA measurements."""

    envelope = candidate.observed_envelope
    region = usability.center_region
    if envelope is None or region is None:
        raise ValueError("synthetic starts need an envelope and feasible region")
    if candidate.estimated_center is None:
        raise ValueError("synthetic starts need a candidate center")
    heading = usability.nominal_pose[2] if usability.nominal_pose else math.pi
    center_x, center_y = candidate.estimated_center
    return (
        ApproachStart(
            start_id="synthetic_usable_region_east_edge",
            x=region.max_x,
            y=center_y,
            yaw_rad=heading,
            source="synthetic_test_fixture",
            description=(
                "east edge of the 01B centre region, westbound; tests a fully "
                "known-geometry start"
            ),
        ),
        ApproachStart(
            start_id="synthetic_east_aisle",
            x=envelope.max_x + 1.5,
            y=center_y,
            yaw_rad=heading,
            source="synthetic_test_fixture",
            description="east aisle, westbound; x > -3.0 is unscanned",
        ),
        ApproachStart(
            start_id="synthetic_north_aisle",
            x=center_x,
            y=envelope.max_y + 2.0,
            yaw_rad=-math.pi / 2.0,
            source="synthetic_test_fixture",
            description="north aisle, southbound; path crosses the north beam",
        ),
        ApproachStart(
            start_id="synthetic_west_inside",
            x=envelope.min_x + 2.94,
            y=center_y,
            yaw_rad=0.0,
            source="synthetic_test_fixture",
            description="inside the west end, eastbound; intersects the wheel stop",
        ),
    )


def generate_offline_approach_endpoints(
    candidate: TargetSlotGeometryCandidate,
    usability: ConservativeUsabilityAssessment,
) -> tuple[ApproachEndpoint, ...]:
    """Sample the existing Alignment tolerances around the candidate center.

    This mirrors the bounded endpoint grid in the production planner, but it
    does not call that planner because its target identity is bay03-only.
    """

    region = usability.center_region
    if region is None:
        raise ValueError("candidate has no feasible center region")
    if candidate.estimated_center is None:
        raise ValueError("candidate has no estimated center")
    if candidate.estimated_heading_rad is None:
        raise ValueError("candidate has no estimated heading")

    center_x, center_y = candidate.estimated_center
    heading = candidate.estimated_heading_rad.value
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    tolerance = AlignmentTolerances()
    longitudinal_offsets = (
        -tolerance.longitudinal_m,
        0.0,
        tolerance.longitudinal_m,
    )
    lateral_offsets = (
        -tolerance.lateral_m,
        -0.5 * tolerance.lateral_m,
        0.0,
        0.5 * tolerance.lateral_m,
        tolerance.lateral_m,
    )

    endpoints: list[ApproachEndpoint] = []
    for longitudinal in longitudinal_offsets:
        for lateral in lateral_offsets:
            x = center_x + forward[0] * longitudinal + left[0] * lateral
            y = center_y + forward[1] * longitudinal + left[1] * lateral
            standoff = _standoff_from_region_edge(region, x, y, forward)
            endpoints.append(
                ApproachEndpoint(
                    endpoint_id=(
                        f"offline_l{longitudinal:+.3f}_t{lateral:+.3f}"
                    ),
                    x=x,
                    y=y,
                    yaw_rad=heading,
                    standoff_m=standoff,
                    lateral_m=lateral,
                    source="offline_north_strip_alignment_tolerance_grid",
                )
            )
    return tuple(endpoints)


def _standoff_from_region_edge(region, x, y, forward) -> float:
    if forward[0] < -_EPS:
        return region.max_x - x
    if forward[0] > _EPS:
        return x - region.min_x
    if forward[1] < -_EPS:
        return region.max_y - y
    return y - region.min_y


def _required_clearance(source: str) -> float:
    if source == BOUNDARY_PAINTED_LINE:
        # A painted line is not a collision mesh. Its 0.05 m final-parking
        # margin is already enforced by the 01B endpoint containment check.
        return 0.0
    if source == BOUNDARY_VISUAL_UNVERIFIED:
        # The east painted line is a gateway into the observed region, not a
        # collision mesh. Poses outside the envelope are counted as unknown.
        return 0.0
    if source in (
        BOUNDARY_STRUCTURAL_WALL,
        BOUNDARY_STRUCTURAL_COLUMN_BEAM,
        BOUNDARY_UNKNOWN_PHYSICAL,
    ):
        return PHYSICAL_OBSTACLE_CLEARANCE_M
    raise ValueError(f"unknown boundary source {source!r}")


def _footprint_segment_clearance(
    x: float,
    y: float,
    heading_rad: float,
    footprint: Footprint,
    start: tuple[float, float],
    end: tuple[float, float],
) -> float:
    corners = footprint.corners(x, y, heading_rad)
    best = float("inf")
    for index in range(4):
        a = corners[index]
        b = corners[(index + 1) % 4]
        best = min(
            best,
            segment_to_segment_distance(
                a[0], a[1], b[0], b[1], start[0], start[1], end[0], end[1]
            ),
        )
    return best


def _pose_clearances(
    x: float,
    y: float,
    heading_rad: float,
    candidate: TargetSlotGeometryCandidate,
    footprint: Footprint,
) -> list[dict]:
    checks: list[dict] = []
    for segment in candidate.boundary_segments:
        checks.append(
            {
                "constraint_id": segment.edge_id,
                "source": segment.source,
                "measured_m": _footprint_segment_clearance(
                    x,
                    y,
                    heading_rad,
                    footprint,
                    segment.start,
                    segment.end,
                ),
                "required_m": _required_clearance(segment.source),
            }
        )
    for stop in candidate.wheel_stops:
        checks.append(
            {
                "constraint_id": stop.actor_id,
                "source": "WHEEL_STOP_SOLID",
                "measured_m": float(
                    footprint_polygon_clearance(
                        x, y, heading_rad, footprint, stop.rectangle
                    )["min_clearance_m"]
                ),
                "required_m": PHYSICAL_OBSTACLE_CLEARANCE_M,
            }
        )
    return checks


def _sample_path_poses(
    path: Sequence[Sequence[float]], step_m: float
) -> tuple[tuple[float, float, float], ...]:
    poses: list[tuple[float, float, float]] = []
    for index in range(1, len(path)):
        ax, ay = path[index - 1]
        bx, by = path[index]
        heading = math.atan2(by - ay, bx - ax)
        length = math.hypot(bx - ax, by - ay)
        if length <= _EPS:
            continue
        count = max(1, int(math.ceil(length / step_m)))
        for sample in range(count + 1):
            t = sample / count
            poses.append(
                (
                    ax + (bx - ax) * t,
                    ay + (by - ay) * t,
                    heading,
                )
            )
    return tuple(poses)


def _footprint_inside_envelope(
    x: float, y: float, heading_rad: float, footprint: Footprint, envelope
) -> bool:
    for px, py in footprint.corners(x, y, heading_rad):
        if not (
            envelope.min_x - 1e-6 <= px <= envelope.max_x + 1e-6
            and envelope.min_y - 1e-6 <= py <= envelope.max_y + 1e-6
        ):
            return False
    return True


def _path_metrics(
    path: Sequence[Sequence[float]],
    candidate: TargetSlotGeometryCandidate,
    footprint: Footprint,
    envelope,
    step_m: float,
) -> dict:
    poses = _sample_path_poses(path, step_m)
    minima: dict[str, dict] = {}
    unknown_poses = 0
    for x, y, heading in poses:
        if not _footprint_inside_envelope(x, y, heading, footprint, envelope):
            unknown_poses += 1
        for check in _pose_clearances(x, y, heading, candidate, footprint):
            key = check["constraint_id"]
            current = minima.get(key)
            if current is None or check["measured_m"] < current["measured_m"]:
                minima[key] = {
                    **check,
                    "worst_pose": {
                        "x": round(x, 4),
                        "y": round(y, 4),
                        "yaw_deg": round(_wrap_degrees(math.degrees(heading)), 4),
                    },
                }
    violations = [
        f"path_clearance_below_required:{key}:{round(value['measured_m'], 4)}"
        for key, value in minima.items()
        if value["measured_m"] + 1e-9 < value["required_m"]
    ]
    return {
        "sample_count": len(poses),
        "path_length_m": round(
            sum(
                math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
                for i in range(1, len(path))
            ),
            4,
        ),
        "min_clearances": {
            key: {
                "source": value["source"],
                "measured_m": round(value["measured_m"], 6),
                "required_m": value["required_m"],
                "worst_pose": value["worst_pose"],
            }
            for key, value in minima.items()
        },
        "known_violations": violations,
        "known_violation_count": len(violations),
        "unknown_space_pose_count": unknown_poses,
    }


def _connector_path(
    start: ApproachStart, endpoint: ApproachEndpoint
) -> tuple[Optional[tuple[tuple[float, float], ...]], Optional[str]]:
    start_xy = (start.x, start.y)
    end_xy = (endpoint.x, endpoint.y)
    delta = (endpoint.x - start.x, endpoint.y - start.y)
    start_dir = (math.cos(start.yaw_rad), math.sin(start.yaw_rad))
    end_dir = (math.cos(endpoint.yaw_rad), math.sin(endpoint.yaw_rad))
    det = _cross(start_dir, end_dir)

    if abs(det) <= 1e-9:
        if abs(_wrap_radians(endpoint.yaw_rad - start.yaw_rad)) > 1e-6:
            return None, "parallel_headings_differ"
        along = _dot(delta, start_dir)
        lateral = _cross(start_dir, delta)
        if along < -1e-9:
            return None, "endpoint_behind_start"
        if abs(lateral) <= 1e-6:
            return (start_xy, end_xy), None
        lead = min(2.0, max(0.5, math.hypot(*delta) / 4.0))
        p1 = (start.x + lead * start_dir[0], start.y + lead * start_dir[1])
        p2 = (
            endpoint.x - lead * end_dir[0],
            endpoint.y - lead * end_dir[1],
        )
        points = _dedupe((start_xy, p1, p2, end_xy))
        return (points, None) if len(points) >= 2 else (None, "degenerate_connector")

    t = _cross(delta, end_dir) / det
    u = _cross(start_dir, delta) / det
    if t < -1e-9 or u < -1e-9:
        return None, "connector_requires_reverse_or_overshoot"
    turn_point = (start.x + t * start_dir[0], start.y + t * start_dir[1])
    points = _dedupe((start_xy, turn_point, end_xy))
    return (points, None) if len(points) >= 2 else (None, "degenerate_connector")


def _dedupe(
    points: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    unique: list[tuple[float, float]] = []
    for point in points:
        if not unique or math.hypot(
            point[0] - unique[-1][0], point[1] - unique[-1][1]
        ) > 1e-9:
            unique.append((float(point[0]), float(point[1])))
    return tuple(unique)


def _evaluate_endpoint(
    start: ApproachStart,
    endpoint: ApproachEndpoint,
    *,
    candidate: TargetSlotGeometryCandidate,
    usability: ConservativeUsabilityAssessment,
    footprint: Footprint,
    tolerance: AlignmentTolerances,
    sample_step_m: float,
) -> ApproachResult:
    envelope = candidate.observed_envelope
    center_region = usability.center_region
    usable_region = usability.usable_region_candidate
    nominal_pose = usability.nominal_pose
    if envelope is None or center_region is None or usable_region is None or nominal_pose is None:
        raise ValueError("usability assessment is incomplete")
    target_x, target_y, target_heading = nominal_pose
    forward = (math.cos(target_heading), math.sin(target_heading))
    left = (-math.sin(target_heading), math.cos(target_heading))

    dx = endpoint.x - target_x
    dy = endpoint.y - target_y
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    heading_error = _wrap_degrees(
        math.degrees(_wrap_radians(endpoint.yaw_rad - target_heading))
    )
    room_x = min(endpoint.x - center_region.min_x, center_region.max_x - endpoint.x)
    room_y = min(endpoint.y - center_region.min_y, center_region.max_y - endpoint.y)
    x_is_longitudinal = abs(forward[0]) >= abs(forward[1])
    longitudinal_room = room_x if x_is_longitudinal else room_y
    lateral_room = room_y if x_is_longitudinal else room_x

    endpoint_corners = footprint.corners(
        endpoint.x, endpoint.y, endpoint.yaw_rad
    )
    footprint_inside_usable = all(
        usable_region.contains_point(px, py) for px, py in endpoint_corners
    )
    endpoint_checks = _pose_clearances(
        endpoint.x, endpoint.y, endpoint.yaw_rad, candidate, footprint
    )
    endpoint_violations = [
        f"endpoint_clearance_below_required:{check['constraint_id']}:"
        f"{round(check['measured_m'], 4)}"
        for check in endpoint_checks
        if check["measured_m"] + 1e-9 < check["required_m"]
    ]
    start_checks = _pose_clearances(
        start.x, start.y, start.yaw_rad, candidate, footprint
    )
    start_violations = [
        f"start_clearance_below_required:{check['constraint_id']}:"
        f"{round(check['measured_m'], 4)}"
        for check in start_checks
        if check["measured_m"] + 1e-9 < check["required_m"]
    ]

    reasons: list[str] = []
    reasons.extend(start_violations)
    if not center_region.contains_point(endpoint.x, endpoint.y):
        reasons.append("endpoint_outside_candidate_center_region")
    if not footprint_inside_usable:
        reasons.append("endpoint_footprint_outside_usable_region")
    if abs(heading_error) > tolerance.heading_deg + 1e-9:
        reasons.append(
            f"endpoint_heading_error_exceeds_alignment_tolerance:"
            f"{round(heading_error, 4)}"
        )
    if longitudinal_room + 1e-9 < tolerance.longitudinal_m:
        reasons.append(
            f"insufficient_alignment_longitudinal_room:{round(longitudinal_room, 4)}"
        )
    if lateral_room + 1e-9 < tolerance.lateral_m:
        reasons.append(
            f"insufficient_alignment_lateral_room:{round(lateral_room, 4)}"
        )
    reasons.extend(endpoint_violations)

    assumptions = (
        "target heading pi is an estimate from the candidate envelope",
        "two-segment forward connector is a feasibility probe, not a global planner",
        "known geometry only; the strip interior has no independent obstacle sweep",
    )
    metrics = {
        "endpoint_longitudinal_offset_m": round(longitudinal, 6),
        "endpoint_lateral_offset_m": round(lateral, 6),
        "endpoint_heading_error_deg": round(heading_error, 6),
        "distance_to_target_center_m": round(math.hypot(dx, dy), 6),
        "alignment_room_longitudinal_m": round(longitudinal_room, 6),
        "alignment_room_lateral_m": round(lateral_room, 6),
        "endpoint_inside_center_region": center_region.contains_point(
            endpoint.x, endpoint.y
        ),
        "endpoint_footprint_inside_usable_region": footprint_inside_usable,
        "endpoint_clearances": {
            check["constraint_id"]: {
                "source": check["source"],
                "measured_m": round(check["measured_m"], 6),
                "required_m": check["required_m"],
            }
            for check in endpoint_checks
        },
        "start_clearances": {
            check["constraint_id"]: {
                "source": check["source"],
                "measured_m": round(check["measured_m"], 6),
                "required_m": check["required_m"],
            }
            for check in start_checks
        },
        "target_heading_is_estimate": bool(
            candidate.estimated_heading_rad is not None
            and candidate.estimated_heading_rad.estimated
        ),
    }

    path, connector_reason = _connector_path(start, endpoint)
    path_metrics = None
    if path is not None:
        turn = turn_metrics(
            path, wheelbase=WHEELBASE, max_steer_rad=MAX_STEER_EFF
        )
        path_metrics = _path_metrics(
            path, candidate, footprint, envelope, sample_step_m
        )
        metrics.update(
            {
                "path": [[round(x, 4), round(y, 4)] for x, y in path],
                "path_sample_count": path_metrics["sample_count"],
                "path_length_m": path_metrics["path_length_m"],
                "path_min_clearances": path_metrics["min_clearances"],
                "path_unknown_space_pose_count": path_metrics[
                    "unknown_space_pose_count"
                ],
                "steering": {
                    "max_required_steer_deg": turn["max_required_steer_deg"],
                    "max_steer_deg": turn["max_steer_deg"],
                    "min_radius_m": turn["min_radius_m"],
                    "kinematically_feasible": turn["kinematically_feasible"],
                },
            }
        )
        reasons.extend(path_metrics["known_violations"])
        if not turn["kinematically_feasible"]:
            reasons.append(
                "steering_limit_exceeded:"
                f"{turn['max_required_steer_deg']}deg>"
                f"{turn['max_steer_deg']}deg"
            )
    unique_reasons = tuple(dict.fromkeys(reasons))
    if unique_reasons:
        return ApproachResult(
            start=start,
            endpoint=endpoint,
            classification=INFEASIBLE,
            reasons=unique_reasons,
            path=path,
            metrics=metrics,
            assumptions=assumptions,
        )
    if path is None:
        return ApproachResult(
            start=start,
            endpoint=endpoint,
            classification=UNKNOWN,
            reasons=(connector_reason or "no_simple_forward_connector",),
            path=None,
            metrics=metrics,
            assumptions=assumptions,
        )
    assert path_metrics is not None
    if path_metrics["unknown_space_pose_count"] > 0:
        return ApproachResult(
            start=start,
            endpoint=endpoint,
            classification=UNKNOWN,
            reasons=(
                "path_enters_unscanned_space:"
                f"{path_metrics['unknown_space_pose_count']}",
            ),
            path=path,
            metrics=metrics,
            assumptions=assumptions,
        )
    return ApproachResult(
        start=start,
        endpoint=endpoint,
        classification=FEASIBLE_UNDER_KNOWN_GEOMETRY,
        reasons=(),
        path=path,
        metrics=metrics,
        assumptions=assumptions,
    )


def evaluate_offline_approach_endpoint(
    start: ApproachStart,
    endpoint: ApproachEndpoint,
    *,
    candidate: TargetSlotGeometryCandidate = NORTH_STRIP_CANDIDATE,
    usability: Optional[ConservativeUsabilityAssessment] = None,
    footprint: Footprint = PARKING_FOOTPRINT,
    sample_step_m: float = APPROACH_SAMPLE_STEP_M,
) -> ApproachResult:
    """Evaluate one explicit offline start/endpoint pair."""

    if not isinstance(start, ApproachStart):
        raise TypeError("start must be an ApproachStart")
    if not isinstance(endpoint, ApproachEndpoint):
        raise TypeError("endpoint must be an ApproachEndpoint")
    if not isinstance(candidate, TargetSlotGeometryCandidate):
        raise TypeError("candidate must be a TargetSlotGeometryCandidate")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    sample_step_m = _finite(sample_step_m, "sample_step_m")
    if sample_step_m <= 0.0:
        raise ValueError("sample_step_m must be positive")
    if usability is None:
        usability = assess_north_strip_usability(candidate, footprint)
    if not isinstance(usability, ConservativeUsabilityAssessment):
        raise TypeError("usability must be a ConservativeUsabilityAssessment")
    return _evaluate_endpoint(
        start,
        endpoint,
        candidate=candidate,
        usability=usability,
        footprint=footprint,
        tolerance=AlignmentTolerances(),
        sample_step_m=sample_step_m,
    )


def _summarize(
    starts: Sequence[ApproachStart], results: Sequence[ApproachResult]
) -> tuple[StartApproachSummary, ...]:
    summaries: list[StartApproachSummary] = []
    for start in starts:
        items = [result for result in results if result.start.start_id == start.start_id]
        feasible = sum(
            1 for item in items if item.classification == FEASIBLE_UNDER_KNOWN_GEOMETRY
        )
        infeasible = sum(1 for item in items if item.classification == INFEASIBLE)
        unknown = sum(1 for item in items if item.classification == UNKNOWN)
        if feasible:
            status = FEASIBLE_UNDER_KNOWN_GEOMETRY
        elif unknown:
            status = UNKNOWN
        else:
            status = INFEASIBLE
        summaries.append(
            StartApproachSummary(
                start_id=start.start_id,
                source=start.source,
                endpoint_count=len(items),
                feasible_count=feasible,
                infeasible_count=infeasible,
                unknown_count=unknown,
                status=status,
            )
        )
    return tuple(summaries)


def assess_north_strip_approaches(
    starts: Optional[Sequence[ApproachStart]] = None,
    *,
    candidate: TargetSlotGeometryCandidate = NORTH_STRIP_CANDIDATE,
    usability: Optional[ConservativeUsabilityAssessment] = None,
    footprint: Footprint = PARKING_FOOTPRINT,
    sample_step_m: float = APPROACH_SAMPLE_STEP_M,
) -> NorthStripApproachAssessment:
    """Evaluate every start against every endpoint; failures are retained."""

    if not isinstance(candidate, TargetSlotGeometryCandidate):
        raise TypeError("candidate must be a TargetSlotGeometryCandidate")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    sample_step_m = _finite(sample_step_m, "sample_step_m")
    if sample_step_m <= 0.0:
        raise ValueError("sample_step_m must be positive")
    if usability is None:
        usability = assess_north_strip_usability(candidate, footprint)
    if not isinstance(usability, ConservativeUsabilityAssessment):
        raise TypeError("usability must be a ConservativeUsabilityAssessment")
    if usability.center_region is None or usability.usable_region_candidate is None:
        raise ValueError("candidate has no feasible usability region")
    if candidate.observed_envelope is None or candidate.estimated_center is None:
        raise ValueError("candidate geometry is incomplete")

    if starts is None:
        candidate_starts = load_scenario_starts() + synthetic_starts(
            candidate, usability
        )
    else:
        candidate_starts = tuple(starts)
        if not candidate_starts:
            raise ValueError("starts must not be empty")
        for start in candidate_starts:
            if not isinstance(start, ApproachStart):
                raise TypeError("every start must be an ApproachStart")

    endpoints = generate_offline_approach_endpoints(candidate, usability)
    tolerance = AlignmentTolerances()
    results = tuple(
        _evaluate_endpoint(
            start,
            endpoint,
            candidate=candidate,
            usability=usability,
            footprint=footprint,
            tolerance=tolerance,
            sample_step_m=sample_step_m,
        )
        for start in candidate_starts
        for endpoint in endpoints
    )
    summaries = _summarize(candidate_starts, results)
    if any(item.classification == FEASIBLE_UNDER_KNOWN_GEOMETRY for item in results):
        overall_status = FEASIBLE_UNDER_KNOWN_GEOMETRY
    elif any(item.classification == UNKNOWN for item in results):
        overall_status = UNKNOWN
    else:
        overall_status = INFEASIBLE

    real_results = tuple(
        item
        for item in results
        if item.start.source == "scenario_config_cap10a01"
    )
    real_start_feasible_count = sum(
        1
        for item in real_results
        if item.classification == FEASIBLE_UNDER_KNOWN_GEOMETRY
    )
    if not real_results:
        real_start_status = UNKNOWN
    elif real_start_feasible_count:
        real_start_status = FEASIBLE_UNDER_KNOWN_GEOMETRY
    elif any(item.classification == UNKNOWN for item in real_results):
        real_start_status = UNKNOWN
    else:
        real_start_status = INFEASIBLE

    return NorthStripApproachAssessment(
        slot_id=candidate.slot_id,
        target_center_xy=candidate.estimated_center,
        target_heading_rad=candidate.estimated_heading_rad.value,
        target_heading_is_estimate=bool(
            candidate.estimated_heading_rad.estimated
        ),
        endpoints=endpoints,
        results=results,
        start_summaries=summaries,
        overall_status=overall_status,
        real_start_feasible_count=real_start_feasible_count,
        real_start_status=real_start_status,
        assumptions=(
            "01B center region is a static candidate, not a verified bay polygon",
            "target heading pi is an estimate; no per-stall heading was measured",
            "foreseeable east/north aisle space is unscanned and not assumed free",
            "connectors are deterministic two-segment forward probes, not a global planner",
            "known geometry only; no dynamic obstacle or floor survey exists",
        ),
        unknown_regions=(
            "east aisle x > -3.0 (visual boundary, unscanned)",
            "north aisle y > -11.0 beyond the structural beam",
            "strip interior has no independent obstacle sweep",
            "no North Strip approach graph or Entry/Alignment geometry",
        ),
        production_ready=False,
        conservative_polygon=None,
    )
