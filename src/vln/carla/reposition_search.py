"""Bounded multi-gear reposition search (CAP-18.03-08-05).

The analytic Dubins family is forward-only; the analytic reverse family is a
single reverse Dubins path. Neither represents a three-point turn, which is the
natural low-curvature way to move a vehicle a short lateral/longitudinal
distance when the minimum radius is 3 m and the production steering command
clamp is 0.9.

This module is a bounded, deterministic A* in continuous pose space:

* primitives are the production analytic line/arc primitives at a selected
  radius (default 6.0 m, the same R6 candidate the Entry search uses);
* both gears are allowed, with a stop/cusp cost and a bounded gear-transition
  count;
* every primitive is sampled at 0.15 m and the *complete* vehicle footprint is
  checked against the measured obstacle points and the bay boundary;
* the search is bounded in expansions and in a rectangular scene neighbourhood
  around the measured start/goal; exhaustion is reported as
  ``SEARCH_LIMIT``, never as a geometric infeasibility proof.

It returns the same :class:`vln.carla.reposition_maneuvers.RepositionManeuver`
the analytic families return, so the production evaluator, phase builder and
Kernel executor treat every topology identically.
"""

from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass
from typing import Optional, Sequence

from vln.carla.north_w6_alternative_connector import DUBINS_WORDS, dubins_candidate
from vln.carla.north_w6_connector_search import (
    Pose2D,
    Primitive,
    arc_primitive,
    line_primitive,
    sample_primitives,
)
from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
)
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE, wrap_angle

__all__ = [
    "RepositionSearchConfig",
    "RepositionSearchResult",
    "search_reposition_maneuver",
]

TOPOLOGY_KINODYNAMIC_CUSP = "KINODYNAMIC_CUSP"
STATUS_PATH_FOUND = "PATH_FOUND"
STATUS_NO_PATH = "NO_PATH"
STATUS_SEARCH_LIMIT = "SEARCH_LIMIT"
STATUS_INVALID = "INVALID"

_EPS = 1e-9
_STEP_M = 0.60
_SAMPLE_STEP_M = 0.15


@dataclass(frozen=True)
class RepositionSearchConfig:
    radius_m: float = 6.00
    step_m: float = _STEP_M
    max_expansions: int = 6000
    xy_resolution_m: float = 0.20
    heading_resolution_deg: float = 8.0
    goal_trigger_distance_m: float = 1.20
    goal_trigger_heading_deg: float = 20.0
    max_gear_transitions: int = 4
    gear_transition_cost_m: float = 2.0
    required_clearance_m: float = 0.20
    boundary_clearance_m: float = 0.10
    scene_margin_m: float = 4.0

    def __post_init__(self) -> None:
        for name in (
            "radius_m",
            "step_m",
            "xy_resolution_m",
            "heading_resolution_deg",
            "goal_trigger_distance_m",
            "goal_trigger_heading_deg",
            "required_clearance_m",
            "boundary_clearance_m",
            "scene_margin_m",
        ):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(float(value)):
                raise ValueError(f"{name} must be a finite number")
            if float(value) <= 0.0:
                raise ValueError(f"{name} must be positive")
        if type(self.max_expansions) is not int or self.max_expansions < 1:
            raise ValueError("max_expansions must be a positive int")
        if type(self.max_gear_transitions) is not int or self.max_gear_transitions < 0:
            raise ValueError("max_gear_transitions must be a non-negative int")


@dataclass(frozen=True)
class RepositionSearchResult:
    status: str
    reason: str
    primitives: tuple[Primitive, ...]
    directions: tuple[str, ...]
    cusp_poses: tuple[tuple[float, float, float], ...]
    path_length_m: Optional[float]
    expansions: int
    generated: int
    gear_transitions: int
    config: RepositionSearchConfig

    @property
    def route_found(self) -> bool:
        return self.status == STATUS_PATH_FOUND

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.reposition_search.v1",
            "status": self.status,
            "reason": self.reason,
            "path_length_m": None
            if self.path_length_m is None
            else round(self.path_length_m, 4),
            "primitive_count": len(self.primitives),
            "directions": list(self.directions),
            "cusp_poses": [
                {
                    "x": round(pose[0], 4),
                    "y": round(pose[1], 4),
                    "yaw_deg": round(math.degrees(pose[2]), 4),
                }
                for pose in self.cusp_poses
            ],
            "gear_transitions": self.gear_transitions,
            "expansions": self.expansions,
            "generated": self.generated,
            "config": {
                "radius_m": self.config.radius_m,
                "step_m": self.config.step_m,
                "max_expansions": self.config.max_expansions,
                "goal_trigger_distance_m": self.config.goal_trigger_distance_m,
                "goal_trigger_heading_deg": self.config.goal_trigger_heading_deg,
                "max_gear_transitions": self.config.max_gear_transitions,
            },
        }


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


@dataclass
class _Node:
    x: float
    y: float
    yaw: float
    gear_index: int
    transitions: int
    cost: float
    primitives: tuple[Primitive, ...]
    directions: tuple[str, ...]
    cusp_poses: tuple[tuple[float, float, float], ...]

    @property
    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)


def _clearance_ok(
    primitive: Primitive,
    *,
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    required_clearance_m: float,
    boundary_clearance_m: float,
) -> tuple[bool, Optional[float], Optional[float]]:
    try:
        samples = sample_primitives((primitive,), _SAMPLE_STEP_M)
    except ValueError:
        return False, None, None
    min_obstacle: Optional[float] = None
    min_boundary: Optional[float] = None
    for sample in samples:
        yaw = sample.yaw_rad
        measured = footprint_clearance(
            sample.x, sample.y, yaw, footprint, obstacle_points
        )
        value = measured.get("min_clearance_m")
        if value is None:
            return False, None, None
        if min_obstacle is None or float(value) < min_obstacle:
            min_obstacle = float(value)
        boundary = footprint_polygon_clearance(
            sample.x, sample.y, yaw, footprint, bay_polygon
        )
        bvalue = boundary.get("min_clearance_m")
        if bvalue is None:
            return False, None, None
        if min_boundary is None or float(bvalue) < min_boundary:
            min_boundary = float(bvalue)
        if min_obstacle < required_clearance_m - 1e-9:
            return False, min_obstacle, min_boundary
        if min_boundary < boundary_clearance_m - 1e-9:
            return False, min_obstacle, min_boundary
    return True, min_obstacle, min_boundary


def _actions(node: _Node, config: RepositionSearchConfig) -> list[tuple[str, str, Primitive]]:
    """(direction, action_name, primitive) for the six production actions."""

    pose = node.pose
    step = config.step_m
    radius = config.radius_m
    delta = step / radius
    actions: list[tuple[str, str, Primitive]] = []
    if node.transitions < config.max_gear_transitions or node.gear_index == 0:
        actions.append(
            ("FORWARD", "FWD_LINE", line_primitive(pose, step))
        )
        actions.append(
            ("FORWARD", "FWD_LEFT", arc_primitive(pose, radius, delta))
        )
        actions.append(
            ("FORWARD", "FWD_RIGHT", arc_primitive(pose, radius, -delta))
        )
    if node.transitions < config.max_gear_transitions or node.gear_index == 1:
        actions.append(
            ("REVERSE", "REV_LINE", line_primitive(pose, step, gear="REVERSE"))
        )
        actions.append(
            (
                "REVERSE",
                "REV_LEFT",
                arc_primitive(pose, radius, -delta, gear="REVERSE"),
            )
        )
        actions.append(
            (
                "REVERSE",
                "REV_RIGHT",
                arc_primitive(pose, radius, delta, gear="REVERSE"),
            )
        )
    return actions


def _connect_candidates(
    node: _Node,
    goal: Pose2D,
    config: RepositionSearchConfig,
) -> list[tuple[str, list[Primitive]]]:
    """Exact connectors from the search node to the goal pose."""

    options: list[tuple[str, list[Primitive]]] = []
    pose = node.pose
    radius = config.radius_m
    # Straight connectors when the heading already points at the goal.
    distance = math.hypot(goal.x - pose.x, goal.y - pose.y)
    if distance > 1e-6:
        bearing = math.atan2(goal.y - pose.y, goal.x - pose.x)
        if abs(_wrap(bearing - pose.yaw_rad)) <= math.radians(0.5):
            options.append(
                (
                    "FORWARD",
                    [line_primitive(pose, distance)],
                )
            )
        if abs(_wrap(bearing + math.pi - pose.yaw_rad)) <= math.radians(0.5):
            options.append(
                (
                    "REVERSE",
                    [line_primitive(pose, distance, gear="REVERSE")],
                )
            )
    for word in DUBINS_WORDS:
        candidate = dubins_candidate(pose, goal, radius, word)
        if candidate is not None and candidate.primitives:
            options.append(("FORWARD", list(candidate.primitives)))
        reverse_pose_start = Pose2D(pose.x, pose.y, _wrap(pose.yaw_rad + math.pi))
        reverse_pose_goal = Pose2D(goal.x, goal.y, _wrap(goal.yaw_rad + math.pi))
        reverse_candidate = dubins_candidate(
            reverse_pose_start, reverse_pose_goal, radius, word
        )
        if reverse_candidate is not None and reverse_candidate.primitives:
            options.append(("REVERSE", list(reverse_candidate.primitives)))
    return options


def search_reposition_maneuver(
    *,
    start_pose: Sequence[float],
    goal_pose: Sequence[float],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    config: Optional[RepositionSearchConfig] = None,
) -> RepositionSearchResult:
    """Bounded bidirectional A* between two measured poses."""

    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    if len(start_pose) != 3 or len(goal_pose) != 3:
        raise ValueError("start_pose and goal_pose must be (x, y, yaw) triples")
    if len(bay_polygon) < 3:
        raise ValueError("bay_polygon needs at least three points")
    config = config or RepositionSearchConfig()
    start = Pose2D(
        float(start_pose[0]), float(start_pose[1]), float(start_pose[2])
    )
    goal = Pose2D(float(goal_pose[0]), float(goal_pose[1]), float(goal_pose[2]))
    if not obstacle_points:
        return RepositionSearchResult(
            status=STATUS_INVALID,
            reason="obstacle_evidence_unavailable",
            primitives=(),
            directions=(),
            cusp_poses=(),
            path_length_m=None,
            expansions=0,
            generated=0,
            gear_transitions=0,
            config=config,
        )
    if math.hypot(goal.x - start.x, goal.y - start.y) <= 1e-6:
        return RepositionSearchResult(
            status=STATUS_INVALID,
            reason="start_equals_goal",
            primitives=(),
            directions=(),
            cusp_poses=(),
            path_length_m=None,
            expansions=0,
            generated=0,
            gear_transitions=0,
            config=config,
        )

    x_min = min(start.x, goal.x) - config.scene_margin_m
    x_max = max(start.x, goal.x) + config.scene_margin_m
    y_min = min(start.y, goal.y) - config.scene_margin_m
    y_max = max(start.y, goal.y) + config.scene_margin_m

    def _in_box(x: float, y: float) -> bool:
        return x_min <= x <= x_max and y_min <= y <= y_max

    def _heading_index(yaw: float) -> int:
        return int(
            round(
                math.degrees(yaw) / config.heading_resolution_deg
            )
        )

    def _key(x: float, y: float, yaw: float, gear_index: int) -> tuple:
        return (
            int(round(x / config.xy_resolution_m)),
            int(round(y / config.xy_resolution_m)),
            _heading_index(yaw),
            int(gear_index),
        )

    root = _Node(
        x=start.x,
        y=start.y,
        yaw=start.yaw_rad,
        gear_index=0,
        transitions=0,
        cost=0.0,
        primitives=(),
        directions=(),
        cusp_poses=(),
    )
    counter = itertools.count()
    open_heap: list[tuple[float, float, int, _Node]] = [
        (
            math.hypot(goal.x - start.x, goal.y - start.y),
            0.0,
            next(counter),
            root,
        )
    ]
    best: dict[tuple, float] = {_key(start.x, start.y, start.yaw_rad, 0): 0.0}
    expansions = 0
    generated = 0
    search_limit = False

    def _try_connect(node: _Node) -> Optional[_Node]:
        distance = math.hypot(goal.x - node.x, goal.y - node.y)
        heading_error = abs(
            math.degrees(_wrap(goal.yaw_rad - node.yaw))
        )
        if (
            distance > config.goal_trigger_distance_m
            or heading_error > config.goal_trigger_heading_deg
        ):
            return None
        connectors = _connect_candidates(node, goal, config)
        connectors.sort(key=lambda item: sum(p.length_m for p in item[1]))
        for direction, primitives in connectors:
            candidate = _Node(
                x=goal.x,
                y=goal.y,
                yaw=goal.yaw_rad,
                gear_index=0 if direction == "FORWARD" else 1,
                transitions=node.transitions,
                cost=node.cost,
                primitives=node.primitives,
                directions=node.directions,
                cusp_poses=node.cusp_poses,
            )
            if candidate.directions and candidate.directions[-1] != direction:
                if candidate.transitions >= config.max_gear_transitions:
                    continue
                candidate.transitions += 1
                candidate.cusp_poses = candidate.cusp_poses + (
                    (node.x, node.y, node.yaw),
                )
                candidate.cost += config.gear_transition_cost_m
            valid = True
            added: list[Primitive] = []
            for primitive in primitives:
                ok, _obs, _bnd = _clearance_ok(
                    primitive,
                    footprint=footprint,
                    obstacle_points=obstacle_points,
                    bay_polygon=bay_polygon,
                    required_clearance_m=config.required_clearance_m,
                    boundary_clearance_m=config.boundary_clearance_m,
                )
                if not ok:
                    valid = False
                    break
                added.append(primitive)
            if not valid:
                continue
            candidate.primitives = candidate.primitives + tuple(added)
            candidate.directions = candidate.directions + (direction,) * len(added)
            candidate.cost += sum(primitive.length_m for primitive in added)
            if all(
                _in_box(primitive.end.x, primitive.end.y) for primitive in added
            ):
                return candidate
        return None

    found: Optional[_Node] = None
    best_cost = float("inf")
    while open_heap and expansions < config.max_expansions:
        if found is not None and open_heap[0][0] >= best_cost:
            break
        _f, _g, _tie, node = heapq.heappop(open_heap)
        expansions += 1
        connected = _try_connect(node)
        if connected is not None and connected.cost < best_cost:
            best_cost = connected.cost
            found = connected
        for direction, _name, primitive in _actions(node, config):
            if not _in_box(primitive.end.x, primitive.end.y):
                continue
            ok, _obs, _bnd = _clearance_ok(
                primitive,
                footprint=footprint,
                obstacle_points=obstacle_points,
                bay_polygon=bay_polygon,
                required_clearance_m=config.required_clearance_m,
                boundary_clearance_m=config.boundary_clearance_m,
            )
            if not ok:
                continue
            generated += 1
            gear_index = 0 if direction == "FORWARD" else 1
            transitions = node.transitions
            cusp_poses = node.cusp_poses
            step_cost = primitive.length_m
            if node.directions and node.directions[-1] != direction:
                if transitions >= config.max_gear_transitions:
                    continue
                transitions += 1
                cusp_poses = cusp_poses + ((node.x, node.y, node.yaw),)
                step_cost += config.gear_transition_cost_m
            cost = node.cost + step_cost
            key = _key(
                primitive.end.x, primitive.end.y, primitive.end.yaw_rad, gear_index
            )
            if key in best and best[key] <= cost + 1e-9:
                continue
            best[key] = cost
            child = _Node(
                x=primitive.end.x,
                y=primitive.end.y,
                yaw=primitive.end.yaw_rad,
                gear_index=gear_index,
                transitions=transitions,
                cost=cost,
                primitives=node.primitives + (primitive,),
                directions=node.directions + (direction,),
                cusp_poses=cusp_poses,
            )
            heuristic = math.hypot(goal.x - child.x, goal.y - child.y)
            heapq.heappush(
                open_heap, (cost + heuristic, cost, next(counter), child)
            )
    else:
        if open_heap:
            search_limit = True

    if found is None:
        return RepositionSearchResult(
            status=STATUS_SEARCH_LIMIT if search_limit else STATUS_NO_PATH,
            reason=(
                "expansion_budget_exhausted"
                if search_limit
                else "open_set_exhausted"
            ),
            primitives=(),
            directions=(),
            cusp_poses=(),
            path_length_m=None,
            expansions=expansions,
            generated=generated,
            gear_transitions=0,
            config=config,
        )
    path_length = sum(primitive.length_m for primitive in found.primitives)
    return RepositionSearchResult(
        status=STATUS_PATH_FOUND,
        reason="bounded_bidirectional_search",
        primitives=found.primitives,
        directions=found.directions,
        cusp_poses=found.cusp_poses,
        path_length_m=path_length,
        expansions=expansions,
        generated=generated,
        gear_transitions=found.transitions,
        config=config,
    )