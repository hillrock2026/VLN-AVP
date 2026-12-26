"""Bounded Hybrid A* connector search over the measured occupancy grid.

The analytic connector families (LAL / Dubins / LALAL) are solved against the
goal pose only; obstacles are consulted afterwards. This module adds a bounded,
deterministic state-space search so the connector topology can be discovered
*from the occupancy evidence*:

* state ``(x, y, heading)`` with a 0.25 m / 5 deg lattice used **only** for
  de-duplication; every node keeps its continuous :class:`Pose2D`;
* motion primitives are the production analytic primitives at the legal
  minimum radius and 1.5x that radius (steering 45 deg / 33.69 deg for the
  measured 3.0 m wheelbase) plus a straight, each 0.6 m long, forward only;
* every primitive is sampled at <= 0.1 m and the *complete* vehicle footprint
  is checked with the production ``intersected_cells`` helper at every sample;
  KNOWN and OUTSIDE are always blocked, UNKNOWN is blocked in ``fail_closed``
  mode and allowed (but never promoted) in ``exploratory`` mode;
* A* uses the existing six-word Dubins length as an admissible heuristic with a
  Euclidean fallback, deterministic tie-breaking and a bounded expansion budget;
* reaching the goal neighbourhood is not success: the search must build an
  **exact** analytic closure from the stored continuous node pose to the goal
  pose, and the merged connector must then be accepted by an injected
  evaluator (the caller passes the unchanged 03B ``evaluate_connector``).

Search failures are classified separately from the candidate classification and
are never reported as a mathematical infeasibility proof.
"""

from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass, field
from typing import Any, Callable, Optional, Sequence

from vln.carla.north_w6_alternative_connector import (
    DUBINS_WORDS,
    dubins_candidate,
    intersected_cells,
)
from vln.carla.north_w6_connector_search import (
    GEAR_FORWARD,
    GEAR_REVERSE,
    Primitive,
    Pose2D,
    arc_primitive,
    line_primitive,
    sample_primitives,
    solve_lal,
)

__all__ = [
    "STATUS_EXACT_CLOSURE_BLOCKED",
    "STATUS_GOAL_REGION_BLOCKED",
    "STATUS_NO_PATH",
    "STATUS_PATH_FOUND",
    "STATUS_SEARCH_LIMIT",
    "TERMINATION_BUDGET_EXHAUSTED",
    "TERMINATION_CANCELLED",
    "TERMINATION_CLOSURE_BLOCKED",
    "TERMINATION_FAILED",
    "TERMINATION_GOAL_REGION_BLOCKED",
    "TERMINATION_NO_PATH",
    "TERMINATION_ROUTE_FOUND",
    "TERMINATION_TIME_LIMIT",
    "ConnectorSearchConfig",
    "ConnectorSearchResult",
    "MODE_EXPLORATORY",
    "MODE_FAIL_CLOSED",
    "plan_kinodynamic_connector",
]

STATUS_PATH_FOUND = "PATH_FOUND"
STATUS_NO_PATH = "NO_PATH_IN_SEARCHED_LATTICE"
STATUS_SEARCH_LIMIT = "SEARCH_LIMIT_REACHED"
STATUS_GOAL_REGION_BLOCKED = "GOAL_REGION_BLOCKED"
STATUS_EXACT_CLOSURE_BLOCKED = "EXACT_CLOSURE_BLOCKED"

#: Explicit termination vocabulary (CAP-18.03-02-05).  A budget-limited search
#: is never described as exhaustive; ``TIME_LIMIT`` and ``CANCELLED`` exist in
#: the vocabulary but are not produced because this search has no wall-clock
#: limit and no cancellation channel.
TERMINATION_ROUTE_FOUND = "ROUTE_FOUND"
TERMINATION_NO_PATH = "SEARCH_COMPLETED_NO_PATH"
TERMINATION_BUDGET_EXHAUSTED = "SEARCH_BUDGET_EXHAUSTED"
TERMINATION_TIME_LIMIT = "SEARCH_TIME_LIMIT"
TERMINATION_CANCELLED = "SEARCH_CANCELLED"
TERMINATION_FAILED = "SEARCH_FAILED"
TERMINATION_GOAL_REGION_BLOCKED = "SEARCH_GOAL_REGION_BLOCKED"
TERMINATION_CLOSURE_BLOCKED = "SEARCH_CLOSURE_BLOCKED"

MODE_FAIL_CLOSED = "fail_closed"
MODE_EXPLORATORY = "exploratory"

#: Deterministic neighbour order: left-min, left-mid, straight, right-mid,
#: right-min. Radii are multiples of the scene's legal minimum radius, so the
#: steering values are exactly the production 45 deg and 33.69 deg limits.
_KINDS = (("L", 1.0), ("L", 1.5), ("S", None), ("R", 1.5), ("R", 1.0))
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


@dataclass(frozen=True)
class ConnectorSearchConfig:
    """Deterministic bounded A* configuration."""

    max_expansions: int = 6000
    xy_resolution_m: float = 0.25
    heading_resolution_deg: float = 5.0
    primitive_length_m: float = 0.6
    footprint_sample_step_m: float = 0.10
    goal_trigger_distance_m: float = 3.0
    goal_trigger_heading_deg: float = 35.0
    mode: str = MODE_FAIL_CLOSED
    max_blocked_records: int = 40
    max_closure_nodes: int = 8
    #: CAP-18.03-03-01 bidirectional extension.  Forward-only remains the
    #: default so every existing caller is byte-identical; the scene-derived
    #: production path enables this explicitly.
    allow_reverse: bool = False
    max_gear_transitions: int = 4
    gear_transition_cost_m: float = 2.0
    reverse_cost_factor: float = 1.05
    min_gear_segment_m: float = 0.6
    #: When the closure-node budget is exhausted, keep expanding instead of
    #: terminating the whole search.  Off by default to preserve the historical
    #: forward-only termination contract; the bidirectional production path
    #: enables it so the bounded expansion budget is actually used.
    continue_after_closure_budget: bool = False

    def __post_init__(self) -> None:
        if type(self.max_expansions) is not int or self.max_expansions < 1:
            raise ValueError("max_expansions must be a positive int")
        for name in (
            "xy_resolution_m",
            "heading_resolution_deg",
            "primitive_length_m",
            "footprint_sample_step_m",
            "goal_trigger_distance_m",
            "goal_trigger_heading_deg",
        ):
            if _finite(getattr(self, name), name) <= 0.0:
                raise ValueError(f"{name} must be positive")
        if not 0.05 <= self.footprint_sample_step_m <= 0.10 + _EPS:
            raise ValueError("footprint sample step must be within [0.05, 0.10] m")
        if not 0.6 - _EPS <= self.primitive_length_m <= 1.0 + _EPS:
            raise ValueError("primitive length must be within [0.6, 1.0] m")
        if self.mode not in (MODE_FAIL_CLOSED, MODE_EXPLORATORY):
            raise ValueError(f"unknown search mode {self.mode!r}")
        if type(self.max_closure_nodes) is not int or self.max_closure_nodes < 1:
            raise ValueError("max_closure_nodes must be a positive int")
        if type(self.max_gear_transitions) is not int or self.max_gear_transitions < 0:
            raise ValueError("max_gear_transitions must be a non-negative int")
        if _finite(self.gear_transition_cost_m, "gear_transition_cost_m") < 0.0:
            raise ValueError("gear_transition_cost_m must be non-negative")
        if _finite(self.reverse_cost_factor, "reverse_cost_factor") < 1.0:
            raise ValueError("reverse_cost_factor must be at least 1.0")
        if _finite(self.min_gear_segment_m, "min_gear_segment_m") < 0.0:
            raise ValueError("min_gear_segment_m must be non-negative")

    def to_metadata(self) -> dict:
        return {
            "max_expansions": self.max_expansions,
            "xy_resolution_m": self.xy_resolution_m,
            "heading_resolution_deg": self.heading_resolution_deg,
            "primitive_length_m": self.primitive_length_m,
            "footprint_sample_step_m": self.footprint_sample_step_m,
            "goal_trigger_distance_m": self.goal_trigger_distance_m,
            "goal_trigger_heading_deg": self.goal_trigger_heading_deg,
            "mode": self.mode,
            "max_closure_nodes": self.max_closure_nodes,
            "allow_reverse": self.allow_reverse,
            "max_gear_transitions": self.max_gear_transitions,
            "gear_transition_cost_m": self.gear_transition_cost_m,
            "reverse_cost_factor": self.reverse_cost_factor,
            "min_gear_segment_m": self.min_gear_segment_m,
            "continue_after_closure_budget": self.continue_after_closure_budget,
            "primitives": [
                {"turn": kind, "radius_factor": factor} for kind, factor in _KINDS
            ],
            "heuristic": (
                "dubins_six_words_min_radius_with_euclidean_fallback"
                if not self.allow_reverse
                else "euclidean_admissible_for_bidirectional"
            ),
            "completeness": (
                "bounded resolution search; same-key pruning is an approximation "
                "and is not a mathematical infeasibility proof"
            ),
        }


@dataclass(frozen=True)
class ConnectorSearchResult:
    status: str
    mode: str
    start_pose: dict
    goal_pose: dict
    primitives: tuple[Primitive, ...]
    path_length_m: Optional[float]
    expansions: int
    generated: int
    pruned_by_dedup: int
    closed_count: int
    open_size: int
    open_peak: int
    blocked_known: int
    blocked_unknown: int
    blocked_outside: int
    blocked_records: tuple[dict, ...]
    goal_region: dict
    closure_attempts: int
    closure_successes: int
    closure_failures: tuple[dict, ...]
    nearest_distance_m: Optional[float]
    nearest_heading_error_deg: Optional[float]
    reason: str
    validated_by_evaluator: bool
    evaluation: Optional[dict] = None
    notes: tuple[str, ...] = field(default_factory=tuple)
    expansion_budget: int = 0
    gear_transitions: int = 0
    reverse_segment_count: int = 0
    reverse_length_m: float = 0.0
    gear_switch_cost_m: float = 0.0
    motion_directions: tuple[str, ...] = ()
    cusp_poses: tuple[dict, ...] = ()
    closure_budget_exhausted: bool = False

    @property
    def route_found(self) -> bool:
        return self.status == STATUS_PATH_FOUND

    @property
    def budget_exhausted(self) -> bool:
        return self.status == STATUS_SEARCH_LIMIT or (
            self.expansion_budget > 0 and self.expansions >= self.expansion_budget
        )

    @property
    def open_set_empty(self) -> bool:
        return self.status == STATUS_NO_PATH

    @property
    def termination_reason(self) -> str:
        return {
            STATUS_PATH_FOUND: TERMINATION_ROUTE_FOUND,
            STATUS_NO_PATH: TERMINATION_NO_PATH,
            STATUS_SEARCH_LIMIT: TERMINATION_BUDGET_EXHAUSTED,
            STATUS_GOAL_REGION_BLOCKED: TERMINATION_GOAL_REGION_BLOCKED,
            STATUS_EXACT_CLOSURE_BLOCKED: TERMINATION_CLOSURE_BLOCKED,
        }.get(self.status, TERMINATION_FAILED)

    def termination_metadata(self) -> dict:
        return {
            "reason": self.termination_reason,
            "status": self.status,
            "route_found": self.route_found,
            "budget_exhausted": self.budget_exhausted,
            "open_set_empty": self.open_set_empty,
            "expansions": self.expansions,
            "expansion_budget": self.expansion_budget,
            "invocations": 1,
            "time_limit": None,
            "closure_budget_exhausted": self.closure_budget_exhausted,
        }

    def to_metadata(self, include_primitives: bool = False) -> dict:
        record = {
            "status": self.status,
            "mode": self.mode,
            "start_pose": dict(self.start_pose),
            "goal_pose": dict(self.goal_pose),
            "path_length_m": (
                None if self.path_length_m is None else round(self.path_length_m, 6)
            ),
            "expansions": self.expansions,
            "expansion_budget": self.expansion_budget,
            "closure_budget_exhausted": self.closure_budget_exhausted,
            "gear": {
                "transitions": self.gear_transitions,
                "reverse_segment_count": self.reverse_segment_count,
                "reverse_length_m": round(self.reverse_length_m, 6),
                "gear_switch_cost_m": round(self.gear_switch_cost_m, 6),
                "motion_directions": list(self.motion_directions),
                "cusp_poses": [dict(item) for item in self.cusp_poses],
            },
            "termination": self.termination_metadata(),
            "generated": self.generated,
            "pruned_by_dedup": self.pruned_by_dedup,
            "closed_count": self.closed_count,
            "open_size": self.open_size,
            "open_peak": self.open_peak,
            "blocked_known": self.blocked_known,
            "blocked_unknown": self.blocked_unknown,
            "blocked_outside": self.blocked_outside,
            "blocked_records": [dict(item) for item in self.blocked_records],
            "goal_region": dict(self.goal_region),
            "closure_attempts": self.closure_attempts,
            "closure_successes": self.closure_successes,
            "closure_failures": [dict(item) for item in self.closure_failures],
            "nearest_distance_m": (
                None
                if self.nearest_distance_m is None
                else round(self.nearest_distance_m, 6)
            ),
            "nearest_heading_error_deg": (
                None
                if self.nearest_heading_error_deg is None
                else round(self.nearest_heading_error_deg, 6)
            ),
            "reason": self.reason,
            "validated_by_evaluator": self.validated_by_evaluator,
            "evaluation": self.evaluation,
            "notes": list(self.notes),
        }
        if include_primitives:
            record["primitives"] = [item.to_metadata() for item in self.primitives]
        return record


def _pose_metadata(pose: Pose2D) -> dict:
    return {
        "x_m": round(pose.x, 6),
        "y_m": round(pose.y, 6),
        "yaw_deg": round(math.degrees(_wrap(pose.yaw_rad)), 6),
    }


class _Node:
    __slots__ = (
        "pose",
        "g",
        "parent",
        "primitive",
        "depth",
        "key",
        "gear",
        "gear_transitions",
        "gear_segment_length",
    )

    def __init__(
        self,
        pose,
        g,
        parent,
        primitive,
        depth,
        key,
        *,
        gear=GEAR_FORWARD,
        gear_transitions=0,
        gear_segment_length=0.0,
    ):
        self.pose = pose
        self.g = g
        self.parent = parent
        self.primitive = primitive
        self.depth = depth
        self.key = key
        self.gear = gear
        self.gear_transitions = gear_transitions
        self.gear_segment_length = gear_segment_length


def _state_key(
    pose: Pose2D,
    config: ConnectorSearchConfig,
    gear: str = GEAR_FORWARD,
    gear_transitions: int = 0,
) -> tuple[int, int, int, str, int]:
    heading = math.degrees(_wrap(pose.yaw_rad)) / config.heading_resolution_deg
    return (
        int(round(pose.x / config.xy_resolution_m)),
        int(round(pose.y / config.xy_resolution_m)),
        int(round(heading)),
        gear,
        int(gear_transitions),
    )


def _heuristic(
    pose: Pose2D,
    goal: Pose2D,
    radius_m: float,
    *,
    allow_reverse: bool = False,
) -> float:
    if not allow_reverse:
        best = None
        for word in DUBINS_WORDS:
            candidate = dubins_candidate(pose, goal, radius_m, word)
            if candidate is None:
                continue
            length = candidate.path_length_m
            if best is None or length < best:
                best = length
        if best is not None:
            return best
    # Euclidean distance is admissible for bidirectional (reverse) motion; a
    # forward-only Dubins length is not an admissible bound once reverse is
    # allowed.
    return math.hypot(goal.x - pose.x, goal.y - pose.y)


def _gear_summary(primitives: Sequence[Primitive]) -> dict:
    transitions = 0
    reverse_count = 0
    reverse_length = 0.0
    directions: list[str] = []
    cusps: list[dict] = []
    previous: Optional[Primitive] = None
    for primitive in primitives:
        directions.append(primitive.gear)
        if primitive.gear == GEAR_REVERSE:
            reverse_count += 1
            reverse_length += primitive.length_m
        if previous is not None and primitive.gear != previous.gear:
            transitions += 1
            cusps.append(
                {
                    "station_kind": "GEAR_TRANSITION",
                    "from_gear": previous.gear,
                    "to_gear": primitive.gear,
                    "pose": primitive.start.to_metadata(),
                }
            )
        previous = primitive
    return {
        "gear_transitions": transitions,
        "reverse_segment_count": reverse_count,
        "reverse_length_m": reverse_length,
        "motion_directions": tuple(directions),
        "cusp_poses": tuple(cusps),
    }


def _primitive_for(
    start: Pose2D,
    kind: str,
    radius_factor: Optional[float],
    radius_m: float,
    length_m: float,
    *,
    gear: str = GEAR_FORWARD,
) -> Primitive:
    if kind == "S":
        return line_primitive(start, length_m, gear=gear)
    assert radius_factor is not None
    radius = radius_factor * radius_m
    steer_delta = length_m / radius
    if kind == "R":
        steer_delta = -steer_delta
    # Reverse steering has the opposite world heading change.
    delta = steer_delta if gear == GEAR_FORWARD else -steer_delta
    return arc_primitive(start, radius, delta, gear=gear)


class _BlockedMask:
    """O(1) axis-aligned box query over hard-blocked cells.

    It is a conservative fast path only: a pose is declared CLEAR without the
    exact cell test only when the footprint's bounding box contains no
    hard-blocked cell. Every other pose goes through the exact cell-square
    intersection used by the production evaluator.
    """

    def __init__(self, inputs, *, block_unknown: bool) -> None:
        cells = inputs.cells
        nx, ny = cells.nx, cells.ny
        self.nx = nx
        self.ny = ny
        self.origin_x = cells.origin_x
        self.origin_y = cells.origin_y
        self.step_m = cells.step_m
        prefix = [[0] * (nx + 1) for _ in range(ny + 1)]
        for iy in range(ny):
            running = 0
            row_previous = prefix[iy]
            row_current = prefix[iy + 1]
            for ix in range(nx):
                status = cells.status(ix, iy)
                border = ix == 0 or iy == 0 or ix == nx - 1 or iy == ny - 1
                blocked = status == "KNOWN_OBSTACLE" or border
                if block_unknown and status == "UNKNOWN":
                    blocked = True
                running += 1 if blocked else 0
                row_current[ix + 1] = row_previous[ix + 1] + running
        self.prefix = prefix

    def _blocked_in(self, ix0: int, ix1: int, iy0: int, iy1: int) -> int:
        ix0 = max(0, min(self.nx - 1, ix0))
        ix1 = max(0, min(self.nx - 1, ix1))
        iy0 = max(0, min(self.ny - 1, iy0))
        iy1 = max(0, min(self.ny - 1, iy1))
        if ix0 > ix1 or iy0 > iy1:
            return 0
        p = self.prefix
        return (
            p[iy1 + 1][ix1 + 1]
            - p[iy0][ix1 + 1]
            - p[iy1 + 1][ix0]
            + p[iy0][ix0]
        )

    def box_clear(self, x_min: float, x_max: float, y_min: float, y_max: float) -> bool:
        ix0 = int(math.floor((x_min - self.origin_x) / self.step_m)) - 1
        ix1 = int(math.ceil((x_max - self.origin_x) / self.step_m)) + 1
        iy0 = int(math.floor((y_min - self.origin_y) / self.step_m)) - 1
        iy1 = int(math.ceil((y_max - self.origin_y) / self.step_m)) + 1
        return self._blocked_in(ix0, ix1, iy0, iy1) == 0


def _first_blocking_cell(
    inputs,
    footprint,
    pose: Pose2D,
    mask: _BlockedMask,
    *,
    block_unknown: bool,
) -> Optional[tuple[str, tuple[int, int]]]:
    """First blocked cell under the search policy, or ``None`` when CLEAR.

    Semantics are identical to ``intersected_cells`` (same cell-square SAT and
    the same coverage check); the rectangle projections are hoisted out of the
    per-cell loop and the scan stops at the first blocked cell.
    """

    cells = inputs.cells
    corners = footprint.corners(pose.x, pose.y, pose.yaw_rad)
    x_min = min(point[0] for point in corners)
    x_max = max(point[0] for point in corners)
    y_min = min(point[1] for point in corners)
    y_max = max(point[1] for point in corners)
    coverage_x0, coverage_x1, coverage_y0, coverage_y1 = cells.coverage_bounds
    if (
        x_min < coverage_x0 - _EPS
        or x_max > coverage_x1 + _EPS
        or y_min < coverage_y0 - _EPS
        or y_max > coverage_y1 + _EPS
    ):
        return "OUTSIDE_GRID", (-1, -1)
    if mask.box_clear(x_min, x_max, y_min, y_max):
        return None
    ix0 = max(0, int(math.floor((x_min - cells.origin_x) / cells.step_m)) - 1)
    ix1 = min(cells.nx - 1, int(math.ceil((x_max - cells.origin_x) / cells.step_m)) + 1)
    iy0 = max(0, int(math.floor((y_min - cells.origin_y) / cells.step_m)) - 1)
    iy1 = min(cells.ny - 1, int(math.ceil((y_max - cells.origin_y) / cells.step_m)) + 1)
    half = 0.5 * cells.step_m
    axes = (
        (1.0, 0.0),
        (0.0, 1.0),
        (math.cos(pose.yaw_rad), math.sin(pose.yaw_rad)),
        (-math.sin(pose.yaw_rad), math.cos(pose.yaw_rad)),
    )
    rect_min = []
    rect_max = []
    for axis_x, axis_y in axes:
        projections = [
            point[0] * axis_x + point[1] * axis_y for point in corners
        ]
        rect_min.append(min(projections))
        rect_max.append(max(projections))
    unknown_cell: Optional[tuple[int, int]] = None
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            center_x = cells.origin_x + cells.step_m * ix
            center_y = cells.origin_y + cells.step_m * iy
            cell_corners = (
                (center_x - half, center_y - half),
                (center_x + half, center_y - half),
                (center_x + half, center_y + half),
                (center_x - half, center_y + half),
            )
            intersects = True
            for index, (axis_x, axis_y) in enumerate(axes):
                projections = [
                    point[0] * axis_x + point[1] * axis_y
                    for point in cell_corners
                ]
                cell_min = min(projections)
                cell_max = max(projections)
                if rect_max[index] < cell_min - _EPS or cell_max < rect_min[index] - _EPS:
                    intersects = False
                    break
            if not intersects:
                continue
            status = cells.status(ix, iy)
            if status == "KNOWN_OBSTACLE":
                return "KNOWN_OBSTACLE", (ix, iy)
            if status == "UNKNOWN" and block_unknown and unknown_cell is None:
                unknown_cell = (ix, iy)
    if unknown_cell is not None:
        return "UNKNOWN", unknown_cell
    return None


def _scan_primitive(
    scene: Any,
    primitive: Primitive,
    config: ConnectorSearchConfig,
    mask: _BlockedMask,
) -> Optional[dict]:
    """Full-footprint sweep of one primitive; returns the first violation.

    Every sampled pose is checked with the complete vehicle footprint. The
    exact production cell semantics are preserved (see ``_first_blocking_cell``)
    and the scan stops at the first blocked sample.
    """

    poses = sample_primitives([primitive], config.footprint_sample_step_m)
    for pose in poses[1:]:
        blocking = _first_blocking_cell(
            scene.inputs,
            scene.footprint,
            pose,
            mask,
            block_unknown=config.mode == MODE_FAIL_CLOSED,
        )
        if blocking is None:
            continue
        status, (ix, iy) = blocking
        return {
            "class": status,
            "x_m": round(pose.x, 6),
            "y_m": round(pose.y, 6),
            "yaw_deg": round(math.degrees(_wrap(pose.yaw_rad)), 6),
            "cells": [] if ix < 0 else [f"x{ix}_y{iy}"],
        }
    return None


def _path_to(node: _Node) -> list[Primitive]:
    primitives: list[Primitive] = []
    cursor = node
    while cursor.parent is not None:
        primitives.append(cursor.primitive)
        cursor = cursor.parent
    primitives.reverse()
    return primitives


def _best_dubins(
    start: Pose2D, goal: Pose2D, radius_m: float
) -> Optional[tuple[str, Any]]:
    best: Optional[tuple[str, Any]] = None
    for word in DUBINS_WORDS:
        candidate = dubins_candidate(start, goal, radius_m, word)
        if candidate is None:
            continue
        if best is None or candidate.path_length_m < best[1].path_length_m:
            best = (word, candidate)
    return best


def _closure_options(
    node_pose: Pose2D,
    goal: Pose2D,
    radius_m: float,
    *,
    allow_reverse: bool = False,
    primitive_length_m: float = 0.6,
):
    """Deterministic analytic closures from the continuous node pose.

    Forward closures are unchanged.  When reverse is allowed, a bounded
    reverse-then-forward cusp family is appended; the reverse leg is a real
    primitive and the cusp pose is preserved in the route.
    """

    options = []
    for turn_mode in ("short", "long"):
        candidate, error = solve_lal(node_pose, goal, radius_m, turn_mode=turn_mode)
        if candidate is None:
            options.append(
                {
                    "family": f"LAL_{turn_mode}",
                    "primitives": None,
                    "error": error,
                }
            )
        else:
            options.append(
                {
                    "family": f"LAL_{turn_mode}",
                    "primitives": candidate.primitives,
                    "error": None,
                }
            )
    for word in DUBINS_WORDS:
        candidate = dubins_candidate(node_pose, goal, radius_m, word)
        options.append(
            {
                "family": f"DUBINS_{word}",
                "primitives": None if candidate is None else candidate.primitives,
                "error": None if candidate is not None else "no_dubins_solution",
            }
        )
    if not allow_reverse:
        return options

    reverse_primitives: list[tuple[str, Primitive]] = []
    length = float(primitive_length_m)
    for index, factor in enumerate((1.0, 2.0)):
        reverse_primitives.append(
            (
                f"REVERSE_LINE_{index}",
                line_primitive(node_pose, length * factor, gear=GEAR_REVERSE),
            )
        )
    for index, sign in enumerate((1.0, -1.0)):
        delta = sign * length / radius_m
        reverse_primitives.append(
            (
                f"REVERSE_ARC_{index}",
                arc_primitive(node_pose, radius_m, delta, gear=GEAR_REVERSE),
            )
        )
    for reverse_name, reverse_primitive in reverse_primitives:
        best = _best_dubins(reverse_primitive.end, goal, radius_m)
        if best is None:
            options.append(
                {
                    "family": f"CUSP_{reverse_name}_DUBINS",
                    "primitives": None,
                    "error": "no_dubins_solution_after_reverse",
                }
            )
            continue
        word, dubins = best
        options.append(
            {
                "family": f"CUSP_{reverse_name}_DUBINS_{word}",
                "primitives": (reverse_primitive,) + tuple(dubins.primitives),
                "error": None,
            }
        )
    return options


def plan_kinodynamic_connector(
    scene: Any,
    endpoint: Any,
    config: Optional[ConnectorSearchConfig] = None,
    *,
    evaluate: Optional[Callable[[Sequence[Primitive]], dict]] = None,
) -> ConnectorSearchResult:
    """Bounded hybrid A* from ``scene`` start to ``endpoint``.

    ``scene`` must expose ``inputs`` (:class:`SearchInputs`), ``footprint``,
    ``wheelbase_m``, ``max_steer_rad`` and ``min_radius_m`` (the planner
    ``ApproachScene`` satisfies this duck-typed contract). ``evaluate`` is the
    unchanged ``evaluate_connector`` wrapper injected by the caller; a closure is
    only accepted when it reports ``accepted=True``.
    """

    config = config or ConnectorSearchConfig()
    start_record = scene.inputs.w6.start
    start = Pose2D(start_record.x, start_record.y, start_record.yaw_rad)
    goal = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    min_radius = float(scene.min_radius_m)
    length = config.primitive_length_m

    notes = [
        "bounded resolution search; same-key pruning is an approximation",
        "collision checks sample the full footprint at "
        f"{config.footprint_sample_step_m} m; this is not a continuous proof",
        (
            "bidirectional: forward and reverse primitives with explicit gear "
            "state, cusp cost and a bounded gear-transition count"
            if config.allow_reverse
            else "forward-only primitives"
        ),
    ]

    mask = _BlockedMask(
        scene.inputs, block_unknown=config.mode == MODE_FAIL_CLOSED
    )
    blocked_records: list[dict] = []
    counts = {"known": 0, "unknown": 0, "outside": 0}

    def note_block(record: dict) -> None:
        if len(blocked_records) < config.max_blocked_records:
            blocked_records.append(record)

    # --- goal region pre-check -------------------------------------------
    goal_cells = intersected_cells(scene.inputs, goal.x, goal.y, goal.yaw_rad)
    if goal_cells is None:
        goal_region = {"status": STATUS_GOAL_REGION_BLOCKED, "class": "OUTSIDE_GRID"}
        return ConnectorSearchResult(
            status=STATUS_GOAL_REGION_BLOCKED,
            mode=config.mode,
            start_pose=_pose_metadata(start),
            goal_pose=_pose_metadata(goal),
            primitives=(),
            path_length_m=None,
            expansions=0,
            generated=0,
            pruned_by_dedup=0,
            closed_count=0,
            open_size=0,
            open_peak=0,
            blocked_known=0,
            blocked_unknown=0,
            blocked_outside=0,
            blocked_records=(),
            goal_region=goal_region,
            closure_attempts=0,
            closure_successes=0,
            closure_failures=(),
            nearest_distance_m=None,
            nearest_heading_error_deg=None,
            reason="goal footprint is outside the measured grid",
            validated_by_evaluator=False,
            notes=tuple(notes),
            expansion_budget=config.max_expansions,
        )
    goal_known = [f"x{ix}_y{iy}" for ix, iy, status in goal_cells if status == "KNOWN_OBSTACLE"]
    goal_unknown = [f"x{ix}_y{iy}" for ix, iy, status in goal_cells if status == "UNKNOWN"]
    goal_blocked = bool(goal_known) or (
        bool(goal_unknown) and config.mode == MODE_FAIL_CLOSED
    )
    goal_region = {
        "status": STATUS_GOAL_REGION_BLOCKED if goal_blocked else "OK",
        "known_cells": goal_known,
        "unknown_cells": goal_unknown,
    }
    if goal_blocked:
        return ConnectorSearchResult(
            status=STATUS_GOAL_REGION_BLOCKED,
            mode=config.mode,
            start_pose=_pose_metadata(start),
            goal_pose=_pose_metadata(goal),
            primitives=(),
            path_length_m=None,
            expansions=0,
            generated=0,
            pruned_by_dedup=0,
            closed_count=0,
            open_size=0,
            open_peak=0,
            blocked_known=0,
            blocked_unknown=0,
            blocked_outside=0,
            blocked_records=(),
            goal_region=goal_region,
            closure_attempts=0,
            closure_successes=0,
            closure_failures=(),
            nearest_distance_m=None,
            nearest_heading_error_deg=None,
            reason="goal footprint is not measured clear under the search policy",
            validated_by_evaluator=False,
            notes=tuple(notes),
            expansion_budget=config.max_expansions,
        )

    counter = itertools.count()
    root = _Node(
        start,
        0.0,
        None,
        None,
        0,
        _state_key(start, config, GEAR_FORWARD, 0),
        gear=GEAR_FORWARD,
        gear_transitions=0,
        gear_segment_length=0.0,
    )
    open_heap: list[tuple[float, float, int, _Node]] = [
        (
            _heuristic(start, goal, min_radius, allow_reverse=config.allow_reverse),
            0.0,
            next(counter),
            root,
        )
    ]
    # Tie-break by larger g (deeper nodes first): deterministic and it cuts the
    # number of expansions without changing admissibility.
    closed: dict[tuple[int, int, int, str, int], _Node] = {root.key: root}
    expansions = 0
    generated = 0
    pruned = 0
    open_peak = 1
    nearest_distance = math.hypot(goal.x - start.x, goal.y - start.y)
    nearest_heading = abs(math.degrees(_wrap(goal.yaw_rad - start.yaw_rad)))
    closure_attempts = 0
    closure_nodes = 0
    closure_successes = 0
    closure_failures: list[dict] = []
    reached_goal_region = False
    closure_budget_exhausted = False

    def result(status: str, primitives=(), evaluation=None, reason="") -> ConnectorSearchResult:
        path_length = (
            sum(item.length_m for item in primitives) if primitives else None
        )
        gear = _gear_summary(primitives)
        return ConnectorSearchResult(
            status=status,
            mode=config.mode,
            start_pose=_pose_metadata(start),
            goal_pose=_pose_metadata(goal),
            primitives=tuple(primitives),
            path_length_m=path_length,
            expansions=expansions,
            generated=generated,
            pruned_by_dedup=pruned,
            closed_count=len(closed),
            open_size=len(open_heap),
            open_peak=open_peak,
            blocked_known=counts["known"],
            blocked_unknown=counts["unknown"],
            blocked_outside=counts["outside"],
            blocked_records=tuple(blocked_records),
            goal_region=goal_region,
            closure_attempts=closure_attempts,
            closure_successes=closure_successes,
            closure_failures=tuple(closure_failures),
            nearest_distance_m=nearest_distance,
            nearest_heading_error_deg=nearest_heading,
            reason=reason,
            validated_by_evaluator=bool(evaluation is not None),
            evaluation=evaluation,
            notes=tuple(notes),
            expansion_budget=config.max_expansions,
            gear_transitions=gear["gear_transitions"],
            reverse_segment_count=gear["reverse_segment_count"],
            reverse_length_m=gear["reverse_length_m"],
            gear_switch_cost_m=(
                gear["gear_transitions"] * config.gear_transition_cost_m
            ),
            motion_directions=gear["motion_directions"],
            cusp_poses=gear["cusp_poses"],
            closure_budget_exhausted=closure_budget_exhausted,
        )

    def attempt_closure(node):
        """Try every bounded closure from one goal-region node.

        Returns a PATH_FOUND result or ``None``.  The counters are shared with
        the search so the termination telemetry still reports every attempt.
        """

        nonlocal closure_attempts, closure_successes, closure_nodes
        closure_nodes += 1
        prefix = _path_to(node)
        for option in _closure_options(
            node.pose,
            goal,
            min_radius,
            allow_reverse=config.allow_reverse,
            primitive_length_m=length,
        ):
            closure_attempts += 1
            if option["primitives"] is None:
                closure_failures.append(
                    {
                        "family": option["family"],
                        "reason": option["error"],
                        "node_pose": _pose_metadata(node.pose),
                    }
                )
                continue
            closure_primitives = tuple(option["primitives"])
            closure_switch = bool(
                prefix and prefix[-1].gear != closure_primitives[0].gear
            )
            if closure_switch:
                if node.gear_transitions >= config.max_gear_transitions:
                    closure_failures.append(
                        {
                            "family": option["family"],
                            "reason": "gear_transition_budget_exhausted",
                            "node_pose": _pose_metadata(node.pose),
                        }
                    )
                    continue
                if (
                    node.parent is not None
                    and node.gear_segment_length < config.min_gear_segment_m
                ):
                    closure_failures.append(
                        {
                            "family": option["family"],
                            "reason": "gear_segment_too_short_for_cusp",
                            "node_pose": _pose_metadata(node.pose),
                        }
                    )
                    continue
            violation = None
            for primitive in closure_primitives:
                violation = _scan_primitive(scene, primitive, config, mask)
                if violation is not None:
                    break
            if violation is not None:
                closure_failures.append(
                    {
                        "family": option["family"],
                        "reason": f"closure_footprint_blocked:{violation['class']}",
                        "node_pose": _pose_metadata(node.pose),
                        "violation": violation,
                    }
                )
                continue
            merged = tuple(prefix) + closure_primitives
            if not merged:
                continue
            if evaluate is not None:
                evaluation = evaluate(merged)
                if not evaluation.get("accepted"):
                    closure_failures.append(
                        {
                            "family": option["family"],
                            "reason": "evaluator_rejected",
                            "node_pose": _pose_metadata(node.pose),
                            "evaluation": evaluation,
                        }
                    )
                    continue
            else:
                evaluation = None
            closure_successes += 1
            return result(
                STATUS_PATH_FOUND,
                primitives=merged,
                evaluation=evaluation,
                reason=f"exact closure via {option['family']}",
            )
        return None

    while open_heap:
        if expansions >= config.max_expansions:
            return result(
                STATUS_SEARCH_LIMIT,
                reason=(
                    f"expansion budget {config.max_expansions} exhausted with "
                    f"{len(open_heap)} open nodes"
                ),
            )
        f, _h, _tie, node = heapq.heappop(open_heap)
        if closed.get(node.key) is not node:
            continue
        expansions += 1
        distance = math.hypot(goal.x - node.pose.x, goal.y - node.pose.y)
        heading_error = abs(math.degrees(_wrap(goal.yaw_rad - node.pose.yaw_rad)))
        if distance < nearest_distance:
            nearest_distance = distance
            nearest_heading = heading_error
        elif abs(distance - nearest_distance) < 1e-9:
            nearest_heading = min(nearest_heading, heading_error)

        if (
            distance <= config.goal_trigger_distance_m
            and heading_error <= config.goal_trigger_heading_deg
        ):
            reached_goal_region = True
            if closure_nodes >= config.max_closure_nodes:
                if not config.continue_after_closure_budget:
                    return result(
                        STATUS_EXACT_CLOSURE_BLOCKED,
                        reason=(
                            "goal neighbourhood reached but the closure node "
                            f"budget {config.max_closure_nodes} was exhausted "
                            "with no exact closure accepted"
                        ),
                    )
                closure_budget_exhausted = True
            else:
                found = attempt_closure(node)
                if found is not None:
                    return found

        gears = (
            (GEAR_FORWARD, GEAR_REVERSE)
            if config.allow_reverse
            else (GEAR_FORWARD,)
        )
        for gear in gears:
            for kind, radius_factor in _KINDS:
                primitive = _primitive_for(
                    node.pose,
                    kind,
                    radius_factor,
                    min_radius,
                    length,
                    gear=gear,
                )
                violation = _scan_primitive(
                    scene, primitive, config, mask
                )
                generated += 1
                if violation is not None:
                    counts_key = {
                        "KNOWN_OBSTACLE": "known",
                        "UNKNOWN": "unknown",
                        "OUTSIDE_GRID": "outside",
                    }[violation["class"]]
                    counts[counts_key] += 1
                    note_block(
                        {
                            "expansion": expansions,
                            "kind": (
                                f"{gear}:{kind}"
                                f"{'' if radius_factor is None else radius_factor}"
                            ),
                            "from": _pose_metadata(node.pose),
                            "violation": violation,
                        }
                    )
                    continue
                switch = gear != node.gear
                new_transitions = node.gear_transitions
                new_segment_length = node.gear_segment_length + primitive.length_m
                switch_cost = 0.0
                if switch:
                    if node.gear_transitions >= config.max_gear_transitions:
                        continue
                    if (
                        node.parent is not None
                        and node.gear_segment_length < config.min_gear_segment_m
                    ):
                        continue
                    new_transitions += 1
                    new_segment_length = primitive.length_m
                    switch_cost = config.gear_transition_cost_m
                successor = primitive.end
                key = _state_key(successor, config, gear, new_transitions)
                if key in closed:
                    pruned += 1
                    continue
                length_cost = primitive.length_m * (
                    config.reverse_cost_factor if gear == GEAR_REVERSE else 1.0
                )
                g = node.g + length_cost + switch_cost
                depth = node.depth + 1
                child = _Node(
                    successor,
                    g,
                    node,
                    primitive,
                    depth,
                    key,
                    gear=gear,
                    gear_transitions=new_transitions,
                    gear_segment_length=new_segment_length,
                )
                closed[key] = child
                h = _heuristic(
                    successor,
                    goal,
                    min_radius,
                    allow_reverse=config.allow_reverse,
                )
                heapq.heappush(
                    open_heap,
                    (g + h, -g, next(counter), child),
                )
                open_peak = max(open_peak, len(open_heap))

    if reached_goal_region and closure_failures:
        return result(
            STATUS_EXACT_CLOSURE_BLOCKED,
            reason=(
                "goal neighbourhood reached but no exact closure was accepted"
            ),
        )
    return result(
        STATUS_NO_PATH,
        reason="open set exhausted inside the searched lattice",
    )
