"""Per-target Approach staging endpoint for the nine-stage parking driver.

Only bay03 has a measured staging envelope (``bay03_alignment_target`` plus
the Entry-feasibility planner). A second target must declare its own staging
pose instead of reusing bay03 geometry.

For bay11 the natural aisle staging poses are southbound poses whose footprint
front just clears the painted north edge of the bay. CAP-12-03-05-03A fixed a
single pose on the w7->w8 aisle centreline; that pose sits east of the
bay11_turn approach node and is outside the production approach area radius.
FIX-01 searches a deterministic grid of lateral offsets across the same aisle
instead of locking the pose to the centreline. Every candidate is validated
with the production footprint, the production bay polygons and the production
terminal planner; the caller still receives a fail-closed refusal when no
candidate satisfies every existing hard constraint.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

from vln.carla.approach_endpoint_execution import (
    APPROACH_TERMINAL_CONNECTOR_MIN_RADIUS_M,
    APPROACH_TERMINAL_MAX_CONNECTOR_DEVIATION_M,
    APPROACH_TERMINAL_MAX_JOIN_LATERAL_M,
    ApproachExecutionTarget,
    ApproachTerminalError,
    plan_approach_terminal,
)
from vln.carla.parking_geometry import (
    footprint_clearance,
    footprint_polygon_clearance,
    point_in_polygon,
)
from vln.carla.parking_verdict import (
    BAY11_POLYGON,
    BAY03_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.route_control import MAX_STEER_EFF
from vln.carla.underground_carpark_parking import (
    BAY11_TURN_NODE_ID,
    BAY11_TURN_XY,
    UNDERGROUND_CARPARK_NODES,
)

__all__ = [
    "BAY11_STAGING_SLOT",
    "STAGING_AREA_RADIUS_LIMIT_M",
    "STAGING_LATERAL_OFFSETS_M",
    "STAGING_STANDOFFS_M",
    "STAGING_SELECTION_POLICY",
    "StagingEndpoint",
    "StagingEndpointError",
    "plan_staging_endpoint",
]

BAY11_STAGING_SLOT = "bay11_slot"

#: Mirrors the upper bound of the existing navigate
#: ``--approach-terminal-area-radius-m`` argument.
STAGING_AREA_RADIUS_LIMIT_M = 5.0

#: Lateral sampling across the w7->w8 aisle. The offset is added to the aisle
#: line in world +x at the candidate's y; +x is the east side of the aisle and
#: -x is the bay side. 0.25 m spacing is a quarter of the vehicle half-width,
#: which keeps the grid dense enough to find the feasible band without
#: generating meaningless near-duplicate poses.
STAGING_LATERAL_OFFSETS_M = (
    -1.5,
    -1.25,
    -1.0,
    -0.75,
    -0.5,
    -0.25,
    0.0,
    0.25,
    0.5,
)

#: Longitudinal standoff from the painted bay11 north edge at a due-south
#: heading. 0.02 m is the historical minimum; the grid then steps north in
#: 0.2 m increments so the search also covers deeper standoffs.
STAGING_STANDOFFS_M = (0.02, 0.22, 0.42)

#: Hard constraint retained from the production terminal planner/vehicle
#: limits. The connector planner's 3.0 m fallback radius is deliberately not
#: used as an acceptance value here: a staging pose that only fits with the
#: fallback is rejected rather than selected.
STAGING_MIN_CURVATURE_RADIUS_M = APPROACH_TERMINAL_CONNECTOR_MIN_RADIUS_M

#: Hard corridor bound on the optional start connector, mirrored from the
#: production terminal planner.
STAGING_MAX_ROUTE_DEVIATION_M = APPROACH_TERMINAL_MAX_CONNECTOR_DEVIATION_M

#: Mirrors ``plan_approach_terminal(required_clearance_m=0.2)``.
STAGING_REQUIRED_CLEARANCE_M = 0.2

#: Lexicographic order for candidates that already satisfy every hard
#: constraint. No numeric weights are added; each key has a direct physical
#: meaning and is taken from the production terminal planner.
STAGING_SELECTION_POLICY = (
    "larger footprint clearance to the bay11 polygon (must survive the 0.10 m "
    "terminal position tolerance)",
    "smaller maximum required steering (larger margin below the 45 deg limit)",
    "larger minimum curvature radius",
    "larger minimum terminal-path obstacle clearance",
    "smaller join lateral error",
    "smaller distance to the approach node",
    "candidate_id lexical order",
)


class StagingEndpointError(RuntimeError):
    """A target staging pose does not satisfy the production constraints."""

    def __init__(self, evidence: dict) -> None:
        self.evidence = dict(evidence)
        super().__init__(self.evidence.get("reason", "staging endpoint refused"))


@dataclass(frozen=True)
class StagingEndpoint:
    bay_id: str
    slot_node_id: str
    approach_node_id: str
    x: float
    y: float
    yaw_rad: float
    area_radius_m: float
    standoff_m: float
    source: str
    footprint_margin_m: float
    approach_node_distance_m: float
    candidate_id: str = ""
    lateral_m: float = 0.0
    evidence: dict = field(default_factory=dict)

    def endpoint_metadata(self) -> dict:
        return {
            "endpoint_id": f"{self.bay_id}_staging",
            "candidate_id": self.candidate_id,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw_rad": round(self.yaw_rad, 6),
            "yaw_deg": round(math.degrees(self.yaw_rad), 4),
            "standoff_m": round(self.standoff_m, 4),
            "lateral_m": round(self.lateral_m, 4),
            "source": self.source,
        }

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.cap12_03_05_03a.staging_endpoint.v1",
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "endpoint": self.endpoint_metadata(),
            "area_radius_m": round(self.area_radius_m, 4),
            "approach_node_distance_m": round(self.approach_node_distance_m, 4),
            "footprint": PARKING_FOOTPRINT.to_metadata(),
            "footprint_margin_m": round(self.footprint_margin_m, 4),
            "selection": dict(self.evidence),
        }


def _segment_intersects(
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
    d: tuple[float, float],
) -> bool:
    def cross(o, p, q):
        return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])

    return (
        cross(c, d, a) * cross(c, d, b) < 0.0
        and cross(a, b, c) * cross(a, b, d) < 0.0
    )


def _footprint_overlaps(
    corners: Sequence[tuple[float, float]],
    polygon: Sequence[Sequence[float]],
) -> bool:
    if any(point_in_polygon(px, py, polygon) for px, py in corners):
        return True
    if any(point_in_polygon(px, py, corners) for px, py in polygon):
        return True
    for index in range(len(corners)):
        a, b = corners[index], corners[(index + 1) % len(corners)]
        for other in range(len(polygon)):
            c, d = polygon[other], polygon[(other + 1) % len(polygon)]
            if _segment_intersects(a, b, c, d):
                return True
    return False


def _aisle_pose_at(y: float) -> tuple[float, float]:
    """Point on the verified w7->w8 aisle line at the requested y."""

    w7 = UNDERGROUND_CARPARK_NODES["w7"]
    w8 = UNDERGROUND_CARPARK_NODES["w8"]
    if abs(w8.y - w7.y) <= 1e-9:
        raise ValueError("w7->w8 aisle is horizontal; cannot interpolate y")
    t = (y - w7.y) / (w8.y - w7.y)
    return (w7.x + (w8.x - w7.x) * t, y)


def _bay11_candidates() -> tuple[dict, ...]:
    """Deterministic lateral-offset grid across the w7->w8 aisle.

    Every candidate keeps the declared due-south staging heading. Using the
    aisle bearing (-82.6 deg) would rotate the 5 m body toward the bay and
    require an even larger standoff.
    """

    north_edge = max(point[1] for point in BAY11_POLYGON)
    yaw = -math.pi / 2.0
    candidates: list[dict] = []
    for standoff in STAGING_STANDOFFS_M:
        y = north_edge + PARKING_FOOTPRINT.half_length + standoff
        aisle_x, _ = _aisle_pose_at(y)
        for offset in STAGING_LATERAL_OFFSETS_M:
            candidates.append(
                {
                    "candidate_id": (
                        f"bay11_staging_s{standoff:.2f}_dx{offset:+.2f}"
                    ),
                    "x": aisle_x + offset,
                    "y": y,
                    "yaw_rad": yaw,
                    "yaw_deg": math.degrees(yaw),
                    "standoff_m": standoff,
                    "lateral_offset_m": offset,
                }
            )
    return tuple(candidates)


def _curvature_radius_m(turn: dict) -> float:
    """Map the production turn audit to an acceptance radius.

    ``turn_metrics`` reports ``None`` only for a collinear path (infinite
    radius, zero curvature). Any other missing/non-finite radius is a broken
    audit, not a straight path.
    """

    radius = turn.get("min_radius_m")
    if radius is None:
        max_turn = turn.get("max_turn_deg")
        if (
            turn.get("kinematically_feasible") is not True
            or type(max_turn) not in (int, float)
            or not math.isfinite(float(max_turn))
            or abs(float(max_turn)) > 1e-9
        ):
            return 0.0
        return math.inf
    if type(radius) not in (int, float) or not math.isfinite(float(radius)):
        return 0.0
    return float(radius)


def _candidate_geometry(
    candidate: dict,
    *,
    area_radius_limit_m: float,
    obstacle_points: Sequence[Sequence[float]],
) -> dict:
    """Full-pose geometry checks shared by every candidate."""

    x, y, yaw = candidate["x"], candidate["y"], candidate["yaw_rad"]
    corners = PARKING_FOOTPRINT.corners(x, y, yaw)
    bay11_check = footprint_polygon_clearance(
        x, y, yaw, PARKING_FOOTPRINT, BAY11_POLYGON
    )
    bay03_check = footprint_polygon_clearance(
        x, y, yaw, PARKING_FOOTPRINT, BAY03_POLYGON
    )
    obstacle_check = footprint_clearance(
        x, y, yaw, PARKING_FOOTPRINT, obstacle_points
    )
    distance = math.hypot(x - BAY11_TURN_XY[0], y - BAY11_TURN_XY[1])
    bay11_overlap = _footprint_overlaps(corners, BAY11_POLYGON)
    bay03_overlap = _footprint_overlaps(corners, BAY03_POLYGON)
    bay11_clearance = float(bay11_check["min_clearance_m"])
    bay03_clearance = float(bay03_check["min_clearance_m"])
    obstacle_clearance = obstacle_check["min_clearance_m"]

    reasons: list[str] = []
    if bay11_overlap:
        reasons.append("footprint_overlaps_bay11")
    if bay03_overlap:
        reasons.append("footprint_overlaps_bay03")
    if bay11_clearance <= 0.0:
        reasons.append(
            f"footprint_not_outside_bay11:{round(bay11_clearance, 4)}"
        )
    if bay03_clearance <= 0.0:
        reasons.append(
            f"footprint_not_outside_bay03:{round(bay03_clearance, 4)}"
        )
    if (
        obstacle_clearance is not None
        and float(obstacle_clearance) < STAGING_REQUIRED_CLEARANCE_M
    ):
        reasons.append(
            "footprint_obstacle_clearance_below_limit:"
            f"{obstacle_clearance}<{STAGING_REQUIRED_CLEARANCE_M}"
        )
    if distance > float(area_radius_limit_m) + 1e-9:
        reasons.append(
            "area_radius_exceeds_limit:"
            f"{round(distance, 4)}>{round(float(area_radius_limit_m), 4)}"
        )
    return {
        "geometry": {
            "bay11_overlap": bay11_overlap,
            "bay03_overlap": bay03_overlap,
            "bay11_polygon_clearance_m": round(bay11_clearance, 4),
            "bay03_polygon_clearance_m": round(bay03_clearance, 4),
            "footprint_obstacle_clearance_m": obstacle_clearance,
            "approach_node_distance_m": round(distance, 4),
        },
        "reasons": reasons,
    }


def _terminal_evaluation(
    candidate: dict,
    *,
    route_points: Sequence[Sequence[float]],
    start_pose: Sequence[float],
    obstacle_points: Sequence[Sequence[float]],
    area_radius_limit_m: float,
    lead_in_m: float,
    max_join_lateral_m: float,
) -> dict:
    """Run the production terminal planner for one geometry-valid candidate."""

    target = ApproachExecutionTarget(
        endpoint_id=candidate["candidate_id"],
        x=candidate["x"],
        y=candidate["y"],
        yaw_rad=candidate["yaw_rad"],
        source="bay11_aisle_staging_endpoint",
        approach_node_id=BAY11_TURN_NODE_ID,
        approach_node_xy=BAY11_TURN_XY,
    )
    try:
        plan = plan_approach_terminal(
            route_points,
            approach_node_xy=BAY11_TURN_XY,
            approach_node_id=BAY11_TURN_NODE_ID,
            target=target,
            start_pose=start_pose,
            footprint=PARKING_FOOTPRINT,
            obstacle_points=obstacle_points,
            approach_area_radius_m=float(area_radius_limit_m),
            max_join_lateral_m=float(max_join_lateral_m),
            lead_in_m=float(lead_in_m),
            required_clearance_m=STAGING_REQUIRED_CLEARANCE_M,
            connector_min_radius_m=STAGING_MIN_CURVATURE_RADIUS_M,
            max_connector_deviation_m=STAGING_MAX_ROUTE_DEVIATION_M,
        )
    except ApproachTerminalError as error:
        return {
            "evaluated": True,
            "ok": False,
            "error_code": error.code,
            "error": str(error),
            "reasons": [f"terminal_plan:{error}"],
        }

    turn = plan.terminal_path_feasibility.get("turn") or {}
    clearance = plan.terminal_path_feasibility.get("clearance") or {}
    radius = _curvature_radius_m(turn)
    max_steer = turn.get("max_required_steer_deg")
    steer_limit = turn.get("max_steer_deg")
    path_clearance = clearance.get("min_clearance_m")
    deviation = plan.start_connector_deviation_m
    if deviation is None:
        deviation = 0.0

    reasons: list[str] = []
    if (
        max_steer is not None
        and steer_limit is not None
        and float(max_steer) > float(steer_limit) + 1e-9
    ):
        reasons.append(
            "required_steer_exceeds_limit:"
            f"{max_steer}>{steer_limit}"
        )
    if radius + 1e-9 < STAGING_MIN_CURVATURE_RADIUS_M:
        reasons.append(
            "min_curvature_radius_below_limit:"
            f"{round(radius, 4)}<{STAGING_MIN_CURVATURE_RADIUS_M}"
        )
    if plan.join_lateral_m > float(max_join_lateral_m) + 1e-9:
        reasons.append(
            "join_lateral_exceeds_limit:"
            f"{round(plan.join_lateral_m, 4)}>{round(float(max_join_lateral_m), 4)}"
        )
    if float(deviation) > STAGING_MAX_ROUTE_DEVIATION_M + 1e-9:
        reasons.append(
            "route_deviation_exceeds_limit:"
            f"{round(float(deviation), 4)}>{STAGING_MAX_ROUTE_DEVIATION_M}"
        )
    if (
        path_clearance is not None
        and float(path_clearance) < STAGING_REQUIRED_CLEARANCE_M
    ):
        reasons.append(
            "terminal_path_clearance_below_limit:"
            f"{path_clearance}<{STAGING_REQUIRED_CLEARANCE_M}"
        )
    return {
        "evaluated": True,
        "ok": not reasons,
        "error_code": None,
        "error": None,
        "join_lateral_m": round(plan.join_lateral_m, 4),
        "lead_in_m": round(plan.lead_in_m, 4),
        "start_connector_used": plan.start_connector_used,
        "route_deviation_m": round(float(deviation), 4),
        "max_required_steer_deg": max_steer,
        "steer_limit_deg": steer_limit,
        "min_curvature_radius_m": (
            None if math.isinf(radius) else round(radius, 4)
        ),
        "terminal_path_clearance_m": path_clearance,
        "required_clearance_m": STAGING_REQUIRED_CLEARANCE_M,
        "reasons": reasons,
    }


def _evaluate_candidate(candidate: dict, **kwargs) -> dict:
    geometry = _candidate_geometry(
        candidate,
        area_radius_limit_m=kwargs["area_radius_limit_m"],
        obstacle_points=kwargs["obstacle_points"],
    )
    reasons = list(geometry["reasons"])
    if reasons:
        terminal = {"evaluated": False, "ok": False, "reasons": []}
    else:
        terminal = _terminal_evaluation(candidate, **kwargs)
        reasons.extend(terminal["reasons"])
    return {
        "candidate_id": candidate["candidate_id"],
        "x": round(candidate["x"], 4),
        "y": round(candidate["y"], 4),
        "yaw_rad": candidate["yaw_rad"],
        "yaw_deg": round(candidate["yaw_deg"], 4),
        "lateral_offset_m": candidate["lateral_offset_m"],
        "standoff_m": candidate["standoff_m"],
        "geometry": geometry["geometry"],
        "terminal_plan": terminal,
        "feasible": not reasons,
        "rejection_reasons": reasons,
    }


def _rank_key(evaluation: dict) -> tuple:
    terminal = evaluation["terminal_plan"]
    geometry = evaluation["geometry"]
    steer = terminal.get("max_required_steer_deg")
    radius = terminal.get("min_curvature_radius_m")
    path_clearance = terminal.get("terminal_path_clearance_m")
    return (
        -float(geometry["bay11_polygon_clearance_m"]),
        math.inf if steer is None else float(steer),
        -math.inf if radius is None else -float(radius),
        -math.inf if path_clearance is None else -float(path_clearance),
        float(terminal.get("join_lateral_m") or 0.0),
        float(geometry["approach_node_distance_m"]),
        evaluation["candidate_id"],
    )


def _selection_evidence(
    *,
    slot_node_id: str,
    area_radius_limit_m: float,
    max_join_lateral_m: float,
    evaluations: Sequence[dict],
    selected: Optional[dict],
) -> dict:
    feasible_count = sum(1 for item in evaluations if item["feasible"])
    return {
        "schema": "vln.cap12_03_05_03a.staging_endpoint.v1",
        "slot_node_id": slot_node_id,
        "approach_node_id": "bay11_turn",
        "area_radius_limit_m": round(float(area_radius_limit_m), 4),
        "selection_policy": list(STAGING_SELECTION_POLICY),
        "constraints": {
            "max_steer_deg": round(math.degrees(MAX_STEER_EFF), 4),
            "min_curvature_radius_m": STAGING_MIN_CURVATURE_RADIUS_M,
            "max_join_lateral_m": round(float(max_join_lateral_m), 4),
            "max_route_deviation_m": STAGING_MAX_ROUTE_DEVIATION_M,
            "min_obstacle_clearance_m": STAGING_REQUIRED_CLEARANCE_M,
            "must_be_outside_bay_polygons": ["bay11", "bay03"],
        },
        "candidate_count": len(evaluations),
        "feasible_count": feasible_count,
        "selected": selected,
        "evaluations": list(evaluations),
        "footprint": PARKING_FOOTPRINT.to_metadata(),
    }


def plan_staging_endpoint(
    *,
    slot_node_id: str,
    area_radius_limit_m: float = STAGING_AREA_RADIUS_LIMIT_M,
    route_points: Optional[Sequence[Sequence[float]]] = None,
    start_pose: Optional[Sequence[float]] = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    lead_in_m: float = 1.5,
    max_join_lateral_m: float = APPROACH_TERMINAL_MAX_JOIN_LATERAL_M,
) -> Optional[StagingEndpoint]:
    """Return the selected staging endpoint, or refuse with full evidence.

    bay03 returns ``None`` because it uses the existing measured alignment
    envelope. bay11 has no measured envelope: every lateral-offset candidate
    is validated against the production constraints here, and the caller must
    refuse before any motion when none is feasible.
    """

    if slot_node_id != BAY11_STAGING_SLOT:
        return None
    if not (0.0 < float(area_radius_limit_m) <= STAGING_AREA_RADIUS_LIMIT_M):
        raise ValueError(
            "area_radius_limit_m must be in (0, "
            f"{STAGING_AREA_RADIUS_LIMIT_M}]"
        )
    if route_points is None or start_pose is None:
        raise ValueError(
            "route_points and start_pose are required to validate the bay11 "
            "staging candidates with the production terminal planner"
        )
    evaluations = tuple(
        _evaluate_candidate(
            candidate,
            route_points=route_points,
            start_pose=start_pose,
            obstacle_points=obstacle_points,
            area_radius_limit_m=float(area_radius_limit_m),
            lead_in_m=float(lead_in_m),
            max_join_lateral_m=float(max_join_lateral_m),
        )
        for candidate in _bay11_candidates()
    )
    feasible = [item for item in evaluations if item["feasible"]]
    if not feasible:
        detail = "; ".join(
            f"{item['candidate_id']}: {', '.join(item['rejection_reasons'])}"
            for item in evaluations
        )
        evidence = _selection_evidence(
            slot_node_id=slot_node_id,
            area_radius_limit_m=float(area_radius_limit_m),
            max_join_lateral_m=float(max_join_lateral_m),
            evaluations=evaluations,
            selected=None,
        )
        evidence["reasons"] = [
            item["rejection_reasons"] for item in evaluations
        ]
        evidence["reason"] = (
            "bay11 staging endpoint is not feasible under the existing "
            f"constraints: {detail}"
        )
        raise StagingEndpointError(evidence)

    selected = min(feasible, key=_rank_key)
    evidence = _selection_evidence(
        slot_node_id=slot_node_id,
        area_radius_limit_m=float(area_radius_limit_m),
        max_join_lateral_m=float(max_join_lateral_m),
        evaluations=evaluations,
        selected=selected,
    )
    evidence["reason"] = (
        f"selected {selected['candidate_id']}: "
        f"required steer {selected['terminal_plan']['max_required_steer_deg']} "
        "deg, minimum radius "
        f"{selected['terminal_plan']['min_curvature_radius_m']} m, "
        f"join lateral {selected['terminal_plan']['join_lateral_m']} m, "
        f"approach-node distance "
        f"{selected['geometry']['approach_node_distance_m']} m"
    )
    standoff = selected["standoff_m"]
    return StagingEndpoint(
        bay_id="bay11",
        slot_node_id=slot_node_id,
        approach_node_id="bay11_turn",
        x=selected["x"],
        y=selected["y"],
        yaw_rad=selected["yaw_rad"],
        area_radius_m=float(area_radius_limit_m),
        standoff_m=standoff,
        source="bay11_aisle_staging_endpoint",
        footprint_margin_m=float(selected["geometry"]["bay11_polygon_clearance_m"]),
        approach_node_distance_m=float(
            selected["geometry"]["approach_node_distance_m"]
        ),
        candidate_id=selected["candidate_id"],
        lateral_m=selected["lateral_offset_m"],
        evidence=evidence,
    )
