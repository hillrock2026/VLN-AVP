"""CAP-16-02-03-01: scene-derived reachable Entry maneuver generation.

The CAP-16-02-02-02 audit showed that every candidate the Entry planner could
build for the real bay-03 scene ended on the one validated 3.56 m arc (or a
cubic connector onto it).  The selected route needed 41.85 deg of wheel angle
(0.930 command), beyond the production clamp, so *no* candidate could ever be
executed even though a clean larger-radius geometry exists in the same scene.

This module widens the *geometry* the planner can propose, not the safety
envelope.  Every maneuver is a pure function of measured inputs:

* the measured Ego pose (position + heading + motion state),
* the measured target pose and heading (the bay axis),
* the measured bay polygon (usable depth / lateral room),
* the measured obstacle points (forward free depth),
* the vehicle footprint and kinematic limits (``wheelbase``, ``max_steer``),
* the production command clamp (``command_limit``).

Families (all forward-only; the production Entry driver is forward-only):

``ARC_ADAPTIVE``
    The single circular arc that starts tangent at the Ego pose and ends
    tangent to the bay axis, followed by the final straight.  Its radius is
    *solved* from the measured start/target geometry, plus the same geometric
    radius ladder evaluated through forward Dubins arc-line-arc words.  A larger
    radius is the direct lever on peak steering demand.
``MULTI_ARC``
    Three-arc Dubins words (``RLR`` / ``LRL``): genuine S-curves that spread the
    heading change over several arcs instead of one tight arc.
``LEAD_IN_EXTENDED``
    A forward lead along the measured heading (length bounded by the measured
    forward free depth) followed by a tangent arc to the target.  This lets the
    turn begin later instead of at the stopped pose.
``APPROACH_POSE``
    An intermediate approach pose on the bay axis (distance behind the target
    bounded by the measured bay extent, lateral offset bounded by the usable
    width).  The approach leg and the final leg are both Dubins paths with the
    bay-axis heading at the junction, so the *connected* route - not the two
    legs separately - is what the production audit evaluates.

Radii come from the vehicle/controller and the scene, never from a bay id:
``r_min = wheelbase / tan(max_steer)`` is the kinematic floor,
``r_command = wheelbase / tan(max_steer * command_limit)`` is the smallest
radius the frozen command law can express, the solved radius comes from the
measured poses, and the search cap comes from the measured forward free depth.
Every generated polyline still goes through
:func:`vln.carla.entry_route.route_geometry_audit` and the layered
:func:`vln.carla.entry_reachability.evaluate_entry_reachability`; nothing here
widens a limit or authorises motion.

The module is pure: it imports no CARLA, Kernel or motion code, and it returns
plain geometry records.  Candidate selection is a planning result, never an
execution permission.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence

from vln.carla.north_w6_alternative_connector import (
    DUBINS_WORDS,
    dubins_candidate,
)
from vln.carla.north_w6_connector_search import (
    Pose2D,
    Primitive,
    arc_primitive,
    line_primitive,
    sample_primitives,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import wrap_angle

__all__ = [
    "FAMILY_ARC_ADAPTIVE",
    "FAMILY_ARC_LINE_ARC",
    "FAMILY_MULTI_ARC",
    "FAMILY_LEAD_IN_EXTENDED",
    "FAMILY_APPROACH_POSE",
    "SCENE_MANEUVER_FAMILIES",
    "ARC_LINE_ARC_WORDS",
    "MULTI_ARC_WORDS",
    "SceneManeuver",
    "continuity_metrics",
    "forward_free_depth",
    "generate_scene_maneuvers",
    "kinematic_min_radius",
    "command_feasible_radius",
    "radius_ladder",
    "solve_tangent_arc",
    "sample_primitives_points",
]

FAMILY_ARC_ADAPTIVE = "ARC_ADAPTIVE"
FAMILY_ARC_LINE_ARC = "ARC_LINE_ARC"
FAMILY_MULTI_ARC = "MULTI_ARC"
FAMILY_LEAD_IN_EXTENDED = "LEAD_IN_EXTENDED"
FAMILY_APPROACH_POSE = "APPROACH_POSE"

SCENE_MANEUVER_FAMILIES = (
    FAMILY_ARC_ADAPTIVE,
    FAMILY_ARC_LINE_ARC,
    FAMILY_MULTI_ARC,
    FAMILY_LEAD_IN_EXTENDED,
    FAMILY_APPROACH_POSE,
)

ARC_LINE_ARC_WORDS = ("RSR", "RSL", "LSR", "LSL")
MULTI_ARC_WORDS = ("RLR", "LRL")

#: Polyline sampling for generated maneuvers.  Arcs are sampled densely so the
#: production curvature sweep cannot miss a joint; straights need only enough
#: points to carry the tangent.
ARC_SAMPLE_STEP_M = 0.05
LINE_SAMPLE_STEP_M = 0.20
_POINT_TOL_M = 1e-6
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _pose3(value: Sequence[float], name: str) -> tuple[float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must be an (x, y, yaw_rad) triple")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.yaw_rad"),
    )


def _dedupe(points: Sequence[Sequence[float]]) -> tuple[tuple[float, float], ...]:
    deduped: list[tuple[float, float]] = []
    for point in points:
        x = _finite(point[0], "point.x")
        y = _finite(point[1], "point.y")
        if not deduped or math.hypot(x - deduped[-1][0], y - deduped[-1][1]) > _POINT_TOL_M:
            deduped.append((x, y))
    return tuple(deduped)


def kinematic_min_radius(wheelbase_m: float, max_steer_rad: float) -> float:
    """The tightest circle the kinematic bicycle can trace from rest."""

    wheelbase = _finite(wheelbase_m, "wheelbase_m")
    max_steer = _finite(max_steer_rad, "max_steer_rad")
    if wheelbase <= 0.0 or not 0.0 < max_steer < math.pi / 2.0:
        raise ValueError("kinematic constants are invalid")
    return wheelbase / math.tan(max_steer)


def command_feasible_radius(
    wheelbase_m: float, max_steer_rad: float, command_limit: float
) -> float:
    """Smallest radius expressible by ``command = steer / max_steer`` clamp."""

    wheelbase = _finite(wheelbase_m, "wheelbase_m")
    max_steer = _finite(max_steer_rad, "max_steer_rad")
    limit = _finite(command_limit, "command_limit")
    if wheelbase <= 0.0 or not 0.0 < max_steer < math.pi / 2.0:
        raise ValueError("kinematic constants are invalid")
    if not 0.0 < limit <= 1.0:
        raise ValueError("command_limit must be in (0, 1]")
    return wheelbase / math.tan(max_steer * limit)


def _ray_polygon_distance(
    origin: tuple[float, float],
    direction: tuple[float, float],
    polygon: Sequence[Sequence[float]],
) -> Optional[float]:
    """First non-negative ray/edge intersection distance, if any."""

    best: Optional[float] = None
    count = len(polygon)
    dx, dy = direction
    for index in range(count):
        ax, ay = float(polygon[index][0]), float(polygon[index][1])
        bx, by = (
            float(polygon[(index + 1) % count][0]),
            float(polygon[(index + 1) % count][1]),
        )
        vx, vy = bx - ax, by - ay
        denominator = dx * vy - dy * vx
        if abs(denominator) <= 1e-12:
            continue
        ax0, ay0 = ax - origin[0], ay - origin[1]
        determinant = -denominator
        t = (-ax0 * vy + vx * ay0) / determinant
        u = (dx * ay0 - ax0 * dy) / determinant
        if t < -_EPS or u < -_EPS or u > 1.0 + _EPS:
            continue
        if best is None or t < best:
            best = t
    return best


def forward_free_depth(
    *,
    start_pose: Sequence[float],
    bay_polygon: Sequence[Sequence[float]],
    obstacle_points: Sequence[Sequence[float]],
    footprint: Footprint,
    max_probe_m: float,
) -> float:
    """Measured distance the Ego can travel forward before a known boundary.

    This is the minimum of the ray/polygon crossing depth and the along-track
    distance to any obstacle point inside the swept lateral band.  It is a
    *search bound* only; every candidate is still fully audited.
    """

    start = _pose3(start_pose, "start_pose")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    probe = _finite(max_probe_m, "max_probe_m")
    if probe <= 0.0:
        raise ValueError("max_probe_m must be positive")
    direction = (math.cos(start[2]), math.sin(start[2]))
    normal = (-direction[1], direction[0])
    depth = probe
    if len(bay_polygon) >= 3:
        crossing = _ray_polygon_distance(
            (start[0], start[1]),
            direction,
            tuple(
                (float(point[0]), float(point[1])) for point in bay_polygon
            ),
        )
        if crossing is not None and crossing > 1e-3:
            depth = min(depth, crossing)
    band = float(footprint.half_width)
    for point in obstacle_points:
        px, py = float(point[0]), float(point[1])
        rel_x, rel_y = px - start[0], py - start[1]
        along = rel_x * direction[0] + rel_y * direction[1]
        lateral = abs(rel_x * normal[0] + rel_y * normal[1])
        if along > 1e-3 and lateral <= band + 1e-6:
            depth = min(depth, along)
    return float(max(0.0, depth))


def solve_tangent_arc(
    *,
    start_pose: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
) -> Optional[tuple[float, float, float]]:
    """Solve the single tangent arc + final straight from measured poses.

    Returns ``(radius_m, straight_m, delta_heading_rad)`` for the arc that
    starts tangent at the Ego pose, ends tangent to ``target_heading_rad`` and
    lands exactly on the line through the target along that heading, followed
    by a straight of ``straight_m``.  ``None`` when the pose pair has no such
    arc (zero or U-turn heading change, or a negative final straight).
    """

    start = _pose3(start_pose, "start_pose")
    if len(target_pose) < 2:
        raise ValueError("target_pose must carry (x, y)")
    target = (
        _finite(target_pose[0], "target_pose.x"),
        _finite(target_pose[1], "target_pose.y"),
    )
    heading = _finite(target_heading_rad, "target_heading_rad")
    delta = wrap_angle(heading - start[2])
    if abs(delta) <= 1e-3 or abs(abs(delta) - math.pi) <= 1e-3:
        return None
    # Unit-radius arc displacement: end(R) = start + R * u.
    unit = arc_primitive(Pose2D(*start), 1.0, delta)
    ux, uy = unit.end.x - start[0], unit.end.y - start[1]
    normal = (-math.sin(heading), math.cos(heading))
    forward = (math.cos(heading), math.sin(heading))
    denominator = ux * normal[0] + uy * normal[1]
    if abs(denominator) <= 1e-9:
        return None
    radius = (
        (target[0] - start[0]) * normal[0]
        + (target[1] - start[1]) * normal[1]
    ) / denominator
    if not math.isfinite(radius) or radius <= 1e-6:
        return None
    end_x = start[0] + radius * ux
    end_y = start[1] + radius * uy
    straight = (
        (target[0] - end_x) * forward[0]
        + (target[1] - end_y) * forward[1]
    )
    if straight < -1e-6:
        return None
    return float(radius), float(max(0.0, straight)), float(delta)


def radius_ladder(
    *,
    r_min: float,
    r_command: float,
    r_solved: Optional[float],
    r_cap: float,
    steps: int = 5,
) -> tuple[float, ...]:
    """Scene/vehicle radius ladder used by the arc and multi-arc families.

    ``r_min`` is the kinematic floor, ``r_command`` the command-feasible floor,
    ``r_solved`` the measured single-arc solution and ``r_cap`` the measured
    forward-space cap.  The ladder spans the command-feasible range
    geometrically and always contains the measured solution.
    """

    r_min = _finite(r_min, "r_min")
    r_command = _finite(r_command, "r_command")
    r_cap = _finite(r_cap, "r_cap")
    if r_min <= 0.0 or r_command <= 0.0 or r_cap <= 0.0:
        raise ValueError("radius bounds must be positive")
    if type(steps) is not int or steps < 1:
        raise ValueError("steps must be a positive int")
    low = max(r_min * 1.02, r_command)
    high = max(r_cap, low)
    values: list[float] = [low]
    if high > low * (1.0 + 1e-6) and steps > 1:
        ratio = (high / low) ** (1.0 / (steps - 1))
        values = [low * ratio ** index for index in range(steps)]
    if r_solved is not None:
        solved = _finite(r_solved, "r_solved")
        if low - 1e-6 <= solved <= high + 1e-6:
            values.append(solved)
    if r_command * 1.02 <= high:
        values.append(r_command * 1.02)
    deduped: list[float] = []
    for value in sorted(values):
        if not deduped or abs(value - deduped[-1]) > 1e-3:
            deduped.append(value)
    return tuple(deduped)


def sample_primitives_points(
    primitives: Sequence[Primitive],
) -> tuple[tuple[float, float], ...]:
    """Sample a primitive chain: dense on arcs, coarse on straights."""

    points: list[tuple[float, float]] = []
    for primitive in primitives:
        step = ARC_SAMPLE_STEP_M if primitive.kind == "ARC" else LINE_SAMPLE_STEP_M
        samples = sample_primitives((primitive,), step)
        for sample in samples:
            if (
                not points
                or math.hypot(
                    sample.x - points[-1][0], sample.y - points[-1][1]
                )
                > _POINT_TOL_M
            ):
                points.append((sample.x, sample.y))
    return tuple(points)


def continuity_metrics(
    primitives: Sequence[Primitive],
) -> dict:
    """Analytic continuity report for a primitive chain.

    Position and tangent gaps are computed from the primitive endpoints, not
    from the sampled polyline, so a dense sampling cannot hide a real joint
    discontinuity.  Curvature is piecewise constant per primitive; the reported
    step is the largest change between adjacent primitives.
    """

    joints = []
    max_position_gap = 0.0
    max_heading_gap_deg = 0.0
    max_curvature_step = 0.0
    for index in range(1, len(primitives)):
        previous = primitives[index - 1]
        current = primitives[index]
        position_gap = math.hypot(
            previous.end.x - current.start.x,
            previous.end.y - current.start.y,
        )
        heading_gap = abs(
            math.degrees(wrap_angle(previous.end.yaw_rad - current.start.yaw_rad))
        )
        step = abs(
            current.signed_curvature_1pm - previous.signed_curvature_1pm
        )
        max_position_gap = max(max_position_gap, position_gap)
        max_heading_gap_deg = max(max_heading_gap_deg, heading_gap)
        max_curvature_step = max(max_curvature_step, step)
        joints.append(
            {
                "index": index,
                "position_gap_m": round(position_gap, 9),
                "heading_gap_deg": round(heading_gap, 9),
                "curvature_step_1pm": round(step, 6),
                "previous_kind": previous.kind,
                "next_kind": current.kind,
            }
        )
    positions_continuous = max_position_gap <= 1e-6
    tangent_continuous = max_heading_gap_deg <= 1e-6
    return {
        "time_continuous": positions_continuous and tangent_continuous,
        "position_continuous": positions_continuous,
        "tangent_continuous": tangent_continuous,
        "max_position_gap_m": round(max_position_gap, 9),
        "max_heading_gap_deg": round(max_heading_gap_deg, 9),
        "max_curvature_step_1pm": round(max_curvature_step, 6),
        "joints": joints,
    }


@dataclass(frozen=True)
class SceneManeuver:
    """One scene-derived maneuver polyline (never an authorization)."""

    maneuver_id: str
    family: str
    points: tuple[tuple[float, float], ...]
    radius_m: Optional[float]
    primitives: tuple[Primitive, ...] = ()
    lead_m: Optional[float] = None
    word: Optional[str] = None
    approach_pose: Optional[tuple[float, float, float]] = None
    notes: tuple[str, ...] = ()
    metrics: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not self.maneuver_id.strip():
            raise ValueError("maneuver_id must be non-blank")
        if self.family not in SCENE_MANEUVER_FAMILIES:
            raise ValueError(f"unknown maneuver family {self.family!r}")
        if len(self.points) < 2:
            raise ValueError("a maneuver needs at least two points")
        if self.radius_m is not None and self.radius_m <= 0.0:
            raise ValueError("maneuver radius must be positive")

    @property
    def path_length_m(self) -> float:
        return sum(
            math.hypot(
                self.points[index][0] - self.points[index - 1][0],
                self.points[index][1] - self.points[index - 1][1],
            )
            for index in range(1, len(self.points))
        )

    def to_metadata(self) -> dict:
        return {
            "maneuver_id": self.maneuver_id,
            "family": self.family,
            "radius_m": None if self.radius_m is None else round(self.radius_m, 6),
            "lead_m": None if self.lead_m is None else round(self.lead_m, 6),
            "word": self.word,
            "approach_pose": (
                None
                if self.approach_pose is None
                else {
                    "x_m": round(self.approach_pose[0], 6),
                    "y_m": round(self.approach_pose[1], 6),
                    "yaw_deg": round(math.degrees(self.approach_pose[2]), 6),
                }
            ),
            "point_count": len(self.points),
            "path_length_m": round(self.path_length_m, 6),
            "primitive_count": len(self.primitives),
            "notes": list(self.notes),
            "metrics": self.metrics,
        }


def _primitive_chain(
    primitives: Sequence[Primitive],
) -> tuple[tuple[Primitive, ...], dict]:
    chain = tuple(primitives)
    metrics = continuity_metrics(chain)
    return chain, metrics


def n_arc_steps(primitives: Sequence[Primitive]) -> int:
    return sum(1 for primitive in primitives if primitive.kind == "ARC")


def _arc_straight_primitives(
    *,
    start: tuple[float, float, float],
    radius: float,
    delta: float,
    straight: float,
    target: tuple[float, float],
) -> Optional[list[Primitive]]:
    start_pose = Pose2D(*start)
    primitives: list[Primitive] = [arc_primitive(start_pose, radius, delta)]
    if straight > 0.05:
        primitives.append(line_primitive(primitives[-1].end, straight))
    if not primitives:
        return None
    end = primitives[-1].end
    if math.hypot(end.x - target[0], end.y - target[1]) > 1e-3:
        return None
    return primitives


def generate_scene_maneuvers(
    *,
    start_pose: Sequence[float],
    target_pose: Sequence[float],
    target_heading_rad: float,
    bay_polygon: Sequence[Sequence[float]],
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    wheelbase_m: float,
    max_steer_rad: float,
    command_limit: float,
    max_total_length_m: float,
    max_maneuvers: int = 160,
) -> tuple[SceneManeuver, ...]:
    """Generate the bounded scene-derived reachable maneuver family.

    Every result is a function of the measured inputs.  No bay id, side or
    pre-baked waypoint is read; the caller audits each maneuver with the
    production route audit and layered reachability.
    """

    start = _pose3(start_pose, "start_pose")
    if len(target_pose) < 2:
        raise ValueError("target_pose must carry (x, y)")
    target = (
        _finite(target_pose[0], "target_pose.x"),
        _finite(target_pose[1], "target_pose.y"),
    )
    heading = _finite(target_heading_rad, "target_heading_rad")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a Footprint")
    limit = _finite(max_total_length_m, "max_total_length_m")
    if limit <= 0.0:
        raise ValueError("max_total_length_m must be positive")
    if type(max_maneuvers) is not int or max_maneuvers < 1:
        raise ValueError("max_maneuvers must be a positive int")

    r_min = kinematic_min_radius(wheelbase_m, max_steer_rad)
    r_command = command_feasible_radius(wheelbase_m, max_steer_rad, command_limit)
    free_depth = forward_free_depth(
        start_pose=start,
        bay_polygon=bay_polygon,
        obstacle_points=obstacle_points,
        footprint=footprint,
        max_probe_m=limit,
    )
    cap = max(r_command, free_depth + float(footprint.half_length))
    solved = solve_tangent_arc(
        start_pose=start, target_pose=target, target_heading_rad=heading
    )
    ladder = radius_ladder(
        r_min=r_min,
        r_command=r_command,
        r_solved=None if solved is None else solved[0],
        r_cap=cap,
        steps=5,
    )

    target_pose_2d = Pose2D(target[0], target[1], heading)
    start_pose_2d = Pose2D(*start)
    maneuvers: list[SceneManeuver] = []
    seen: set[tuple] = set()

    def accept(
        *,
        maneuver_id: str,
        family: str,
        primitives: Sequence[Primitive],
        radius: Optional[float],
        notes: Sequence[str],
        lead: Optional[float] = None,
        word: Optional[str] = None,
        approach_pose: Optional[tuple[float, float, float]] = None,
    ) -> None:
        if not primitives:
            return
        chain, metrics = _primitive_chain(primitives)
        if not metrics["position_continuous"] or not metrics["tangent_continuous"]:
            return
        points = _dedupe(sample_primitives_points(chain))
        if len(points) < 2:
            return
        length = sum(primitive.length_m for primitive in chain)
        if length > limit + 1e-6:
            return
        # Reject self-overlapping duplicates across families (same sampled
        # geometry) so the audit is not spent on identical routes.
        signature = (
            tuple((round(x, 1), round(y, 1)) for x, y in points[:: max(1, len(points) // 12)]),
        )
        if signature in seen:
            return
        seen.add(signature)
        metrics = dict(metrics)
        metrics["primitive_kinds"] = [primitive.kind for primitive in chain]
        metrics["arc_count"] = sum(
            1 for primitive in chain if primitive.kind == "ARC"
        )
        maneuvers.append(
            SceneManeuver(
                maneuver_id=maneuver_id,
                family=family,
                points=points,
                radius_m=radius,
                primitives=chain,
                lead_m=lead,
                word=word,
                approach_pose=approach_pose,
                notes=tuple(notes),
                metrics=metrics,
            )
        )

    # 1. The solved single tangent arc + final straight (larger radius ARC).
    if solved is not None:
        radius, straight, delta = solved
        primitives = _arc_straight_primitives(
            start=start,
            radius=radius,
            delta=delta,
            straight=straight,
            target=target,
        )
        if primitives is not None:
            accept(
                maneuver_id=f"{FAMILY_ARC_ADAPTIVE}_SOLVED_R{radius:.3f}",
                family=FAMILY_ARC_ADAPTIVE,
                primitives=primitives,
                radius=radius,
                notes=(
                    "measured single tangent arc (solved radius) + final "
                    "straight; radius from the measured start/target poses",
                ),
            )

    # 2. Forward Dubins arc-line-arc and multi-arc words over the ladder.
    for radius in ladder:
        for word in DUBINS_WORDS:
            candidate = dubins_candidate(
                start_pose_2d, target_pose_2d, radius, word
            )
            if candidate is None:
                continue
            if candidate.path_length_m > limit + 1e-6:
                continue
            arc_count = n_arc_steps(candidate.primitives)
            family = (
                FAMILY_MULTI_ARC
                if word in MULTI_ARC_WORDS
                else FAMILY_ARC_LINE_ARC
            )
            accept(
                maneuver_id=f"{family}_{word}_R{radius:.3f}",
                family=family,
                primitives=candidate.primitives,
                radius=radius,
                word=word,
                notes=(
                    f"forward Dubins {word} over the scene radius ladder "
                    f"({arc_count} arcs, R={radius:.3f} m)",
                ),
            )

    # 3. Extended lead-in along the measured heading, bounded by measured free
    #    depth, then a tangent arc solved from the lead pose.
    lead_fractions = (0.25, 0.50, 0.75)
    leads = sorted(
        {
            round(max(0.0, min(free_depth * fraction, free_depth - 0.05)), 3)
            for fraction in lead_fractions
        }
    )
    for lead in leads:
        if lead <= 0.10:
            continue
        lead_pose = (
            start[0] + math.cos(start[2]) * lead,
            start[1] + math.sin(start[2]) * lead,
            start[2],
        )
        lead_primitive = line_primitive(start_pose_2d, lead)
        lead_solved = solve_tangent_arc(
            start_pose=lead_pose, target_pose=target, target_heading_rad=heading
        )
        if lead_solved is not None and lead_solved[0] >= r_min - 1e-9:
            radius, straight, delta = lead_solved
            arc_primitives = _arc_straight_primitives(
                start=lead_pose,
                radius=radius,
                delta=delta,
                straight=straight,
                target=target,
            )
            if arc_primitives is not None:
                accept(
                    maneuver_id=(
                        f"{FAMILY_LEAD_IN_EXTENDED}_L{lead:.2f}"
                        f"_SOLVED_R{radius:.3f}"
                    ),
                    family=FAMILY_LEAD_IN_EXTENDED,
                    primitives=[lead_primitive, *arc_primitives],
                    radius=radius,
                    lead=lead,
                    notes=(
                        "forward lead bounded by measured free depth, then a "
                        "tangent arc solved from the lead pose",
                    ),
                )
        # A Dubins RSR from the lead pose gives a second, differently shaped
        # lead-in without inventing a waypoint.
        lead_pose_2d = Pose2D(*lead_pose)
        for radius in ladder[:2]:
            candidate = dubins_candidate(
                lead_pose_2d, target_pose_2d, radius, "RSR"
            )
            if candidate is None:
                continue
            if lead + candidate.path_length_m > limit + 1e-6:
                continue
            accept(
                maneuver_id=(
                    f"{FAMILY_LEAD_IN_EXTENDED}_L{lead:.2f}_RSR_R{radius:.3f}"
                ),
                family=FAMILY_LEAD_IN_EXTENDED,
                primitives=[lead_primitive, *candidate.primitives],
                radius=radius,
                lead=lead,
                word="RSR",
                notes=(
                    "forward lead bounded by measured free depth, then a Dubins "
                    "arc-line-arc into the target",
                ),
            )

    # 4. Alternative approach pose on the bay axis.  The pose is derived from
    #    the measured target heading and the measured bay extent; the whole
    #    connected route is what gets audited (approach reachability included).
    polygon = tuple(
        (float(point[0]), float(point[1])) for point in bay_polygon
    )
    if len(polygon) >= 3:
        forward = (math.cos(heading), math.sin(heading))
        normal = (-forward[1], forward[0])
        behind = [
            (vertex[0] - target[0]) * (-forward[0])
            + (vertex[1] - target[1]) * (-forward[1])
            for vertex in polygon
        ]
        behind = [value for value in behind if value > 0.0]
        extent = max(behind) if behind else None
        lateral_room = min(
            (
                abs((vertex[0] - target[0]) * normal[0] + (vertex[1] - target[1]) * normal[1])
                for vertex in polygon
            ),
            default=0.0,
        )
        usable_lateral = max(
            0.0, lateral_room - float(footprint.half_width) - 0.05
        )
        if extent is not None and extent > 0.5:
            distances = sorted(
                {
                    round(min(0.75, extent * 0.25), 3),
                    round(min(1.75, extent * 0.5), 3),
                    round(min(3.00, extent * 0.8), 3),
                }
            )
            offsets = sorted(
                {
                    -round(min(0.25, usable_lateral), 3),
                    0.0,
                    round(min(0.25, usable_lateral), 3),
                }
            )
            for distance in distances:
                for lateral in offsets:
                    approach = (
                        target[0] - forward[0] * distance + normal[0] * lateral,
                        target[1] - forward[1] * distance + normal[1] * lateral,
                        heading,
                    )
                    if math.hypot(
                        approach[0] - start[0], approach[1] - start[1]
                    ) <= 0.30:
                        continue
                    approach_pose_2d = Pose2D(*approach)
                    for radius in ladder[:2]:
                        first = dubins_candidate(
                            start_pose_2d, approach_pose_2d, radius, "RSR"
                        )
                        if first is None:
                            first = dubins_candidate(
                                start_pose_2d, approach_pose_2d, radius, "LSR"
                            )
                        if first is None:
                            continue
                        if distance <= 0.05:
                            second = None
                        else:
                            second = dubins_candidate(
                                approach_pose_2d, target_pose_2d, radius, "RSR"
                            )
                        primitives = list(first.primitives)
                        if second is not None:
                            primitives.extend(second.primitives)
                        if (
                            sum(primitive.length_m for primitive in primitives)
                            > limit + 1e-6
                        ):
                            continue
                        accept(
                            maneuver_id=(
                                f"{FAMILY_APPROACH_POSE}_d{distance:.2f}"
                                f"_l{lateral:+.2f}_R{radius:.3f}"
                            ),
                            family=FAMILY_APPROACH_POSE,
                            primitives=primitives,
                            radius=radius,
                            approach_pose=approach,
                            notes=(
                                "measured approach pose on the bay axis, "
                                "connected approach + final Dubins legs "
                                "evaluated as one route",
                            ),
                        )

    if len(maneuvers) > max_maneuvers:
        maneuvers = maneuvers[:max_maneuvers]
    return tuple(maneuvers)
