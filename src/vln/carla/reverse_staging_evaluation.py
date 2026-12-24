"""CAP-SIM-LOOP-12-WP2-R1 Phase C: reverse trajectory evaluation.

The evaluator is deliberately separate from CARLA execution validation.  A
reverse trajectory is checked with the measured discrete command/curvature
points from :mod:`vln.carla.reverse_staging_profile`:

* reverse arcs must match (exactly, never interpolated) one measured curvature
  point and its measured steering command;
* forward segments keep the unchanged production forward steering-support
  envelope and command clamp;
* gear transitions/cusps are validated;
* path clearance and consecutive-pose convex-hull clearance use the caller's
  actual obstacle points; missing geometry fails closed as ``UNKNOWN``;
* the reverse preview is explicitly a discrete-curvature kinematic planning
  model, not execution validation and not long-distance closed-loop proof;
* every candidate keeps ``execution_ready=False``.
"""

from __future__ import annotations

import hashlib
import json
import math
from typing import Any, Mapping, Optional, Sequence

from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
    path_clearance,
    point_to_segment_distance,
)
from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    MAX_STEER_EFF,
    WHEELBASE,
    _ENDPOINT_HEADING_TOL_DEG,
    _ENDPOINT_POSITION_TOL_M,
    RepositionManeuver,
    sample_maneuver,
)
from vln.carla.reverse_staging_profile import (
    MEASURED_SUBSET_ONLY,
    ReverseStagingProfile,
    ReverseStagingProfileUse,
)
from vln.carla.route_control import STEER_COMMAND_LIMIT, wrap_angle
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "REVERSE_EVALUATION_SCHEMA",
    "REVERSE_PREVIEW_SCHEMA",
    "REVERSE_CLEARANCE_SCHEMA",
    "DIRECTION_CLASS_FORWARD_ONLY",
    "DIRECTION_CLASS_REVERSE_ONLY",
    "DIRECTION_CLASS_MIXED",
    "EVALUATION_FEASIBLE",
    "EVALUATION_INFEASIBLE",
    "EVALUATION_UNKNOWN",
    "obstacle_geometry_metadata",
    "maneuver_direction_class",
    "validate_gear_transitions",
    "validate_topology_continuity",
    "evaluate_direction_support",
    "evaluate_maneuver_clearance",
    "preview_reverse_trajectory",
    "evaluate_reposition_candidate",
    "apply_entry_route_budget",
]

REVERSE_EVALUATION_SCHEMA = "vln.carla.reverse_staging_evaluation.v1"
REVERSE_PREVIEW_SCHEMA = "vln.carla.reverse_staging_preview.v1"
REVERSE_CLEARANCE_SCHEMA = "vln.carla.reverse_staging_clearance.v1"

DIRECTION_CLASS_FORWARD_ONLY = "FORWARD_ONLY"
DIRECTION_CLASS_REVERSE_ONLY = "REVERSE_ONLY"
DIRECTION_CLASS_MIXED = "MIXED"

EVALUATION_FEASIBLE = "FEASIBLE"
EVALUATION_INFEASIBLE = "INFEASIBLE"
EVALUATION_UNKNOWN = "UNKNOWN"

_MIN_RADIUS_M = WHEELBASE / math.tan(MAX_STEER_EFF)
_MAX_COMMANDABLE_STEER_DEG = math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT
_SUPPORT_EPS_DEG = 0.5
_DEFAULT_SAMPLE_STEP_M = 0.10
_PREVIEW_DT_S = 0.05
_PREVIEW_STATION_STEP_M = 0.10
_UNKNOWN_REASON_PREFIXES = (
    "obstacle_geometry_missing",
    "preview_obstacle_geometry_missing",
    "bay_polygon_missing",
    "reverse_profile_missing",
    "reverse_profile_unusable",
    "reverse_evidence_missing",
    "reverse_evidence_stale",
    "reverse_evidence_future",
    "reverse_speed_scope_missing",
    "reverse_freshness_timestamp_missing",
    "reverse_preview_not_evaluated",
)


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def obstacle_geometry_metadata(
    obstacle_points: Sequence[Sequence[float]],
    *,
    source: Optional[str] = None,
) -> dict:
    """Traceable obstacle geometry associated with one evaluation."""

    points: list[list[float]] = []
    for point in obstacle_points or ():
        if isinstance(point, (list, tuple)) and len(point) >= 2:
            x = _finite(point[0])
            y = _finite(point[1])
            if x is not None and y is not None:
                points.append([round(x, 6), round(y, 6)])
    if not points:
        return {
            "schema": REVERSE_EVALUATION_SCHEMA + ".obstacle_geometry",
            "status": "MISSING",
            "source": source,
            "point_count": 0,
            "sha256": None,
            "points": [],
            "reason": "obstacle_geometry_not_preserved_or_not_provided",
        }
    canonical = json.dumps(points, sort_keys=False, separators=(",", ":"))
    digest = hashlib.sha256(canonical.encode("utf-8")).hexdigest()
    return {
        "schema": REVERSE_EVALUATION_SCHEMA + ".obstacle_geometry",
        "status": "PROVIDED",
        "source": source,
        "point_count": len(points),
        "sha256": digest,
        "points": points,
    }


def maneuver_direction_class(maneuver: RepositionManeuver) -> str:
    directions = set(str(item) for item in maneuver.directions)
    if directions == {DIRECTION_FORWARD}:
        return DIRECTION_CLASS_FORWARD_ONLY
    if directions == {DIRECTION_REVERSE}:
        return DIRECTION_CLASS_REVERSE_ONLY
    return DIRECTION_CLASS_MIXED


def validate_gear_transitions(maneuver: RepositionManeuver) -> tuple[str, ...]:
    reasons: list[str] = []
    if len(maneuver.primitives) != len(maneuver.directions):
        reasons.append("gear_direction_count_mismatch")
    if not maneuver.directions:
        reasons.append("gear_direction_missing")
        return tuple(reasons)
    for direction in maneuver.directions:
        if direction not in (DIRECTION_FORWARD, DIRECTION_REVERSE):
            reasons.append(f"illegal_direction:{direction}")
    deduped: list[str] = []
    for direction in maneuver.directions:
        if not deduped or deduped[-1] != direction:
            deduped.append(direction)
    if tuple(deduped) != tuple(maneuver.gear_sequence):
        reasons.append("gear_sequence_mismatch")
    transitions = 0
    for index in range(1, len(maneuver.directions)):
        if maneuver.directions[index] != maneuver.directions[index - 1]:
            transitions += 1
    if len(maneuver.cusp_poses) != transitions:
        reasons.append(
            f"cusp_count_mismatch:{len(maneuver.cusp_poses)}!={transitions}"
        )
    for primitive in maneuver.primitives:
        if _finite(primitive.length_m) is None or primitive.length_m <= 0.0:
            reasons.append("primitive_non_positive_length")
    return tuple(dict.fromkeys(reasons))


def _vehicle_yaw_from_motion_yaw(world_motion_yaw_rad: float, direction: str) -> float:
    if direction == DIRECTION_FORWARD:
        return float(world_motion_yaw_rad)
    return wrap_angle(float(world_motion_yaw_rad) + math.pi)


def validate_topology_continuity(maneuver: RepositionManeuver) -> tuple[str, ...]:
    """Validate mixed topology order, cusps, frames and actual motion direction."""

    reasons: list[str] = list(validate_gear_transitions(maneuver))
    primitives = tuple(getattr(maneuver, "primitives", ()) or ())
    directions = tuple(getattr(maneuver, "directions", ()) or ())
    cusp_poses = tuple(getattr(maneuver, "cusp_poses", ()) or ())
    if len(primitives) != len(directions):
        reasons.append("topology_primitive_direction_count_mismatch")
        return tuple(dict.fromkeys(reasons))
    for index in range(1, len(primitives)):
        previous = primitives[index - 1]
        current = primitives[index]
        previous_end = getattr(previous, "end", None)
        current_start = getattr(current, "start", None)
        if previous_end is None or current_start is None:
            reasons.append(f"topology_geometry_unreadable:{index}")
            continue
        position_gap = math.hypot(
            previous_end.x - current_start.x,
            previous_end.y - current_start.y,
        )
        if position_gap > 1e-6:
            reasons.append(
                f"topology_position_discontinuity:{index}:{position_gap:.6g}"
            )
        world_heading_gap = abs(
            wrap_angle(previous_end.yaw_rad - current_start.yaw_rad)
        )
        if directions[index] == directions[index - 1]:
            if world_heading_gap > 1e-6:
                reasons.append(
                    f"topology_heading_discontinuity:{index}:"
                    f"{math.degrees(world_heading_gap):.6g}"
                )
        elif abs(world_heading_gap - math.pi) > 1e-6:
            reasons.append(
                f"topology_gear_heading_flip_invalid:{index}:"
                f"{math.degrees(world_heading_gap):.6g}"
            )
        vehicle_before = _vehicle_yaw_from_motion_yaw(
            previous_end.yaw_rad, directions[index - 1]
        )
        vehicle_after = _vehicle_yaw_from_motion_yaw(
            current_start.yaw_rad, directions[index]
        )
        vehicle_gap = abs(wrap_angle(vehicle_before - vehicle_after))
        if vehicle_gap > 1e-6:
            reasons.append(
                f"topology_vehicle_heading_discontinuity:{index}:"
                f"{math.degrees(vehicle_gap):.6g}"
            )
    transitions = [
        index
        for index in range(1, len(directions))
        if directions[index] != directions[index - 1]
    ]
    if len(cusp_poses) != len(transitions):
        reasons.append(
            f"topology_cusp_count_mismatch:{len(cusp_poses)}!={len(transitions)}"
        )
    for cusp_index, transition_index in enumerate(transitions):
        if cusp_index >= len(cusp_poses):
            break
        cusp = cusp_poses[cusp_index]
        if len(cusp) != 3 or any(
            _finite(value) is None for value in cusp
        ):
            reasons.append(f"cusp_pose_invalid:{cusp_index}")
            continue
        before = primitives[transition_index - 1].end
        after = primitives[transition_index].start
        for label, pose, direction in (
            ("before", before, directions[transition_index - 1]),
            ("after", after, directions[transition_index]),
        ):
            gap = math.hypot(
                float(cusp[0]) - float(pose.x),
                float(cusp[1]) - float(pose.y),
            )
            if gap > 1e-6:
                reasons.append(
                    f"cusp_position_continuity_{label}:"
                    f"{cusp_index}:{gap:.6g}"
                )
            vehicle_yaw = _vehicle_yaw_from_motion_yaw(
                pose.yaw_rad, direction
            )
            yaw_gap = abs(wrap_angle(float(cusp[2]) - vehicle_yaw))
            if yaw_gap > 1e-6:
                reasons.append(
                    f"cusp_heading_continuity_{label}:"
                    f"{cusp_index}:{math.degrees(yaw_gap):.6g}"
                )
    try:
        rows = sample_maneuver(maneuver, step_m=0.2)
    except Exception as error:  # noqa: BLE001 - fail closed
        reasons.append(
            f"topology_sample_error:{type(error).__name__}:{error}"
        )
        rows = ()
    for index in range(1, len(rows)):
        previous = rows[index - 1]
        current = rows[index]
        if int(previous[5]) != int(current[5]):
            continue
        dx = float(current[1]) - float(previous[1])
        dy = float(current[2]) - float(previous[2])
        if math.hypot(dx, dy) <= 1e-12:
            continue
        vehicle_yaw = float(previous[3])
        forward_dot = dx * math.cos(vehicle_yaw) + dy * math.sin(vehicle_yaw)
        direction = str(previous[4])
        if direction == DIRECTION_FORWARD and forward_dot <= 1e-9:
            reasons.append(
                f"topology_motion_direction_conflict:{index}:FORWARD"
            )
            break
        if direction == DIRECTION_REVERSE and forward_dot >= -1e-9:
            reasons.append(
                f"topology_motion_direction_conflict:{index}:REVERSE"
            )
            break
    return tuple(dict.fromkeys(reasons))


def _vehicle_curvature_for_primitive(primitive: Any, direction: str) -> float:
    """Vehicle steering curvature in the reverse-evidence sign convention.

    ``arc_primitive``/``dubins_candidate`` primitives are built in motion
    space.  Qualification defines reverse curvature as
    ``delta_yaw_rad / signed_longitudinal_displacement`` where the signed
    longitudinal displacement is negative in reverse.  Converting through the
    vehicle direction yields one gear-independent convention: positive means a
    left steering command.
    """

    if primitive.kind == "LINE":
        return 0.0
    sign = 1.0 if direction == DIRECTION_FORWARD else -1.0
    return (float(primitive.delta_psi_rad) / float(primitive.length_m)) * sign


def evaluate_direction_support(
    maneuver: RepositionManeuver,
    *,
    profile: Optional[ReverseStagingProfile],
    profile_use: Optional[ReverseStagingProfileUse],
    forward_support_envelope_deg: Optional[float],
    forward_support_status: Optional[str] = None,
    forward_evidence_valid: bool = True,
) -> dict:
    """Check reverse measured-command support and forward support envelope."""

    reasons: list[str] = []
    direction_class = maneuver_direction_class(maneuver)
    has_reverse = DIRECTION_REVERSE in maneuver.directions
    has_forward = DIRECTION_FORWARD in maneuver.directions
    reverse_rows: list[dict] = []
    forward_rows: list[dict] = []
    matched_points: list[dict] = []
    reverse_physical_reasons: list[str] = []

    if has_reverse:
        if profile is None:
            reasons.append("reverse_profile_missing")
        elif profile_use is None or not profile_use.usable:
            reasons.append("reverse_profile_unusable")
            if profile_use is not None:
                reasons.extend(
                    f"reverse_profile_unusable:{reason}"
                    for reason in profile_use.reasons
                )
        if profile is not None and not profile.qualified:
            reasons.append(
                f"reverse_qualification_not_qualified:{profile.qualification_status}"
            )
        if profile is not None and profile.extrapolation_allowed:
            reasons.append("reverse_extrapolation_not_allowed")
        if profile is not None and (
            profile.envelope_status != MEASURED_SUBSET_ONLY
        ):
            reasons.append(
                f"reverse_envelope_not_measured_subset_only:"
                f"{profile.envelope_status}"
            )

    for index, (primitive, direction) in enumerate(
        zip(maneuver.primitives, maneuver.directions)
    ):
        curvature = _vehicle_curvature_for_primitive(primitive, direction)
        if direction == DIRECTION_REVERSE:
            row: dict[str, Any] = {
                "index": index,
                "kind": primitive.kind,
                "length_m": round(float(primitive.length_m), 6),
                "vehicle_curvature_1_per_m": round(curvature, 9),
                "supported": False,
                "reason": None,
            }
            if primitive.kind == "LINE" or abs(curvature) <= 1e-9:
                row["supported"] = bool(
                    profile is not None
                    and profile_use is not None
                    and profile_use.usable
                )
                row["reason"] = (
                    "reverse_straight_no_steering_required"
                    if row["supported"]
                    else "reverse_profile_missing"
                )
                row["steering_command"] = 0.0
                row["matched_point"] = None
                if row["supported"]:
                    row["basis"] = "reverse_straight_zero_steering"
                reverse_rows.append(row)
                continue
            radius = 1.0 / abs(curvature)
            row["radius_m"] = round(radius, 6)
            if radius < _MIN_RADIUS_M - 1e-6:
                reverse_physical_reasons.append(
                    f"reverse_curvature_below_physical_min_radius:"
                    f"{radius:.4f}m<{_MIN_RADIUS_M:.4f}m"
                )
                row["reason"] = "reverse_curvature_below_physical_min_radius"
            if profile is None or profile_use is None or not profile_use.usable:
                row["reason"] = row["reason"] or "reverse_profile_unusable"
                reverse_rows.append(row)
                continue
            supported, point, reason = profile.support_for_curvature(curvature)
            row["curvature_support_reason"] = reason
            if not supported or point is None:
                row["reason"] = reason
                reasons.append(reason)
                reverse_rows.append(row)
                continue
            command_support = profile.support_for_command(
                point.steering_command
            )
            row["steering_command"] = point.steering_command
            row["matched_point"] = point.to_metadata()
            row["curvature_match_error"] = abs(
                curvature - point.curvature_1_per_m
            )
            row["command_support"] = command_support.to_metadata()
            expected_side = "LEFT" if curvature > 0.0 else "RIGHT"
            if point.side != expected_side:
                reason = (
                    f"reverse_measured_side_conflict:"
                    f"{point.side}!={expected_side}"
                )
                row["reason"] = reason
                reasons.append(reason)
                reverse_rows.append(row)
                continue
            if not command_support.supported:
                row["reason"] = command_support.reason
                reasons.append(command_support.reason)
                reverse_rows.append(row)
                continue
            if abs(point.steering_command) > STEER_COMMAND_LIMIT + 1e-9:
                reason = (
                    f"reverse_measured_command_exceeds_clamp:"
                    f"{point.steering_command:.6g}>{STEER_COMMAND_LIMIT}"
                )
                row["reason"] = reason
                reasons.append(reason)
                reverse_rows.append(row)
                continue
            row["supported"] = True
            row["reason"] = "measured_exact_curvature_and_command_point"
            row["basis"] = "measured_discrete_curvature_point"
            reverse_rows.append(row)
            matched_points.append(point.to_metadata())
        elif direction == DIRECTION_FORWARD:
            required_steer_deg = (
                math.degrees(math.atan(WHEELBASE * abs(curvature)))
                if primitive.kind == "ARC"
                else 0.0
            )
            row = {
                "index": index,
                "kind": primitive.kind,
                "length_m": round(float(primitive.length_m), 6),
                "vehicle_curvature_1_per_m": round(curvature, 9),
                "required_steer_deg": round(required_steer_deg, 4),
                "supported": False,
                "reason": None,
            }
            if required_steer_deg <= 1e-9:
                row["supported"] = True
                row["reason"] = "forward_straight_no_steering_required"
                forward_rows.append(row)
                continue
            if 1.0 / abs(curvature) < _MIN_RADIUS_M - 1e-6:
                reason = (
                    f"forward_curvature_below_physical_min_radius:"
                    f"{1.0 / abs(curvature):.4f}m<{_MIN_RADIUS_M:.4f}m"
                )
                row["reason"] = reason
                reasons.append(reason)
            if required_steer_deg > math.degrees(MAX_STEER_EFF) + 1e-6:
                reason = (
                    f"required_steer_exceeds_physical_limit:"
                    f"{required_steer_deg:.3f}>"
                    f"{math.degrees(MAX_STEER_EFF):.3f}"
                )
                row["reason"] = reason
                reasons.append(reason)
            if required_steer_deg > _MAX_COMMANDABLE_STEER_DEG + 1e-9:
                reason = (
                    f"required_command_exceeds_clamp:"
                    f"{required_steer_deg:.3f}deg>"
                    f"{_MAX_COMMANDABLE_STEER_DEG:.3f}deg"
                )
                row["reason"] = reason
                reasons.append(reason)
            declared = (
                forward_support_status
                if forward_support_status is not None
                else (
                    "MEASURED_AND_SUPPORTED"
                    if forward_support_envelope_deg is not None
                    else "UNMEASURED"
                )
            )
            if not forward_evidence_valid:
                reason = "forward_steering_evidence_invalid"
                row["reason"] = reason
                reasons.append(reason)
            elif declared == "UNMEASURED" or forward_support_envelope_deg is None:
                reason = (
                    f"forward_steering_unmeasured:{required_steer_deg:.3f}deg"
                )
                row["reason"] = reason
                reasons.append(reason)
            elif declared == "MEASURED_BUT_UNSUPPORTED":
                reason = (
                    f"forward_telemetry_support:"
                    f"forward_steer:{required_steer_deg:.3f}deg"
                )
                row["reason"] = reason
                reasons.append(reason)
            elif declared != "MEASURED_AND_SUPPORTED":
                reason = f"forward_support_status_unknown:{declared}"
                row["reason"] = reason
                reasons.append(reason)
            elif required_steer_deg > float(forward_support_envelope_deg) + 1e-9:
                reason = (
                    f"forward_steer_exceeds_supported_envelope:"
                    f"{required_steer_deg:.3f}>"
                    f"{float(forward_support_envelope_deg):.3f}"
                )
                row["reason"] = reason
                reasons.append(reason)
            elif row["reason"] is None:
                row["supported"] = True
                row["reason"] = "forward_support_envelope_satisfied"
            forward_rows.append(row)

    for reason in reverse_physical_reasons:
        reasons.append(reason)
    return {
        "ok": not reasons,
        "reasons": tuple(dict.fromkeys(reasons)),
        "direction_class": direction_class,
        "has_reverse": has_reverse,
        "has_forward": has_forward,
        "reverse": {
            "required": has_reverse,
            "primitives": reverse_rows,
            "matched_points": matched_points,
            "profile_id": None if profile is None else profile.profile_id,
            "profile_use": (
                None if profile_use is None else profile_use.to_metadata()
            ),
        },
        "forward": {
            "required": has_forward,
            "support_envelope_deg": (
                None
                if forward_support_envelope_deg is None
                else round(float(forward_support_envelope_deg), 4)
            ),
            "support_status": forward_support_status,
            "evidence_valid": bool(forward_evidence_valid),
            "primitives": forward_rows,
        },
    }


def _cross(origin: tuple[float, float], a: tuple[float, float], b: tuple[float, float]) -> float:
    return (a[0] - origin[0]) * (b[1] - origin[1]) - (
        a[1] - origin[1]
    ) * (b[0] - origin[0])


def _convex_hull(points: Sequence[tuple[float, float]]) -> tuple[tuple[float, float], ...]:
    pts = sorted(set((float(x), float(y)) for x, y in points))
    if len(pts) <= 2:
        return tuple(pts)
    lower: list[tuple[float, float]] = []
    for point in pts:
        while (
            len(lower) >= 2
            and _cross(lower[-2], lower[-1], point) <= 0.0
        ):
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(pts):
        while (
            len(upper) >= 2
            and _cross(upper[-2], upper[-1], point) <= 0.0
        ):
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


def _point_in_convex_polygon(
    point: tuple[float, float], polygon: Sequence[tuple[float, float]]
) -> bool:
    if len(polygon) < 3:
        return False
    positive = negative = False
    for index in range(len(polygon)):
        a = polygon[index]
        b = polygon[(index + 1) % len(polygon)]
        value = _cross(a, b, point)
        if value > 1e-12:
            positive = True
        elif value < -1e-12:
            negative = True
        if positive and negative:
            return False
    return True


def _distance_point_to_polygon(
    point: tuple[float, float], polygon: Sequence[tuple[float, float]]
) -> float:
    if _point_in_convex_polygon(point, polygon):
        return 0.0
    if not polygon:
        return float("inf")
    best = float("inf")
    for index in range(len(polygon)):
        a = polygon[index]
        b = polygon[(index + 1) % len(polygon)]
        distance = point_to_segment_distance(
            point[0], point[1], a[0], a[1], b[0], b[1]
        )
        if distance < best:
            best = distance
    return best


def _point_to_polyline_distance(
    x: float, y: float, points: Sequence[Sequence[float]]
) -> float:
    if len(points) == 1:
        return math.hypot(x - points[0][0], y - points[0][1])
    best = float("inf")
    for index in range(1, len(points)):
        distance = point_to_segment_distance(
            x,
            y,
            points[index - 1][0],
            points[index - 1][1],
            points[index][0],
            points[index][1],
        )
        if distance < best:
            best = distance
    return best


def _swept_hull_clearance(
    rows: Sequence[tuple[float, float, float, float, str, int]],
    footprint: Footprint,
    obstacle_points: Sequence[tuple[float, float]],
    *,
    sample_step_m: float,
) -> dict:
    best = float("inf")
    worst: Optional[dict] = None
    pair_count = 0
    for index in range(len(rows) - 1):
        first = rows[index]
        second = rows[index + 1]
        pose_a = (first[1], first[2], first[3])
        pose_b = (second[1], second[2], second[3])
        hull = _convex_hull(
            tuple(footprint.corners(*pose_a)) + tuple(footprint.corners(*pose_b))
        )
        pair_count += 1
        if len(hull) < 3:
            continue
        for ox, oy in obstacle_points:
            distance = _distance_point_to_polygon((ox, oy), hull)
            if distance < best:
                best = distance
                worst = {
                    "pair_index": index,
                    "first_pose": {
                        "x": round(first[1], 4),
                        "y": round(first[2], 4),
                        "yaw_deg": round(math.degrees(first[3]), 4),
                    },
                    "second_pose": {
                        "x": round(second[1], 4),
                        "y": round(second[2], 4),
                        "yaw_deg": round(math.degrees(second[3]), 4),
                    },
                    "obstacle": [round(ox, 4), round(oy, 4)],
                }
    return {
        "schema": REVERSE_CLEARANCE_SCHEMA + ".swept_hull",
        "status": "COMPUTED" if pair_count else "NOT_APPLICABLE",
        "method": "SAMPLED_FOOTPRINT_CONSECUTIVE_CONVEX_HULL_POINTS",
        "full_swept_volume_validated": False,
        "note": (
            "Consecutive sampled footprint poses are bounded by a convex hull; "
            "this is not a continuous full swept-volume validation."
        ),
        "sample_step_m": round(float(sample_step_m), 6),
        "pose_pair_count": pair_count,
        "min_clearance_m": (
            None if best == float("inf") else round(float(best), 4)
        ),
        "worst": worst,
    }


def evaluate_maneuver_clearance(
    maneuver: RepositionManeuver,
    *,
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    required_obstacle_clearance_m: float,
    required_boundary_clearance_m: float,
    sample_step_m: float = _DEFAULT_SAMPLE_STEP_M,
    obstacle_geometry_source: Optional[str] = None,
    dynamic_obstacle_constraint: Any = None,
) -> dict:
    reasons: list[str] = []
    warnings: list[str] = []
    obstacle_provenance = obstacle_geometry_metadata(
        obstacle_points, source=obstacle_geometry_source
    )
    rows = sample_maneuver(maneuver, step_m=float(sample_step_m))
    dynamic_check = None
    if dynamic_obstacle_constraint is not None:
        dynamic_check = dynamic_obstacle_constraint.check_poses(
            [(row[1], row[2], row[3]) for row in rows],
            footprint,
            required_clearance_m=float(required_obstacle_clearance_m),
            scope="restaging_maneuver",
        )
        reasons.extend(dynamic_check.get("reasons") or ())
    if len(bay_polygon) < 3:
        reasons.append("bay_polygon_missing")
        boundary_status = "UNKNOWN"
        min_boundary = None
    else:
        boundary_values = []
        for row in rows:
            measured = footprint_polygon_clearance(
                row[1], row[2], row[3], footprint, bay_polygon
            ).get("min_clearance_m")
            if measured is not None:
                boundary_values.append(float(measured))
        min_boundary = (
            min(boundary_values) if boundary_values else None
        )
        boundary_status = "COMPUTED" if min_boundary is not None else "UNKNOWN"
        if min_boundary is None:
            reasons.append("boundary_clearance_not_measured")
        elif min_boundary < float(required_boundary_clearance_m) - 1e-9:
            reasons.append(
                f"boundary_clearance:{min_boundary:.3f}m<"
                f"{float(required_boundary_clearance_m):.3f}m"
            )

    if not obstacle_points:
        status = "UNKNOWN"
        reasons.append("obstacle_geometry_missing")
        return {
            "schema": REVERSE_CLEARANCE_SCHEMA,
            "status": status,
            "reasons": tuple(dict.fromkeys(reasons)),
            "warnings": tuple(warnings),
            "obstacle_geometry": obstacle_provenance,
            "path_clearance": None,
            "sampled_footprint_clearance": {
                "status": "MISSING",
                "min_clearance_m": None,
            },
            "swept_hull_clearance": {
                "schema": REVERSE_CLEARANCE_SCHEMA + ".swept_hull",
                "status": "MISSING",
                "method": "SAMPLED_FOOTPRINT_CONSECUTIVE_CONVEX_HULL_POINTS",
                "full_swept_volume_validated": False,
                "min_clearance_m": None,
            },
            "boundary_clearance": {
                "status": boundary_status,
                "min_clearance_m": (
                    None if min_boundary is None else round(min_boundary, 4)
                ),
                "required_m": float(required_boundary_clearance_m),
            },
            "required_obstacle_clearance_m": float(
                required_obstacle_clearance_m
            ),
            "required_boundary_clearance_m": float(
                required_boundary_clearance_m
            ),
            "full_swept_volume_validated": False,
            "dynamic_obstacle_check": dynamic_check,
        }

    obstacle_tuples = tuple((float(p[0]), float(p[1])) for p in obstacle_points)
    sampled_values = []
    worst_sampled = None
    for row in rows:
        measured = footprint_clearance(
            row[1], row[2], row[3], footprint, obstacle_tuples
        )
        value = measured.get("min_clearance_m")
        if value is not None:
            sampled_values.append(float(value))
            if worst_sampled is None or value < worst_sampled.get(
                "min_clearance_m", float("inf")
            ):
                worst_sampled = {
                    "x": round(row[1], 4),
                    "y": round(row[2], 4),
                    "yaw_deg": round(math.degrees(row[3]), 4),
                    "min_clearance_m": float(value),
                    "worst_obstacle": measured.get("worst_obstacle"),
                    "source": "vln.parking_geometry.footprint_clearance",
                }
    sampled_min = min(sampled_values) if sampled_values else None
    path_result = path_clearance(
        maneuver.points,
        footprint,
        obstacle_tuples,
        sample_step_m=float(sample_step_m),
    )
    swept = _swept_hull_clearance(
        rows,
        footprint,
        obstacle_tuples,
        sample_step_m=float(sample_step_m),
    )
    if sampled_min is None:
        reasons.append("clearance_not_measured")
    elif sampled_min < float(required_obstacle_clearance_m) - 1e-9:
        reasons.append(
            f"obstacle_clearance:{sampled_min:.3f}m<"
            f"{float(required_obstacle_clearance_m):.3f}m"
        )
    swept_min = swept.get("min_clearance_m")
    if swept_min is not None and swept_min < float(
        required_obstacle_clearance_m
    ) - 1e-9:
        reasons.append(
            f"swept_hull_obstacle_clearance:{swept_min:.3f}m<"
            f"{float(required_obstacle_clearance_m):.3f}m"
        )
    path_min = path_result.get("min_clearance_m")
    if path_min is not None and path_min < float(
        required_obstacle_clearance_m
    ) - 1e-9:
        # Keep the existing helper result for traceability; the sampled/hull
        # checks above are the authoritative reasons.
        warnings.append(
            f"path_clearance_helper_below_threshold:{path_min:.3f}m"
        )
    status = "CLEAR" if not reasons else (
        "UNKNOWN"
        if any(
            reason in (
                "clearance_not_measured",
                "obstacle_geometry_missing",
                "bay_polygon_missing",
                "boundary_clearance_not_measured",
            )
            for reason in reasons
        )
        else "BLOCKED"
    )
    if dynamic_check is not None:
        if dynamic_check.get("status") == "UNKNOWN":
            status = "UNKNOWN"
        elif dynamic_check.get("status") == "CONFLICT":
            status = "BLOCKED"
    return {
        "schema": REVERSE_CLEARANCE_SCHEMA,
        "status": status,
        "reasons": tuple(dict.fromkeys(reasons)),
        "warnings": tuple(warnings),
        "obstacle_geometry": obstacle_provenance,
        "path_clearance": {
            "schema": REVERSE_CLEARANCE_SCHEMA + ".path_helper",
            "method": "sampled_footprint_point_obstacle_distance",
            "min_clearance_m": path_min,
            "worst_pose": path_result.get("worst_pose"),
            "sample_step_m": path_result.get("sample_step_m"),
            "sample_count": path_result.get("sample_count"),
            "obstacle_count": path_result.get("obstacle_count"),
            "full_swept_volume_validated": False,
        },
        "sampled_footprint_clearance": {
            "status": "COMPUTED" if sampled_min is not None else "MISSING",
            "min_clearance_m": (
                None if sampled_min is None else round(sampled_min, 4)
            ),
            "samples": len(rows),
            "sample_step_m": float(sample_step_m),
            "worst": worst_sampled,
            "method": "SAMPLED_FOOTPRINT_AT_VEHICLE_YAW_POSES",
        },
        "swept_hull_clearance": swept,
        "boundary_clearance": {
            "status": boundary_status,
            "min_clearance_m": (
                None if min_boundary is None else round(min_boundary, 4)
            ),
            "required_m": float(required_boundary_clearance_m),
            "method": "SAMPLED_FOOTPRINT_AGAINST_BAY_POLYGON",
        },
        "required_obstacle_clearance_m": float(required_obstacle_clearance_m),
        "required_boundary_clearance_m": float(required_boundary_clearance_m),
        "full_swept_volume_validated": False,
        "dynamic_obstacle_check": dynamic_check,
    }


def _simulate_maneuver(
    maneuver: RepositionManeuver,
    curvature_by_index: Mapping[int, float],
    *,
    reverse_speed_cap_mps: float,
    forward_speed_cap_mps: float,
    footprint: Footprint,
    obstacle_points: Sequence[tuple[float, float]],
    bay_polygon: Sequence[Sequence[float]],
    station_step_m: float = _PREVIEW_STATION_STEP_M,
) -> dict:
    x = float(maneuver.start_pose[0])
    y = float(maneuver.start_pose[1])
    yaw = float(maneuver.start_pose[2])
    max_cross = 0.0
    min_obstacle = None
    min_boundary = None
    max_primitive_position_error = 0.0
    max_primitive_heading_error = 0.0
    sim_seconds = 0.0
    steps = 0
    for index, primitive in enumerate(maneuver.primitives):
        direction = maneuver.directions[index]
        reverse = direction == DIRECTION_REVERSE
        gear_sign = -1.0 if reverse else 1.0
        speed = (
            reverse_speed_cap_mps if reverse else forward_speed_cap_mps
        )
        length = float(primitive.length_m)
        station_step = max(1e-6, float(station_step_m))
        n_steps = max(1, int(math.ceil(length / station_step)))
        ds = length / n_steps
        curvature = float(curvature_by_index.get(index, 0.0))
        for _ in range(n_steps):
            delta_yaw = curvature * gear_sign * ds
            mid_yaw = yaw + 0.5 * delta_yaw
            x_next = x + gear_sign * ds * math.cos(mid_yaw)
            y_next = y + gear_sign * ds * math.sin(mid_yaw)
            yaw = wrap_angle(yaw + delta_yaw)
            x, y = x_next, y_next
            sim_seconds += ds / speed
            steps += 1
            max_cross = max(
                max_cross,
                _point_to_polyline_distance(x, y, maneuver.points),
            )
            if obstacle_points:
                measured = footprint_clearance(
                    x, y, yaw, footprint, obstacle_points
                ).get("min_clearance_m")
                if measured is not None and (
                    min_obstacle is None or measured < min_obstacle
                ):
                    min_obstacle = float(measured)
            if len(bay_polygon) >= 3:
                measured = footprint_polygon_clearance(
                    x, y, yaw, footprint, bay_polygon
                ).get("min_clearance_m")
                if measured is not None and (
                    min_boundary is None or measured < min_boundary
                ):
                    min_boundary = float(measured)
        expected_yaw = (
            primitive.end.yaw_rad
            if not reverse
            else wrap_angle(primitive.end.yaw_rad + math.pi)
        )
        max_primitive_position_error = max(
            max_primitive_position_error,
            math.hypot(x - primitive.end.x, y - primitive.end.y),
        )
        max_primitive_heading_error = max(
            max_primitive_heading_error,
            abs(math.degrees(wrap_angle(yaw - expected_yaw))),
        )
    end_position_error = math.hypot(
        x - float(maneuver.goal_pose[0]),
        y - float(maneuver.goal_pose[1]),
    )
    end_heading_error = abs(
        math.degrees(wrap_angle(yaw - float(maneuver.goal_pose[2])))
    )
    return {
        "steps": steps,
        "sim_seconds": round(sim_seconds, 4),
        "max_cross_track_m": round(max_cross, 4),
        "max_primitive_position_error_m": round(
            max_primitive_position_error, 4
        ),
        "max_primitive_heading_error_deg": round(
            max_primitive_heading_error, 4
        ),
        "end_position_error_m": round(end_position_error, 4),
        "end_heading_error_deg": round(end_heading_error, 4),
        "end_pose": {
            "x": round(x, 4),
            "y": round(y, 4),
            "yaw_deg": round(math.degrees(yaw), 4),
        },
        "min_obstacle_clearance_m": (
            None if min_obstacle is None else round(min_obstacle, 4)
        ),
        "min_boundary_clearance_m": (
            None if min_boundary is None else round(min_boundary, 4)
        ),
    }


def preview_reverse_trajectory(
    maneuver: RepositionManeuver,
    *,
    profile: Optional[ReverseStagingProfile],
    profile_use: Optional[ReverseStagingProfileUse],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    boundary_clearance_m: float,
    uncertainty_sigma: float = 1.0,
    dt_s: float = _PREVIEW_DT_S,
    station_step_m: float = _PREVIEW_STATION_STEP_M,
) -> dict:
    reasons: list[str] = []
    warnings: list[str] = []
    has_reverse = DIRECTION_REVERSE in maneuver.directions
    base = {
        "schema": REVERSE_PREVIEW_SCHEMA,
        "model": "MEASURED_DISCRETE_CURVATURE_KINEMATIC_PLANNING_MODEL",
        "execution_validation": False,
        "long_distance_tracking_validated": False,
        "discrete_curvature_only": True,
        "interpolation_used": False,
        "note": (
            "Planning-model preview using measured discrete reverse curvature "
            "points; not a CARLA execution result and not long-distance "
            "closed-loop validation."
        ),
    }
    if not has_reverse:
        return {
            **base,
            "applicable": False,
            "ok": True,
            "status": "NOT_APPLICABLE_FORWARD_ONLY",
            "reasons": (),
            "warnings": (),
        }
    if profile is None:
        return {
            **base,
            "applicable": True,
            "ok": False,
            "status": "UNKNOWN",
            "reasons": ("reverse_profile_missing",),
            "warnings": (),
        }
    if profile_use is None or not profile_use.usable:
        reasons.append("reverse_profile_unusable")
        if profile_use is not None:
            reasons.extend(
                f"reverse_profile_unusable:{item}"
                for item in profile_use.reasons
            )
    speed_max = _finite(profile.speed_max_mps)
    speed_min = _finite(profile.speed_min_mps)
    if speed_max is None or speed_max <= 0.0:
        reasons.append("reverse_speed_scope_missing")
        reverse_speed_cap = None
    else:
        reverse_speed_cap = min(float(budget.speed_cap_mps), speed_max)
        if reverse_speed_cap <= 0.0:
            reasons.append("reverse_speed_cap_not_positive")
    forward_speed_cap = float(budget.speed_cap_mps)

    nominal: dict[int, float] = {}
    lower: dict[int, float] = {}
    upper: dict[int, float] = {}
    reverse_distance = 0.0
    for index, (primitive, direction) in enumerate(
        zip(maneuver.primitives, maneuver.directions)
    ):
        curvature = _vehicle_curvature_for_primitive(primitive, direction)
        if direction == DIRECTION_REVERSE:
            reverse_distance += float(primitive.length_m)
        if primitive.kind != "ARC" or abs(curvature) <= 1e-9:
            nominal[index] = 0.0
            lower[index] = 0.0
            upper[index] = 0.0
            continue
        if direction == DIRECTION_REVERSE:
            supported, point, reason = profile.support_for_curvature(curvature)
            if not supported or point is None:
                reasons.append(reason)
                nominal[index] = curvature
                lower[index] = curvature
                upper[index] = curvature
                continue
            command_support = profile.support_for_command(
                point.steering_command
            )
            if not command_support.supported:
                reasons.append(command_support.reason)
            sign = 1.0 if point.curvature_1_per_m >= 0.0 else -1.0
            absolute = abs(float(point.curvature_1_per_m))
            sigma = abs(float(point.curvature_stdev_1_per_m or 0.0)) * float(
                uncertainty_sigma
            )
            nominal[index] = float(point.curvature_1_per_m)
            lower[index] = sign * max(0.0, absolute - sigma)
            upper[index] = sign * (absolute + sigma)
        else:
            nominal[index] = curvature
            lower[index] = curvature
            upper[index] = curvature

    if reasons or reverse_speed_cap is None:
        return {
            **base,
            "applicable": True,
            "ok": False,
            "status": "UNKNOWN" if any(
                item.startswith(_UNKNOWN_REASON_PREFIXES) for item in reasons
            ) else "INFEASIBLE",
            "reasons": tuple(dict.fromkeys(reasons)),
            "warnings": tuple(warnings),
            "reverse_distance_m": round(reverse_distance, 4),
            "speed_cap_mps": {
                "reverse": reverse_speed_cap,
                "forward": forward_speed_cap,
                "measured_min": speed_min,
                "measured_max": speed_max,
            },
        }

    obstacle_tuples = tuple((float(p[0]), float(p[1])) for p in obstacle_points)
    scenarios = {}
    for name, curvature_map in (
        ("nominal", nominal),
        ("reverse_curvature_lower", lower),
        ("reverse_curvature_upper", upper),
    ):
        if name != "nominal" and lower == nominal and upper == nominal:
            continue
        scenarios[name] = _simulate_maneuver(
            maneuver,
            curvature_map,
            reverse_speed_cap_mps=float(reverse_speed_cap),
            forward_speed_cap_mps=forward_speed_cap,
            footprint=footprint,
            obstacle_points=obstacle_tuples,
            bay_polygon=bay_polygon,
            station_step_m=station_step_m,
        )

    scenario_reasons: list[str] = []
    for name, result in scenarios.items():
        if result["max_cross_track_m"] > float(tolerances.route_deviation_m) + 1e-9:
            scenario_reasons.append(
                f"reverse_preview_cross_track_exceeded:{name}:"
                f"{result['max_cross_track_m']:.3f}>"
                f"{float(tolerances.route_deviation_m):.3f}"
            )
        if result["end_position_error_m"] > float(tolerances.position_m) + 1e-9:
            scenario_reasons.append(
                f"reverse_preview_endpoint_position_exceeded:{name}:"
                f"{result['end_position_error_m']:.3f}>"
                f"{float(tolerances.position_m):.3f}"
            )
        if result["end_heading_error_deg"] > float(tolerances.heading_deg) + 1e-9:
            scenario_reasons.append(
                f"reverse_preview_endpoint_heading_exceeded:{name}:"
                f"{result['end_heading_error_deg']:.3f}>"
                f"{float(tolerances.heading_deg):.3f}"
            )
        if result["max_primitive_position_error_m"] > 0.25 + 1e-9:
            scenario_reasons.append(
                f"reverse_preview_primitive_position_drift:{name}:"
                f"{result['max_primitive_position_error_m']:.3f}"
            )
        if result["sim_seconds"] > float(budget.max_total_sim_seconds) + 1e-9:
            scenario_reasons.append(
                f"reverse_preview_sim_time_exceeded:{name}:"
                f"{result['sim_seconds']:.3f}>"
                f"{float(budget.max_total_sim_seconds):.3f}"
            )
        if obstacle_tuples:
            clearance = result["min_obstacle_clearance_m"]
            if clearance is None or clearance < float(
                tolerances.obstacle_clearance_m
            ) - 1e-9:
                scenario_reasons.append(
                    f"reverse_preview_obstacle_clearance_exceeded:{name}:"
                    f"{clearance}<{float(tolerances.obstacle_clearance_m):.3f}"
                )
        else:
            warnings.append("preview_obstacle_geometry_missing")
        if len(bay_polygon) >= 3:
            boundary = result["min_boundary_clearance_m"]
            if boundary is None or boundary < float(boundary_clearance_m) - 1e-9:
                scenario_reasons.append(
                    f"reverse_preview_boundary_clearance_exceeded:{name}:"
                    f"{boundary}<{float(boundary_clearance_m):.3f}"
                )
    if obstacle_tuples is not None and not obstacle_tuples:
        scenario_reasons.append("preview_obstacle_geometry_missing")

    max_measured_single = _finite(profile.max_single_motion_distance_m)
    distance_scope = "UNKNOWN"
    if max_measured_single is not None:
        if reverse_distance > max_measured_single + 1e-9:
            distance_scope = "EXCEEDS_MEASURED_SINGLE_MOTION"
            warnings.append(
                "reverse_distance_exceeds_measured_single_motion:"
                f"{reverse_distance:.3f}m>{max_measured_single:.3f}m"
            )
        else:
            distance_scope = "WITHIN_MEASURED_SINGLE_MOTION"
    else:
        warnings.append("reverse_distance_scope_unknown")

    reasons.extend(scenario_reasons)
    status = "PASS" if not reasons else (
        "UNKNOWN"
        if all(
            item.startswith(_UNKNOWN_REASON_PREFIXES)
            for item in reasons
        )
        else "INFEASIBLE"
    )
    return {
        **base,
        "applicable": True,
        "ok": not reasons,
        "status": status,
        "reasons": tuple(dict.fromkeys(reasons)),
        "warnings": tuple(dict.fromkeys(warnings)),
        "reverse_distance_m": round(reverse_distance, 4),
        "reverse_distance_scope": distance_scope,
        "max_measured_single_motion_distance_m": max_measured_single,
        "speed_cap_mps": {
            "reverse": round(float(reverse_speed_cap), 6),
            "forward": round(forward_speed_cap, 6),
            "measured_min": speed_min,
            "measured_max": speed_max,
        },
        "uncertainty_sigma": float(uncertainty_sigma),
        "curvature_points": {
            "nominal": {str(k): round(v, 9) for k, v in nominal.items()},
            "lower": {str(k): round(v, 9) for k, v in lower.items()},
            "upper": {str(k): round(v, 9) for k, v in upper.items()},
        },
        "scenarios": scenarios,
        "worst_cross_track_m": max(
            result["max_cross_track_m"] for result in scenarios.values()
        ),
        "worst_end_position_error_m": max(
            result["end_position_error_m"] for result in scenarios.values()
        ),
        "worst_end_heading_error_deg": max(
            result["end_heading_error_deg"] for result in scenarios.values()
        ),
    }


def _status_from_reasons(reasons: Sequence[str]) -> str:
    if not reasons:
        return EVALUATION_FEASIBLE
    if all(
        any(reason == prefix or reason.startswith(prefix + ":") for prefix in _UNKNOWN_REASON_PREFIXES)
        for reason in reasons
    ):
        return EVALUATION_UNKNOWN
    return EVALUATION_INFEASIBLE


def evaluate_reposition_candidate(
    maneuver: RepositionManeuver,
    *,
    profile: Optional[ReverseStagingProfile],
    profile_use: Optional[ReverseStagingProfileUse],
    forward_support_envelope_deg: Optional[float],
    forward_support_status: Optional[str] = None,
    forward_evidence_valid: bool = True,
    forward_evidence_provenance: Optional[Mapping[str, Any]] = None,
    footprint: Footprint,
    obstacle_points: Sequence[Sequence[float]],
    bay_polygon: Sequence[Sequence[float]],
    tolerances: EntryTolerances,
    budget: EntryBudget,
    boundary_clearance_m: float = 0.10,
    total_budget_m: Optional[float] = None,
    alignment_budget_m: Optional[float] = None,
    joint_budget_m: Optional[float] = None,
    entry_route_length_m: Optional[float] = None,
    obstacle_geometry_source: Optional[str] = None,
    require_preview: bool = True,
    preview_uncertainty_sigma: float = 1.0,
    dynamic_obstacle_constraint: Any = None,
) -> dict:
    """Evaluate one forward/reverse/mixed reposition maneuver."""

    reasons: list[str] = []
    warnings: list[str] = []
    direction_class = maneuver_direction_class(maneuver)
    has_reverse = DIRECTION_REVERSE in maneuver.directions
    continuity_reasons = validate_topology_continuity(maneuver)
    reasons.extend(continuity_reasons)
    support = evaluate_direction_support(
        maneuver,
        profile=profile,
        profile_use=profile_use,
        forward_support_envelope_deg=forward_support_envelope_deg,
        forward_support_status=forward_support_status,
        forward_evidence_valid=forward_evidence_valid,
    )
    reasons.extend(support["reasons"])

    rows = sample_maneuver(maneuver)
    endpoint_position_error = math.hypot(
        maneuver.points[-1][0] - maneuver.goal_pose[0],
        maneuver.points[-1][1] - maneuver.goal_pose[1],
    )
    endpoint_heading_error = abs(
        math.degrees(wrap_angle(rows[-1][3] - maneuver.goal_pose[2]))
    )
    if endpoint_position_error > _ENDPOINT_POSITION_TOL_M + 1e-9:
        reasons.append(
            f"endpoint_position:{endpoint_position_error:.3f}m>"
            f"{_ENDPOINT_POSITION_TOL_M:.3f}m"
        )
    if endpoint_heading_error > _ENDPOINT_HEADING_TOL_DEG + 1e-9:
        reasons.append(
            f"endpoint_heading:{endpoint_heading_error:.3f}deg>"
            f"{_ENDPOINT_HEADING_TOL_DEG:.3f}deg"
        )

    clearance = evaluate_maneuver_clearance(
        maneuver,
        footprint=footprint,
        obstacle_points=obstacle_points,
        bay_polygon=bay_polygon,
        required_obstacle_clearance_m=float(tolerances.obstacle_clearance_m),
        required_boundary_clearance_m=float(boundary_clearance_m),
        obstacle_geometry_source=obstacle_geometry_source,
        dynamic_obstacle_constraint=dynamic_obstacle_constraint,
    )
    reasons.extend(clearance["reasons"])
    warnings.extend(clearance.get("warnings") or ())

    preview = None
    if has_reverse:
        if require_preview:
            preview = preview_reverse_trajectory(
                maneuver,
                profile=profile,
                profile_use=profile_use,
                tolerances=tolerances,
                budget=budget,
                footprint=footprint,
                obstacle_points=obstacle_points,
                bay_polygon=bay_polygon,
                boundary_clearance_m=float(boundary_clearance_m),
                uncertainty_sigma=preview_uncertainty_sigma,
            )
            # Missing obstacle geometry is already recorded by clearance; keep the
            # preview reason once for traceability.
            for reason in preview.get("reasons") or ():
                if reason not in reasons:
                    reasons.append(reason)
            warnings.extend(preview.get("warnings") or ())
        else:
            preview = {
                "schema": REVERSE_PREVIEW_SCHEMA,
                "model": "MEASURED_DISCRETE_CURVATURE_KINEMATIC_PLANNING_MODEL",
                "execution_validation": False,
                "long_distance_tracking_validated": False,
                "discrete_curvature_only": True,
                "interpolation_used": False,
                "applicable": True,
                "executed": False,
                "ok": False,
                "status": "UNKNOWN",
                "reasons": ("reverse_preview_not_evaluated",),
                "warnings": (),
            }
            reasons.append("reverse_preview_not_evaluated")

    total_budget = (
        float(budget.max_total_distance_m)
        if total_budget_m is None
        else float(total_budget_m)
    )
    alignment_budget = (
        6.0
        if alignment_budget_m is None
        else float(alignment_budget_m)
    )
    budget_result = {
        "total_budget_m": total_budget,
        "alignment_budget_m": alignment_budget,
        "joint_budget_m": (
            total_budget + alignment_budget
            if joint_budget_m is None
            else float(joint_budget_m)
        ),
        "reposition_path_length_m": round(
            float(maneuver.path_length_m), 4
        ),
        "entry_route_length_m": (
            None if entry_route_length_m is None else round(float(entry_route_length_m), 4)
        ),
        "entry_route_length_checked": entry_route_length_m is not None,
        "reasons": [],
    }
    if entry_route_length_m is None:
        budget_result["status"] = "ENTRY_LENGTH_PENDING"
        if float(maneuver.path_length_m) > total_budget + 1e-9:
            reason = (
                f"reposition_budget:{float(maneuver.path_length_m):.3f}m>"
                f"{total_budget:.3f}m"
            )
            reasons.append(reason)
            budget_result["reasons"].append(reason)
        if budget_result["reasons"]:
            budget_result["status"] = "EXCEEDED"
    else:
        budget_result["status"] = "WITHIN_BUDGET"
        planned_total = float(maneuver.path_length_m) + float(entry_route_length_m)
        budget_result["planned_total_m"] = round(planned_total, 4)
        if float(entry_route_length_m) > total_budget + 1e-9:
            reason = (
                f"entry_route_budget:{float(entry_route_length_m):.3f}m>"
                f"{total_budget:.3f}m"
            )
            reasons.append(reason)
            budget_result["reasons"].append(reason)
        if float(maneuver.path_length_m) > total_budget + 1e-9:
            reason = (
                f"reposition_budget:{float(maneuver.path_length_m):.3f}m>"
                f"{total_budget:.3f}m"
            )
            reasons.append(reason)
            budget_result["reasons"].append(reason)
        if planned_total > budget_result["joint_budget_m"] + 1e-9:
            reason = (
                f"joint_budget:{planned_total:.3f}m>"
                f"{budget_result['joint_budget_m']:.3f}m"
            )
            reasons.append(reason)
            budget_result["reasons"].append(reason)
        if budget_result["reasons"]:
            budget_result["status"] = "EXCEEDED"

    reverse_distance = sum(
        float(primitive.length_m)
        for primitive, direction in zip(
            maneuver.primitives, maneuver.directions
        )
        if direction == DIRECTION_REVERSE
    )
    status = _status_from_reasons(reasons)
    primitive_sequence = []
    for index, (primitive, direction) in enumerate(
        zip(maneuver.primitives, maneuver.directions)
    ):
        curvature = _vehicle_curvature_for_primitive(primitive, direction)
        primitive_sequence.append(
            {
                "index": index,
                "kind": primitive.kind,
                "direction": direction,
                "length_m": round(float(primitive.length_m), 6),
                "vehicle_curvature_1_per_m": round(curvature, 9),
                "radius_m": (
                    None
                    if primitive.radius_m is None
                    else round(float(primitive.radius_m), 6)
                ),
                "primitive_gear_metadata": getattr(primitive, "gear", None),
                "start": primitive.start.to_metadata(),
                "end": primitive.end.to_metadata(),
            }
        )

    return {
        "schema": REVERSE_EVALUATION_SCHEMA,
        "maneuver_id": maneuver.maneuver_id,
        "topology": maneuver.topology,
        "direction_class": direction_class,
        "directions": list(maneuver.directions),
        "gear_sequence": list(maneuver.gear_sequence),
        "gear_transitions": int(maneuver.gear_transitions),
        "cusp_poses": [
            {
                "x": round(float(pose[0]), 4),
                "y": round(float(pose[1]), 4),
                "yaw_deg": round(math.degrees(float(pose[2])), 4),
            }
            for pose in maneuver.cusp_poses
        ],
        "topology_continuity": {
            "ok": not continuity_reasons,
            "reasons": list(continuity_reasons),
            "direction_class": direction_class,
            "directions": list(maneuver.directions),
            "gear_sequence": list(maneuver.gear_sequence),
            "gear_transitions": int(maneuver.gear_transitions),
            "cusp_count": len(maneuver.cusp_poses),
            "checked": (
                "primitive_order",
                "motion_direction_frame",
                "gear_transition",
                "cusp_position",
                "cusp_heading",
                "vehicle_heading_continuity",
            ),
        },
        "primitive_sequence": primitive_sequence,
        "measured_response_compatibility": support,
        "endpoint": {
            "start_pose": {
                "x": round(float(maneuver.start_pose[0]), 4),
                "y": round(float(maneuver.start_pose[1]), 4),
                "yaw_deg": round(math.degrees(float(maneuver.start_pose[2])), 4),
            },
            "goal_pose": {
                "x": round(float(maneuver.goal_pose[0]), 4),
                "y": round(float(maneuver.goal_pose[1]), 4),
                "yaw_deg": round(math.degrees(float(maneuver.goal_pose[2])), 4),
            },
            "sampled_end_pose": {
                "x": round(float(rows[-1][1]), 4),
                "y": round(float(rows[-1][2]), 4),
                "yaw_deg": round(math.degrees(float(rows[-1][3])), 4),
            },
            "position_error_m": round(endpoint_position_error, 4),
            "heading_error_deg": round(endpoint_heading_error, 4),
        },
        "clearance": clearance,
        "preview": preview,
        "budget": budget_result,
        "path_length_m": round(float(maneuver.path_length_m), 4),
        "reverse_distance_m": round(reverse_distance, 4),
        "status": status,
        "feasible": status == EVALUATION_FEASIBLE,
        "reasons": tuple(dict.fromkeys(reasons)),
        "warnings": tuple(dict.fromkeys(warnings)),
        "planning_only": bool(has_reverse),
        "execution_ready": False,
        "reverse_execution_ready": False,
        "staging_execution_ready": False,
        "forward_evidence_provenance": dict(forward_evidence_provenance or {}),
        "profile": None if profile is None else {
            "profile_id": profile.profile_id,
            "source_run_id": profile.source_run_id,
            "qualification_status": profile.qualification_status,
            "envelope_status": profile.envelope_status,
            "measurement_scope": MEASURED_SUBSET_ONLY,
            "vehicle_configuration_hash": profile.vehicle_configuration_hash,
            "vehicle_type_id": profile.vehicle_type_id,
            "source_digest": profile.source_digest,
        },
        "profile_use": None if profile_use is None else profile_use.to_metadata(),
        "obstacle_geometry": clearance.get("obstacle_geometry"),
        "dynamic_obstacle_check": clearance.get("dynamic_obstacle_check"),
        "non_claims": [
            "Planning evaluation only; no CARLA motion executed.",
            "Reverse preview is a measured-curvature planning model, not execution validation.",
            "Sampled footprint/hull clearance is not full swept-volume validation.",
            "execution_ready is always False for this evaluator.",
        ],
    }


def apply_entry_route_budget(
    evaluation: Mapping[str, Any],
    *,
    entry_route_length_m: Optional[float],
    total_budget_m: float,
    alignment_budget_m: float = 6.0,
    joint_budget_m: Optional[float] = None,
) -> dict:
    """Attach the final Entry-route-aware budget check after Entry evaluation."""

    output = dict(evaluation)
    reasons = list(output.get("reasons") or ())
    budget = dict(output.get("budget") or {})
    total_budget = float(total_budget_m)
    alignment_budget = float(alignment_budget_m)
    joint_limit = (
        total_budget + alignment_budget
        if joint_budget_m is None
        else float(joint_budget_m)
    )
    budget.update(
        {
            "total_budget_m": total_budget,
            "alignment_budget_m": alignment_budget,
            "joint_budget_m": joint_limit,
            "entry_route_length_m": (
                None
                if entry_route_length_m is None
                else round(float(entry_route_length_m), 4)
            ),
            "entry_route_length_checked": entry_route_length_m is not None,
            "reasons": [],
        }
    )
    if entry_route_length_m is None:
        budget["status"] = "ENTRY_ROUTE_FEASIBILITY_UNAVAILABLE"
        for reason in reasons:
            if reason.startswith(
                ("reposition_budget:", "entry_route_budget:", "joint_budget:")
            ):
                budget["reasons"].append(reason)
        if budget["reasons"]:
            budget["status"] = "EXCEEDED"
        output["budget"] = budget
        return output
    path_length = float(output.get("path_length_m") or 0.0)
    planned_total = path_length + float(entry_route_length_m)
    budget["planned_total_m"] = round(planned_total, 4)
    budget["status"] = "WITHIN_BUDGET"
    # Recompute the three budget reasons cleanly (do not duplicate old ones).
    reasons = [
        reason
        for reason in reasons
        if not reason.startswith(
            ("reposition_budget:", "entry_route_budget:", "joint_budget:")
        )
    ]
    budget_reasons: list[str] = []
    if float(entry_route_length_m) > total_budget + 1e-9:
        budget_reasons.append(
            f"entry_route_budget:{float(entry_route_length_m):.3f}m>"
            f"{total_budget:.3f}m"
        )
    if path_length > total_budget + 1e-9:
        budget_reasons.append(
            f"reposition_budget:{path_length:.3f}m>{total_budget:.3f}m"
        )
    if planned_total > joint_limit + 1e-9:
        budget_reasons.append(
            f"joint_budget:{planned_total:.3f}m>{joint_limit:.3f}m"
        )
    reasons.extend(budget_reasons)
    budget["reasons"] = budget_reasons
    if budget_reasons:
        budget["status"] = "EXCEEDED"
    output["budget"] = budget
    output["reasons"] = tuple(dict.fromkeys(reasons))
    output["status"] = _status_from_reasons(output["reasons"])
    output["feasible"] = output["status"] == EVALUATION_FEASIBLE
    return output
