"""CAP-SIM-LOOP-13-C1-R3: joint Alignment-Entry terminal planning.

Replaces the fixed-Alignment-reference deadlock with a bounded search for
terminal poses that are simultaneously:

* reachable by a production Reposition plan from the real current pose;
* Entry-feasible from the terminal pose with direction-resolved steering
  evidence;
* inside the Alignment acceptance envelope (with relocation metadata only
  changing reference/region, never identity/tolerances/bay geometry);
* clear of static and dynamic obstacles along the complete route;
* within the unchanged Entry(15 m) + Alignment(6 m) distance envelope.

Everything here is pure planning: no CARLA, Kernel, Session, Permit or motion.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from types import SimpleNamespace
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.entry_reachability import (
    EVIDENCE_MODE_LIVE,
    LAYER_FEASIBLE,
    LAYER_INFEASIBLE,
    LAYER_UNKNOWN,
    MOTION_FORWARD,
    MOTION_REVERSE,
    SteeringEvidenceExpectation,
    SteeringModel,
    TURN_LEFT,
    TURN_RIGHT,
    directional_required_steer_support,
    evaluate_steering_evidence_validity,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.production_reposition import (
    plan_production_reposition,
    production_reposition_target,
)
from vln.carla.reposition_maneuvers import (
    DEFAULT_ALIGNMENT_BUDGET_M,
    build_reposition_phases,
    sample_maneuver,
)
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE, wrap_angle
from vln.parking.entry import EntryBudget

__all__ = [
    "JOINT_TERMINAL_PLAN_SCHEMA",
    "JointTerminalSearchSpec",
    "generate_joint_terminal_poses",
    "relocate_alignment_target",
    "maneuver_directional_demand",
    "plan_joint_terminal",
]

JOINT_TERMINAL_PLAN_SCHEMA = "vln.carla.joint_terminal_plan.v1"


@dataclass(frozen=True)
class JointTerminalSearchSpec:
    """Explicit bounded search space for terminal x/y/yaw candidates."""

    lateral_offsets_m: tuple[float, ...] = (0.0, -0.3, 0.3, -0.6, 0.6)
    longitudinal_offsets_m: tuple[float, ...] = (
        0.0,
        0.3,
        0.6,
        0.9,
        1.2,
        1.5,
    )
    heading_offsets_deg: tuple[float, ...] = (0.0, -5.0, 5.0)
    max_poses: int = 30
    radius_factors: Optional[tuple[float, ...]] = None
    include_alignment_replan: bool = False
    stop_at_reference_if_feasible: bool = True
    adaptive_refinement: bool = True
    coarse_fraction: float = 0.65

    def to_metadata(self) -> dict:
        return {
            "lateral_offsets_m": list(self.lateral_offsets_m),
            "longitudinal_offsets_m": list(self.longitudinal_offsets_m),
            "heading_offsets_deg": list(self.heading_offsets_deg),
            "resolution_m": 0.3,
            "heading_resolution_deg": 5.0,
            "max_poses": int(self.max_poses),
            "radius_factors": (
                None
                if self.radius_factors is None
                else list(self.radius_factors)
            ),
            "include_alignment_replan": bool(self.include_alignment_replan),
            "stop_at_reference_if_feasible": bool(
                self.stop_at_reference_if_feasible
            ),
            "adaptive_refinement": bool(self.adaptive_refinement),
            "coarse_fraction": round(float(self.coarse_fraction), 4),
            "coverage_note": (
                "coarse-to-fine bounded grid around the measured Alignment "
                "reference: reference first, then offset-box extremes/zeros "
                "(lateral +/-0.6 m, up-route 0..1.5 m, heading +/-5 deg), "
                "then interior offsets; optional adaptive midpoint refinement "
                "around the best partial candidate; not a claim of global "
                "scene coverage"
            ),
        }


def generate_joint_terminal_poses(
    *,
    reference_xy: Sequence[float],
    reference_heading_rad: float,
    spec: JointTerminalSearchSpec,
    current_pose: Optional[Sequence[float]] = None,
) -> list[dict]:
    """Generate the bounded terminal pose grid, nearest-first to the ego."""

    reference = (float(reference_xy[0]), float(reference_xy[1]))
    heading = float(reference_heading_rad)
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    poses: list[dict] = []
    seen: set[tuple[float, float, float]] = set()
    for heading_offset in spec.heading_offsets_deg:
        pose_heading = heading + math.radians(float(heading_offset))
        for longitudinal in spec.longitudinal_offsets_m:
            for lateral in spec.lateral_offsets_m:
                x = reference[0] + left[0] * lateral - forward[0] * longitudinal
                y = reference[1] + left[1] * lateral - forward[1] * longitudinal
                key = (round(x, 4), round(y, 4), round(pose_heading, 4))
                if key in seen:
                    continue
                seen.add(key)
                distance = None
                if current_pose is not None:
                    distance = math.hypot(
                        x - float(current_pose[0]),
                        y - float(current_pose[1]),
                    )
                poses.append(
                    {
                        "pose": (x, y, pose_heading),
                        "x": round(x, 4),
                        "y": round(y, 4),
                        "yaw_rad": round(pose_heading, 6),
                        "yaw_deg": round(math.degrees(pose_heading), 4),
                        "lateral_offset_m": round(float(lateral), 4),
                        "up_route_offset_m": round(float(longitudinal), 4),
                        "heading_offset_deg": round(float(heading_offset), 4),
                        "distance_from_current_m": (
                            None if distance is None else round(distance, 4)
                        ),
                    }
                )
    if current_pose is not None:
        max_lat = max((abs(float(v)) for v in spec.lateral_offsets_m), default=0.0)
        max_lon = max(
            (abs(float(v)) for v in spec.longitudinal_offsets_m), default=0.0
        )
        max_head = max(
            (abs(float(v)) for v in spec.heading_offsets_deg), default=0.0
        )

        def _axis_level(value: float, axis_max: float) -> int:
            if abs(value) <= 1e-9:
                return 0
            if axis_max > 0.0 and abs(abs(value) - axis_max) <= 1e-9:
                return 1
            return 2

        def _coarse_to_fine_key(row: dict) -> tuple:
            lat = float(row["lateral_offset_m"])
            lon = float(row["up_route_offset_m"])
            head = float(row["heading_offset_deg"])
            levels = (
                _axis_level(lat, max_lat),
                _axis_level(lon, max_lon),
                _axis_level(head, max_head),
            )
            is_reference = (
                abs(lat) <= 1e-9 and abs(lon) <= 1e-9 and abs(head) <= 1e-9
            )
            has_fine_axis = any(level == 2 for level in levels)
            return (
                0 if is_reference else 1,
                1 if has_fine_axis else 0,
                float(row["distance_from_current_m"] or 0.0),
                abs(head),
                abs(lat),
                lon,
            )

        poses.sort(key=_coarse_to_fine_key)
    return poses


def relocate_alignment_target(
    target: Any,
    pose: Sequence[float],
    *,
    path_points: Sequence[Sequence[float]] = (),
) -> Any:
    """Create the Alignment target at a joint terminal pose.

    Identity, bay geometry, footprint and tolerances are unchanged; only the
    reference/terminal pose and the allowed region (covering the approach
    path) move.  This mirrors the existing Alignment recovery relocation.
    """

    x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
    xs = [x]
    ys = [y]
    for point in path_points or ():
        xs.append(float(point[0]))
        ys.append(float(point[1]))
    updates = {
        "reference_xy": (x, y),
        "reference_heading_rad": yaw,
        "approach_terminal_xy": (x, y),
        "region_x_min": min(float(getattr(target, "region_x_min", x)), min(xs) - 0.75),
        "region_x_max": max(float(getattr(target, "region_x_max", x)), max(xs) + 0.75),
        "region_y_min": float(getattr(target, "region_y_min", y)),
        "region_y_max": max(float(getattr(target, "region_y_max", y)), max(ys) + 0.75),
        "source": (
            str(getattr(target, "source", "measured_target"))
            + " | joint Alignment-Entry terminal pose relocated from the "
            "bounded production search (identity, tolerances and bay boundary "
            "unchanged; region extended over the measured path only)"
        ),
    }
    try:
        return replace(target, **updates)
    except Exception:  # noqa: BLE001 - SimpleNamespace fixture fallback
        data = dict(getattr(target, "__dict__", {}))
        data.update(updates)
        return SimpleNamespace(**data)


def maneuver_directional_demand(
    maneuver: Any,
    *,
    wheelbase_m: float = WHEELBASE,
) -> dict:
    """Describe forward left/right and reverse steering demands of a maneuver."""

    forward_left = 0.0
    forward_right = 0.0
    reverse_left = 0.0
    reverse_right = 0.0
    reverse_arc_unmapped = False
    for primitive in getattr(maneuver, "primitives", ()) or ():
        try:
            required = float(primitive.required_steer_deg(float(wheelbase_m)))
        except Exception:  # noqa: BLE001
            required = 0.0
        if required <= 1e-9:
            continue
        gear = str(getattr(primitive, "gear", "FORWARD")).upper()
        steer_direction = str(
            getattr(primitive, "steer_direction", "STRAIGHT")
        ).upper()
        if gear == MOTION_REVERSE:
            reverse_arc_unmapped = True
            if steer_direction == TURN_LEFT:
                reverse_left = max(reverse_left, required)
            elif steer_direction == TURN_RIGHT:
                reverse_right = max(reverse_right, required)
        elif steer_direction == TURN_LEFT:
            forward_left = max(forward_left, required)
        elif steer_direction == TURN_RIGHT:
            forward_right = max(forward_right, required)
    return {
        "forward_left_required_steer_deg": round(forward_left, 4),
        "forward_right_required_steer_deg": round(forward_right, 4),
        "reverse_left_required_steer_deg": round(reverse_left, 4),
        "reverse_right_required_steer_deg": round(reverse_right, 4),
        "reverse_arc_unmapped_for_directional_evidence": bool(
            reverse_arc_unmapped
        ),
        "max_forward_required_steer_deg": round(
            max(forward_left, forward_right), 4
        ),
        "max_reverse_required_steer_deg": round(
            max(reverse_left, reverse_right), 4
        ),
    }


def _maneuver_pose_samples(maneuver: Any) -> list[tuple[float, float, float]]:
    try:
        rows = sample_maneuver(maneuver)
    except Exception:  # noqa: BLE001
        return []
    return [(row[1], row[2], row[3]) for row in rows]


def _entry_route_pose_samples(
    points: Sequence[Sequence[float]],
) -> list[tuple[float, float, float]]:
    poses: list[tuple[float, float, float]] = []
    if len(points) < 2:
        return poses
    for index, point in enumerate(points):
        x, y = float(point[0]), float(point[1])
        if index < len(points) - 1:
            yaw = math.atan2(
                float(points[index + 1][1]) - y,
                float(points[index + 1][0]) - x,
            )
        else:
            yaw = math.atan2(
                y - float(points[index - 1][1]),
                x - float(points[index - 1][0]),
            )
        poses.append((x, y, yaw))
    return poses


def _default_entry_evaluator(**kwargs: Any) -> Any:
    from vln.parking.entry_recovery import evaluate_entry_start_feasibility

    return evaluate_entry_start_feasibility(**kwargs)


def _evidence_directional_check(
    evidence: Any,
    *,
    demands: Mapping[str, Any],
    model: SteeringModel,
) -> dict:
    """Check forward directional demands; reverse arcs stay UNKNOWN.

    Missing demand geometry (for example an Entry route without usable
    points) is UNKNOWN, never a zero-demand FEASIBLE.
    """

    resolutions: dict[str, Any] = {}
    if demands.get("route_geometry_available") is False:
        geometry_reasons = list(
            demands.get("route_geometry_reasons")
            or ("entry_route_points_missing",)
        )
        for key in ("forward_left", "forward_right"):
            resolutions[key] = {
                "status": LAYER_UNKNOWN,
                "required_steer_deg": None,
                "support_envelope_deg": None,
                "qualified": False,
                "reasons": list(geometry_reasons),
            }
        return {
            "status": LAYER_UNKNOWN,
            "resolutions": resolutions,
            "reasons": list(dict.fromkeys(geometry_reasons)),
            "route_geometry_available": False,
        }
    statuses: list[str] = []
    reasons: list[str] = []
    for turn, key in (
        (TURN_LEFT, "forward_left"),
        (TURN_RIGHT, "forward_right"),
    ):
        raw_required = demands.get(f"{key}_required_steer_deg")
        if raw_required is None:
            resolutions[key] = {
                "status": LAYER_UNKNOWN,
                "required_steer_deg": None,
                "support_envelope_deg": None,
                "qualified": False,
                "reasons": ["directional_required_steer_unavailable"],
            }
            statuses.append(LAYER_UNKNOWN)
            reasons.append("directional_required_steer_unavailable")
            continue
        required = float(raw_required)
        resolution = directional_required_steer_support(
            evidence,
            motion_mode=MOTION_FORWARD,
            turn_direction=turn,
            required_steer_deg=required,
            model=model,
        )
        resolution_detail = resolution.get("resolution") or {}
        qualified = (
            True
            if required <= 1e-9
            else bool(resolution_detail.get("qualified") is True)
        )
        resolutions[key] = {
            "status": resolution["status"],
            "required_steer_deg": round(required, 4),
            "support_envelope_deg": resolution.get("support_envelope_deg"),
            "qualified": bool(qualified),
            "reasons": list(resolution.get("reasons") or ()),
        }
        if required > 1e-9:
            statuses.append(resolution["status"])
            reasons.extend(str(item) for item in (resolution.get("reasons") or ()))
    if demands.get("reverse_arc_unmapped_for_directional_evidence"):
        statuses.append(LAYER_UNKNOWN)
        reasons.append(
            "reverse_arc_directional_steering_evidence_unknown:"
            "reverse_steering_sign_unmeasured"
        )
    if any(status == LAYER_INFEASIBLE for status in statuses):
        status = LAYER_INFEASIBLE
    elif any(status == LAYER_UNKNOWN for status in statuses):
        status = LAYER_UNKNOWN
    else:
        status = LAYER_FEASIBLE
    return {
        "status": status,
        "resolutions": resolutions,
        "reasons": list(dict.fromkeys(reasons)),
        "route_geometry_available": True,
    }


def _entry_route_directional_demand(
    points: Sequence[Sequence[float]],
    directions: Sequence[str],
    *,
    model: SteeringModel,
) -> dict:
    """Compute left/right curvature demand of an Entry route polyline.

    Missing, empty, non-finite or single-point route geometry returns UNKNOWN
    demand (required steer None), never zero steering demand and FEASIBLE.
    A valid two-point straight segment has a real zero-curvature demand.
    """

    def _unavailable(reason: str) -> dict:
        return {
            "route_geometry_available": False,
            "route_geometry_reasons": [reason],
            "forward_left_required_steer_deg": None,
            "forward_right_required_steer_deg": None,
            "reverse_left_required_steer_deg": None,
            "reverse_right_required_steer_deg": None,
            "reverse_arc_unmapped_for_directional_evidence": False,
            "max_forward_required_steer_deg": None,
            "max_reverse_required_steer_deg": None,
        }

    if not points:
        return _unavailable("entry_route_points_missing")
    coerced: list[tuple[float, float]] = []
    try:
        for index, point in enumerate(points):
            if len(point) < 2:
                return _unavailable(
                    f"entry_route_point_invalid:{index}"
                )
            x = float(point[0])
            y = float(point[1])
            if not (math.isfinite(x) and math.isfinite(y)):
                return _unavailable(
                    f"entry_route_point_non_finite:{index}"
                )
            coerced.append((x, y))
    except (TypeError, ValueError, IndexError):
        return _unavailable("entry_route_points_invalid")
    if len(coerced) < 2:
        return _unavailable("entry_route_points_insufficient")
    left_curv = 0.0
    right_curv = 0.0
    for index in range(1, len(coerced) - 1):
        prev, cur, nxt = (
            coerced[index - 1],
            coerced[index],
            coerced[index + 1],
        )
        incoming = math.atan2(cur[1] - prev[1], cur[0] - prev[0])
        outgoing = math.atan2(nxt[1] - cur[1], nxt[0] - cur[0])
        delta = wrap_angle(outgoing - incoming)
        if abs(delta) <= 1e-9:
            continue
        a = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        b = math.hypot(nxt[0] - cur[0], nxt[1] - cur[1])
        c = math.hypot(nxt[0] - prev[0], nxt[1] - prev[1])
        if a <= 1e-9 or b <= 1e-9 or c <= 1e-9:
            continue
        area2 = abs(
            (cur[0] - prev[0]) * (nxt[1] - prev[1])
            - (cur[1] - prev[1]) * (nxt[0] - prev[0])
        )
        if area2 <= 1e-12:
            continue
        radius = (a * b * c) / (2.0 * area2)
        if not math.isfinite(radius) or radius <= 1e-9:
            continue
        curvature = 1.0 / radius
        if delta > 0.0:
            left_curv = max(left_curv, curvature)
        else:
            right_curv = max(right_curv, curvature)
    motion_directions = {
        str(item or "").upper() for item in (directions or ("FORWARD",))
    }
    has_reverse = MOTION_REVERSE in motion_directions
    forward_left = (
        0.0 if left_curv <= 1e-9 else model.required_steer_deg(left_curv)
    )
    forward_right = (
        0.0 if right_curv <= 1e-9 else model.required_steer_deg(right_curv)
    )
    return {
        "route_geometry_available": True,
        "route_geometry_reasons": [],
        "forward_left_required_steer_deg": round(forward_left, 4),
        "forward_right_required_steer_deg": round(forward_right, 4),
        "reverse_arc_unmapped_for_directional_evidence": bool(
            has_reverse and (left_curv > 1e-9 or right_curv > 1e-9)
        ),
        "max_forward_required_steer_deg": round(
            max(forward_left, forward_right), 4
        ),
        "max_reverse_required_steer_deg": 0.0,
    }


def _dimension(status: str, reasons: Sequence[str] = (), **extra: Any) -> dict:
    return {
        "status": str(status),
        "reasons": list(dict.fromkeys(str(item) for item in reasons if str(item))),
        **extra,
    }


def _generate_refinement_rows(
    *,
    reference_xy: Sequence[float],
    reference_heading_rad: float,
    spec: JointTerminalSearchSpec,
    anchors: Sequence[Mapping[str, Any]],
    existing_keys: set[tuple[float, float, float]],
    current_pose: Optional[Sequence[float]],
) -> list[dict]:
    """Generate midpoint refinement poses around the best partial anchors."""

    reference = (float(reference_xy[0]), float(reference_xy[1]))
    heading = float(reference_heading_rad)
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    lat_axis = sorted({float(v) for v in spec.lateral_offsets_m})
    lon_axis = sorted({float(v) for v in spec.longitudinal_offsets_m})
    head_axis = sorted({float(v) for v in spec.heading_offsets_deg})

    def _midpoints(anchor: float, axis: Sequence[float]) -> list[float]:
        values: list[float] = []
        for value in axis:
            midpoint = (anchor + value) / 2.0
            if abs(midpoint - anchor) <= 1e-9:
                continue
            if any(abs(midpoint - item) <= 1e-9 for item in axis):
                continue
            if abs(midpoint) <= 1e-9:
                continue
            values.append(midpoint)
        return values

    rows: list[dict] = []
    keys = set(existing_keys)
    for anchor in anchors:
        anchor_lat = float(anchor["lateral_offset_m"])
        anchor_lon = float(anchor["up_route_offset_m"])
        anchor_head = float(anchor["heading_offset_deg"])
        candidates = [
            (mid, anchor_lon, anchor_head, "lateral")
            for mid in _midpoints(anchor_lat, lat_axis)
        ] + [
            (anchor_lat, mid, anchor_head, "longitudinal")
            for mid in _midpoints(anchor_lon, lon_axis)
        ] + [
            (anchor_lat, anchor_lon, mid, "heading")
            for mid in _midpoints(anchor_head, head_axis)
        ]
        for lat, lon, head, axis in candidates[:6]:
            pose_heading = heading + math.radians(float(head))
            x = reference[0] + left[0] * lat - forward[0] * lon
            y = reference[1] + left[1] * lat - forward[1] * lon
            key = (round(x, 4), round(y, 4), round(pose_heading, 4))
            if key in keys:
                continue
            keys.add(key)
            distance = None
            if current_pose is not None:
                distance = math.hypot(
                    x - float(current_pose[0]),
                    y - float(current_pose[1]),
                )
            rows.append(
                {
                    "pose": (x, y, pose_heading),
                    "x": round(x, 4),
                    "y": round(y, 4),
                    "yaw_rad": round(pose_heading, 6),
                    "yaw_deg": round(math.degrees(pose_heading), 4),
                    "lateral_offset_m": round(float(lat), 4),
                    "up_route_offset_m": round(float(lon), 4),
                    "heading_offset_deg": round(float(head), 4),
                    "distance_from_current_m": (
                        None if distance is None else round(distance, 4)
                    ),
                    "adaptive_refinement_axis": axis,
                    "anchor_candidate_id": anchor.get("candidate_id"),
                }
            )
    return rows


def _candidate_id(index: int, pose: Mapping[str, Any]) -> str:
    return (
        f"joint_{index:02d}_lat{float(pose['lateral_offset_m']):+.2f}_"
        f"lon{float(pose['up_route_offset_m']):.2f}_"
        f"h{float(pose['heading_offset_deg']):+.1f}"
    )


def plan_joint_terminal(
    *,
    current_pose: Sequence[float],
    current_state: Mapping[str, Any],
    start_source: str,
    target: Any,
    steering_evidence: Any,
    evidence_validity: Any = None,
    evidence_now_utc: Any = None,
    evidence_expectation: Optional[SteeringEvidenceExpectation] = None,
    scene_evidence: Optional[Mapping[str, Any]] = None,
    dynamic_obstacle_constraint: Any = None,
    live_obstacle_points: Optional[Sequence[Sequence[float]]] = None,
    scene_snapshot_id: Optional[str] = None,
    search_spec: Optional[JointTerminalSearchSpec] = None,
    total_budget_m: Optional[float] = None,
    alignment_budget_m: float = DEFAULT_ALIGNMENT_BUDGET_M,
    wheelbase_m: float = WHEELBASE,
    max_steer_rad: float = MAX_STEER_EFF,
    max_candidates: int = 640,
    entry_evaluator: Optional[Callable[..., Any]] = None,
    reposition_planner: Optional[Callable[..., Any]] = None,
) -> dict:
    """Jointly search terminal poses for Reposition + Alignment + Entry."""

    spec = search_spec or JointTerminalSearchSpec()
    entry_eval = entry_evaluator or _default_entry_evaluator
    reposition_plan = reposition_planner or plan_production_reposition
    model = SteeringModel(
        wheelbase_m=float(wheelbase_m),
        max_steer_deg=math.degrees(float(max_steer_rad)),
        command_limit=float(
            SteeringModel.from_production().command_limit
        ),
    )
    total_budget = float(
        EntryBudget().max_total_distance_m
        if total_budget_m is None
        else total_budget_m
    )
    joint_budget = float(total_budget + float(alignment_budget_m))
    expectation = evidence_expectation
    if expectation is None and steering_evidence is not None:
        vehicle = getattr(steering_evidence, "vehicle", None)
        map_name = getattr(steering_evidence, "map_name", None)
        if vehicle and map_name:
            expectation = SteeringEvidenceExpectation(
                vehicle_id=str(vehicle), map_name=str(map_name)
            )
    validity = evidence_validity
    if validity is None and steering_evidence is not None:
        validity = evaluate_steering_evidence_validity(
            steering_evidence,
            mode=EVIDENCE_MODE_LIVE,
            expectation=expectation,
            now_utc=evidence_now_utc,
        )
    base_target = target
    if live_obstacle_points is not None:
        base_target = production_reposition_target(
            target,
            obstacle_points=tuple(
                (float(point[0]), float(point[1]))
                for point in live_obstacle_points
            ),
            scene_snapshot_id=str(scene_snapshot_id or "joint_terminal_scene"),
        )
    reference = getattr(base_target, "reference_xy", None)
    heading = getattr(base_target, "reference_heading_rad", None)
    if reference is None or heading is None:
        return {
            "schema": JOINT_TERMINAL_PLAN_SCHEMA,
            "status": "UNKNOWN",
            "ok": False,
            "reason": "NO_FEASIBLE_JOINT_TERMINAL:target_reference_missing",
            "reasons": ["target_reference_missing"],
            "selected": None,
            "candidates": [],
            "candidate_count": 0,
            "search_space": spec.to_metadata(),
        }
    poses = generate_joint_terminal_poses(
        reference_xy=reference,
        reference_heading_rad=float(heading),
        spec=spec,
        current_pose=current_pose,
    )
    evidence_live = bool(
        validity is not None
        and getattr(validity, "live_eligible", False) is True
    )
    evidence_reasons = list(getattr(validity, "reasons", ()) or ())
    directional = getattr(steering_evidence, "directional_evidence", None)
    if directional is None:
        directional = getattr(steering_evidence, "directional_evidence", None)
    directional_present = directional is not None
    # Production calibration evidence always carries directional_evidence.
    # Legacy/synthetic fixtures without it keep their historical pooled scope;
    # they can never populate a missing directional entry.
    identity_ok = bool(
        steering_evidence is not None
        and (
            getattr(steering_evidence, "quality", None)
            == "REAL_CARLA_INFERRED_FROM_YAW"
            or (not directional_present and validity is not None)
        )
    )
    candidate_rows: list[dict] = []
    feasible_rows: list[dict] = []
    planning_rows: list[dict] = []
    rejection_counts: dict[str, int] = {}
    budget = max(0, int(spec.max_poses))
    initial_cut = budget
    if spec.adaptive_refinement and budget > 1:
        initial_cut = min(
            budget - 1,
            max(1, int(math.ceil(budget * float(spec.coarse_fraction)))),
        )
    evaluation_queue = list(poses)
    initial_done = False
    adaptive_refinement_added = 0
    existing_pose_keys = {
        (round(float(row["x"]), 4), round(float(row["y"]), 4), round(float(row["pose"][2]), 4))
        for row in poses
    }
    while len(candidate_rows) < budget:
        if not initial_done and (
            len(candidate_rows) >= initial_cut or not evaluation_queue
        ):
            initial_done = True
            if (
                spec.adaptive_refinement
                and not feasible_rows
                and not planning_rows
                and candidate_rows
            ):
                anchors = sorted(
                    candidate_rows,
                    key=lambda item: (
                        0
                        if item["dimensions"]["PHYSICAL_FEASIBILITY"]["status"]
                        == LAYER_FEASIBLE
                        else 1,
                        0
                        if item["dimensions"]["GEOMETRIC_FEASIBILITY"]["status"]
                        == LAYER_FEASIBLE
                        else 1,
                    ),
                )[:2]
                refinement_rows = _generate_refinement_rows(
                    reference_xy=reference,
                    reference_heading_rad=float(heading),
                    spec=spec,
                    anchors=anchors,
                    existing_keys=existing_pose_keys,
                    current_pose=current_pose,
                )
                if refinement_rows:
                    evaluation_queue = refinement_rows + evaluation_queue
                    adaptive_refinement_added += len(refinement_rows)
                    existing_pose_keys.update(
                        (
                            round(float(item["x"]), 4),
                            round(float(item["y"]), 4),
                            round(float(item["pose"][2]), 4),
                        )
                        for item in refinement_rows
                    )
        if not evaluation_queue:
            break
        row = evaluation_queue.pop(0)
        index = len(candidate_rows)
        pose = row["pose"]
        candidate_id = _candidate_id(index, row)
        candidate_target = relocate_alignment_target(
            base_target, pose, path_points=()
        )
        audit: dict[str, Any] = {
            "candidate_id": candidate_id,
            "pose": {
                "x": row["x"],
                "y": row["y"],
                "yaw_rad": row["yaw_rad"],
                "yaw_deg": row["yaw_deg"],
            },
            "lateral_offset_m": row["lateral_offset_m"],
            "up_route_offset_m": row["up_route_offset_m"],
            "heading_offset_deg": row["heading_offset_deg"],
            "distance_from_current_m": row["distance_from_current_m"],
            "entry": None,
            "reposition": None,
            "alignment": None,
            "directional_evidence": None,
            "dimensions": {},
            "status": "UNKNOWN",
            "rejection_class": None,
            "reasons": [],
        }
        entry_geometry_status = LAYER_UNKNOWN
        entry_geometry_reasons: list[str] = []
        entry_physical_status = LAYER_UNKNOWN
        entry_physical_reasons: list[str] = []
        entry_dynamic: dict[str, Any] = {
            "status": "NOT_PROVIDED",
            "reasons": [],
        }
        entry_dynamic_checked = False
        entry_dynamic_failed = False
        entry_dir_demand: dict[str, Any] = {
            "route_geometry_available": False,
            "route_geometry_reasons": ["entry_route_points_unavailable"],
            "forward_left_required_steer_deg": None,
            "forward_right_required_steer_deg": None,
            "reverse_arc_unmapped_for_directional_evidence": False,
            "max_forward_required_steer_deg": None,
            "max_reverse_required_steer_deg": None,
        }
        entry_dir_check: dict[str, Any] = {
            "status": LAYER_UNKNOWN,
            "resolutions": {},
            "reasons": ["entry_evaluation_unavailable"],
            "route_geometry_available": False,
        }
        entry_meta: dict[str, Any] = {}
        entry: Any = None
        route_points = None
        route_directions: tuple[str, ...] = ("FORWARD",)
        entry_execution_ready: Any = False
        entry_evidence_status: Any = "UNAVAILABLE"
        entry_gate_ok = False
        entry_gate_reasons: list[str] = []
        entry_evaluation_failed = False

        # 1. Entry geometry evaluation (no motion). Directional evidence or
        #    validity is a separate dimension and never short-circuits the
        #    geometric/physical route audit.
        try:
            entry = entry_eval(
                target=candidate_target,
                pose=pose,
                closed_loop_evidence=steering_evidence,
                evidence_validity=validity,
                evidence_expectation=expectation,
                require_fresh_evidence=True,
                include_alignment_replan=bool(spec.include_alignment_replan),
                evidence_now_utc=evidence_now_utc,
                geometry_evaluation_regardless_of_evidence=True,
            )
        except Exception as error:  # noqa: BLE001 - fail closed per candidate
            entry_evaluation_failed = True
            entry_geometry_status = LAYER_INFEASIBLE
            entry_geometry_reasons = [
                f"entry_evaluation_error:{type(error).__name__}:{error}"
            ]
            audit["entry"] = {
                "ok": False,
                "reasons": list(entry_geometry_reasons),
            }
        if entry is not None:
            try:
                entry_meta = entry.to_metadata()
            except Exception:  # noqa: BLE001 - metadata must not crash planner
                entry_meta = {}
            route_points = getattr(entry, "selected_route_points", None)
            route_directions = getattr(
                entry, "selected_route_directions", None
            ) or ("FORWARD",)
            entry_dir_demand = _entry_route_directional_demand(
                route_points or (), route_directions, model=model
            )
            entry_dir_check = (
                _evidence_directional_check(
                    steering_evidence,
                    demands=entry_dir_demand,
                    model=model,
                )
                if directional_present
                else {
                    "status": LAYER_FEASIBLE,
                    "resolutions": {},
                    "reasons": [],
                    "route_geometry_available": bool(
                        entry_dir_demand.get("route_geometry_available")
                    ),
                    "legacy_pooled_scope": "ABSENT_LEGACY",
                }
            )
            entry_meta["directional_demand"] = entry_dir_demand
            entry_meta["directional_check"] = entry_dir_check
            audit["entry"] = entry_meta
            audit["directional_evidence"] = {
                "entry": entry_dir_check,
                "reposition": None,
                "has_directional_evidence": directional_present,
            }
            entry_reasons = [
                str(item) for item in (getattr(entry, "reasons", ()) or ())
            ]
            candidate_reason_text: list[str] = []
            for state_row in entry_meta.get("candidate_states") or ():
                if isinstance(state_row, Mapping):
                    candidate_reason_text.extend(
                        str(item)
                        for item in (state_row.get("reasons") or ())
                    )
            all_entry_reasons = list(
                dict.fromkeys([*entry_reasons, *candidate_reason_text])
            )
            selection_status = getattr(entry, "selection_status", None)
            if selection_status is None:
                selection_status = entry_meta.get("selection_status")
            if selection_status in (
                "SELECTED",
                "INFEASIBLE",
                "UNKNOWN",
            ):
                if selection_status == "SELECTED":
                    entry_geometry_status = LAYER_FEASIBLE
                elif selection_status == "INFEASIBLE":
                    entry_geometry_status = LAYER_INFEASIBLE
                    entry_geometry_reasons = all_entry_reasons[:12]
                else:
                    entry_geometry_status = LAYER_UNKNOWN
                    entry_geometry_reasons = all_entry_reasons[:12]
            else:
                lower_reasons = " ".join(all_entry_reasons).lower()
                has_route_points = bool(
                    route_points is not None and len(route_points) >= 2
                )
                if bool(getattr(entry, "ok", False)) is True:
                    entry_geometry_status = LAYER_FEASIBLE
                elif any(
                    token in lower_reasons
                    for token in (
                        "entry_geometry",
                        "geometry",
                        "clearance",
                        "no_candidate",
                        "not_inside",
                        "corridor",
                    )
                ):
                    entry_geometry_status = LAYER_INFEASIBLE
                    entry_geometry_reasons = all_entry_reasons[:12]
                elif any(
                    token in lower_reasons
                    for token in (
                        "directional",
                        "evidence",
                        "closed_loop",
                        "execution_ready",
                        "not_execution_ready",
                    )
                ) and has_route_points:
                    entry_geometry_status = LAYER_FEASIBLE
                else:
                    entry_geometry_status = LAYER_UNKNOWN
                    entry_geometry_reasons = all_entry_reasons[:12] or [
                        "entry_route_geometry_unknown"
                    ]
            if (
                entry_geometry_status != LAYER_FEASIBLE
                and not entry_geometry_reasons
            ):
                entry_geometry_reasons = all_entry_reasons[:12]

            # Entry physical feasibility is independent of evidence too.
            reachability_meta = getattr(entry, "reachability", None)
            if not isinstance(reachability_meta, Mapping):
                reachability_meta = entry_meta.get("reachability")
            if isinstance(reachability_meta, Mapping) and (
                reachability_meta.get("physical_steering_status") is not None
                or reachability_meta.get("command_mapping_status") is not None
            ):
                phys_parts = [
                    str(
                        reachability_meta.get("physical_steering_status")
                        or LAYER_UNKNOWN
                    ),
                    str(
                        reachability_meta.get("command_mapping_status")
                        or LAYER_UNKNOWN
                    ),
                ]
                if LAYER_INFEASIBLE in phys_parts:
                    entry_physical_status = LAYER_INFEASIBLE
                elif all(part == LAYER_FEASIBLE for part in phys_parts):
                    entry_physical_status = LAYER_FEASIBLE
                else:
                    entry_physical_status = LAYER_UNKNOWN
                if entry_physical_status != LAYER_FEASIBLE:
                    entry_physical_reasons = [
                        str(item)
                        for item in (reachability_meta.get("reasons") or ())
                        if any(
                            token in str(item).lower()
                            for token in (
                                "steer",
                                "command",
                                "kinematic",
                                "radius",
                            )
                        )
                    ][:8]
            else:
                required_entry_steer = getattr(
                    entry, "required_steer_deg", None
                )
                if required_entry_steer is None:
                    entry_physical_status = (
                        LAYER_FEASIBLE
                        if entry_geometry_status == LAYER_FEASIBLE
                        else LAYER_UNKNOWN
                    )
                else:
                    try:
                        required_entry = float(required_entry_steer)
                    except (TypeError, ValueError):
                        required_entry = float("nan")
                    if not math.isfinite(required_entry):
                        entry_physical_status = LAYER_UNKNOWN
                        entry_physical_reasons = [
                            "entry_required_steer_invalid"
                        ]
                    elif required_entry > float(model.max_steer_deg) + 1e-9:
                        entry_physical_status = LAYER_INFEASIBLE
                        entry_physical_reasons = [
                            "required_steer_exceeds_physical_limit:"
                            f"{required_entry:.3f}>{float(model.max_steer_deg):.3f}"
                        ]
                    elif (
                        required_entry
                        > float(model.max_commandable_steer_deg) + 1e-9
                    ):
                        entry_physical_status = LAYER_INFEASIBLE
                        entry_physical_reasons = [
                            "required_command_exceeds_clamp:"
                            f"{required_entry:.3f}>{float(model.max_commandable_steer_deg):.3f}"
                        ]
                    else:
                        entry_physical_status = LAYER_FEASIBLE

            entry_execution_ready = getattr(entry, "execution_ready", None)
            entry_evidence_status = getattr(entry, "evidence_status", None)
            entry_gate_ok = bool(
                getattr(entry, "ok", False) is True
                and entry_execution_ready is not False
                and entry_evidence_status in (None, "VALID")
            )
            if not entry_gate_ok:
                entry_gate_reasons = [
                    item
                    for item in all_entry_reasons
                    if any(
                        token in str(item).lower()
                        for token in (
                            "directional",
                            "evidence",
                            "closed_loop",
                            "execution_ready",
                            "ready",
                        )
                    )
                ]
                if not entry_gate_reasons:
                    entry_gate_reasons = all_entry_reasons[:12] or [
                        "entry_not_execution_ready"
                    ]

            # Entry route dynamic obstacle check (complete route poses).
            route_poses_for_dynamic = _entry_route_pose_samples(
                route_points or ()
            )
            if dynamic_obstacle_constraint is not None and route_poses_for_dynamic:
                entry_dynamic_checked = True
                try:
                    entry_dynamic = dynamic_obstacle_constraint.check_poses(
                        route_poses_for_dynamic,
                        base_target.footprint,
                        required_clearance_m=float(
                            base_target.tolerances.obstacle_clearance_m
                        ),
                        scope="joint_entry_route",
                        candidate_id=candidate_id,
                    )
                except Exception as error:  # noqa: BLE001
                    entry_dynamic = {
                        "status": "UNKNOWN",
                        "reasons": [
                            f"entry_dynamic_check_error:{type(error).__name__}:{error}"
                        ],
                    }
            elif dynamic_obstacle_constraint is not None and (
                directional_present or route_points is not None
            ):
                entry_dynamic_checked = True
                entry_dynamic = {
                    "status": "UNKNOWN",
                    "reasons": [
                        "entry_route_geometry_unavailable_for_dynamic_check"
                    ],
                }
            if entry_dynamic_checked and (
                entry_dynamic.get("status") != "CLEAR"
                or entry_dynamic.get("trusted") is not True
            ):
                entry_dynamic_failed = True
            if isinstance(audit.get("entry"), dict):
                audit["entry"]["dynamic_obstacle_check"] = entry_dynamic

        # 2. Reposition geometry/physical evaluation from the real current
        #    pose (kinematics, swept hull, static/dynamic clearance, budget
        #    and terminal error). Evidence/direction is evaluated separately.
        rep_geometry_status = LAYER_UNKNOWN
        rep_geometry_reasons: list[str] = []
        rep_explicit_failure_class: Optional[str] = None
        rep_physical_status = LAYER_UNKNOWN
        rep_physical_reasons: list[str] = []
        rep_dynamic_infeasible = False
        rep_dynamic_unknown = False
        selected_meta: dict[str, Any] = {}
        rep_meta: dict[str, Any] = {}
        maneuver: Any = None
        maneuver_demand: dict[str, Any] = {
            "forward_left_required_steer_deg": 0.0,
            "forward_right_required_steer_deg": 0.0,
            "reverse_arc_unmapped_for_directional_evidence": False,
            "max_forward_required_steer_deg": 0.0,
            "max_reverse_required_steer_deg": 0.0,
        }
        rep_dir_check: dict[str, Any] = {
            "status": LAYER_UNKNOWN,
            "resolutions": {},
            "reasons": ["reposition_not_evaluated"],
        }
        entry_route_length_value = (
            getattr(entry, "route_length_m", None)
            if entry is not None
            else None
        )
        entry_route_length_ok = False
        if entry_route_length_value is not None:
            try:
                entry_route_length_float = float(entry_route_length_value)
                entry_route_length_ok = bool(
                    math.isfinite(entry_route_length_float)
                    and entry_route_length_float > 0.0
                )
            except (TypeError, ValueError):
                entry_route_length_ok = False
        if not entry_route_length_ok:
            rep_geometry_status = LAYER_UNKNOWN
            rep_geometry_reasons = ["entry_route_length_unavailable"]
        else:
            try:
                reposition_kwargs = dict(
                    start_state=dict(current_state),
                    start_source=start_source,
                    target=candidate_target,
                    steering_evidence=steering_evidence,
                    evidence_validity=validity,
                    entry_route_length_m=float(entry_route_length_value),
                    scene_evidence=dict(scene_evidence or {}),
                    dynamic_obstacle_constraint=dynamic_obstacle_constraint,
                    require_dynamic_constraint=True,
                    goal_source="joint_alignment_terminal_pose",
                    goal_pose=pose,
                    goal_id=candidate_id,
                    total_budget_m=total_budget,
                    alignment_budget_m=float(alignment_budget_m),
                    wheelbase_m=float(wheelbase_m),
                    max_steer_rad=float(max_steer_rad),
                    max_candidates=int(max_candidates),
                    geometry_evaluation_only=True,
                )
                if spec.radius_factors is not None:
                    reposition_kwargs["radius_factors"] = spec.radius_factors
                reposition = reposition_plan(**reposition_kwargs)
            except Exception as error:  # noqa: BLE001
                rep_geometry_status = LAYER_INFEASIBLE
                rep_geometry_reasons = [
                    f"reposition_planning_error:{type(error).__name__}:{error}"
                ]
                rep_explicit_failure_class = "REPOSITION"
                rep_meta = {
                    "ok": False,
                    "reasons": list(rep_geometry_reasons),
                }
                audit["reposition"] = rep_meta
            else:
                rep_meta = (
                    reposition.to_metadata()
                    if hasattr(reposition, "to_metadata")
                    else dict(reposition or {})
                )
                rep_ok = bool(
                    getattr(reposition, "ok", None) is True
                    if not isinstance(reposition, Mapping)
                    else reposition.get("ok") is True
                )
                selected_meta = rep_meta.get("selected") or {}
                try:
                    plan_obj = getattr(reposition, "plan", None)
                    if (
                        plan_obj is not None
                        and getattr(plan_obj, "selected", None) is not None
                    ):
                        maneuver = plan_obj.selected.maneuver
                except Exception:  # noqa: BLE001
                    maneuver = None
                maneuver_demand = (
                    maneuver_directional_demand(
                        maneuver, wheelbase_m=wheelbase_m
                    )
                    if maneuver is not None
                    else {
                        "forward_left_required_steer_deg": 0.0,
                        "forward_right_required_steer_deg": 0.0,
                        "reverse_arc_unmapped_for_directional_evidence": False,
                        "max_forward_required_steer_deg": 0.0,
                        "max_reverse_required_steer_deg": 0.0,
                    }
                )
                rep_dir_check = (
                    _evidence_directional_check(
                        steering_evidence,
                        demands=maneuver_demand,
                        model=model,
                    )
                    if directional_present
                    else {
                        "status": LAYER_FEASIBLE,
                        "resolutions": {},
                        "reasons": [],
                        "legacy_pooled_scope": "ABSENT_LEGACY",
                    }
                )
                rep_meta["directional_demand"] = maneuver_demand
                rep_meta["directional_check"] = rep_dir_check
                audit["reposition"] = rep_meta
                if rep_ok:
                    rep_geometry_status = LAYER_FEASIBLE
                    if dynamic_obstacle_constraint is not None:
                        rep_dyn = (
                            (selected_meta.get("swept_hull") or {}).get(
                                "dynamic_obstacle_check"
                            )
                            or {}
                        )
                        if (
                            rep_dyn.get("status") != "CLEAR"
                            or rep_dyn.get("trusted") is not True
                        ):
                            rep_dyn_reasons = list(
                                rep_dyn.get("reasons")
                                or ["reposition_dynamic_not_clear"]
                            )
                            if rep_dyn.get("status") == "UNKNOWN":
                                rep_dynamic_unknown = True
                                rep_geometry_status = LAYER_UNKNOWN
                            else:
                                rep_dynamic_infeasible = True
                                rep_geometry_status = LAYER_INFEASIBLE
                            rep_geometry_reasons = rep_dyn_reasons[:8]
                            rep_explicit_failure_class = "DYNAMIC"
                else:
                    rep_geometry_status = LAYER_INFEASIBLE
                    reasons = list(
                        rep_meta.get("reasons")
                        or (
                            rep_meta.get("failure_reason")
                            and [rep_meta.get("failure_reason")]
                        )
                        or ()
                    )
                    rep_geometry_reasons = reasons[:12]
                    text = " ".join(str(item).lower() for item in reasons)
                    if any(
                        token in text
                        for token in (
                            "dynamic",
                            "obstacle_collision",
                            "dynamic_obstacle",
                        )
                    ):
                        rep_dynamic_infeasible = True
                        rep_explicit_failure_class = "DYNAMIC"
                    elif any(
                        token in text
                        for token in (
                            "directional",
                            "requires_reverse",
                            "evidence_gap",
                            "support",
                        )
                    ):
                        rep_explicit_failure_class = "DIRECTIONAL_EVIDENCE"
                    elif any(
                        token in text for token in ("budget", "distance")
                    ):
                        rep_explicit_failure_class = "BUDGET"
                    elif any(
                        token in text
                        for token in (
                            "terminal_out_of_tolerance",
                            "endpoint",
                            "heading",
                        )
                    ):
                        rep_explicit_failure_class = "ALIGNMENT"
                    else:
                        rep_explicit_failure_class = "REPOSITION"
                # Reposition physical steering / command feasibility.
                rep_required_steer = selected_meta.get("required_steer_deg")
                if rep_required_steer is None and maneuver is not None:
                    rep_required_steer = (
                        maneuver_demand.get("max_forward_required_steer_deg")
                        or maneuver_demand.get(
                            "max_reverse_required_steer_deg"
                        )
                    )
                if rep_required_steer is None:
                    rep_physical_status = (
                        LAYER_FEASIBLE if rep_ok else LAYER_UNKNOWN
                    )
                else:
                    try:
                        rep_required_float = float(rep_required_steer)
                    except (TypeError, ValueError):
                        rep_required_float = float("nan")
                    if not math.isfinite(rep_required_float):
                        rep_physical_status = LAYER_UNKNOWN
                        rep_physical_reasons = [
                            "reposition_required_steer_invalid"
                        ]
                    elif (
                        rep_required_float
                        > float(model.max_steer_deg) + 1e-9
                    ):
                        rep_physical_status = LAYER_INFEASIBLE
                        rep_physical_reasons = [
                            "required_steer_exceeds_physical_limit:"
                            f"{rep_required_float:.3f}>{float(model.max_steer_deg):.3f}"
                        ]
                    elif (
                        rep_required_float
                        > float(model.max_commandable_steer_deg) + 1e-9
                    ):
                        rep_physical_status = LAYER_INFEASIBLE
                        rep_physical_reasons = [
                            "required_command_exceeds_clamp:"
                            f"{rep_required_float:.3f}>{float(model.max_commandable_steer_deg):.3f}"
                        ]
                    else:
                        rep_physical_status = LAYER_FEASIBLE
        if isinstance(audit.get("directional_evidence"), dict):
            audit["directional_evidence"]["reposition"] = rep_dir_check
        else:
            audit["directional_evidence"] = {
                "entry": entry_dir_check,
                "reposition": rep_dir_check,
                "has_directional_evidence": directional_present,
            }

        # 3. Budget + Alignment tolerance closure at the relocated pose.
        reposition_length = float(
            selected_meta.get("path_length_m")
            or (selected_meta.get("maneuver") or {}).get("path_length_m")
            or 0.0
        )
        entry_length = 0.0
        try:
            entry_length = float(entry_route_length_value or 0.0)
        except (TypeError, ValueError):
            entry_length = 0.0
        total_length = reposition_length + entry_length
        terminal_error = selected_meta.get("terminal_error_m") or {}
        alignment_error_m = abs(
            float(terminal_error.get("position_error_m") or 0.0)
        )
        alignment_heading_error = abs(
            float(terminal_error.get("heading_deg") or 0.0)
        )
        alignment_ok = bool(
            bool(selected_meta)
            and alignment_error_m
            <= math.hypot(
                float(base_target.tolerances.lateral_m),
                float(base_target.tolerances.longitudinal_m),
            )
            + 1e-6
            and alignment_heading_error
            <= float(base_target.tolerances.heading_deg) + 1e-6
        )
        if selected_meta:
            alignment_status = (
                LAYER_FEASIBLE if alignment_ok else LAYER_INFEASIBLE
            )
            alignment_reasons = (
                []
                if alignment_ok
                else ["terminal_pose_outside_alignment_tolerance"]
            )
        else:
            alignment_status = LAYER_UNKNOWN
            alignment_reasons = ["reposition_terminal_pose_unavailable"]
        within_joint_budget = bool(total_length <= joint_budget + 1e-6)
        if selected_meta:
            budget_status = (
                LAYER_FEASIBLE if within_joint_budget else LAYER_INFEASIBLE
            )
            budget_reasons = (
                []
                if within_joint_budget
                else [
                    f"joint_budget_exceeded:{total_length:.3f}>{joint_budget:.3f}"
                ]
            )
        else:
            budget_status = LAYER_UNKNOWN
            budget_reasons = ["reposition_length_unavailable"]
        audit["alignment"] = {
            "ok": alignment_ok,
            "terminal_reference": audit["pose"],
            "predicted_terminal_error_m": round(alignment_error_m, 4),
            "predicted_terminal_heading_error_deg": round(
                alignment_heading_error, 4
            ),
            "correction_required": bool(
                alignment_error_m > 1e-3 or alignment_heading_error > 1e-3
            ),
            "reposition_path_length_m": round(reposition_length, 4),
            "entry_route_length_m": round(entry_length, 4),
            "total_route_length_m": round(total_length, 4),
            "joint_budget_m": round(joint_budget, 4),
            "within_joint_budget": within_joint_budget,
        }

        # 4. Independent five-dimension evaluation. Every dimension is
        #    computed for every candidate; none short-circuits another.
        geom_infeasible = False
        geom_unknown = False
        geom_reasons: list[str] = []
        if entry_geometry_status == LAYER_INFEASIBLE:
            geom_infeasible = True
            geom_reasons.extend(
                entry_geometry_reasons or ["entry_geometry_infeasible"]
            )
        elif entry_geometry_status == LAYER_UNKNOWN:
            geom_unknown = True
            geom_reasons.extend(
                entry_geometry_reasons or ["entry_geometry_unknown"]
            )
        entry_dynamic_infeasible = False
        entry_dynamic_unknown = False
        if entry_dynamic_checked:
            if (
                entry_dynamic.get("status") != "CLEAR"
                or entry_dynamic.get("trusted") is not True
            ):
                dyn_reasons = list(
                    entry_dynamic.get("reasons")
                    or ["dynamic_obstacle_not_clear"]
                )
                if entry_dynamic.get("status") == "UNKNOWN":
                    entry_dynamic_unknown = True
                    geom_unknown = True
                else:
                    entry_dynamic_infeasible = True
                    geom_infeasible = True
                geom_reasons.extend(dyn_reasons[:8])
        if rep_geometry_status == LAYER_INFEASIBLE:
            geom_infeasible = True
            geom_reasons.extend(
                rep_geometry_reasons or ["reposition_geometry_infeasible"]
            )
        elif rep_geometry_status == LAYER_UNKNOWN:
            geom_unknown = True
            geom_reasons.extend(
                rep_geometry_reasons or ["reposition_geometry_unknown"]
            )
        if alignment_status == LAYER_INFEASIBLE:
            geom_infeasible = True
            geom_reasons.extend(alignment_reasons)
        elif alignment_status == LAYER_UNKNOWN:
            geom_unknown = True
            geom_reasons.extend(alignment_reasons)
        if budget_status == LAYER_INFEASIBLE:
            geom_infeasible = True
            geom_reasons.extend(budget_reasons)
        elif budget_status == LAYER_UNKNOWN:
            geom_unknown = True
            geom_reasons.extend(budget_reasons)
        geom_status = (
            LAYER_INFEASIBLE
            if geom_infeasible
            else (LAYER_UNKNOWN if geom_unknown else LAYER_FEASIBLE)
        )

        phys_reasons = [
            *entry_physical_reasons,
            *rep_physical_reasons,
        ]
        if (
            entry_physical_status == LAYER_INFEASIBLE
            or rep_physical_status == LAYER_INFEASIBLE
        ):
            phys_status = LAYER_INFEASIBLE
        elif (
            entry_physical_status == LAYER_UNKNOWN
            or rep_physical_status == LAYER_UNKNOWN
        ):
            phys_status = LAYER_UNKNOWN
        else:
            phys_status = LAYER_FEASIBLE

        directional_statuses = [
            str(entry_dir_check.get("status") or LAYER_UNKNOWN),
            str(rep_dir_check.get("status") or LAYER_UNKNOWN),
        ]
        directional_reasons = [
            *[str(item) for item in entry_dir_check.get("reasons") or ()],
            *[str(item) for item in rep_dir_check.get("reasons") or ()],
        ]
        if LAYER_INFEASIBLE in directional_statuses:
            directional_status = LAYER_INFEASIBLE
        elif LAYER_UNKNOWN in directional_statuses:
            directional_status = LAYER_UNKNOWN
        else:
            directional_status = LAYER_FEASIBLE

        sufficiency_reasons: list[str] = []
        if steering_evidence is None:
            sufficiency_status = LAYER_UNKNOWN
            sufficiency_reasons = ["steering_evidence_missing"]
        elif validity is None:
            sufficiency_status = LAYER_UNKNOWN
            sufficiency_reasons = ["steering_evidence_validity_unavailable"]
        elif not evidence_live or not identity_ok:
            sufficiency_status = LAYER_UNKNOWN
            sufficiency_reasons = [
                "steering_evidence_not_live_eligible:"
                + (",".join(evidence_reasons) or "unavailable")
            ]
            if not identity_ok:
                sufficiency_reasons.append(
                    "steering_evidence_identity_unverified"
                )
        elif not directional_present:
            # Legacy/synthetic fixtures without directional_evidence keep
            # their historical pooled scope; they never populate a missing
            # directional entry.
            sufficiency_status = LAYER_FEASIBLE
        elif entry_dir_demand.get("route_geometry_available") is False:
            sufficiency_status = LAYER_UNKNOWN
            sufficiency_reasons = list(
                entry_dir_demand.get("route_geometry_reasons")
                or ["entry_route_points_missing"]
            )
        else:
            unqualified: list[str] = []
            for check in (entry_dir_check, rep_dir_check):
                for key, resolution in (
                    (check.get("resolutions") or {}).items()
                ):
                    required_value = resolution.get("required_steer_deg")
                    if (
                        required_value is not None
                        and float(required_value) > 1e-9
                        and not resolution.get("qualified", False)
                    ):
                        unqualified.extend(
                            str(item)
                            for item in (
                                resolution.get("reasons")
                                or [f"directional_evidence_unqualified:{key}"]
                            )
                        )
            if unqualified:
                sufficiency_status = LAYER_UNKNOWN
                sufficiency_reasons = unqualified
            else:
                sufficiency_status = LAYER_FEASIBLE

        prior_statuses = [
            geom_status,
            phys_status,
            directional_status,
            sufficiency_status,
        ]
        prior_reasons = [
            *geom_reasons,
            *phys_reasons,
            *directional_reasons,
            *sufficiency_reasons,
        ]
        authorized = False
        if LAYER_INFEASIBLE in prior_statuses:
            auth_status = LAYER_INFEASIBLE
            auth_reasons = list(dict.fromkeys(prior_reasons))[:12]
        elif LAYER_UNKNOWN in prior_statuses:
            auth_status = LAYER_UNKNOWN
            auth_reasons = list(dict.fromkeys(prior_reasons))[:12]
        elif (
            entry_gate_ok
            and entry_execution_ready is not False
            and entry_evidence_status in (None, "VALID")
        ):
            auth_status = LAYER_FEASIBLE
            authorized = True
            auth_reasons = []
        else:
            auth_status = LAYER_UNKNOWN
            auth_reasons = list(entry_gate_reasons or ["entry_not_execution_ready"])
        audit["dimensions"] = {
            "GEOMETRIC_FEASIBILITY": _dimension(geom_status, geom_reasons),
            "PHYSICAL_FEASIBILITY": _dimension(phys_status, phys_reasons),
            "DIRECTIONAL_CAPABILITY": _dimension(
                directional_status, directional_reasons
            ),
            "EVIDENCE_SUFFICIENCY": _dimension(
                sufficiency_status, sufficiency_reasons
            ),
            "EXECUTION_AUTHORIZATION": _dimension(
                auth_status,
                auth_reasons,
                authorized=authorized,
            ),
        }

        all_dimensions = [
            geom_status,
            phys_status,
            directional_status,
            sufficiency_status,
            auth_status,
        ]
        if LAYER_INFEASIBLE in all_dimensions:
            audit["status"] = "REJECTED"
        elif all(item == LAYER_FEASIBLE for item in all_dimensions):
            audit["status"] = "FEASIBLE"
        else:
            audit["status"] = "UNKNOWN"

        rejection_class: Optional[str] = None
        if audit["status"] != "FEASIBLE":
            if LAYER_INFEASIBLE in all_dimensions:
                if entry_geometry_status == LAYER_INFEASIBLE:
                    rejection_class = "ENTRY"
                elif (
                    entry_dynamic_infeasible
                    or rep_dynamic_infeasible
                    or rep_explicit_failure_class == "DYNAMIC"
                ):
                    rejection_class = "DYNAMIC"
                elif alignment_status == LAYER_INFEASIBLE:
                    rejection_class = "ALIGNMENT"
                elif budget_status == LAYER_INFEASIBLE:
                    rejection_class = "BUDGET"
                elif rep_geometry_status == LAYER_INFEASIBLE:
                    rejection_class = (
                        rep_explicit_failure_class or "REPOSITION"
                    )
                elif entry_physical_status == LAYER_INFEASIBLE:
                    rejection_class = "ENTRY"
                elif rep_physical_status == LAYER_INFEASIBLE:
                    rejection_class = "REPOSITION"
                elif directional_status == LAYER_INFEASIBLE:
                    rejection_class = "DIRECTIONAL_EVIDENCE"
                else:
                    rejection_class = "REPOSITION"
            else:
                if (
                    directional_status != LAYER_FEASIBLE
                    or sufficiency_status != LAYER_FEASIBLE
                    or auth_status != LAYER_FEASIBLE
                ):
                    rejection_class = "DIRECTIONAL_EVIDENCE"
                elif geom_status != LAYER_FEASIBLE:
                    rejection_class = "ENTRY"
                elif phys_status != LAYER_FEASIBLE:
                    rejection_class = "ENTRY"
                else:
                    rejection_class = "REPOSITION"
            audit["rejection_class"] = rejection_class
            audit["reasons"] = list(
                dict.fromkeys(
                    [
                        *geom_reasons,
                        *phys_reasons,
                        *directional_reasons,
                        *sufficiency_reasons,
                        *(
                            auth_reasons
                            if auth_status != LAYER_FEASIBLE
                            else []
                        ),
                    ]
                )
            )[:12]
        else:
            audit["rejection_class"] = None
            audit["reasons"] = []

        planning_feasible = bool(
            geom_status == LAYER_FEASIBLE
            and phys_status == LAYER_FEASIBLE
        )
        stop_at_reference = False
        if planning_feasible:
            static_clearance = selected_meta.get("swept_hull") or {}
            obstacle_clearance = float(
                static_clearance.get("obstacle_clearance_m")
                if static_clearance.get("obstacle_clearance_m") is not None
                else (
                    getattr(entry, "min_obstacle_clearance_m", None) or 0.0
                )
            )
            entry_clearance = float(
                getattr(entry, "min_obstacle_clearance_m", None) or 0.0
            )
            min_static_clearance = min(obstacle_clearance, entry_clearance)
            support_margins: list[float] = []
            for check in (entry_dir_check, rep_dir_check):
                for resolution in (check.get("resolutions") or {}).values():
                    if (
                        resolution.get("required_steer_deg") is not None
                        and float(resolution["required_steer_deg"]) > 1e-9
                        and resolution.get("support_envelope_deg") is not None
                    ):
                        support_margins.append(
                            float(resolution["support_envelope_deg"])
                            - float(resolution["required_steer_deg"])
                        )
            support_margin = min(support_margins) if support_margins else None
            complexity = (
                int(selected_meta.get("cusp_count") or 0),
                int(selected_meta.get("primitive_count") or 0),
            )
            audit["ranking"] = {
                "total_route_length_m": round(total_length, 4),
                "min_directional_support_margin_deg": (
                    None
                    if support_margin is None
                    else round(support_margin, 4)
                ),
                "min_static_obstacle_clearance_m": round(
                    min_static_clearance, 4
                ),
                "reposition_cusp_count": complexity[0],
                "reposition_primitive_count": complexity[1],
                "predicted_alignment_error_m": round(alignment_error_m, 4),
                "entry_required_steer_deg": (
                    getattr(entry, "required_steer_deg", None)
                    if entry is not None
                    else None
                ),
            }
            planning_rows.append(audit)
            if audit["status"] == "FEASIBLE":
                feasible_rows.append(audit)
                stop_at_reference = bool(
                    spec.stop_at_reference_if_feasible
                    and abs(float(row["lateral_offset_m"])) <= 1e-9
                    and abs(float(row["up_route_offset_m"])) <= 1e-9
                    and abs(float(row["heading_offset_deg"])) <= 1e-9
                )
        if audit["status"] != "FEASIBLE":
            rejection_counts[audit["rejection_class"]] = (
                rejection_counts.get(audit["rejection_class"], 0) + 1
            )
        candidate_rows.append(audit)
        if stop_at_reference:
            break

    def _ranking_key(item: dict) -> tuple:
        ranking = item.get("ranking") or {}
        margin = ranking.get("min_directional_support_margin_deg")
        return (
            float(ranking.get("total_route_length_m") or 1e9),
            -(float(margin) if margin is not None else 0.0),
            -float(ranking.get("min_static_obstacle_clearance_m") or 0.0),
            int(ranking.get("reposition_cusp_count") or 0),
            int(ranking.get("reposition_primitive_count") or 0),
            float(ranking.get("predicted_alignment_error_m") or 0.0),
        )

    feasible_rows.sort(key=_ranking_key)
    planning_rows.sort(key=_ranking_key)
    unknown_rows = any(
        row.get("status") == "UNKNOWN" for row in candidate_rows
    )
    status = (
        "FEASIBLE"
        if feasible_rows
        else (
            "UNKNOWN"
            if (not evidence_live or unknown_rows or planning_rows)
            else "NO_FEASIBLE_JOINT_TERMINAL"
        )
    )
    selected = feasible_rows[0] if feasible_rows else None
    selected_planning = planning_rows[0] if planning_rows else None

    def _dimension_count(dimension: str, target: str) -> int:
        return sum(
            1
            for row in candidate_rows
            if (
                (row.get("dimensions") or {}).get(dimension, {}).get(
                    "status"
                )
                == target
            )
        )

    reasons: list[str] = []
    if selected is None:
        reasons.append("NO_FEASIBLE_JOINT_TERMINAL")
        if status == "UNKNOWN":
            reasons.append("directional_evidence_unknown_or_insufficient")
        for key, count in sorted(rejection_counts.items()):
            if count:
                reasons.append(f"{key.lower()}_rejected:{count}")
        if not candidate_rows:
            reasons.append("no_candidates_evaluated")
    return {
        "schema": JOINT_TERMINAL_PLAN_SCHEMA,
        "ok": bool(selected is not None),
        "planning_ok": bool(selected_planning is not None),
        "status": status,
        "reason": None if selected is not None else ":".join(reasons),
        "reasons": reasons,
        "current_pose": {
            "x": round(float(current_pose[0]), 4),
            "y": round(float(current_pose[1]), 4),
            "yaw_rad": round(float(current_pose[2]), 6),
            "yaw_deg": round(math.degrees(float(current_pose[2])), 4),
        },
        "search_space": spec.to_metadata(),
        "adaptive_refinement_added_pose_count": int(
            adaptive_refinement_added
        ),
        "candidate_count": len(candidate_rows),
        "domain_pose_count": len(poses),
        "feasible_count": len(feasible_rows),
        "planning_feasible_count": len(planning_rows),
        "geometric_feasible_count": _dimension_count(
            "GEOMETRIC_FEASIBILITY", LAYER_FEASIBLE
        ),
        "physical_feasible_count": _dimension_count(
            "PHYSICAL_FEASIBILITY", LAYER_FEASIBLE
        ),
        "directional_feasible_count": _dimension_count(
            "DIRECTIONAL_CAPABILITY", LAYER_FEASIBLE
        ),
        "evidence_sufficient_count": _dimension_count(
            "EVIDENCE_SUFFICIENCY", LAYER_FEASIBLE
        ),
        "execution_authorized_count": _dimension_count(
            "EXECUTION_AUTHORIZATION", LAYER_FEASIBLE
        ),
        "rejection_counts": rejection_counts,
        "selected": selected,
        "selected_candidate_id": (
            None if selected is None else selected["candidate_id"]
        ),
        "selected_pose": None if selected is None else selected["pose"],
        "selected_planning": selected_planning,
        "selected_planning_candidate_id": (
            None
            if selected_planning is None
            else selected_planning["candidate_id"]
        ),
        "selected_planning_pose": (
            None if selected_planning is None else selected_planning["pose"]
        ),
        "candidates": candidate_rows,
        "directional_evidence_present": directional is not None,
        "evidence_validity": (
            validity.to_metadata()
            if callable(getattr(validity, "to_metadata", None))
            else None
        ),
        "evidence_now_utc": (
            None
            if evidence_now_utc is None
            else str(evidence_now_utc)
        ),
        "planning_only": True,
        "reposition_candidate_direction_policy": (
            "FORWARD_AND_REVERSE_CANDIDATES_GENERATED_WITHOUT_FORCED_GEAR_ASSUMPTION"
        ),
        "motion_or_kernel_actions_performed": False,
    }
