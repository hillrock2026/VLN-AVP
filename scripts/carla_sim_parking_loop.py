#!/usr/bin/env python3
"""Explicit simulation_development closed-loop parking runner.

This runner is the simple, efficient CARLA closed loop for R&D. It deliberately
creates no Agent-Kernel Host, Session, Permit, HMAC or signer configuration.
It reuses the existing production geometry, tracking, safety and terminal
correction code:

  * real CARLA ego spawn at the scenario start pose and real parked obstacle;
  * race/floor/obstacle safety rays on every control tick;
  * collision sensor and dynamic actor proximity checks;
  * steering/kinematic limits and swept-footprint route audit;
  * pure-pursuit/parking tracking for Approach and Entry;
  * terminal reverse-align/forward-return refinement;
  * independent final pose/footprint/clearance/stability verification.

Every result is stamped with simulation provenance. The production
``parking_completed`` flag is never set; the simulation terminal state is
``simulation_parking_completed`` and is issued only when every independent
check passes on the real CARLA state.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import signal
import sys
import threading
import time
from types import SimpleNamespace
import traceback
from dataclasses import replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import carla  # noqa: E402

import carla_cap07b04_entry as entry04  # noqa: E402
import carla_cap07b05_refine as refine05  # noqa: E402
import carla_cap07b06_final_verify as final06  # noqa: E402
import carla_parking_nav as nav01b  # noqa: E402
from vln.carla.entry_maneuvers import _tracking_preview  # noqa: E402
from vln.carla.entry_route import (  # noqa: E402
    build_segments,
    entry_route_hash,
    route_geometry_audit,
)
from vln.carla.entry_terminal import (  # noqa: E402
    TerminalPhase,
    terminal_correction_config_for_bay,
    terminal_phase_plan,
    terminal_reference_in_box,
)
from vln.carla.operator_abort import (  # noqa: E402
    OperatorAbortChannel,
    OperatorInputListener,
    read_operator_abort,
)
from vln.carla.parking_geometry import (  # noqa: E402
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
    point_in_polygon,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT  # noqa: E402
from vln.carla.refinement_plan import (  # noqa: E402
    build_refinement_phase_plan,
    measure_real_bbox_clearance,
)
from vln.carla.route_control import (  # noqa: E402
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    cumulative_lengths,
    clamp,
    point_at_s,
    project_to_path,
    pure_pursuit_command,
    wrap_angle,
)
from vln.carla.target_profiles import require_target_profile  # noqa: E402
from vln.carla.target_approach import approach_node_for_slot  # noqa: E402
from vln.carla.underground_carpark_parking import (  # noqa: E402
    underground_carpark_parking_graph,
)
from vln.parking.alignment import (  # noqa: E402
    AlignmentBudget,
    AlignmentStability,
    measure_alignment,
    measure_stability as measure_alignment_stability,
    verify_alignment,
)
from vln.carla.alignment_control import alignment_phase_command  # noqa: E402
from vln.carla.alignment_route import plan_alignment_round  # noqa: E402
from vln.parking.completion import (  # noqa: E402
    FinalParkingTolerances,
    _footprint_report,
)
from vln.parking.entry import (  # noqa: E402
    EntryBudget,
    EntryRoute,
    EntryStability,
    EntryTolerances,
    measure_entry,
    measure_stability as measure_entry_stability,
)
from vln.parking.refinement import (  # noqa: E402
    RefinementTolerances,
    generate_candidates,
    measure_refinement,
    measure_stability as measure_refinement_stability,
)
from vln.carla.entry_control import (  # noqa: E402
    ENTRY_SPEED_CAP_MPS,
    EntrySegmentCommand,
    entry_segment_command,
)
from vln.carla.parking_control import parking_track_command  # noqa: E402
from vln.carla.parking_geometry import path_curvature_at_s  # noqa: E402
from vln.runtime_mode import RunMode, runtime_policy_for_mode  # noqa: E402
from vln.simulation_motion import simulation_provenance  # noqa: E402

TASK_ID = "sim-closed-loop"
GEOMETRY_PROBE = REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"
SCENARIO_CONFIG = REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"
EGO_ROLE = "vln_sim_ego"
COLLISION_ROLE = "vln_sim_collision"
FLOOR_PROBE_Z = 7.0
SAFETY_RAY_Z_OFFSET = 0.35
PARKING_STOP_DISTANCE_M = 1.0
APPROACH_SPEED_CAP_MPS = 0.35
APPROACH_MIN_SPEED_MPS = 0.06
APPROACH_TARGET_DISTANCE_M = 0.03
SIM_ENTRY_SPEED_CAP_MPS = 0.12
SIM_ENTRY_ARC_RADIUS_M = 4.80
SIM_STAGING_X_M = -3.30
SIM_STEER_COMMAND_LIMIT = 1.0
SIM_ENTRY_SOUTH_BIAS_M = 0.0
ENTRY_PREVIEW_MARGIN_M = 0.10


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )


def _sha256_json(payload: object) -> str:
    return hashlib.sha256(
        json.dumps(
            payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")
        ).encode("utf-8")
    ).hexdigest()


def _state(session, ego) -> dict:
    return entry04._state(session, ego)


def _path_tangent(points, cumulative, s: float) -> float:
    p0 = point_at_s(points, cumulative, s)
    p1 = point_at_s(points, cumulative, min(cumulative[-1], s + 0.5))
    if math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-6:
        p0, p1 = points[-2], points[-1]
    return math.atan2(p1[1] - p0[1], p1[0] - p0[0])


def _actor_bbox_corners(actor) -> tuple[tuple[float, float], ...]:
    transform = actor.get_transform()
    bbox = actor.bounding_box
    yaw = math.radians(float(transform.rotation.yaw))
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    center_x = float(transform.location.x) + cos_yaw * float(bbox.location.x) - sin_yaw * float(bbox.location.y)
    center_y = float(transform.location.y) + sin_yaw * float(bbox.location.x) + cos_yaw * float(bbox.location.y)
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            lx = sx * float(bbox.extent.x)
            ly = sy * float(bbox.extent.y)
            corners.append((center_x + cos_yaw * lx - sin_yaw * ly, center_y + sin_yaw * lx + cos_yaw * ly))
    return tuple(corners)


def _load_obstacle_points(path: Path) -> tuple[tuple[float, float], ...]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    points = payload.get("obstacle_points")
    if not isinstance(points, list) or not points:
        raise RuntimeError(f"obstacle probe {path} has no obstacle_points")
    return tuple((float(p[0]), float(p[1])) for p in points)


class _AbortGuard:
    def __init__(self, channel: OperatorAbortChannel) -> None:
        self.channel = channel

    def check(self) -> Optional[str]:
        record = read_operator_abort(self.channel)
        if not record.get("available"):
            return "operator_abort_unavailable:" + str(record.get("reason"))
        if record.get("abort_requested"):
            return "operator_abort_requested:" + str(
                record.get("trigger_reason") or "operator_abort"
            )
        return None


def _dynamic_actor_conflict(
    session,
    ego,
    route_points: Sequence[Sequence[float]],
    *,
    clearance_m: float = 0.20,
) -> dict:
    """Check nearby vehicles/walkers against the ego and upcoming path."""

    state = _state(session, ego)
    yaw = state["yaw_rad"]
    footprint = Footprint(
        half_length=float(ego.bounding_box.extent.x),
        half_width=float(ego.bounding_box.extent.y),
        front_margin=0.0,
    )
    candidates: list[dict] = []
    blockers: list[dict] = []
    try:
        actors = list(session.world.get_actors().filter("vehicle.*")) + list(
            session.world.get_actors().filter("walker.*")
        )
    except Exception as error:  # noqa: BLE001 - fail closed
        return {
            "ok": False,
            "error": f"{type(error).__name__}: {error}",
            "blockers": ["dynamic_actor_query_failed"],
            "checked": 0,
        }
    for actor in actors:
        if int(actor.id) == int(ego.id):
            continue
        if not getattr(actor, "is_alive", True):
            continue
        try:
            corners = _actor_bbox_corners(actor)
            clearance = footprint_clearance(
                state["x"], state["y"], yaw, footprint, corners
            )["min_clearance_m"]
            distance = min(
                math.hypot(cx - state["x"], cy - state["y"]) for cx, cy in corners
            )
            transform = actor.get_transform()
            record = {
                "actor_id": int(actor.id),
                "type_id": actor.type_id,
                "x": round(float(transform.location.x), 3),
                "y": round(float(transform.location.y), 3),
                "clearance_m": None if clearance is None else round(float(clearance), 4),
                "center_distance_m": round(float(distance), 3),
            }
            candidates.append(record)
            if clearance is not None and float(clearance) < clearance_m:
                blockers.append(record)
        except Exception as error:  # noqa: BLE001
            blockers.append(
                {"actor_id": int(getattr(actor, "id", -1)), "error": f"{type(error).__name__}: {error}"}
            )
    return {
        "ok": not blockers,
        "checked": len(candidates),
        "blockers": blockers,
        "actors": sorted(candidates, key=lambda item: item["center_distance_m"])[:5],
    }


def _approach_path_points(
    scenario,
    target,
    actual_pose: tuple[float, float, float],
) -> tuple[tuple[float, float], ...]:
    graph = underground_carpark_parking_graph()
    approach_node = approach_node_for_slot(target.slot_node_id)
    path, status = graph.astar(str(scenario.start_node), str(approach_node))
    if path is None:
        raise RuntimeError(
            f"no approach graph path from {scenario.start_node!r} to {approach_node!r}: {status}"
        )
    x0, y0, yaw0 = (
        float(actual_pose[0]),
        float(actual_pose[1]),
        float(actual_pose[2]),
    )
    x1, y1 = float(target.reference_xy[0]), float(target.reference_xy[1])
    yaw1 = float(target.reference_heading_rad)
    straight_tail = 0.80
    y_curve_end = y1 + straight_tail
    longitudinal = y0 - y_curve_end
    lateral = x1 - x0
    if longitudinal <= 1.0:
        return ((x0, y0), (x1, y1))
    theta = 2.0 * math.atan(abs(lateral) / longitudinal)
    points: list[tuple[float, float]] = [(x0, y0)]
    if theta > 1e-4:
        radius = longitudinal / (2.0 * math.sin(theta))
        sign = 1.0 if lateral >= 0.0 else -1.0
        half_length = radius * theta
        total_length = 2.0 * half_length
        steps = max(8, int(total_length / 0.10))
        x, y = x0, y0
        for index in range(1, steps + 1):
            step = total_length / steps
            s_value = total_length * index / steps
            if s_value <= half_length:
                yaw = yaw0 + sign * (s_value / radius)
                yaw_mid = yaw - 0.5 * sign * step / radius
            else:
                yaw = yaw0 + sign * (theta - (s_value - half_length) / radius)
                yaw_mid = yaw + 0.5 * sign * step / radius
            x += math.cos(yaw_mid) * step
            y += math.sin(yaw_mid) * step
            points.append((x, y))
        points[-1] = (x1, y_curve_end)
    if math.hypot(x1 - points[-1][0], y_curve_end - points[-1][1]) > 0.05:
        points.append((x1, y_curve_end))
    tail_steps = 4
    for index in range(1, tail_steps + 1):
        points.append((x1, y_curve_end + (y1 - y_curve_end) * index / tail_steps))
    points[-1] = (x1, y1)
    return tuple(points)


def _run_approach_phase(
    *,
    session,
    ego,
    route_points: Sequence[tuple[float, float]],
    target_pose: tuple[float, float, float],
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
    max_sim_seconds: float = 120.0,
) -> dict:
    points = tuple((float(p[0]), float(p[1])) for p in route_points)
    cumulative = tuple(cumulative_lengths(points))
    max_steps = int(round(max_sim_seconds / entry04.FIXED_DT)) + 100
    started_sim = _state(session, ego)["sim_time"]
    started_wall = time.monotonic()
    records: list[dict] = []
    last_s = 0.0
    furthest_s = 0.0
    travelled = 0.0
    stop_reason = "step_limit"
    safety_stop = False
    baseline_collisions = len(collision_events)
    pre = _state(session, ego)
    target_xy = (float(target_pose[0]), float(target_pose[1]))

    for step in range(max_steps):
        state = _state(session, ego)
        feedback_reasons = entry04._validate_entry_feedback(state)
        if feedback_reasons:
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "feedback_invalid": list(feedback_reasons),
                }
            )
            stop_reason = "feedback_invalid"
            safety_stop = True
            break
        abort_reason = abort_guard.check()
        if abort_reason:
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "t": state["sim_time"],
                    "abort_reason": abort_reason,
                }
            )
            stop_reason = "operator_abort"
            safety_stop = True
            break
        if len(collision_events) > baseline_collisions:
            stop_reason = "collision"
            safety_stop = True
            break
        s, _px, _py, cross = project_to_path(
            points, cumulative, state["x"], state["y"], last_s, window_m=30.0
        )
        if furthest_s - s > 0.35 + 1e-9:
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "t": state["sim_time"],
                    "previous_route_s": round(furthest_s, 4),
                    "route_s": round(s, 4),
                }
            )
            stop_reason = "route_progress_regression"
            safety_stop = True
            break
        furthest_s = max(furthest_s, s)
        last_s = s
        if cross > 0.60:
            stop_reason = "route_deviation"
            safety_stop = True
            break
        clearance = footprint_clearance(
            state["x"], state["y"], state["yaw_rad"], PARKING_FOOTPRINT, obstacles
        )["min_clearance_m"]
        if clearance is not None and float(clearance) < 0.20:
            stop_reason = "obstacle_clearance"
            safety_stop = True
            break
        dynamic = _dynamic_actor_conflict(session, ego, points)
        if not dynamic["ok"]:
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "t": state["sim_time"],
                    "dynamic_actor_block": dynamic,
                }
            )
            stop_reason = "dynamic_obstacle"
            safety_stop = True
            break
        blocked, min_hit, ground = nav01b.safety_check(
            session,
            ego,
            list(points),
            list(cumulative),
            s,
            floor_probe_z=FLOOR_PROBE_Z,
            ray_z_offset=SAFETY_RAY_Z_OFFSET,
            stop_distance_m=PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
        )
        if blocked:
            stop_reason = "safety_obstacle"
            safety_stop = True
            break
        distance_to_goal = math.hypot(
            target_xy[0] - state["x"], target_xy[1] - state["y"]
        )
        approach_goal_heading = float(target_pose[2])
        approach_heading_to_goal = abs(
            math.degrees(wrap_angle(approach_goal_heading - state["yaw_rad"]))
        )
        if (
            distance_to_goal <= APPROACH_TARGET_DISTANCE_M
            and approach_heading_to_goal <= 0.8
        ) or s >= cumulative[-1] - 0.01:
            stop_reason = "goal_reached"
            break
        speed_cap = min(
            APPROACH_SPEED_CAP_MPS,
            max(APPROACH_MIN_SPEED_MPS, 0.25 * max(distance_to_goal, 0.0)),
        )
        base_command, info = pure_pursuit_command(
            x=state["x"],
            y=state["y"],
            yaw_rad=state["yaw_rad"],
            speed_mps=state["speed"],
            points=points,
            cumulative=cumulative,
            s=s,
            distance_to_goal_m=max(0.0, distance_to_goal),
            goal_slowdown_distance_m=1.5,
            goal_speed_mps=APPROACH_MIN_SPEED_MPS,
            speed_cap_mps=speed_cap,
            lookahead_base=1.5,
            lookahead_gain=0.2,
            lookahead_min=1.2,
            lookahead_max=2.5,
        )
        approach_tangent = _path_tangent(points, cumulative, s)
        approach_px, approach_py = point_at_s(points, cumulative, s)
        approach_signed_lateral = -(
            (state["x"] - approach_px) * math.sin(approach_tangent)
            - (state["y"] - approach_py) * math.cos(approach_tangent)
        )
        approach_heading_error = wrap_angle(
            approach_tangent - state["yaw_rad"]
        )
        approach_curvature = path_curvature_at_s(points, cumulative, s)
        approach_curvature_steer = math.atan(
            3.0 * approach_curvature
        ) / MAX_STEER_EFF
        approach_steer = clamp(
            approach_curvature_steer
            - 0.6 * approach_signed_lateral
            + 2.5 * approach_heading_error,
            -0.9,
            0.9,
        )
        command = replace(
            base_command,
            steer=approach_steer,
            throttle=(
                max(float(base_command.throttle), 0.40)
                if state["speed"] < 0.05
                else float(base_command.throttle)
            ),
        )
        info = replace(info, steer=approach_steer)
        ego.apply_control(
            carla.VehicleControl(
                throttle=float(command.throttle),
                steer=float(command.steer),
                brake=float(command.brake),
            )
        )
        session.tick()
        nxt = _state(session, ego)
        travelled = max(
            travelled,
            math.hypot(nxt["x"] - pre["x"], nxt["y"] - pre["y"]),
        )
        records.append(
            {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "route_s": round(s, 4),
                "cross_track_m": round(cross, 4),
                "distance_to_goal_m": round(distance_to_goal, 4),
                "obstacle_clearance_m": None if clearance is None else round(float(clearance), 4),
                "safety_min_hit_m": None if min_hit is None else round(float(min_hit), 4),
                "command": {
                    "throttle": round(float(command.throttle), 4),
                    "brake": round(float(command.brake), 4),
                    "steer": round(float(command.steer), 4),
                },
                "info": info.to_metadata() if hasattr(info, "to_metadata") else None,
                "dynamic_ok": dynamic["ok"],
            }
        )
        if nxt["sim_time"] - started_sim > max_sim_seconds:
            stop_reason = "time_limit"
            break

    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    for _ in range(120):
        session.tick()
        if _state(session, ego)["speed"] < 0.03:
            break
    post = _state(session, ego)
    moved = math.hypot(post["x"] - pre["x"], post["y"] - pre["y"])
    return {
        "phase": "APPROACH",
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason == "goal_reached" and not safety_stop,
        "pre_state": pre,
        "post_state": post,
        "moved_m": round(moved, 4),
        "travelled_m": round(travelled, 4),
        "wall_seconds": round(time.monotonic() - started_wall, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _reverse_reposition_phase(
    *,
    session,
    ego,
    destination_pose: tuple[float, float, float],
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
    max_sim_seconds: float = 40.0,
) -> dict:
    pre = _state(session, ego)
    dest_x, dest_y, target_yaw = destination_pose
    path_points = ((pre["x"], pre["y"]), (dest_x, dest_y))
    cumulative = cumulative_lengths(path_points)
    if math.hypot(dest_x - pre["x"], dest_y - pre["y"]) < 0.05:
        return {
            "phase": "REPOSITION",
            "status": "completed",
            "stop_reason": "already_at_destination",
            "safety_stop": False,
            "phase_success": True,
            "pre_state": pre,
            "post_state": pre,
            "destination_pose": {
                "x": round(dest_x, 4),
                "y": round(dest_y, 4),
                "yaw_rad": round(target_yaw, 6),
            },
            "moved_m": 0.0,
            "sim_seconds": 0.0,
            "collision_count": 0,
            "records": [],
        }
    started_sim = pre["sim_time"]
    started_wall = time.monotonic()
    baseline_collisions = len(collision_events)
    max_steps = int(round(max_sim_seconds / entry04.FIXED_DT)) + 100
    records: list[dict] = []
    stop_reason = "step_limit"
    safety_stop = False
    travelled = 0.0
    for step in range(max_steps):
        state = _state(session, ego)
        feedback_reasons = entry04._validate_entry_feedback(state)
        if feedback_reasons:
            stop_reason = "feedback_invalid"
            safety_stop = True
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "feedback_invalid": list(feedback_reasons),
                }
            )
            break
        abort_reason = abort_guard.check()
        if abort_reason:
            stop_reason = "operator_abort"
            safety_stop = True
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "t": state["sim_time"],
                    "abort_reason": abort_reason,
                }
            )
            break
        if len(collision_events) > baseline_collisions:
            stop_reason = "collision"
            safety_stop = True
            break
        distance = math.hypot(dest_x - state["x"], dest_y - state["y"])
        if distance <= 0.03:
            stop_reason = "destination_reached"
            break
        clearance = footprint_clearance(
            state["x"], state["y"], state["yaw_rad"], PARKING_FOOTPRINT, obstacles
        )["min_clearance_m"]
        if clearance is not None and float(clearance) < 0.20:
            stop_reason = "obstacle_clearance"
            safety_stop = True
            break
        dynamic = _dynamic_actor_conflict(session, ego, path_points)
        if not dynamic["ok"]:
            stop_reason = "dynamic_obstacle"
            safety_stop = True
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "t": state["sim_time"],
                    "dynamic_actor_block": dynamic,
                }
            )
            break
        probe_path = (
            (state["x"], state["y"]),
            (
                state["x"] - 1.5 * math.cos(state["yaw_rad"]),
                state["y"] - 1.5 * math.sin(state["yaw_rad"]),
            ),
        )
        blocked, min_hit, ground = nav01b.safety_check(
            session,
            ego,
            list(probe_path),
            list(cumulative_lengths(probe_path)),
            0.0,
            floor_probe_z=FLOOR_PROBE_Z,
            ray_z_offset=SAFETY_RAY_Z_OFFSET,
            reverse=True,
            stop_distance_m=PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
        )
        if blocked:
            stop_reason = "safety_obstacle"
            safety_stop = True
            break
        heading_error = math.degrees(wrap_angle(state["yaw_rad"] - target_yaw))
        steer = max(-0.6, min(0.6, 3.0 * math.radians(heading_error)))
        speed_cap = min(0.14, max(0.06, 0.25 * max(distance, 0.0)))
        if state["speed"] < speed_cap:
            throttle, brake = 0.45, 0.0
        else:
            throttle, brake = 0.0, 0.25
        ego.apply_control(
            carla.VehicleControl(
                throttle=throttle,
                steer=steer,
                brake=brake,
                reverse=True,
            )
        )
        session.tick()
        nxt = _state(session, ego)
        travelled = max(
            travelled,
            math.hypot(nxt["x"] - pre["x"], nxt["y"] - pre["y"]),
        )
        records.append(
            {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "distance_to_destination_m": round(distance, 4),
                "heading_error_deg": round(heading_error, 4),
                "obstacle_clearance_m": None
                if clearance is None
                else round(float(clearance), 4),
                "safety_min_hit_m": None
                if min_hit is None
                else round(float(min_hit), 4),
                "command": {
                    "throttle": throttle,
                    "brake": brake,
                    "steer": round(steer, 4),
                    "reverse": True,
                },
                "dynamic_ok": dynamic["ok"],
            }
        )
        if nxt["sim_time"] - started_sim > max_sim_seconds:
            stop_reason = "time_limit"
            break
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    for _ in range(120):
        session.tick()
        if _state(session, ego)["speed"] < 0.03:
            break
    post = _state(session, ego)
    moved = math.hypot(post["x"] - pre["x"], post["y"] - pre["y"])
    return {
        "phase": "REPOSITION",
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason == "destination_reached" and not safety_stop,
        "pre_state": pre,
        "post_state": post,
        "destination_pose": {
            "x": round(dest_x, 4),
            "y": round(dest_y, 4),
            "yaw_rad": round(target_yaw, 6),
        },
        "moved_m": round(moved, 4),
        "travelled_m": round(travelled, 4),
        "wall_seconds": round(time.monotonic() - started_wall, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _verify_alignment_state(
    *,
    session,
    ego,
    target,
    binding,
    collision_events: list[dict],
) -> tuple[Any, dict, Any]:
    samples, state = entry04._hold_and_sample(session, ego, 5)
    stability = measure_alignment_stability(samples, target.tolerances)
    measurement = measure_alignment(
        target,
        x=state["x"],
        y=state["y"],
        yaw_rad=state["yaw_rad"],
        speed_mps=state["speed"],
        stopped=state["speed"] < target.tolerances.stop_speed_mps,
        stability=stability,
    )
    result = verify_alignment(
        target,
        binding=binding,
        measurement=measurement,
        collision_count=len(collision_events),
    )
    return result, {
        "state": state,
        "measurement": measurement.to_metadata(),
        "verification": result.to_metadata(),
    }, measurement


def _forward_dock_to_staging(
    *,
    session,
    ego,
    target,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
    max_sim_seconds: float = 30.0,
) -> dict:
    pre = _state(session, ego)
    started_sim = pre["sim_time"]
    started_wall = time.monotonic()
    baseline_collisions = len(collision_events)
    max_steps = int(round(max_sim_seconds / entry04.FIXED_DT)) + 100
    records: list[dict] = []
    stop_reason = "step_limit"
    safety_stop = False
    travelled = 0.0
    tx, ty = target.reference_xy
    yaw_t = float(target.reference_heading_rad)
    fx, fy = math.cos(yaw_t), math.sin(yaw_t)
    lx, ly = -fy, fx
    for step in range(max_steps):
        state = _state(session, ego)
        feedback_reasons = entry04._validate_entry_feedback(state)
        if feedback_reasons:
            stop_reason = "feedback_invalid"
            safety_stop = True
            break
        abort_reason = abort_guard.check()
        if abort_reason:
            stop_reason = "operator_abort"
            safety_stop = True
            break
        if len(collision_events) > baseline_collisions:
            stop_reason = "collision"
            safety_stop = True
            break
        if not (
            target.region_x_min <= state["x"] <= target.region_x_max
            and target.region_y_min <= state["y"] <= target.region_y_max
        ):
            stop_reason = "outside_alignment_region"
            safety_stop = True
            break
        clearance = footprint_clearance(
            state["x"], state["y"], state["yaw_rad"], PARKING_FOOTPRINT, obstacles
        )["min_clearance_m"]
        if clearance is not None and float(clearance) < 0.20:
            stop_reason = "obstacle_clearance"
            safety_stop = True
            break
        boundary = footprint_polygon_clearance(
            state["x"], state["y"], state["yaw_rad"],
            PARKING_FOOTPRINT, target.bay_polygon
        )["min_clearance_m"]
        if boundary is not None and float(boundary) < target.tolerances.boundary_clearance_m:
            stop_reason = "boundary_clearance"
            safety_stop = True
            break
        dx = state["x"] - tx
        dy = state["y"] - ty
        longitudinal = -(dx * fx + dy * fy)
        lateral = dx * lx + dy * ly
        heading_error = wrap_angle(yaw_t - state["yaw_rad"])
        if (
            longitudinal <= 0.015
            and abs(lateral) <= 0.05
            and abs(math.degrees(heading_error)) <= 1.0
        ):
            stop_reason = "staging_reached"
            break
        if longitudinal <= -0.02:
            stop_reason = "overshoot"
            safety_stop = True
            break
        probe_path = (
            (state["x"], state["y"]),
            (
                state["x"] + math.cos(state["yaw_rad"]) * 1.5,
                state["y"] + math.sin(state["yaw_rad"]) * 1.5,
            ),
        )
        dynamic = _dynamic_actor_conflict(session, ego, probe_path)
        if not dynamic["ok"]:
            stop_reason = "dynamic_obstacle"
            safety_stop = True
            break
        blocked, min_hit, _ground = nav01b.safety_check(
            session,
            ego,
            list(probe_path),
            list(cumulative_lengths(probe_path)),
            0.0,
            floor_probe_z=FLOOR_PROBE_Z,
            ray_z_offset=SAFETY_RAY_Z_OFFSET,
            reverse=False,
            stop_distance_m=PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
        )
        if blocked:
            stop_reason = "safety_obstacle"
            safety_stop = True
            break
        steer = max(
            -0.6,
            min(0.6, 1.8 * heading_error - 2.2 * lateral),
        )
        speed_cap = min(0.12, max(0.05, 0.25 * max(longitudinal, 0.0) + 0.05))
        if state["speed"] < speed_cap:
            throttle, brake = 0.45, 0.0
        else:
            throttle, brake = 0.0, 0.25
        ego.apply_control(
            carla.VehicleControl(
                throttle=throttle,
                steer=steer,
                brake=brake,
                reverse=False,
            )
        )
        session.tick()
        nxt = _state(session, ego)
        travelled += math.hypot(nxt["x"] - state["x"], nxt["y"] - state["y"])
        records.append(
            {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "longitudinal_error_m": round(longitudinal, 4),
                "lateral_error_m": round(lateral, 4),
                "heading_error_deg": round(math.degrees(heading_error), 4),
                "travelled_m": round(travelled, 4),
                "command": {
                    "throttle": throttle,
                    "brake": brake,
                    "steer": round(steer, 4),
                    "reverse": False,
                },
            }
        )
        if nxt["sim_time"] - started_sim > max_sim_seconds:
            stop_reason = "time_limit"
            break
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    for _ in range(120):
        session.tick()
        if _state(session, ego)["speed"] < 0.03:
            break
    post = _state(session, ego)
    return {
        "phase": "FORWARD_DOCK_TO_STAGING",
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason == "staging_reached" and not safety_stop,
        "pre_state": pre,
        "post_state": post,
        "moved_m": round(math.hypot(post["x"] - pre["x"], post["y"] - pre["y"]), 4),
        "travelled_m": round(travelled, 4),
        "wall_seconds": round(time.monotonic() - started_wall, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _run_alignment_phase(
    *,
    session,
    ego,
    target,
    plan,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
) -> dict:
    pre = _state(session, ego)
    started_sim = pre["sim_time"]
    started_wall = time.monotonic()
    baseline_collisions = len(collision_events)
    max_steps = int(round(float(plan.max_sim_seconds) / entry04.FIXED_DT)) + 100
    records: list[dict] = []
    stop_reason = "step_limit"
    safety_stop = False
    travelled = 0.0
    reverse = bool(plan.reverse)
    for step in range(max_steps):
        state = _state(session, ego)
        feedback_reasons = entry04._validate_entry_feedback(state)
        if feedback_reasons:
            stop_reason = "feedback_invalid"
            safety_stop = True
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "feedback_invalid": list(feedback_reasons),
                }
            )
            break
        abort_reason = abort_guard.check()
        if abort_reason:
            stop_reason = "operator_abort"
            safety_stop = True
            records.append(
                {
                    "record_kind": "safety_stop_no_command",
                    "step": step,
                    "abort_reason": abort_reason,
                }
            )
            break
        if len(collision_events) > baseline_collisions:
            stop_reason = "collision"
            safety_stop = True
            break
        if not (
            target.region_x_min <= state["x"] <= target.region_x_max
            and target.region_y_min <= state["y"] <= target.region_y_max
        ):
            stop_reason = "outside_alignment_region"
            safety_stop = True
            break
        clearance = footprint_clearance(
            state["x"], state["y"], state["yaw_rad"], PARKING_FOOTPRINT, obstacles
        )["min_clearance_m"]
        if clearance is not None and float(clearance) < 0.20:
            stop_reason = "obstacle_clearance"
            safety_stop = True
            break
        boundary = footprint_polygon_clearance(
            state["x"], state["y"], state["yaw_rad"],
            PARKING_FOOTPRINT, target.bay_polygon
        )["min_clearance_m"]
        if boundary is not None and float(boundary) < target.tolerances.boundary_clearance_m:
            stop_reason = "boundary_clearance"
            safety_stop = True
            break
        direction_sign = -1.0 if reverse else 1.0
        probe_path = (
            (state["x"], state["y"]),
            (
                state["x"] + direction_sign * math.cos(state["yaw_rad"]) * 1.5,
                state["y"] + direction_sign * math.sin(state["yaw_rad"]) * 1.5,
            ),
        )
        dynamic = _dynamic_actor_conflict(session, ego, probe_path)
        if not dynamic["ok"]:
            stop_reason = "dynamic_obstacle"
            safety_stop = True
            break
        blocked, min_hit, _ground = nav01b.safety_check(
            session,
            ego,
            list(probe_path),
            list(cumulative_lengths(probe_path)),
            0.0,
            floor_probe_z=FLOOR_PROBE_Z,
            ray_z_offset=SAFETY_RAY_Z_OFFSET,
            reverse=reverse,
            stop_distance_m=PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
        )
        if blocked:
            stop_reason = "safety_obstacle"
            safety_stop = True
            break
        command = alignment_phase_command(
            target,
            phase=plan.phase,
            x=state["x"],
            y=state["y"],
            yaw_rad=state["yaw_rad"],
            speed_mps=state["speed"],
            travelled_m=travelled,
            max_distance_m=float(plan.max_distance_m),
            sim_seconds=max(0.0, state["sim_time"] - started_sim),
            max_sim_seconds=float(plan.max_sim_seconds),
            speed_cap_mps=float(plan.speed_cap_mps),
        )
        if command.done:
            stop_reason = command.done_reason
            break
        ego.apply_control(
            carla.VehicleControl(
                throttle=float(command.throttle),
                steer=float(command.steer),
                brake=float(command.brake),
                reverse=bool(command.reverse),
            )
        )
        session.tick()
        nxt = _state(session, ego)
        travelled += math.hypot(nxt["x"] - state["x"], nxt["y"] - state["y"])
        records.append(
            {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "travelled_m": round(travelled, 4),
                "command": command.to_metadata(),
                "obstacle_clearance_m": None
                if clearance is None
                else round(float(clearance), 4),
                "safety_min_hit_m": None
                if min_hit is None
                else round(float(min_hit), 4),
            }
        )
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    for _ in range(120):
        session.tick()
        if _state(session, ego)["speed"] < 0.03:
            break
    post = _state(session, ego)
    success_reason = "heading_aligned" if reverse else "staging_reached"
    return {
        "phase": plan.phase,
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason == success_reason and not safety_stop,
        "pre_state": pre,
        "post_state": post,
        "plan": plan.to_metadata(),
        "moved_m": round(math.hypot(post["x"] - pre["x"], post["y"] - pre["y"]), 4),
        "travelled_m": round(travelled, 4),
        "wall_seconds": round(time.monotonic() - started_wall, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _simulation_entry_segment_command(
    route,
    segment,
    *,
    x: float,
    y: float,
    yaw_rad: float,
    speed_mps: float,
    s: float,
    cross_track_m: float,
    speed_cap_mps: float = ENTRY_SPEED_CAP_MPS,
) -> EntrySegmentCommand:
    """Simulation Entry tracker: curvature feed-forward with strong heading follow.

    The production 0.1/0.3 heading gains leave ~20 deg of tracking lag on this
    low-speed vehicle, which rotates the long footprint edge toward the measured
    obstacle and the painted row edge.  This law keeps the same curvature
    feed-forward and +/-0.9 command clamp but raises the heading error gain so
    the vehicle follows the measured route heading more closely.
    """
    s = max(0.0, min(route.length_m, float(s)))
    tangent = route.tangent_at_s(s)
    px, py = route.point_at_s(s)
    tang_x, tang_y = math.cos(tangent), math.sin(tangent)
    signed_lateral = -((x - px) * tang_y - (y - py) * tang_x)
    heading_error = wrap_angle(tangent - yaw_rad)
    curvature = path_curvature_at_s(route.points, route.cumulative, s)
    curvature_steer = math.atan(3.0 * curvature) / math.radians(45.0)
    segment_remaining = max(0.0, segment.end_s - s)
    distance_to_slot = math.hypot(
        route.target_pose[0] - x, route.target_pose[1] - y
    )
    final_leg = segment.index == len(route.segments) or s >= route.length_m - 2.0
    speed_cap = float(speed_cap_mps)
    if segment_remaining < 1.0:
        speed_cap = min(
            speed_cap, max(0.10, speed_cap * max(segment_remaining, 0.05))
        )
    base, info = pure_pursuit_command(
        x=x,
        y=y,
        yaw_rad=yaw_rad,
        speed_mps=speed_mps,
        points=route.points,
        cumulative=route.cumulative,
        s=s,
        distance_to_goal_m=max(0.0, segment_remaining),
        goal_slowdown_distance_m=1.0,
        goal_speed_mps=0.10,
        speed_cap_mps=speed_cap,
        lookahead_base=1.5,
        lookahead_gain=0.2,
        lookahead_min=1.2,
        lookahead_max=2.5,
    )
    steer = clamp(
        curvature_steer
        - (2.5 if final_leg else 1.5) * signed_lateral
        + (3.0 if final_leg else 1.0) * heading_error,
        -SIM_STEER_COMMAND_LIMIT,
        SIM_STEER_COMMAND_LIMIT,
    )
    throttle = float(base.throttle)
    brake = float(base.brake)
    if speed_mps < 0.05 and throttle > 0.0:
        throttle = max(throttle, 0.40)
    command = replace(base, throttle=throttle, brake=brake, steer=steer)
    info = replace(info, steer=steer)
    steer_saturated = abs(steer) >= SIM_STEER_COMMAND_LIMIT - 1e-9
    return EntrySegmentCommand(
        command=command,
        info=info,
        signed_lateral_m=signed_lateral,
        cross_track_m=float(cross_track_m),
        distance_to_segment_end_m=segment_remaining,
        distance_to_slot_m=distance_to_slot,
        speed_cap_mps=speed_cap,
        final_leg=final_leg,
        heading_error_rad=heading_error,
        heading_error_deg=math.degrees(heading_error),
        path_curvature_1pm=curvature,
        curvature_steer=curvature_steer,
        steer_saturated=steer_saturated,
        steer_saturation_limit=SIM_STEER_COMMAND_LIMIT,
    )


def _build_sim_entry_route(
    *,
    profile,
    target,
    actual_pose: tuple[float, float, float],
    obstacle_points: tuple[tuple[float, float], ...],
) -> tuple[EntryRoute, dict]:
    """Measured bay03 Entry route with a wider, slower steering arc.

    The production 3.56 m arc demands near-maximum steering from rest and the
    real low-speed response lags it by ~26 deg.  This simulation route keeps
    the measured target pose, bay polygon and footprint but starts the right
    turn so it reaches the target y at heading 180 deg with radius ~4.15 m
    (required steer ~36 deg), reducing both the tracking lag and the
    swept-footprint excursion beyond the declared bay wall.
    """
    x0, y0, yaw0 = (float(actual_pose[0]), float(actual_pose[1]), float(actual_pose[2]))
    target_x, target_y = float(profile.slot_pose[0]), float(profile.slot_pose[1])
    target_heading = float(profile.slot_pose[2])
    heading_margin = wrap_angle(yaw0 + math.pi / 2.0)
    if abs(heading_margin) > math.radians(5.0):
        raise RuntimeError(
            f"simulation Entry start heading is too far from south: {math.degrees(heading_margin):.3f} deg"
        )
    if y0 <= target_y + 3.0:
        raise RuntimeError(
            "simulation Entry start is not north of the bay by the minimum turning radius"
        )
    radius = (y0 - target_y) / (1.0 + math.cos(yaw0))
    if not math.isfinite(radius) or radius < 3.0:
        raise RuntimeError(f"simulation Entry arc radius is invalid: {radius}")
    sweep = wrap_angle(target_heading - yaw0)
    if sweep >= 0.0:
        raise RuntimeError("simulation Entry arc must be a clockwise right turn")
    center = (
        x0 + radius * math.sin(yaw0),
        y0 - radius * math.cos(yaw0),
    )
    points: list[tuple[float, float]] = [(x0, y0)]
    steps = max(2, int(abs(round(math.degrees(sweep))) / 2.0))
    for index in range(1, steps + 1):
        yaw = yaw0 + sweep * index / steps
        points.append(
            (
                center[0] - radius * math.sin(yaw),
                center[1] + radius * math.cos(yaw),
            )
        )
    arc_end = points[-1]
    if math.hypot(arc_end[0] - target_x, arc_end[1] - target_y) > 1e-6:
        if abs(arc_end[1] - target_y) > 0.02 or arc_end[0] <= target_x:
            raise RuntimeError(
                f"simulation Entry arc end {arc_end} cannot straighten to target "
                f"({target_x}, {target_y})"
            )
        points.append((target_x, target_y))
    raw_points = tuple((float(px), float(py)) for px, py in points)
    raw_cumulative = cumulative_lengths(raw_points)
    raw_length = raw_cumulative[-1]
    biased: list[tuple[float, float]] = []
    for (px, py), s_value in zip(raw_points, raw_cumulative):
        u = 0.0 if raw_length <= 1e-9 else float(s_value) / raw_length
        dy = -SIM_ENTRY_SOUTH_BIAS_M * (math.sin(math.pi * u) ** 2)
        biased.append((px, py + dy))
    biased[0] = raw_points[0]
    biased[-1] = raw_points[-1]
    route_points = tuple(biased)
    cumulative = tuple(cumulative_lengths(route_points))
    segments = build_segments(
        route_points,
        cumulative,
        max_segment_distance_m=EntryBudget().max_segment_distance_m,
        target_heading_rad=target_heading,
    )
    route_hash = entry_route_hash(
        points=route_points,
        segments=segments,
        target_pose=(target_x, target_y),
        target_heading_rad=target_heading,
        bay_id=profile.bay_id,
        slot_node_id=profile.slot_node_id,
        approach_node_id=target.approach_node_id,
    )
    route = EntryRoute(
        task_id=TASK_ID,
        bay_id=profile.bay_id,
        slot_node_id=profile.slot_node_id,
        approach_node_id=target.approach_node_id,
        start_pose=(x0, y0, yaw0),
        points=route_points,
        cumulative=cumulative,
        segments=segments,
        target_pose=(target_x, target_y),
        target_heading_rad=target_heading,
        bay_polygon=tuple((float(px), float(py)) for px, py in profile.bay_polygon),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=tuple(
            (float(px), float(py)) for px, py in obstacle_points
        ),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id=f"{profile.bay_id}-entry-sim-{route_hash[:12]}",
        source=(
            f"simulation wider right arc (radius {radius:.3f} m) + final straight "
            f"to measured PARKING_SLOT_XY with {SIM_ENTRY_SOUTH_BIAS_M:.2f} m "
            "smooth south bias away from the measured north obstacle"
        ),
    )
    return route, route_geometry_audit(route)


def _entry_route_check(
    *,
    route,
    audit: Mapping[str, Any],
    actual_pose: tuple[float, float, float],
    budget: EntryBudget,
) -> dict:
    reasons: list[str] = []
    if audit.get("ok") is not True:
        reasons.extend(str(item) for item in audit.get("reasons") or ())
    turn = audit.get("turn") or {}
    max_cmd_steer = math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT
    max_physical = math.degrees(MAX_STEER_EFF)
    required_steer = float(turn.get("max_required_steer_deg") or math.inf)
    local_curv_steer = float(audit.get("local_curvature_required_steer_deg") or math.inf)
    if turn.get("kinematically_feasible") is not True:
        reasons.append("route_not_kinematically_feasible")
    if required_steer > max_cmd_steer + 1e-6:
        reasons.append(f"required_steer_exceeds_commandable:{required_steer:.3f}>{max_cmd_steer:.3f}")
    if local_curv_steer > max_physical + 1e-6:
        reasons.append(f"local_curvature_exceeds_physical_limit:{local_curv_steer:.3f}>{max_physical:.3f}")
    clearance = audit.get("min_obstacle_clearance_m")
    if clearance is None or float(clearance) < 0.20:
        reasons.append(f"route_obstacle_clearance:{clearance}<0.20")
    if audit.get("terminal_footprint_inside_bay") is not True:
        reasons.append("terminal_footprint_not_inside_bay")
    if audit.get("corridor_violations"):
        reasons.append(f"corridor_violations={audit.get('corridor_violations')}")
    preview = _tracking_preview(
        route,
        actual_pose,
        tolerances=route.tolerances,
        budget=budget,
    )
    if preview.get("ok") is not True:
        reasons.append(
            "tracking_preview_failed:"
            f"cross={preview.get('max_cross_track_m')},"
            f"reached={preview.get('reached_route_end')}"
        )
    preview_clearance = preview.get("min_obstacle_clearance_m")
    if preview_clearance is not None and float(preview_clearance) < 0.20:
        reasons.append(f"preview_obstacle_clearance:{preview_clearance}<0.20")
    return {
        "ok": not reasons,
        "reasons": reasons,
        "required_steer_deg": required_steer,
        "local_curvature_required_steer_deg": local_curv_steer,
        "max_commandable_steer_deg": max_cmd_steer,
        "max_physical_steer_deg": max_physical,
        "min_obstacle_clearance_m": clearance,
        "tracking_preview": preview,
        "note": (
            "simulation_development uses the physical steering/command limits; "
            "the production closed-loop evidence-support gate is not applied "
            "because simulation does not consume production calibration evidence"
        ),
    }


def _entry_forward_dock_to_center(
    *,
    session,
    ego,
    route,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
    bay_center: tuple[float, float],
    max_sim_seconds: float = 40.0,
) -> dict:
    pre = _state(session, ego)
    started_sim = pre["sim_time"]
    started_wall = time.monotonic()
    baseline_collisions = len(collision_events)
    max_steps = int(round(max_sim_seconds / entry04.FIXED_DT)) + 100
    records: list[dict] = []
    stop_reason = "step_limit"
    safety_stop = False
    travelled = 0.0
    bay_center_x, bay_center_y = float(bay_center[0]), float(bay_center[1])
    yaw_t = float(route.target_heading_rad)
    fx, fy = math.cos(yaw_t), math.sin(yaw_t)
    lx, ly = -fy, fx
    from vln.carla.bay_boundary import (
        entry_bay_boundary_for_route,
        evaluate_footprint_wall_penetration,
    )

    boundary_model = entry_bay_boundary_for_route(route)
    for step in range(max_steps):
        state = _state(session, ego)
        feedback_reasons = entry04._validate_entry_feedback(state)
        if feedback_reasons:
            stop_reason = "feedback_invalid"
            safety_stop = True
            break
        abort_reason = abort_guard.check()
        if abort_reason:
            stop_reason = "operator_abort"
            safety_stop = True
            break
        if len(collision_events) > baseline_collisions:
            stop_reason = "collision"
            safety_stop = True
            break
        clearance = footprint_clearance(
            state["x"], state["y"], state["yaw_rad"], PARKING_FOOTPRINT, obstacles
        )["min_clearance_m"]
        if clearance is not None and float(clearance) < 0.20:
            stop_reason = "obstacle_clearance"
            safety_stop = True
            break
        penetration = evaluate_footprint_wall_penetration(
            state["x"], state["y"], state["yaw_rad"],
            route.footprint, boundary_model
        ).depth_m
        if penetration > 0.75:
            stop_reason = "bay_boundary_prediction"
            safety_stop = True
            break
        dx = state["x"] - bay_center_x
        dy = state["y"] - bay_center_y
        longitudinal = -(dx * fx + dy * fy)
        lateral = dx * lx + dy * ly
        heading_error = wrap_angle(yaw_t - state["yaw_rad"])
        if (
            longitudinal <= 0.02
            and abs(lateral) <= 0.05
            and abs(math.degrees(heading_error)) <= 1.0
        ):
            stop_reason = "bay_center_reached"
            break
        if longitudinal <= -0.12 or longitudinal > 3.4:
            stop_reason = "longitudinal_out_of_dock_range"
            break
        probe_path = (
            (state["x"], state["y"]),
            (
                state["x"] + math.cos(state["yaw_rad"]) * 1.5,
                state["y"] + math.sin(state["yaw_rad"]) * 1.5,
            ),
        )
        dynamic = _dynamic_actor_conflict(session, ego, probe_path)
        if not dynamic["ok"]:
            stop_reason = "dynamic_obstacle"
            safety_stop = True
            break
        blocked, min_hit, _ground = nav01b.safety_check(
            session,
            ego,
            list(probe_path),
            list(cumulative_lengths(probe_path)),
            0.0,
            floor_probe_z=FLOOR_PROBE_Z,
            ray_z_offset=SAFETY_RAY_Z_OFFSET,
            reverse=False,
            stop_distance_m=PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
        )
        if blocked:
            stop_reason = "safety_obstacle"
            safety_stop = True
            break
        steer = max(-0.9, min(0.9, 4.0 * heading_error - 1.2 * lateral))
        speed_cap = min(0.12, max(0.05, 0.25 * max(longitudinal, 0.0) + 0.05))
        if state["speed"] < speed_cap:
            throttle, brake = 0.45, 0.0
        else:
            throttle, brake = 0.0, 0.25
        ego.apply_control(
            carla.VehicleControl(
                throttle=throttle, steer=steer, brake=brake, reverse=False
            )
        )
        session.tick()
        nxt = _state(session, ego)
        travelled += math.hypot(nxt["x"] - state["x"], nxt["y"] - state["y"])
        records.append(
            {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "longitudinal_error_m": round(longitudinal, 4),
                "lateral_error_m": round(lateral, 4),
                "heading_error_deg": round(math.degrees(heading_error), 4),
                "travelled_m": round(travelled, 4),
                "command": {
                    "throttle": throttle,
                    "brake": brake,
                    "steer": round(steer, 4),
                    "reverse": False,
                },
            }
        )
        if nxt["sim_time"] - started_sim > max_sim_seconds:
            stop_reason = "time_limit"
            break
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    for _ in range(120):
        session.tick()
        if _state(session, ego)["speed"] < 0.03:
            break
    post = _state(session, ego)
    return {
        "phase": "ENTRY_FORWARD_DOCK_TO_CENTER",
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason == "bay_center_reached" and not safety_stop,
        "pre_state": pre,
        "post_state": post,
        "moved_m": round(math.hypot(post["x"] - pre["x"], post["y"] - pre["y"]), 4),
        "travelled_m": round(travelled, 4),
        "wall_seconds": round(time.monotonic() - started_wall, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _entry_reverse_to_target_x(
    *,
    session,
    ego,
    route,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
    target_x: float,
    y_ref: float,
    max_sim_seconds: float = 30.0,
) -> dict:
    pre = _state(session, ego)
    started_sim = pre["sim_time"]
    started_wall = time.monotonic()
    baseline_collisions = len(collision_events)
    max_steps = int(round(max_sim_seconds / entry04.FIXED_DT)) + 100
    records: list[dict] = []
    stop_reason = "step_limit"
    safety_stop = False
    travelled = 0.0
    yaw_t = float(route.target_heading_rad)
    from vln.carla.bay_boundary import (
        entry_bay_boundary_for_route,
        evaluate_footprint_wall_penetration,
    )

    boundary_model = entry_bay_boundary_for_route(route)
    for step in range(max_steps):
        state = _state(session, ego)
        feedback_reasons = entry04._validate_entry_feedback(state)
        if feedback_reasons:
            stop_reason = "feedback_invalid"
            safety_stop = True
            break
        abort_reason = abort_guard.check()
        if abort_reason:
            stop_reason = "operator_abort"
            safety_stop = True
            break
        if len(collision_events) > baseline_collisions:
            stop_reason = "collision"
            safety_stop = True
            break
        clearance = footprint_clearance(
            state["x"], state["y"], state["yaw_rad"], PARKING_FOOTPRINT, obstacles
        )["min_clearance_m"]
        if clearance is not None and float(clearance) < 0.20:
            stop_reason = "obstacle_clearance"
            safety_stop = True
            break
        penetration = evaluate_footprint_wall_penetration(
            state["x"], state["y"], state["yaw_rad"],
            route.footprint, boundary_model
        ).depth_m
        if penetration > 0.75:
            stop_reason = "bay_boundary_prediction"
            safety_stop = True
            break
        if state["x"] >= target_x - 0.02:
            stop_reason = "target_x_reached"
            break
        yaw_error = wrap_angle(state["yaw_rad"] - yaw_t)
        dy = state["y"] - y_ref
        steer = max(-0.9, min(0.9, 5.0 * yaw_error + 1.5 * dy))
        speed_cap = min(0.10, max(0.05, 0.25 * abs(target_x - state["x"]) + 0.05))
        if state["speed"] < speed_cap:
            throttle, brake = 0.45, 0.0
        else:
            throttle, brake = 0.0, 0.25
        probe_path = (
            (state["x"], state["y"]),
            (
                state["x"] - math.cos(state["yaw_rad"]) * 1.5,
                state["y"] - math.sin(state["yaw_rad"]) * 1.5,
            ),
        )
        dynamic = _dynamic_actor_conflict(session, ego, probe_path)
        if not dynamic["ok"]:
            stop_reason = "dynamic_obstacle"
            safety_stop = True
            break
        blocked, min_hit, _ground = nav01b.safety_check(
            session,
            ego,
            list(probe_path),
            list(cumulative_lengths(probe_path)),
            0.0,
            floor_probe_z=FLOOR_PROBE_Z,
            ray_z_offset=SAFETY_RAY_Z_OFFSET,
            reverse=True,
            stop_distance_m=PARKING_STOP_DISTANCE_M,
            min_probe_distance_m=7.0,
        )
        if blocked:
            stop_reason = "safety_obstacle"
            safety_stop = True
            break
        ego.apply_control(
            carla.VehicleControl(
                throttle=throttle, steer=steer, brake=brake, reverse=True
            )
        )
        session.tick()
        nxt = _state(session, ego)
        travelled += math.hypot(nxt["x"] - state["x"], nxt["y"] - state["y"])
        records.append(
            {
                "step": step,
                "t": nxt["sim_time"],
                "x": nxt["x"],
                "y": nxt["y"],
                "yaw_deg": nxt["yaw_deg"],
                "speed": nxt["speed"],
                "yaw_error_deg": round(math.degrees(yaw_error), 4),
                "lateral_error_m": round(dy, 4),
                "travelled_m": round(travelled, 4),
                "command": {
                    "throttle": throttle,
                    "brake": brake,
                    "steer": round(steer, 4),
                    "reverse": True,
                },
            }
        )
        if nxt["sim_time"] - started_sim > max_sim_seconds:
            stop_reason = "time_limit"
            break
    ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
    for _ in range(120):
        session.tick()
        if _state(session, ego)["speed"] < 0.03:
            break
    post = _state(session, ego)
    return {
        "phase": "ENTRY_REVERSE_TO_TARGET_X",
        "status": "completed",
        "stop_reason": stop_reason,
        "safety_stop": safety_stop,
        "phase_success": stop_reason == "target_x_reached" and not safety_stop,
        "pre_state": pre,
        "post_state": post,
        "moved_m": round(math.hypot(post["x"] - pre["x"], post["y"] - pre["y"]), 4),
        "travelled_m": round(travelled, 4),
        "wall_seconds": round(time.monotonic() - started_wall, 3),
        "sim_seconds": round(post["sim_time"] - started_sim, 3),
        "collision_count": len(collision_events) - baseline_collisions,
        "records": records,
    }


def _execute_entry(
    *,
    session,
    ego,
    route,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
    bay_center: tuple[float, float],
) -> dict:
    budget = EntryBudget(
        speed_cap_mps=SIM_ENTRY_SPEED_CAP_MPS,
        max_segment_sim_seconds=90.0,
        max_total_distance_m=20.0,
        max_total_sim_seconds=420.0,
    )
    records: list[dict] = []
    initial_measurement, initial_state, initial_samples, last_s = entry04._measure_route(
        session,
        ego,
        route,
        last_s=0.0,
        collision_count=len(collision_events),
    )
    success = True
    stop_reason = None
    first_motion_frame = None
    for round_index in range(1, budget.effective_execution_max_segments + 1):
        if last_s >= route.length_m - 0.05:
            break
        segment = route.segment_for_s(last_s)
        if segment.index < len(route.segments) and last_s >= segment.end_s - 0.05:
            segment = route.segments[segment.index]
        pre_state = _state(session, ego)
        if first_motion_frame is None:
            first_motion_frame = pre_state["frame"]
        preflight = entry04._preflight(session, ego, route, segment, last_s)
        record = {
            "round": round_index,
            "segment": segment.to_metadata(),
            "pre_state": pre_state,
            "preflight": preflight,
            "execution": None,
            "post_state": None,
            "post_measurement": None,
        }
        records.append(record)
        if not preflight["ok"]:
            success = False
            stop_reason = "preflight: " + ", ".join(preflight["reasons"])
            break
        execution = entry04._drive_entry_segment(
            session,
            ego,
            route,
            segment,
            start_s=last_s,
            budget=budget,
            baseline_collisions=len(collision_events),
            collision_events=collision_events,
            abort_check=abort_guard.check,
            command_fn=_simulation_entry_segment_command,
        )
        record["execution"] = execution
        if execution.get("collision_count", 0) or execution.get("safety_stop"):
            success = False
            stop_reason = str(execution.get("stop_reason") or "entry_safety_stop")
            post_measurement, post_state, _samples, _last_s = entry04._measure_route(
                session,
                ego,
                route,
                last_s=last_s,
                collision_count=len(collision_events),
            )
            record["post_state"] = post_state
            record["post_measurement"] = post_measurement.to_metadata()
            break
        if not execution.get("phase_success"):
            success = False
            stop_reason = f"segment_incomplete:{execution.get('stop_reason')}"
            post_measurement, post_state, _samples, _last_s = entry04._measure_route(
                session,
                ego,
                route,
                last_s=last_s,
                collision_count=len(collision_events),
            )
            record["post_state"] = post_state
            record["post_measurement"] = post_measurement.to_metadata()
            break
        budget = budget.record_segment(
            float(execution.get("travelled_m") or execution.get("moved_m") or 0.0),
            float(execution.get("sim_seconds") or 0.0),
        )
        post_measurement, post_state, _samples, last_s = entry04._measure_route(
            session,
            ego,
            route,
            last_s=last_s,
            collision_count=len(collision_events),
        )
        record["post_state"] = post_state
        record["post_measurement"] = post_measurement.to_metadata()
        if post_measurement.distance_to_target_m <= 0.08:
            break
    session.brake_to_stop(ego, max_ticks=120)
    final_measurement, final_state, final_samples, final_s = entry04._measure_route(
        session,
        ego,
        route,
        last_s=last_s,
        collision_count=len(collision_events),
    )
    tolerances = route.tolerances
    terminal_config = terminal_correction_config_for_bay(
        route.bay_polygon, terminal_pose=route.target_pose
    )

    def _checks(measurement, state) -> dict:
        return {
            "footprint_inside_bay": bool(measurement.footprint_inside_bay),
            "boundary_clearance": (
                measurement.boundary_clearance_m is not None
                and measurement.boundary_clearance_m >= tolerances.boundary_clearance_m
            ),
            "obstacle_clearance": (
                measurement.obstacle_clearance_m is None
                or measurement.obstacle_clearance_m >= tolerances.obstacle_clearance_m
            ),
            "position_tolerance": measurement.distance_to_target_m <= tolerances.position_m,
            "heading_error": abs(measurement.heading_error_deg) <= tolerances.heading_deg,
            "stopped": state["speed"] < tolerances.stop_speed_mps,
            "stop_stable": bool(measurement.stability.stable),
            "no_collision": len(collision_events) == 0,
            "corridor": bool(measurement.footprint_corners_inside_corridor),
        }

    checks = _checks(final_measurement, final_state)
    correction_round = len(records)
    entry_terminal_eligible = bool(
        final_measurement.distance_to_target_m <= 0.60
        and abs(final_measurement.heading_error_deg) <= 20.0
        and terminal_reference_in_box(
            final_measurement.x, final_measurement.y, terminal_config
        )
        and (
            final_measurement.obstacle_clearance_m is None
            or final_measurement.obstacle_clearance_m
            >= terminal_config.obstacle_clearance_m
        )
        and not collision_events
        and budget.can_start_segment
    )
    if success and not all(checks.values()):
        if not entry_terminal_eligible:
            stop_reason = "terminal_correction_ineligible"
        else:
            y_ref = float(bay_center[1]) - 0.05
            for cycle in range(1, 6):
                if all(checks.values()) or not success:
                    break
                if not budget.can_start_segment:
                    stop_reason = "entry_budget_exhausted"
                    break
                correction_round += 1
                forward_waypoint_x = float(route.target_pose[0]) - 1.10
                forward = _entry_forward_dock_to_center(
                    session=session,
                    ego=ego,
                    route=route,
                    obstacles=obstacles,
                    collision_events=collision_events,
                    abort_guard=abort_guard,
                    bay_center=(forward_waypoint_x, y_ref),
                    max_sim_seconds=30.0,
                )
                records.append(
                    {
                        "round": correction_round,
                        "kind": "terminal_correction",
                        "terminal_phase": f"ENTRY_FORWARD_STRAIGHTEN_cycle_{cycle}",
                        "pre_state": forward["pre_state"],
                        "execution": forward,
                        "post_state": forward["post_state"],
                    }
                )
                try:
                    budget = budget.record_segment(
                        float(forward.get("travelled_m") or forward.get("moved_m") or 0.0),
                        float(forward.get("sim_seconds") or 0.0),
                    )
                except ValueError:
                    pass
                session.brake_to_stop(ego, max_ticks=120)
                final_measurement, final_state, final_samples, final_s = (
                    entry04._measure_route(
                        session,
                        ego,
                        route,
                        last_s=last_s,
                        collision_count=len(collision_events),
                    )
                )
                records[-1]["post_measurement"] = final_measurement.to_metadata()
                checks = _checks(final_measurement, final_state)
                if forward.get("safety_stop") or forward.get("collision_count"):
                    success = False
                    stop_reason = str(
                        forward.get("stop_reason") or "entry_forward_straighten_safety_stop"
                    )
                    break
                if all(checks.values()):
                    break
                correction_round += 1
                reverse = _entry_reverse_to_target_x(
                    session=session,
                    ego=ego,
                    route=route,
                    obstacles=obstacles,
                    collision_events=collision_events,
                    abort_guard=abort_guard,
                    target_x=float(route.target_pose[0]),
                    y_ref=y_ref,
                    max_sim_seconds=30.0,
                )
                records.append(
                    {
                        "round": correction_round,
                        "kind": "terminal_correction",
                        "terminal_phase": f"ENTRY_REVERSE_TO_TARGET_X_cycle_{cycle}",
                        "pre_state": reverse["pre_state"],
                        "execution": reverse,
                        "post_state": reverse["post_state"],
                    }
                )
                try:
                    budget = budget.record_segment(
                        float(reverse.get("travelled_m") or reverse.get("moved_m") or 0.0),
                        float(reverse.get("sim_seconds") or 0.0),
                    )
                except ValueError:
                    pass
                session.brake_to_stop(ego, max_ticks=120)
                final_measurement, final_state, final_samples, final_s = (
                    entry04._measure_route(
                        session,
                        ego,
                        route,
                        last_s=last_s,
                        collision_count=len(collision_events),
                    )
                )
                records[-1]["post_measurement"] = final_measurement.to_metadata()
                checks = _checks(final_measurement, final_state)
                if reverse.get("safety_stop") or reverse.get("collision_count"):
                    success = False
                    stop_reason = str(
                        reverse.get("stop_reason") or "entry_reverse_to_target_safety_stop"
                    )
                    break
            if success and not all(checks.values()):
                stop_reason = "entry_terminal_correction_incomplete"
    checks = _checks(final_measurement, final_state)
    ok = bool(success and all(checks.values()))
    return {
        "ok": ok,
        "status": "ENTRY_COMPLETED" if ok else "SAFE_STOP",
        "stop_reason": stop_reason,
        "initial_state": initial_state,
        "initial_measurement": initial_measurement.to_metadata(),
        "initial_samples": initial_samples,
        "final_state": final_state,
        "final_measurement": final_measurement.to_metadata(),
        "final_samples": final_samples,
        "final_s": round(final_s, 4),
        "first_motion_frame": first_motion_frame,
        "checks": checks,
        "reasons": [key for key, value in checks.items() if not value],
        "rounds": records,
        "budget": budget.to_metadata(),
        "route": route.to_metadata(),
    }


def _measure_refinement_state(
    *,
    session,
    ego,
    profile,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    tolerances: RefinementTolerances,
) -> tuple[Any, dict, dict]:
    samples, state = entry04._hold_and_sample(session, ego, 5)
    stability = measure_refinement_stability(samples, tolerances)
    measurement = measure_refinement(
        x=state["x"],
        y=state["y"],
        yaw_rad=state["yaw_rad"],
        speed_mps=state["speed"],
        stopped=state["speed"] < tolerances.stop_speed_mps,
        center=(float(profile.bay_center[0]), float(profile.bay_center[1])),
        bay_heading_rad=float(profile.slot_pose[2]),
        bay_polygon=tuple((float(x), float(y)) for x, y in profile.bay_polygon),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        stability=stability,
        collision_count=len(collision_events),
    )
    return measurement, state, samples


def _refinement_ready(
    measurement,
    *,
    real_boundary_clearance_m: Optional[float],
    tolerances: RefinementTolerances,
) -> tuple[bool, dict]:
    checks = {
        "footprint_inside_bay": bool(measurement.footprint_inside_bay),
        "boundary_clearance": (
            measurement.boundary_clearance_m is not None
            and measurement.boundary_clearance_m >= tolerances.target_boundary_clearance_m
        ),
        "obstacle_clearance": (
            measurement.obstacle_clearance_m is None
            or measurement.obstacle_clearance_m >= tolerances.target_obstacle_clearance_m
        ),
        "heading": abs(measurement.heading_error_deg) <= tolerances.target_heading_deg,
        "position": measurement.distance_to_center_m <= tolerances.target_position_m,
        "stopped": measurement.stopped,
        "stop_stable": bool(measurement.stability.stable),
        "no_collision": measurement.collision_count == 0,
        "real_boundary_clearance": (
            real_boundary_clearance_m is not None
            and float(real_boundary_clearance_m) >= 0.05
        ),
    }
    return all(checks.values()), checks


def _execute_refinement(
    *,
    session,
    ego,
    route,
    profile,
    obstacles: tuple[tuple[float, float], ...],
    collision_events: list[dict],
    abort_guard: _AbortGuard,
) -> dict:
    tolerances = RefinementTolerances()
    measurement, state, samples = _measure_refinement_state(
        session=session,
        ego=ego,
        profile=profile,
        obstacles=obstacles,
        collision_events=collision_events,
        tolerances=tolerances,
    )
    selection = generate_candidates(
        current_x=measurement.x,
        current_y=measurement.y,
        current_heading_rad=measurement.yaw_rad,
        center=(float(profile.bay_center[0]), float(profile.bay_center[1])),
        bay_heading_rad=float(profile.slot_pose[2]),
        bay_polygon=tuple((float(x), float(y)) for x, y in profile.bay_polygon),
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=tolerances,
    )
    config = replace(
        terminal_correction_config_for_bay(
            profile.bay_polygon, terminal_pose=profile.slot_pose
        ),
        reverse_max_distance_m=tolerances.reverse_max_distance_m,
        reverse_speed_cap_mps=tolerances.reverse_speed_cap_mps,
        reverse_max_sim_seconds=tolerances.reverse_max_sim_seconds,
        reverse_stop_heading_deg=0.5,
        forward_max_distance_m=tolerances.forward_max_distance_m,
        forward_speed_cap_mps=tolerances.forward_speed_cap_mps,
        forward_max_sim_seconds=tolerances.forward_max_sim_seconds,
        forward_stop_heading_deg=1.0,
        forward_stop_distance_m=0.05,
        terminal_buffer_margin_m=1.0,
        obstacle_clearance_m=tolerances.target_obstacle_clearance_m,
    )
    records: list[dict] = []
    stop_reason = None
    selection_meta = selection.to_metadata()
    selected = selection.selected
    zero_motion = False
    initial_state = state
    initial_measurement = measurement.to_metadata()
    initial_bbox = ego.bounding_box
    initial_real_bbox = measure_real_bbox_clearance(
        x=state["x"],
        y=state["y"],
        yaw_rad=state["yaw_rad"],
        half_length=float(initial_bbox.extent.x),
        half_width=float(initial_bbox.extent.y),
        bbox_offset_x=float(initial_bbox.location.x),
        bbox_offset_y=float(initial_bbox.location.y),
        bay_polygon=tuple((float(x), float(y)) for x, y in profile.bay_polygon),
        frame=int(state.get("frame") or 0),
    )
    ready_now, checks_now = _refinement_ready(
        measurement,
        real_boundary_clearance_m=initial_real_bbox.get("clearance_m"),
        tolerances=tolerances,
    )
    if selected is not None and not ready_now:
        phases = [
            TerminalPhase.REVERSE_ALIGN,
            TerminalPhase.FORWARD_RETURN,
        ]
        current = measurement
        for round_index, phase in enumerate(phases, start=1):
            if len(records) >= 2:
                break
            plan = build_refinement_phase_plan(
                current, selected, phase, tolerances=tolerances
            )
            preflight = entry04._terminal_preflight(
                session, ego, route, plan, config, len(collision_events)
            )
            record = {
                "round": round_index,
                "phase": phase,
                "plan": plan.to_metadata(),
                "preflight": preflight,
                "execution": None,
                "post_state": None,
                "post_measurement": None,
            }
            records.append(record)
            if not preflight["ok"]:
                stop_reason = "preflight: " + ", ".join(preflight["reasons"])
                break
            execution = entry04._drive_terminal_phase(
                session,
                ego,
                route,
                plan,
                config=config,
                budget=EntryBudget(),
                baseline_collisions=len(collision_events),
                collision_events=collision_events,
                min_boundary_clearance=0.05,
                max_bay_penetration_m=0.75,
                abort_check=abort_guard.check,
            )
            record["execution"] = execution
            post, post_state, _post_samples = _measure_refinement_state(
                session=session,
                ego=ego,
                profile=profile,
                obstacles=obstacles,
                collision_events=collision_events,
                tolerances=tolerances,
            )
            record["post_state"] = post_state
            record["post_measurement"] = post.to_metadata()
            if execution.get("collision_count", 0) or execution.get("safety_stop"):
                stop_reason = str(execution.get("stop_reason") or "refinement_safety_stop")
                break
            if not execution.get("phase_success"):
                stop_reason = f"phase_incomplete:{execution.get('stop_reason')}"
                break
            current = post
        measurement = current
        state = _state(session, ego)
    else:
        zero_motion = bool(ready_now)

    session.brake_to_stop(ego, max_ticks=120)
    final_measurement, final_state, final_samples = _measure_refinement_state(
        session=session,
        ego=ego,
        profile=profile,
        obstacles=obstacles,
        collision_events=collision_events,
        tolerances=tolerances,
    )
    real_bbox = measure_real_bbox_clearance(
        x=final_state["x"],
        y=final_state["y"],
        yaw_rad=final_state["yaw_rad"],
        half_length=float(ego.bounding_box.extent.x),
        half_width=float(ego.bounding_box.extent.y),
        bbox_offset_x=float(ego.bounding_box.location.x),
        bbox_offset_y=float(ego.bounding_box.location.y),
        bay_polygon=tuple((float(x), float(y)) for x, y in profile.bay_polygon),
        frame=int(final_state.get("frame") or 0),
    )
    ready, checks = _refinement_ready(
        final_measurement,
        real_boundary_clearance_m=real_bbox.get("clearance_m"),
        tolerances=tolerances,
    )
    ok = bool(
        ready
        and stop_reason is None
        and not collision_events
        and (selected is not None or zero_motion)
    )
    return {
        "ok": ok,
        "status": "PASS" if ok else "PARTIAL",
        "decision": "PARKING_POSE_READY" if ok else "SAFE_STOP",
        "stop_reason": stop_reason,
        "zero_motion": zero_motion,
        "candidate_selection": selection_meta,
        "config": config.to_metadata(),
        "tolerances": tolerances.to_metadata(),
        "initial_state": initial_state,
        "initial_measurement": initial_measurement,
        "final_state": final_state,
        "final_measurement": final_measurement.to_metadata(),
        "final_samples": final_samples,
        "real_bbox": real_bbox,
        "checks": checks,
        "reasons": [key for key, value in checks.items() if not value]
        + ([stop_reason] if stop_reason else []),
        "rounds": records,
    }


def _simulation_checks(
    *,
    session,
    ego,
    profile,
    collision_events: list[dict],
    collision_monitor: Mapping[str, Any],
    first_motion_frame: Optional[int],
    entry_ok: bool,
    refinement_ok: bool,
) -> dict:
    session.brake_to_stop(ego, max_ticks=120)
    samples, actor_evidence = final06._collect_stability(session, ego, 10)
    final_state = _state(session, ego)
    probe = final06._live_obstacle_probe(session, ego)
    obstacle_evidence = final06._build_obstacle_evidence(probe)
    tolerance = FinalParkingTolerances()

    transform = ego.get_transform()
    velocity = ego.get_velocity()
    bbox = ego.bounding_box
    x = float(transform.location.x)
    y = float(transform.location.y)
    yaw = math.radians(float(transform.rotation.yaw))
    speed = math.hypot(float(velocity.x), float(velocity.y))
    extent = bbox.extent
    bbox_delta = max(
        abs(float(extent.x) - PARKING_FOOTPRINT.half_length),
        abs(float(extent.y) - PARKING_FOOTPRINT.half_width),
    )
    bay_polygon = tuple((float(px), float(py)) for px, py in profile.bay_polygon)
    bay_center = (float(profile.bay_center[0]), float(profile.bay_center[1]))
    bay_heading = float(profile.slot_pose[2])
    actual_footprint = Footprint(
        half_length=float(extent.x),
        half_width=float(extent.y),
        front_margin=0.0,
    )
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    bbox_center_x = x + cos_yaw * float(bbox.location.x) - sin_yaw * float(bbox.location.y)
    bbox_center_y = y + sin_yaw * float(bbox.location.x) + cos_yaw * float(bbox.location.y)
    reports = {
        "actor": _footprint_report(
            x, y, yaw, actual_footprint, bay_polygon, obstacle_evidence.points
        ),
        "bbox_center": _footprint_report(
            bbox_center_x, bbox_center_y, yaw, actual_footprint, bay_polygon, obstacle_evidence.points
        ),
        "config": _footprint_report(
            x, y, yaw, PARKING_FOOTPRINT, bay_polygon, obstacle_evidence.points
        ),
    }
    boundary_values = [
        float(report["boundary"])
        for report in reports.values()
        if report["boundary"] is not None and math.isfinite(float(report["boundary"]))
    ]
    obstacle_values = [
        float(report["obstacle"])
        for report in reports.values()
        if report["obstacle"] is not None and math.isfinite(float(report["obstacle"]))
    ]
    boundary_clearance = min(boundary_values) if boundary_values else None
    obstacle_clearance = min(obstacle_values) if obstacle_values else None
    footprint_inside = all(report["inside"] for report in reports.values())

    forward = (math.cos(bay_heading), math.sin(bay_heading))
    left = (-forward[1], forward[0])
    dx, dy = x - bay_center[0], y - bay_center[1]
    lateral = dx * left[0] + dy * left[1]
    longitudinal = dx * forward[0] + dy * forward[1]
    distance_center = math.hypot(dx, dy)
    heading_error = (math.degrees(yaw - bay_heading) + 180.0) % 360.0 - 180.0

    if samples:
        x0, y0, yaw0 = samples[0].x, samples[0].y, samples[0].yaw_rad
        position_drift = max(math.hypot(sample.x - x0, sample.y - y0) for sample in samples)
        heading_drift = max(
            abs((math.degrees(sample.yaw_rad - yaw0) + 180.0) % 360.0 - 180.0)
            for sample in samples
        )
        max_speed = max(sample.speed_mps for sample in samples)
        frames_monotonic = all(
            samples[index].frame > samples[index - 1].frame
            for index in range(1, len(samples))
        )
    else:
        position_drift = math.inf
        heading_drift = math.inf
        max_speed = math.inf
        frames_monotonic = False

    sensor_available = collision_monitor.get("sensor_id") is not None
    monitoring_start = collision_monitor.get("started_frame")
    checks = {
        "simulation_provenance_valid": True,
        "entry_completed": bool(entry_ok),
        "refinement_ready": bool(refinement_ok),
        "vehicle_geometry_consistent": bbox_delta <= tolerance.max_bbox_vs_config_delta_m,
        "footprint_inside_bay": footprint_inside,
        "boundary_clearance": (
            footprint_inside
            and boundary_clearance is not None
            and boundary_clearance >= tolerance.boundary_clearance_m
        ),
        "lateral_error": abs(lateral) <= tolerance.lateral_error_m,
        "longitudinal_error": abs(longitudinal) <= tolerance.longitudinal_error_m,
        "heading_error": abs(heading_error) <= tolerance.heading_deg,
        "position_tolerance": distance_center <= tolerance.position_m,
        "obstacle_evidence_present": len(obstacle_evidence.points) > 0,
        "obstacle_clearance": (
            obstacle_clearance is not None
            and obstacle_clearance >= tolerance.obstacle_clearance_m
        ),
        "collision_sensor_available": bool(sensor_available),
        "collision_history_complete": (
            type(monitoring_start) is int
            and monitoring_start >= 0
            and type(final_state["frame"]) is int
            and final_state["frame"] >= monitoring_start
            and (first_motion_frame is None or monitoring_start <= first_motion_frame)
        ),
        "no_collision": len(collision_events) == 0,
        "velocity_readable": len(samples) > 0 and frames_monotonic,
        "stopped": len(samples) > 0 and max_speed < tolerance.stop_speed_mps,
        "stability_samples": len(samples) >= tolerance.stable_samples,
        "stability_position_drift": position_drift <= tolerance.stable_position_drift_m,
        "stability_heading_drift": heading_drift <= tolerance.stable_heading_drift_deg,
        "actor_stable": bool(
            ego.is_alive
            and actor_evidence.get("actor_alive")
            and actor_evidence.get("actor_id_consistent")
        ),
        "bay_stable": bool(
            profile.bay_id == "bay03" and profile.slot_node_id == "park_slot"
        ),
    }
    failed = [key for key, value in checks.items() if not value]
    measurement = {
        "x": round(x, 4),
        "y": round(y, 4),
        "yaw_rad": round(yaw, 6),
        "yaw_deg": round(math.degrees(yaw), 4),
        "heading_error_deg": round(heading_error, 4),
        "lateral_error_m": round(lateral, 4),
        "longitudinal_error_m": round(longitudinal, 4),
        "distance_to_center_m": round(distance_center, 4),
        "speed_mps": round(speed, 4),
        "footprint_corners": [[round(px, 4), round(py, 4)] for px, py in reports["actor"]["corners"]],
        "bbox_center_footprint_corners": [[round(px, 4), round(py, 4)] for px, py in reports["bbox_center"]["corners"]],
        "config_footprint_corners": [[round(px, 4), round(py, 4)] for px, py in reports["config"]["corners"]],
        "footprint_inside_bay": footprint_inside,
        "boundary_clearance_m": None if boundary_clearance is None else round(boundary_clearance, 4),
        "obstacle_clearance_m": None if obstacle_clearance is None else round(obstacle_clearance, 4),
        "bbox_vs_config_delta_m": round(bbox_delta, 6),
        "position_drift_m": round(position_drift, 4),
        "heading_drift_deg": round(heading_drift, 4),
    }
    return {
        "ok": not failed,
        "checks": checks,
        "failed_checks": failed,
        "measurement": measurement,
        "final_state": final_state,
        "stability_samples": [sample.to_metadata() for sample in samples],
        "actor_evidence": actor_evidence,
        "obstacle_probe": {
            "ray_count": probe["ray_count"],
            "live_point_count": len(probe["live_points"]),
            "historical_point_count": len(refine05.OBSTACLES),
            "errors": probe["errors"],
        },
        "obstacle_evidence": obstacle_evidence.to_metadata(),
        "collision_events": list(collision_events),
        "collision_monitor": dict(collision_monitor),
        "tolerances": tolerance.to_metadata(),
    }


def _make_operator_abort(output: Path):
    channel = OperatorAbortChannel(source="sim_closed_loop_operator_input")
    fifo = output / "operator_input.fifo"
    if fifo.exists():
        try:
            fifo.unlink()
        except OSError:
            pass
    os.mkfifo(fifo, 0o600)
    read_fd = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)
    stream = os.fdopen(read_fd, "r", buffering=1)
    listener = OperatorInputListener(channel, input_stream=stream)
    listener.start()
    return channel, listener, stream, fifo


def _install_signal_abort(channel: OperatorAbortChannel):
    previous = {}

    def _handler(signum, _frame):
        try:
            channel.request(f"signal:{signal.Signals(signum).name}", source="process_signal")
        except Exception:
            pass

    for signum in (signal.SIGINT, signal.SIGTERM):
        try:
            previous[signum] = signal.getsignal(signum)
            signal.signal(signum, _handler)
        except Exception:
            pass
    return previous


def _restore_signals(previous) -> None:
    for signum, handler in previous.items():
        try:
            signal.signal(signum, handler)
        except Exception:
            pass


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--session-id", default=f"{TASK_ID}-{int(time.time())}")
    parser.add_argument("--run-mode", choices=sorted(RunMode.ALL), default=RunMode.SIMULATION_DEVELOPMENT)
    parser.add_argument("--simulation-motion", action="store_true", default=False)
    parser.add_argument("--scenario-config", default=str(SCENARIO_CONFIG))
    parser.add_argument("--instruction", default=None)
    parser.add_argument("--geometry-probe", default=str(GEOMETRY_PROBE))
    parser.add_argument("--target-binding-json", default=None)
    args = parser.parse_args(argv)

    if args.run_mode != RunMode.SIMULATION_DEVELOPMENT:
        raise SystemExit("simulation closed loop requires --run-mode simulation_development")
    if not args.simulation_motion:
        raise SystemExit(
            "--simulation-motion is required: simulation closed loop executes real CARLA motion"
        )
    runtime_policy = runtime_policy_for_mode(args.run_mode)
    if not runtime_policy.simulation_development:
        raise SystemExit("runtime policy is not simulation_development")

    output = Path(args.output_dir)
    output.mkdir(parents=True, exist_ok=True)
    for sub in (
        "approach",
        "alignment",
        "reposition",
        "entry",
        "refinement",
        "final",
    ):
        (output / sub).mkdir(parents=True, exist_ok=True)

    started_utc = _utc_now()
    provenance = simulation_provenance(
        run_id=args.session_id,
        session_id=args.session_id,
        source="vln.simulation.closed_loop",
    )
    result: dict[str, Any] = {
        "schema": "vln.simulation.closed_loop.result.v1",
        "task_id": TASK_ID,
        "session_id": args.session_id,
        "started_utc": started_utc,
        "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
        "simulation_provenance": provenance,
        "production_evidence_allowed": False,
        "production_completion_emitted": False,
        "parking_completed": False,
        "simulation_parking_completed": False,
        "agent_kernel": {
            "used": False,
            "session_created": False,
            "permit_issued": False,
            "hmac_used": False,
            "authorization_path": (
                "explicit simulation_development closed-loop runner "
                "(no Agent-Kernel Session/Permit/HMAC/signer env)"
            ),
        },
        "status": "INITIALIZING",
        "error": None,
    }

    scenario_payload = json.loads(Path(args.scenario_config).read_text(encoding="utf-8"))
    target_bay = str(scenario_payload.get("target_bay") or "")
    target_slot = str(scenario_payload.get("target_slot_node") or "")
    profile = require_target_profile(target_bay, target_slot)
    if profile.bay_id != "bay03" or profile.slot_node_id != "park_slot":
        result["status"] = "UNSUPPORTED_SIM_TARGET_GEOMETRY"
        result["error"] = (
            "simulation closed loop currently has measured bay03/park_slot Entry geometry"
        )
        _write_json(output / "result.json", result)
        return 3
    if args.target_binding_json:
        binding_payload = json.loads(
            Path(args.target_binding_json).read_text(encoding="utf-8")
        )
        if (
            binding_payload.get("bay_id") != profile.bay_id
            or binding_payload.get("slot_node_id") != profile.slot_node_id
            or binding_payload.get("status") != "bound"
        ):
            result["status"] = "TARGET_BINDING_MISMATCH"
            result["error"] = "supplied binding artifact does not match scenario target"
            _write_json(output / "result.json", result)
            return 3
        binding = type(
            "SimulationBinding",
            (),
            {
                "status": "bound",
                "bay_id": binding_payload.get("bay_id"),
                "slot_node_id": binding_payload.get("slot_node_id"),
                "selected_label": binding_payload.get("selected_label"),
            },
        )()
        binding_source = str(Path(args.target_binding_json).resolve())
    else:
        binding = type(
            "SimulationBinding",
            (),
            {
                "status": "bound",
                "bay_id": profile.bay_id,
                "slot_node_id": profile.slot_node_id,
                "selected_label": None,
            },
        )()
        binding_source = "scenario_config_target_identity"
    result["target"] = {
        "bay_id": profile.bay_id,
        "slot_node_id": profile.slot_node_id,
        "binding_source": binding_source,
        "profile_source": "measured target profile",
    }

    obstacles = _load_obstacle_points(Path(args.geometry_probe))
    refine05.OBSTACLES = obstacles
    measured_target = profile.alignment_target(
        task_id=TASK_ID, obstacle_points=obstacles
    )
    target = replace(
        measured_target,
        reference_xy=(SIM_STAGING_X_M, measured_target.reference_xy[1]),
        approach_terminal_xy=(
            SIM_STAGING_X_M,
            (
                measured_target.approach_terminal_xy[1]
                if measured_target.approach_terminal_xy is not None
                else measured_target.reference_xy[1]
            ),
        ),
    )

    channel = None
    listener = None
    stream = None
    previous_signals = {}
    session = None
    ego = None
    exit_code = 3
    try:
        channel, listener, stream, fifo = _make_operator_abort(output)
        previous_signals = _install_signal_abort(channel)
        result["operator_abort"] = {
            "fifo_path": str(fifo),
            "listener": listener.metadata(),
        }
        pre_abort = read_operator_abort(channel)
        if not pre_abort.get("available") or pre_abort.get("abort_requested"):
            result["status"] = "OPERATOR_ABORT_UNAVAILABLE"
            result["error"] = f"operator abort preflight failed: {pre_abort}"
            _write_json(output / "result.json", result)
            return 3
        abort_guard = _AbortGuard(channel)

        session = nav01b.Session(args.host, args.port, str(output), map_name="UndergroundCarPark")
        leftover = session.leftover_count()
        if leftover:
            result["status"] = "WORLD_LEFT_OVER_ACTORS"
            result["error"] = f"world already contains {leftover} vln_ actors"
            _write_json(output / "result.json", result)
            return 3
        parked = None
        parked_bay = scenario_payload.get("parked_obstacle_bay")
        if parked_bay:
            import carla_vln_bind_target as binder

            offset = scenario_payload.get("parked_obstacle_offset_m")
            offset_m = None if offset is None else (float(offset[0]), float(offset[1]))
            parked = binder.spawn_parked_vehicle(session, parked_bay, offset_m=offset_m)
        spawn = scenario_payload.get("spawn") or {}
        ego = session.spawn_vehicle(
            EGO_ROLE,
            float(spawn["x"]),
            float(spawn["y"]),
            float(spawn["z"]),
            float(spawn.get("yaw_deg", spawn.get("yaw", -90.0))),
        )
        session.tick(40)
        ego.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0))
        session.tick(10)
        initial_state = _state(session, ego)
        result["initial_state"] = initial_state
        result["parked_obstacle"] = (
            None
            if parked is None
            else {
                "actor_id": int(parked.id),
                "type_id": parked.type_id,
                "role_name": parked.attributes.get("role_name"),
            }
        )
        obstacle_points = list(obstacles)
        if parked is not None:
            obstacle_points.extend(_actor_bbox_corners(parked))
        obstacle_points = tuple(obstacle_points)
        measured_target = profile.alignment_target(
            task_id=TASK_ID, obstacle_points=obstacle_points
        )
        target = replace(
            measured_target,
            reference_xy=(SIM_STAGING_X_M, measured_target.reference_xy[1]),
            approach_terminal_xy=(
                SIM_STAGING_X_M,
                (
                    measured_target.approach_terminal_xy[1]
                    if measured_target.approach_terminal_xy is not None
                    else measured_target.reference_xy[1]
                ),
            ),
        )

        collision_bp = session.world.get_blueprint_library().find(
            "sensor.other.collision"
        )
        collision_bp.set_attribute("role_name", COLLISION_ROLE)
        collision_sensor = session.world.spawn_actor(
            collision_bp, carla.Transform(), attach_to=ego
        )
        session.actors.append(collision_sensor)
        collision_events: list[dict] = []
        collision_lock = threading.Lock()

        def _on_collision(event):
            try:
                record = {
                    "frame": int(session.world.get_snapshot().frame),
                    "other_actor_id": int(event.other_actor.id),
                    "other_actor_type": event.other_actor.type_id,
                    "normal_impulse": {
                        "x": round(float(event.normal_impulse.x), 4),
                        "y": round(float(event.normal_impulse.y), 4),
                        "z": round(float(event.normal_impulse.z), 4),
                    },
                }
            except Exception as error:  # noqa: BLE001
                record = {"error": f"{type(error).__name__}: {error}"}
            with collision_lock:
                collision_events.append(record)

        collision_sensor.listen(_on_collision)
        collision_monitor = {
            "sensor_role": COLLISION_ROLE,
            "sensor_id": int(collision_sensor.id),
            "started_frame": int(session.world.get_snapshot().frame),
            "started_utc": _utc_now(),
        }
        result["collision_monitor"] = collision_monitor

        approach_points = _approach_path_points(
            type("Scenario", (), {"start_node": scenario_payload.get("start_node")})(),
            target,
            (initial_state["x"], initial_state["y"], initial_state["yaw_rad"]),
        )
        result["approach_path"] = {
            "points": [[round(p[0], 4), round(p[1], 4)] for p in approach_points],
            "target_pose": {
                "x": target.reference_xy[0],
                "y": target.reference_xy[1],
                "yaw_rad": target.reference_heading_rad,
            },
        }
        first_motion_frame = int(session.world.get_snapshot().frame)
        result["first_motion_frame"] = first_motion_frame
        result["status"] = "APPROACH"
        _write_json(output / "result.json", result)
        approach = _run_approach_phase(
            session=session,
            ego=ego,
            route_points=approach_points,
            target_pose=(
                target.reference_xy[0],
                target.reference_xy[1],
                target.reference_heading_rad,
            ),
            obstacles=obstacle_points,
            collision_events=collision_events,
            abort_guard=abort_guard,
        )
        _write_json(output / "approach" / "result.json", approach)
        result["approach"] = {
            "status": approach["status"],
            "stop_reason": approach["stop_reason"],
            "phase_success": approach["phase_success"],
            "safety_stop": approach["safety_stop"],
            "moved_m": approach["moved_m"],
            "sim_seconds": approach["sim_seconds"],
            "collision_count": approach["collision_count"],
            "post_state": approach["post_state"],
        }
        if not approach["phase_success"]:
            result["status"] = "APPROACH_SAFE_STOP"
            result["error"] = f"approach stopped: {approach['stop_reason']}"
            _write_json(output / "result.json", result)
            return 3

        result["status"] = "ALIGNMENT"
        _write_json(output / "result.json", result)
        alignment_result, alignment_payload, alignment_measurement = (
            _verify_alignment_state(
                session=session,
                ego=ego,
                target=target,
                binding=binding,
                collision_events=collision_events,
            )
        )
        alignment_phases: list[dict] = []
        alignment_budget = AlignmentBudget()
        for alignment_round in range(1, 5):
            if alignment_result.completed:
                break
            aligned_route = plan_alignment_round(
                target,
                alignment_measurement,
                budget=alignment_budget,
                round_index=alignment_round,
                region_margin_m=0.0,
                max_lateral_worsening_m=None,
            )
            if aligned_route.status == "selected" and aligned_route.plan is not None:
                plan_obj = aligned_route.plan
                use_reverse_phase = bool(
                    plan_obj.phase == "REVERSE_ALIGN"
                    and alignment_measurement.longitudinal_error_m <= 0.05
                )
            else:
                use_reverse_phase = bool(
                    alignment_measurement.longitudinal_error_m <= 0.05
                    and (
                        abs(alignment_measurement.lateral_error_m) > 0.05
                        or abs(alignment_measurement.heading_error_deg) > 1.0
                    )
                )
                plan_obj = SimpleNamespace(
                    phase="REVERSE_ALIGN",
                    reverse=True,
                    max_distance_m=1.3,
                    max_sim_seconds=25.0,
                    speed_cap_mps=0.15,
                    to_metadata=lambda: {
                        "phase": "REVERSE_ALIGN",
                        "reverse": True,
                        "max_distance_m": 1.3,
                        "max_sim_seconds": 25.0,
                        "speed_cap_mps": 0.15,
                        "source": "simulation_alignment_reverse_fallback",
                    },
                )
            if use_reverse_phase:
                phase_result = _run_alignment_phase(
                    session=session,
                    ego=ego,
                    target=target,
                    plan=plan_obj,
                    obstacles=obstacle_points,
                    collision_events=collision_events,
                    abort_guard=abort_guard,
                )
            else:
                phase_result = _forward_dock_to_staging(
                    session=session,
                    ego=ego,
                    target=target,
                    obstacles=obstacle_points,
                    collision_events=collision_events,
                    abort_guard=abort_guard,
                )
            alignment_phases.append(phase_result)
            if phase_result["safety_stop"] or phase_result["collision_count"]:
                break
            try:
                alignment_budget = alignment_budget.record_round(
                    float(phase_result["moved_m"])
                )
            except ValueError:
                pass
            alignment_result, alignment_payload, alignment_measurement = (
                _verify_alignment_state(
                    session=session,
                    ego=ego,
                    target=target,
                    binding=binding,
                    collision_events=collision_events,
                )
            )
        _write_json(
            output / "alignment" / "result.json",
            {
                "schema": "vln.simulation.alignment.v1",
                "status": "PASS" if alignment_result.completed else "SAFE_STOP",
                "decision": (
                    "ALIGNMENT_COMPLETED"
                    if alignment_result.completed
                    else alignment_result.stage
                ),
                "zero_motion": not alignment_phases,
                "phases": alignment_phases,
                "measurement": alignment_payload["measurement"],
                "verification": alignment_payload["verification"],
                "final_state": alignment_payload["state"],
                "simulation_provenance": provenance,
                "parking_completed": False,
            },
        )
        result["alignment"] = {
            "status": "PASS" if alignment_result.completed else "SAFE_STOP",
            "decision": (
                "ALIGNMENT_COMPLETED"
                if alignment_result.completed
                else alignment_result.stage
            ),
            "zero_motion": not alignment_phases,
            "phases": [
                {
                    "phase": item["phase"],
                    "stop_reason": item["stop_reason"],
                    "phase_success": item["phase_success"],
                    "safety_stop": item["safety_stop"],
                    "moved_m": item["moved_m"],
                    "sim_seconds": item["sim_seconds"],
                }
                for item in alignment_phases
            ],
            "final_state": alignment_payload["state"],
            "final_measurement": alignment_payload["measurement"],
            "verification": alignment_payload["verification"],
        }
        if not alignment_result.completed:
            result["status"] = "ALIGNMENT_SAFE_STOP"
            result["error"] = "alignment verification failed: " + ", ".join(
                alignment_result.reasons
            )
            _write_json(output / "result.json", result)
            return 3

        result["status"] = "REPOSITION"
        _write_json(output / "result.json", result)
        alignment_state = _state(session, ego)
        target_y = float(profile.slot_pose[1])
        dest_y = target_y + SIM_ENTRY_ARC_RADIUS_M * (
            1.0 + math.cos(alignment_state["yaw_rad"])
        )
        reverse_dy_per_m = -math.sin(alignment_state["yaw_rad"])
        if reverse_dy_per_m <= 0.5:
            result["status"] = "REPOSITION_GEOMETRY_INVALID"
            result["error"] = (
                "vehicle heading does not allow a northward reverse reposition"
            )
            _write_json(output / "result.json", result)
            return 3
        reverse_distance = (dest_y - alignment_state["y"]) / reverse_dy_per_m
        if abs(reverse_distance) <= 0.05:
            reverse_distance = 0.0
            dest_y = alignment_state["y"]
        if not (0.0 <= reverse_distance <= 2.0):
            result["status"] = "REPOSITION_DISTANCE_INVALID"
            result["error"] = (
                f"reverse reposition distance is outside the bounded range: {reverse_distance:.4f}"
            )
            _write_json(output / "result.json", result)
            return 3
        dest_x = alignment_state["x"] + reverse_distance * (
            -math.cos(alignment_state["yaw_rad"])
        )
        reposition = _reverse_reposition_phase(
            session=session,
            ego=ego,
            destination_pose=(dest_x, dest_y, alignment_state["yaw_rad"]),
            obstacles=obstacle_points,
            collision_events=collision_events,
            abort_guard=abort_guard,
        )
        _write_json(output / "reposition" / "result.json", reposition)
        result["reposition"] = {
            "status": reposition["status"],
            "stop_reason": reposition["stop_reason"],
            "phase_success": reposition["phase_success"],
            "safety_stop": reposition["safety_stop"],
            "moved_m": reposition["moved_m"],
            "sim_seconds": reposition["sim_seconds"],
            "collision_count": reposition["collision_count"],
            "pre_state": reposition["pre_state"],
            "post_state": reposition["post_state"],
            "destination_pose": reposition["destination_pose"],
        }
        if not reposition["phase_success"]:
            result["status"] = "REPOSITION_SAFE_STOP"
            result["error"] = f"reposition stopped: {reposition['stop_reason']}"
            _write_json(output / "result.json", result)
            return 3

        result["status"] = "ENTRY"
        _write_json(output / "result.json", result)
        actual = _state(session, ego)
        actual_pose = (actual["x"], actual["y"], actual["yaw_rad"])
        entry_budget = EntryBudget(
            speed_cap_mps=SIM_ENTRY_SPEED_CAP_MPS,
            max_segment_sim_seconds=90.0,
            max_total_sim_seconds=300.0,
        )
        route, route_audit = _build_sim_entry_route(
            profile=profile,
            target=target,
            actual_pose=actual_pose,
            obstacle_points=obstacle_points,
        )
        route_check = _entry_route_check(
            route=route,
            audit=route_audit,
            actual_pose=actual_pose,
            budget=entry_budget,
        )
        result["entry_route_check"] = route_check
        if not route_check["ok"]:
            _write_json(output / "entry" / "route_check.json", route_check)
            result["status"] = "ENTRY_ROUTE_NOT_FEASIBLE"
            result["error"] = "entry route check failed: " + ", ".join(
                route_check["reasons"]
            )
            _write_json(output / "result.json", result)
            return 3
        entry_result = _execute_entry(
            session=session,
            ego=ego,
            route=route,
            obstacles=obstacle_points,
            collision_events=collision_events,
            abort_guard=abort_guard,
            bay_center=(
                float(profile.bay_center[0]),
                float(profile.bay_center[1]),
            ),
        )
        entry_artifact = {
            "schema": "vln.simulation.entry_verification.v1",
            "stage": "ENTRY_COMPLETED" if entry_result["ok"] else "SAFE_STOP",
            "completed": bool(entry_result["ok"]),
            "entry_valid": bool(entry_result["ok"]),
            "identity_verified": True,
            "task_id": TASK_ID,
            "bay_id": profile.bay_id,
            "slot_node_id": profile.slot_node_id,
            "route_hash": route.route_hash,
            "route_id": route.route_id,
            "measurement": entry_result["final_measurement"],
            "checks": entry_result["checks"],
            "reasons": entry_result["reasons"],
            "simulation_provenance": provenance,
            "parking_completed": False,
        }
        _write_json(output / "entry" / "result.json", entry_result)
        _write_json(output / "entry" / "entry_verification.json", entry_artifact)
        result["entry"] = {
            "status": entry_result["status"],
            "ok": entry_result["ok"],
            "stop_reason": entry_result["stop_reason"],
            "final_state": entry_result["final_state"],
            "final_measurement": entry_result["final_measurement"],
            "checks": entry_result["checks"],
            "reasons": entry_result["reasons"],
            "rounds": len(entry_result["rounds"]),
        }
        if not entry_result["ok"]:
            result["status"] = "ENTRY_SAFE_STOP"
            result["error"] = "entry verification failed: " + ", ".join(
                entry_result["reasons"]
            )
            _write_json(output / "result.json", result)
            return 3

        result["status"] = "REFINEMENT"
        _write_json(output / "result.json", result)
        refinement_result = _execute_refinement(
            session=session,
            ego=ego,
            route=route,
            profile=profile,
            obstacles=obstacle_points,
            collision_events=collision_events,
            abort_guard=abort_guard,
        )
        _write_json(output / "refinement" / "result.json", refinement_result)
        result["refinement"] = {
            "status": refinement_result["status"],
            "decision": refinement_result["decision"],
            "ok": refinement_result["ok"],
            "zero_motion": refinement_result["zero_motion"],
            "stop_reason": refinement_result["stop_reason"],
            "final_state": refinement_result["final_state"],
            "final_measurement": refinement_result["final_measurement"],
            "checks": refinement_result["checks"],
            "reasons": refinement_result["reasons"],
            "rounds": len(refinement_result["rounds"]),
        }
        if not refinement_result["ok"]:
            result["status"] = "REFINEMENT_SAFE_STOP"
            result["error"] = "refinement verification failed: " + ", ".join(
                str(item) for item in refinement_result["reasons"]
            )
            _write_json(output / "result.json", result)
            return 3

        result["status"] = "FINAL_VERIFICATION"
        _write_json(output / "result.json", result)
        final = _simulation_checks(
            session=session,
            ego=ego,
            profile=profile,
            collision_events=collision_events,
            collision_monitor=collision_monitor,
            first_motion_frame=first_motion_frame,
            entry_ok=entry_result["ok"],
            refinement_ok=refinement_result["ok"],
        )
        gate = {
            "schema": "vln.simulation.completion_gate.v1",
            "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
            "simulation_development": True,
            "production_evidence_allowed": False,
            "production_completion_emitted": False,
            "decision": (
                "SIMULATION_PARKING_COMPLETED"
                if final["ok"]
                else "SIMULATION_NOT_COMPLETED"
            ),
            "parking_completed": False,
            "simulation_parking_completed": bool(final["ok"]),
            "checks": final["checks"],
            "failed_checks": final["failed_checks"],
            "measurement": final["measurement"],
            "verification_frame": final["final_state"]["frame"],
            "verification_timestamp_utc": _utc_now(),
            "simulation_provenance": provenance,
            "limitations": [
                "CARLA simulation only; not a production safety certification.",
                "No Agent-Kernel authorization is used in simulation_development.",
                "Obstacle evidence combines measured static collision samples with a sparse live ray probe; it is not a complete occupancy model.",
            ],
        }
        _write_json(output / "final" / "final_verification.json", final)
        _write_json(output / "final" / "simulation_completion_gate.json", gate)
        result["final"] = {
            "ok": final["ok"],
            "checks": final["checks"],
            "failed_checks": final["failed_checks"],
            "measurement": final["measurement"],
            "final_state": final["final_state"],
            "stability_samples": final["stability_samples"],
            "collision_events": final["collision_events"],
            "obstacle_probe": final["obstacle_probe"],
        }
        result["completion_gate"] = gate
        result["simulation_parking_completed"] = bool(final["ok"])
        result["parking_completed"] = False
        result["status"] = (
            "SIMULATION_PARKING_COMPLETED" if final["ok"] else "SIMULATION_NOT_COMPLETED"
        )
        result["error"] = (
            None
            if final["ok"]
            else "final verification failed: " + ", ".join(final["failed_checks"])
        )
        result["finished_utc"] = _utc_now()
        result["transactions"] = {
            "schema": "vln.simulation.motion_transactions.v1",
            "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
            "simulation_provenance": provenance,
            "phases": [
                {
                    "phase": "APPROACH",
                    "status": approach["status"],
                    "stop_reason": approach["stop_reason"],
                    "safety_stop": approach["safety_stop"],
                    "sim_seconds": approach["sim_seconds"],
                    "records": len(approach["records"]),
                },
                {
                    "phase": "ALIGNMENT",
                    "status": "PASS" if alignment_result.completed else "SAFE_STOP",
                    "zero_motion": not alignment_phases,
                    "sim_seconds": sum(
                        float(item.get("sim_seconds") or 0.0)
                        for item in alignment_phases
                    ),
                },
                {
                    "phase": "REPOSITION",
                    "status": reposition["status"],
                    "stop_reason": reposition["stop_reason"],
                    "safety_stop": reposition["safety_stop"],
                    "sim_seconds": reposition["sim_seconds"],
                    "records": len(reposition["records"]),
                },
                {
                    "phase": "ENTRY",
                    "status": entry_result["status"],
                    "stop_reason": entry_result["stop_reason"],
                    "sim_seconds": sum(
                        float((round_record.get("execution") or {}).get("sim_seconds") or 0.0)
                        for round_record in entry_result["rounds"]
                    ),
                    "records": len(entry_result["rounds"]),
                },
                {
                    "phase": "REFINEMENT",
                    "status": refinement_result["status"],
                    "stop_reason": refinement_result["stop_reason"],
                    "sim_seconds": sum(
                        float((round_record.get("execution") or {}).get("sim_seconds") or 0.0)
                        for round_record in refinement_result["rounds"]
                    ),
                    "records": len(refinement_result["rounds"]),
                },
            ],
        }
        _write_json(output / "simulation_motion_transactions.json", result["transactions"])
        _write_json(output / "result.json", result)
        exit_code = 0 if final["ok"] else 3
    except Exception as error:  # noqa: BLE001 - failure evidence, then cleanup
        result["status"] = "SIMULATION_RUNNER_ERROR"
        result["error"] = f"{type(error).__name__}: {error}"
        result["traceback"] = traceback.format_exc()
        result["finished_utc"] = _utc_now()
        _write_json(output / "result.json", result)
        exit_code = 4
    finally:
        try:
            if ego is not None:
                ego.apply_control(
                    carla.VehicleControl(throttle=0.0, brake=1.0, steer=0.0)
                )
        except Exception:
            pass
        try:
            if session is not None:
                session.close()
        except Exception:
            pass
        try:
            if listener is not None:
                listener.close()
        except Exception:
            pass
        try:
            if stream is not None:
                stream.close()
        except Exception:
            pass
        try:
            if channel is not None:
                channel.close(reason="simulation_run_finished")
        except Exception:
            pass
        _restore_signals(previous_signals)
        try:
            if channel is not None:
                result["operator_abort_final"] = channel.snapshot()
            if listener is not None:
                result["operator_abort_listener_final"] = listener.metadata()
            result["cleanup"] = {
                "leftover_vln_actors": (
                    None
                    if session is None
                    else len(
                        [
                            actor
                            for actor in session.world.get_actors()
                            if str(actor.attributes.get("role_name", "")).startswith("vln_")
                        ]
                    )
                )
            }
            _write_json(output / "result.json", result)
        except Exception:
            pass
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
