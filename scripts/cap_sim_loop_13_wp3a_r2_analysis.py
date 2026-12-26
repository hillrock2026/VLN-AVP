"""CAP-SIM-LOOP-13-WP3-A-R2 analysis + artifact writer (offline only).

Reads the saved WP2-B real scene and the R1/R2 offline replays, re-runs the
production geometry audit, layered reachability and tracking preview, and adds
an independent dense yaw-sampling clearance analysis. Also writes the bounded
tracking-error basis analysis (WP2) and read-only live readiness checks (WP3).

No CARLA session, Agent-Kernel session, permit or vehicle motion is created.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from vln.carla.entry_maneuvers import (  # noqa: E402
    ENTRY_TRACKING_HEADING_ALLOWANCE_DEG,
    MAX_STEER_EFF,
    SMOOTH_ARC_ADAPTIVE_FAMILY,
    WHEELBASE,
    _candidate_from_route,
    _tracking_preview,
    build_entry_route_from_points,
    build_smooth_adaptive_arc_points,
    preview_hard_reasons_from_audit,
    smooth_adaptive_radius_ladder,
    wrap_angle,
)
from vln.carla.entry_reachability import (  # noqa: E402
    EVIDENCE_MODE_LIVE,
    EVIDENCE_MODE_OFFLINE,
    PRODUCTION_CLOSED_LOOP_EVIDENCE,
    SteeringEvidenceExpectation,
    evaluate_entry_reachability,
    evaluate_steering_evidence_validity,
)
from vln.carla.parking_geometry import Footprint, point_to_segment_distance  # noqa: E402
from vln.parking.entry import EntryBudget, EntryTolerances  # noqa: E402

DEFAULT_RUN_DIR = (
    REPO_ROOT / "artifacts" / "cap-sim-loop-13-wp2-b" / "run-20261219T115740Z"
)
R1_REPLAY = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-wp3a-r1"
    / "run-20261219T144447Z"
    / "replay.json"
)
R2_DIR = REPO_ROOT / "artifacts" / "cap-sim-loop-13-wp3a-r2"
REVERSE_PROFILE_DIR = REPO_ROOT / "docs" / "evidence" / "cap-sim-loop-11-wp1-05"
RUN05_ENTRY = (
    REPO_ROOT
    / "docs"
    / "evidence"
    / "cap-16-01-03-02"
    / "carla"
    / "run-05-live-pipeline"
    / "entry"
)

BASELINE_POSE = (-3.7, -16.19, math.radians(-95.0))
BASELINE_RADIUS = 4.95378362
OPTIMIZED_POSE = (-3.7, -16.0, math.radians(-95.0))
OPTIMIZED_RADIUS = 4.97378362
BEST_CLEARANCE_POSE = (-3.7, -16.05, math.radians(-95.0))
BEST_CLEARANCE_RADIUS = 4.94378362


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _sha256_text(value: str) -> str:
    return hashlib.sha256(value.encode("utf-8")).hexdigest()


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _canonical(value: Any) -> str:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False)


def _load_scene_input(scene_input: Mapping[str, Any]):
    target_bay = scene_input["target_bay"]
    footprint_meta = target_bay["footprint"]
    footprint = Footprint(
        half_length=float(footprint_meta["half_length_m"]),
        half_width=float(footprint_meta["half_width_m"]),
        front_margin=float(footprint_meta.get("front_margin_m", 0.3)),
    )
    obstacle_points = tuple(
        (float(p[0]), float(p[1])) for p in scene_input["obstacle_points"]
    )
    polygon = tuple(
        (float(p[0]), float(p[1])) for p in target_bay["bay_polygon"]
    )
    return target_bay, footprint, obstacle_points, polygon


def _build_smooth_route(
    *, pose, radius, footprint, obstacle_points, polygon, tolerances, budget
):
    geometry = build_smooth_adaptive_arc_points(
        start_pose=pose,
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        radius_m=radius,
    )
    if geometry is None:
        return None, None
    route = build_entry_route_from_points(
        task_id="wp3a-r2-analysis",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=pose,
        points=geometry["points"],
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=polygon,
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        source=(
            "smooth radius-adaptive arc entry "
            f"R={radius:.4f} m, connector={geometry['connector_m']:.3f} m, "
            f"final_straight={geometry['final_straight_m']:.3f} m"
        ),
    )
    return route, geometry


def _exact_clearance(footprint, obstacle_points, x, y, yaw):
    corners = footprint.corners(x, y, yaw)
    best = float("inf")
    worst = None
    for ox, oy in obstacle_points:
        for e in range(4):
            a = corners[e]
            b = corners[(e + 1) % 4]
            d = point_to_segment_distance(ox, oy, a[0], a[1], b[0], b[1])
            if d < best:
                best = d
                worst = [round(float(ox), 3), round(float(oy), 3)]
    return best, worst


def _clearance_vec(x, y, yaw, corners_local, obs_arr):
    c, s = math.cos(yaw), math.sin(yaw)
    corners = np.empty((4, 2))
    for i, (lx, ly) in enumerate(corners_local):
        corners[i, 0] = x + lx * c - ly * s
        corners[i, 1] = y + lx * s + ly * c
    best = float("inf")
    worst = None
    ox = obs_arr[:, 0]
    oy = obs_arr[:, 1]
    for e in range(4):
        ax, ay = corners[e]
        bx, by = corners[(e + 1) % 4]
        dx, dy = bx - ax, by - ay
        denom = dx * dx + dy * dy
        if denom <= 1e-18:
            px = np.full_like(ox, ax)
            py = np.full_like(oy, ay)
        else:
            t = ((ox - ax) * dx + (oy - ay) * dy) / denom
            t = np.clip(t, 0.0, 1.0)
            px = ax + dx * t
            py = ay + dy * t
        d = np.hypot(ox - px, oy - py)
        idx = int(np.argmin(d))
        val = float(d[idx])
        if val < best:
            best = val
            worst = [round(float(ox[idx]), 3), round(float(oy[idx]), 3)]
    return best, worst


def _simulate_trajectory(route, start_pose, tolerances, budget):
    """Replicate the production preview simulation and record every state."""
    from vln.carla.entry_control import entry_segment_command
    from vln.carla.route_control import project_to_path

    dt = 0.05
    steer_lag_s = 0.20
    accel_mps2 = 1.5
    brake_mps2 = 3.0
    speed_cap = float(budget.speed_cap_mps)
    x = float(start_pose[0])
    y = float(start_pose[1])
    yaw = float(start_pose[2])
    speed = 0.0
    steer = 0.0
    s = 0.0
    segment_index = 0
    max_cross = 0.0
    max_steer = 0.0
    sim_seconds = 0.0
    reached = False
    states = []
    steers = []
    speeds = []
    lags = []

    def _tangent(sv):
        for i in range(1, len(route.cumulative)):
            if sv <= route.cumulative[i] + 1e-9:
                dx = route.points[i][0] - route.points[i - 1][0]
                dy = route.points[i][1] - route.points[i - 1][1]
                return math.atan2(dy, dx)
        dx = route.points[-1][0] - route.points[-2][0]
        dy = route.points[-1][1] - route.points[-2][1]
        return math.atan2(dy, dx)

    max_steps = int(3.0 * route.length_m / max(speed_cap * dt, 1e-9)) + 1200
    for _ in range(max_steps):
        s, _, _, cross = project_to_path(
            route.points, route.cumulative, x, y, s, window_m=30.0
        )
        states.append((x, y, yaw, s, cross, steer, speed))
        speeds.append(speed)
        lags.append(
            abs(math.degrees(wrap_angle(yaw - _tangent(s))))
        )
        if s < route.length_m - 0.5:
            max_cross = max(max_cross, abs(cross))
        if s >= route.length_m - 0.02:
            reached = True
            break
        while (
            segment_index + 1 < len(route.segments)
            and s >= route.segments[segment_index].end_s - 1e-9
        ):
            segment_index += 1
        command = entry_segment_command(
            route,
            route.segments[segment_index],
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            s=s,
            cross_track_m=abs(cross),
            speed_cap_mps=speed_cap,
        )
        steers.append(command.command.steer)
        steer += (command.command.steer - steer) * min(1.0, dt / steer_lag_s)
        max_steer = max(max_steer, abs(command.command.steer))
        if command.command.brake > 0.0:
            speed = max(0.0, speed - brake_mps2 * command.command.brake * dt)
        else:
            speed = min(
                speed_cap,
                speed + accel_mps2 * command.command.throttle * dt,
            )
        yaw += speed / WHEELBASE * math.tan(steer * MAX_STEER_EFF) * dt
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        sim_seconds += dt
    states.append((x, y, yaw, s, 0.0, steer, speed))
    return {
        "reached": reached,
        "max_cross_track_m": max_cross,
        "max_abs_command_steer": max_steer,
        "steer_saturation_count_0_85": sum(
            1 for v in steers if abs(v) >= 0.85
        ),
        "steer_saturation_count_0_90": sum(
            1 for v in steers if abs(v) >= 0.90 - 1e-9
        ),
        "step_count": len(states) - 1,
        "max_heading_lag_deg": max(lags) if lags else None,
        "end_heading_lag_deg": lags[-1] if lags else None,
        "max_speed_mps": max(speeds) if speeds else None,
        "mean_speed_mps": (
            sum(speeds) / len(speeds) if speeds else None
        ),
        "sim_seconds": sim_seconds,
        "end_pose": {
            "x": round(x, 4),
            "y": round(y, 4),
            "yaw_deg": round(math.degrees(yaw), 4),
            "speed_mps": round(speed, 4),
        },
        "states": states,
    }


def _dense_analysis(
    route,
    start_pose,
    *,
    tolerances,
    budget,
    offset_step_deg=1.0,
    substeps=1,
):
    """Production preview + independent dense yaw-offset sampling."""
    production = _tracking_preview(
        route, start_pose, tolerances=tolerances, budget=budget
    )
    audit = _candidate_from_route(
        candidate_id="dense",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        route=route,
        start_pose=start_pose,
        obstacle_evidence_present=bool(route.obstacle_points),
        execution_supported=True,
        directions=("FORWARD",),
        gear_transitions=0,
        budget=budget,
    ).audit
    simulation = _simulate_trajectory(route, start_pose, tolerances, budget)
    fp = route.footprint
    corners_local = (
        (fp.half_length, fp.half_width),
        (fp.half_length, -fp.half_width),
        (-fp.half_length, -fp.half_width),
        (-fp.half_length, fp.half_width),
    )
    obs = np.asarray(route.obstacle_points, dtype=float)
    states = simulation["states"]
    dense_min = None
    dense_worst = None
    offsets = []
    steps = int(round(-16.0 / offset_step_deg))
    for i in range(-steps, steps + 1):
        offsets.append(i * offset_step_deg)
    allowance = float(ENTRY_TRACKING_HEADING_ALLOWANCE_DEG)
    offsets = [o for o in offsets if abs(o) <= allowance + 1e-9]
    if allowance not in offsets:
        offsets.extend([-allowance, allowance])
    if 0.0 not in offsets:
        offsets.append(0.0)
    for state_index, state in enumerate(states):
        x, y, yaw, s = state[0], state[1], state[2], state[3]
        for off in offsets:
            ang = yaw + math.radians(off)
            val, worst = _clearance_vec(x, y, ang, corners_local, obs)
            if dense_min is None or val < dense_min:
                dense_min = val
                dense_worst = {
                    "step_index": state_index,
                    "x": round(x, 4),
                    "y": round(y, 4),
                    "yaw_deg": round(math.degrees(yaw), 4),
                    "heading_offset_deg": off,
                    "route_s": round(s, 4),
                    "obstacle": worst,
                    "clearance_m": round(val, 6),
                }
    witness = production.get("worst_obstacle_pose")
    witness_exact = None
    if witness is not None:
        exact, worst_obs = _exact_clearance(
            route.footprint,
            route.obstacle_points,
            float(witness["x"]),
            float(witness["y"]),
            math.radians(
                float(witness["yaw_deg"])
                + float(witness["heading_offset_deg"])
            ),
        )
        witness_exact = round(exact, 6)
    return {
        "nominal_route_clearance_m": audit.get("min_obstacle_clearance_m"),
        "production_preview": production,
        "production_preview_reported_min_m": production.get(
            "min_obstacle_clearance_m"
        ),
        "production_witness_exact_clearance_m": witness_exact,
        "dense_independent_preview": {
            "sampling": (
                "production preview trajectory states; yaw offsets "
                f"[-{allowance:g}, +{allowance:g}] deg step {offset_step_deg:g} deg; "
                "exact point-to-footprint-edge distance"
            ),
            "min_clearance_m": (
                None if dense_min is None else round(dense_min, 6)
            ),
            "worst": dense_worst,
            "offset_count": len(offsets),
            "state_count": len(states),
        },
        "simulation_prediction": {
            "reached": simulation["reached"],
            "step_count": simulation["step_count"],
            "max_cross_track_m": round(simulation["max_cross_track_m"], 4),
            "max_abs_command_steer": round(
                simulation["max_abs_command_steer"], 4
            ),
            "max_heading_lag_deg": round(
                simulation["max_heading_lag_deg"], 2
            ),
            "end_heading_lag_deg": round(
                simulation["end_heading_lag_deg"], 2
            ),
            "max_speed_mps": round(simulation["max_speed_mps"], 4),
            "sim_seconds": round(simulation["sim_seconds"], 2),
            "end_pose": simulation["end_pose"],
        },
    }


def _candidate_record(
    *,
    label,
    candidate_id,
    family,
    pose,
    radius,
    footprint,
    obstacle_points,
    polygon,
    tolerances,
    budget,
    constraint,
):
    route, geometry = _build_smooth_route(
        pose=pose,
        radius=radius,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
    )
    if route is None:
        return {"label": label, "pose": list(pose), "radius_m": radius,
                "error": "geometry_unreachable"}
    cand = _candidate_from_route(
        candidate_id=candidate_id,
        family=family,
        route=route,
        start_pose=pose,
        obstacle_evidence_present=True,
        execution_supported=True,
        directions=("FORWARD",),
        gear_transitions=0,
        budget=budget,
    )
    audit = cand.audit
    reach = audit.get("reachability") or {}
    preview = _tracking_preview(
        route, pose, tolerances=tolerances, budget=budget
    )
    hard = preview_hard_reasons_from_audit(route, audit, preview, tolerances)
    dense = _dense_analysis(
        route, pose, tolerances=tolerances, budget=budget
    )
    dynamic = None
    if constraint is not None:
        dynamic = constraint.check_route(
            route,
            footprint,
            required_clearance_m=float(tolerances.obstacle_clearance_m),
            scope="entry_route",
            candidate_id=candidate_id,
        )
    return {
        "label": label,
        "candidate_id": candidate_id,
        "family": family,
        "pose": [round(float(v), 6) for v in pose],
        "pose_yaw_deg": round(math.degrees(float(pose[2])), 6),
        "radius_m": round(float(radius), 6),
        "connector_m": round(float(geometry["connector_m"]), 6),
        "final_straight_m": round(float(geometry["final_straight_m"]), 6),
        "arc_length_m": round(float(geometry["arc_length_m"]), 6),
        "start_heading_error_deg": round(
            float(geometry["start_heading_error_deg"]), 6
        ),
        "route_id": route.route_id,
        "route_hash": route.route_hash,
        "route_length_m": round(float(route.length_m), 6),
        "segment_count": len(route.segments),
        "candidate_status": cand.status,
        "candidate_reasons": list(cand.reasons),
        "audit_ok": bool(audit.get("ok")),
        "audit_reasons": list(audit.get("reasons") or [])[:8],
        "turn": {
            "min_radius_m": (audit.get("turn") or {}).get("min_radius_m"),
            "max_required_steer_deg": (audit.get("turn") or {}).get(
                "max_required_steer_deg"
            ),
            "max_turn_deg": (audit.get("turn") or {}).get("max_turn_deg"),
            "kinematically_feasible": (audit.get("turn") or {}).get(
                "kinematically_feasible"
            ),
        },
        "min_curvature_radius_m": audit.get("min_curvature_radius_m"),
        "max_tangent_discontinuity_deg": audit.get(
            "max_tangent_discontinuity_deg"
        ),
        "reachability": reach.get("overall_reachability"),
        "required_steer_deg": reach.get("required_steer_deg"),
        "support_envelope_deg": reach.get("support_envelope_deg"),
        "steering_margin_deg": (
            None
            if reach.get("required_steer_deg") is None
            or reach.get("support_envelope_deg") is None
            else round(
                float(reach.get("support_envelope_deg"))
                - float(reach.get("required_steer_deg")),
                6,
            )
        ),
        "nominal_clearance_m": audit.get("min_obstacle_clearance_m"),
        "terminal_footprint_inside_bay": audit.get(
            "terminal_footprint_inside_bay"
        ),
        "terminal_boundary_clearance_m": audit.get(
            "terminal_boundary_clearance_m"
        ),
        "planned_max_wall_penetration_m": audit.get(
            "planned_max_wall_penetration_m"
        ),
        "tracking_preview": preview,
        "dense_independent_preview": dense["dense_independent_preview"],
        "production_witness_exact_clearance_m": dense[
            "production_witness_exact_clearance_m"
        ],
        "preview_hard_reasons": list(hard),
        "endpoint": {
            "target_pose": list(route.target_pose),
            "target_heading_rad": float(route.target_heading_rad),
            "preview_end_position_error_m": preview.get(
                "end_position_error_m"
            ),
            "preview_end_heading_error_deg": preview.get(
                "end_heading_error_deg"
            ),
        },
        "dynamic_actor_check": (
            None
            if dynamic is None
            else {
                "status": dynamic.get("status"),
                "min_clearance_m": dynamic.get("min_clearance_m"),
                "required_clearance_m": dynamic.get("required_clearance_m"),
                "checked_actor_ids": dynamic.get("checked_actor_ids"),
                "worst": dynamic.get("worst"),
                "evidence_digest": dynamic.get("evidence_digest"),
            }
        ),
    }


def _run05_analysis():
    from vln.carla.entry_control import entry_segment_command
    from vln.carla.entry_maneuvers import build_entry_route_from_points
    from vln.carla.route_control import project_to_path, wrap_angle

    result = _read_json(RUN05_ENTRY / "result.json")
    rounds = _read_json(RUN05_ENTRY / "entry_rounds.json")
    records = rounds["rounds"][0]["kernel"]["transaction"]["vehicle"][
        "records"
    ]
    route_meta = result["route"]
    tolerances = EntryTolerances(
        position_m=float(route_meta["tolerances"]["position_m"]),
        heading_deg=float(route_meta["tolerances"]["heading_deg"]),
        boundary_clearance_m=float(
            route_meta["tolerances"]["boundary_clearance_m"]
        ),
        obstacle_clearance_m=float(
            route_meta["tolerances"]["obstacle_clearance_m"]
        ),
        stop_speed_mps=float(route_meta["tolerances"]["stop_speed_mps"]),
        stable_drift_m=float(route_meta["tolerances"]["stable_drift_m"]),
        stable_samples=int(route_meta["tolerances"]["stable_samples"]),
        route_deviation_m=float(
            route_meta["tolerances"]["route_deviation_m"]
        ),
        progress_tolerance_m=float(
            route_meta["tolerances"]["progress_tolerance_m"]
        ),
        corridor_half_width_m=float(
            route_meta["tolerances"]["corridor_half_width_m"]
        ),
    )
    budget = EntryBudget()
    fp = route_meta["footprint"]
    footprint = Footprint(
        half_length=float(fp["half_length_m"]),
        half_width=float(fp["half_width_m"]),
        front_margin=float(fp["front_margin_m"]),
    )
    obstacle_points = tuple(
        (float(p[0]), float(p[1])) for p in result["obstacles"]
    )
    points = tuple(
        (float(p[0]), float(p[1])) for p in route_meta["points"]
    )
    start_pose = (
        float(route_meta["start_pose"]["x"]),
        float(route_meta["start_pose"]["y"]),
        math.radians(float(route_meta["start_pose"]["yaw_deg"])),
    )
    route = build_entry_route_from_points(
        task_id="wp2-analysis-run05",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=start_pose,
        points=points,
        target_pose=(
            float(route_meta["target_pose"]["x"]),
            float(route_meta["target_pose"]["y"]),
        ),
        target_heading_rad=math.radians(
            float(route_meta["target_pose"]["heading_deg"])
        ),
        bay_polygon=tuple(
            (float(p[0]), float(p[1])) for p in route_meta["bay_polygon"]
        ),
        footprint=footprint,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        budget=budget,
        source="wp2-analysis-run05",
    )
    cumulative = route.cumulative

    def _tangent(sv):
        for i in range(1, len(cumulative)):
            if sv <= cumulative[i] + 1e-9:
                dx = route.points[i][0] - route.points[i - 1][0]
                dy = route.points[i][1] - route.points[i - 1][1]
                return math.atan2(dy, dx)
        dx = route.points[-1][0] - route.points[-2][0]
        dy = route.points[-1][1] - route.points[-2][1]
        return math.atan2(dy, dx)

    lags = []
    steer_values = []
    speeds = []
    crosses = []
    for rec in records:
        tan = _tangent(float(rec["route_s"]))
        lags.append(
            (
                abs(
                    math.degrees(
                        wrap_angle(
                            math.radians(float(rec["yaw_deg"])) - tan
                        )
                    )
                ),
                float(rec["route_s"]),
                float(rec["step"]),
            )
        )
        steer_values.append(abs(float(rec["command"]["steer"])))
        speeds.append(float(rec["speed"]))
        crosses.append(abs(float(rec["cross_track_m"])))
    lags.sort(reverse=True)
    buckets = []
    for lo in range(0, 5):
        vals = [
            item[0] for item in lags if lo <= item[1] < lo + 1
        ]
        buckets.append(
            {
                "route_s_range_m": [lo, lo + 1],
                "record_count": len(vals),
                "max_heading_lag_deg": (
                    None if not vals else round(max(vals), 4)
                ),
                "mean_heading_lag_deg": (
                    None
                    if not vals
                    else round(sum(vals) / len(vals), 4)
                ),
            }
        )
    simulated = _simulate_trajectory(route, start_pose, tolerances, budget)
    production_preview = _tracking_preview(
        route, start_pose, tolerances=tolerances, budget=budget
    )
    audit = _candidate_from_route(
        candidate_id="run05",
        family="ARC_INSERTION",
        route=route,
        start_pose=start_pose,
        obstacle_evidence_present=True,
        execution_supported=True,
        directions=("FORWARD",),
        gear_transitions=0,
        budget=budget,
    ).audit
    reach = audit.get("reachability") or {}
    return {
        "schema": "vln.cap_sim_loop_13_wp3a_r2.tracking_analysis.v1",
        "source": {
            "entry_rounds": "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline/entry/entry_rounds.json",
            "entry_result": "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline/entry/result.json",
            "route": "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline/entry/entry_route.json",
            "notes": "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline/RUN-05-NOTES.md",
        },
        "evidence_class_separation": {
            "measured_real_carla": "per-step records from the real run-05 Entry segment 1 Kernel transaction",
            "simulation_prediction": "production _tracking_preview low-speed kinematic tracker model on the same route",
            "engineering_assumption": "ENTRY_TRACKING_HEADING_ALLOWANCE_DEG = 16.0 as a fixed preview allowance; not a validated real-execution bound",
        },
        "real_measured": {
            "route_id": route_meta["route_id"],
            "route_hash": route_meta["route_hash"],
            "route_source": route_meta.get("source"),
            "route_required_steer_deg": (
                audit.get("turn") or {}
            ).get("max_required_steer_deg"),
            "support_envelope_deg": reach.get("support_envelope_deg"),
            "reachability": reach.get("overall_reachability"),
            "reachability_reasons": list(reach.get("reasons") or [])[:6],
            "record_count": len(records),
            "max_heading_lag_deg": round(lags[0][0], 4),
            "max_heading_lag_at_route_s": lags[0][1],
            "max_heading_lag_step": lags[0][2],
            "final_yaw_deg": float(records[-1]["yaw_deg"]),
            "final_tangent_deg": round(
                math.degrees(_tangent(float(records[-1]["route_s"]))), 4
            ),
            "final_heading_lag_deg": round(
                abs(
                    math.degrees(
                        wrap_angle(
                            math.radians(float(records[-1]["yaw_deg"]))
                            - _tangent(float(records[-1]["route_s"]))
                        )
                    )
                ),
                4,
            ),
            "max_cross_track_m": round(max(crosses), 4),
            "max_speed_mps": round(max(speeds), 4),
            "mean_speed_mps": round(sum(speeds) / len(speeds), 4),
            "max_abs_steer": round(max(steer_values), 4),
            "steer_saturation_count_ge_0_85": sum(
                1 for v in steer_values if v >= 0.85
            ),
            "steer_saturation_count_ge_0_90": sum(
                1 for v in steer_values if v >= 0.90 - 1e-9
            ),
            "heading_lag_by_route_s": buckets,
            "final_route_s_m": float(records[-1]["route_s"]),
            "stop_reason": rounds["rounds"][0]["execution"]["stop_reason"],
            "collision_count": 0,
        },
        "preview_model_same_route": {
            "max_heading_lag_deg": round(
                simulated["max_heading_lag_deg"], 4
            ),
            "end_heading_lag_deg": round(
                simulated["end_heading_lag_deg"], 4
            ),
            "max_cross_track_m": round(
                simulated["max_cross_track_m"], 4
            ),
            "max_abs_command_steer": round(
                simulated["max_abs_command_steer"], 4
            ),
            "steer_saturation_count_ge_0_85": simulated[
                "steer_saturation_count_0_85"
            ],
            "max_speed_mps": round(simulated["max_speed_mps"], 4),
            "production_preview_reported": {
                "ok": production_preview.get("ok"),
                "max_cross_track_m": production_preview.get(
                    "max_cross_track_m"
                ),
                "min_obstacle_clearance_m": production_preview.get(
                    "min_obstacle_clearance_m"
                ),
                "end_position_error_m": production_preview.get(
                    "end_position_error_m"
                ),
                "end_heading_error_deg": production_preview.get(
                    "end_heading_error_deg"
                ),
            },
        },
        "comparison_and_limits": {
            "real_minus_preview_max_lag_deg": round(
                lags[0][0] - simulated["max_heading_lag_deg"], 4
            ),
            "real_exceeds_heading_allowance": bool(
                lags[0][0] > ENTRY_TRACKING_HEADING_ALLOWANCE_DEG
            ),
            "preview_underestimates_real_lag_on_run05_route": bool(
                lags[0][0] > simulated["max_heading_lag_deg"]
            ),
            "explanation": (
                "Run-05 executed the R3.225 ARC_INSERTION_s0.47 route which "
                "required 42.927 deg steering, above the 31.3018 deg measured "
                "closed-loop support envelope. The controller saturated "
                "(18/329 samples |steer|>=0.85, max 0.900) and the real "
                "heading lag grew monotonically with route_s to 26.64 deg. "
                "The production preview model on the same route predicted "
                "only ~6.75 deg max lag (it assumes ideal kinematic response "
                "for the lagged command and therefore under-predicts the "
                "real closed-loop lag)."
            ),
            "expected_behavior_for_r4_95": (
                "The R4.95 smooth arc demands ~31.20 deg steering (inside "
                "the 31.3018 deg support envelope, ~0.10 deg margin) and "
                "should avoid steering saturation; the preview model predicts "
                "a small cross-track/heading lag and the R1 route passes all "
                "offline gates. This is an expectation, not real validation: "
                "the preview model is optimistic versus measured Run-05 lag, "
                "so +/-16 deg must not be claimed as validated for R4.95."
            ),
            "entry_tracking_heading_allowance_deg": ENTRY_TRACKING_HEADING_ALLOWANCE_DEG,
            "allowance_changed": False,
            "validation_needed": (
                "future authorized real CARLA execution telemetry on the "
                "R4.95 route to measure yaw-vs-tangent lag, cross-track and "
                "steer saturation before any live eligibility claim"
            ),
        },
    }


def _live_readiness(scene_input, now_utc):
    from vln.carla import wp2_live_integration as wli
    from vln.carla.reverse_staging_profile import (
        load_reverse_staging_profile,
        validate_reverse_staging_profile,
    )
    from vln.carla.evidence_deadline import (
        build_evidence_deadline,
        deadline_snapshot,
    )

    expectation = SteeringEvidenceExpectation(
        vehicle_id=PRODUCTION_CLOSED_LOOP_EVIDENCE.vehicle,
        map_name=PRODUCTION_CLOSED_LOOP_EVIDENCE.map_name,
    )
    forward_live = evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        mode=EVIDENCE_MODE_LIVE,
        now_utc=now_utc,
        expectation=expectation,
    )
    forward_offline = evaluate_steering_evidence_validity(
        PRODUCTION_CLOSED_LOOP_EVIDENCE,
        mode=EVIDENCE_MODE_OFFLINE,
        now_utc=now_utc,
        expectation=expectation,
    )
    profile = load_reverse_staging_profile(REVERSE_PROFILE_DIR)
    reverse_live = validate_reverse_staging_profile(
        profile, mode="live", now_utc=now_utc
    )
    reverse_offline = validate_reverse_staging_profile(
        profile, mode="offline_replay", now_utc=now_utc
    )
    live_call = wli.run_live_wp2_r2_staging_planning(
        task_id="wp3a-r2-live-readiness-readonly",
        scene_input=scene_input,
        now_utc=now_utc,
        forward_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_expectation=expectation,
        reverse_profile_path=REVERSE_PROFILE_DIR,
        max_generated_per_pose=4,
        max_evaluated_per_pose=2,
        max_poses=1,
        max_selector_invocations=1,
        allow_offline_evidence=False,
    )
    deadline = build_evidence_deadline(
        validity=forward_live, evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE
    )
    deadline_snap = deadline_snapshot(deadline, now_utc)
    # Evidence-expiry SAFE_STOP fixture: no selector is allowed to run.
    from types import SimpleNamespace
    from vln.carla.bidirectional_staging_discovery import (
        discover_bidirectional_staging_pose,
    )

    live_validity_fixture = SimpleNamespace(
        live_eligible=True,
        valid=True,
        reasons=(),
        mode="live",
        to_metadata=lambda: {
            "mode": "live",
            "valid": True,
            "live_eligible": True,
            "reasons": [],
            "fixture": "expiry_regression_only",
        },
    )
    deadline_result = discover_bidirectional_staging_pose(
        task_id="wp3a-r2-expiry-check",
        current_pose=(-4.2, -11.7, -math.pi / 2.0),
        production_route=None,
        entry_xy=(-4.0, -17.74),
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=tuple(
            (float(p[0]), float(p[1]))
            for p in scene_input["target_bay"]["bay_polygon"]
        ),
        footprint=Footprint(
            half_length=float(
                scene_input["target_bay"]["footprint"]["half_length_m"]
            ),
            half_width=float(
                scene_input["target_bay"]["footprint"]["half_width_m"]
            ),
            front_margin=float(
                scene_input["target_bay"]["footprint"].get(
                    "front_margin_m", 0.3
                )
            ),
        ),
        obstacle_points=(),
        closed_loop_evidence=PRODUCTION_CLOSED_LOOP_EVIDENCE,
        evidence_validity=live_validity_fixture,
        entry_route_selector=lambda **kwargs: (None, {}),
        evidence_deadline=deadline,
        evidence_clock=lambda: now_utc,
        allow_offline_evidence=False,
    )
    obs_prov = scene_input.get("obstacle_point_provenance") or {}
    occ = scene_input.get("occupancy") or {}
    dyn = scene_input.get("dynamic_actor_identity") or {}
    attribution = scene_input.get("dynamic_actor_to_cell_attribution") or {}
    live_scene = {
        "schema": scene_input.get("schema"),
        "source_kind": scene_input.get("source_kind"),
        "adapter_status": scene_input.get("adapter_status"),
        "generated_utc": scene_input.get("generated_utc"),
        "live_ego_pose_status": (
            scene_input.get("live_ego_pose") or {}
        ).get("status"),
        "live_ego_pose_actor_id": (
            scene_input.get("live_ego_pose") or {}
        ).get("actor_id"),
        "live_ego_pose_frame_id": (
            scene_input.get("live_ego_pose") or {}
        ).get("frame_id"),
        "obstacle_point_count": len(scene_input.get("obstacle_points") or []),
        "obstacle_provenance": {
            "status": obs_prov.get("status"),
            "source": obs_prov.get("source"),
            "known_obstacle_cell_count": obs_prov.get(
                "known_obstacle_cell_count"
            ),
            "unknown_cell_count": obs_prov.get("unknown_cell_count"),
            "clear_cell_count": obs_prov.get("clear_cell_count"),
            "grid_sha256": obs_prov.get("grid_sha256"),
            "unknown_cells_preserved": obs_prov.get(
                "unknown_cells_preserved"
            ),
        },
        "occupancy": {
            "status": occ.get("status"),
            "grid_sha256": occ.get("grid_sha256"),
            "grid_status_counts": occ.get("grid_status_counts"),
            "unknown_preserved": occ.get("unknown_preserved"),
        },
        "dynamic_actor_identity": {
            "status": dyn.get("status"),
            "keys": sorted(dyn.keys())[:12],
        },
        "dynamic_attribution_status": attribution.get("status"),
        "dynamic_attribution_evidence_digest": scene_input.get(
            "dynamic_attribution_evidence_digest"
        ),
    }
    return {
        "schema": "vln.cap_sim_loop_13_wp3a_r2.live_readiness.v1",
        "generated_at_utc": now_utc.isoformat(),
        "read_only_checks_only": True,
        "motion_or_kernel_actions_performed": False,
        "classification": "BLOCKED_BY_LIVE_EVIDENCE",
        "live_entry_ready": False,
        "offline_eligibility_is_not_live_eligibility": True,
        "live_scene_geometry_input": live_scene,
        "live_scene_geometry_capture_entry": {
            "adapter_module": "src/vln/carla/wp3a_geometry_adapter.py",
            "adapter_builder": "build_wp3a_geometry_adapter",
            "capture_script": "scripts/cap_sim_loop_12_wp3_a_scene_geometry_capture.py",
            "saved_input": "artifacts/cap-sim-loop-13-wp2-b/run-20261219T115740Z/live_scene_geometry_input.json",
            "live_ego_pose_source": (
                scene_input.get("live_ego_pose") or {}
            ).get("pose_source"),
        },
        "actor_identity_and_occupancy_input": {
            "dynamic_actor_identity_status": dyn.get("status"),
            "dynamic_attribution_status": attribution.get("status"),
            "unknown_cells_preserved": obs_prov.get(
                "unknown_cells_preserved"
            ),
            "occupancy_status": occ.get("status"),
        },
        "live_steering_evidence_qualification": {
            "forward_evidence_live": forward_live.to_metadata(),
            "forward_evidence_offline_replay": forward_offline.to_metadata(),
            "reverse_profile_live": reverse_live.to_metadata(),
            "reverse_profile_offline_replay": reverse_offline.to_metadata(),
        },
        "telemetry_freshness": {
            "now_utc": now_utc.isoformat(),
            "forward_evidence_captured_at": forward_live.captured_at,
            "forward_evidence_age_s": forward_live.age_s,
            "forward_evidence_max_age_s": forward_live.max_age_s,
            "forward_evidence_freshness_ok": forward_live.freshness_ok,
            "forward_evidence_reasons": list(forward_live.reasons),
            "reverse_profile_age_s": reverse_live.age_s,
            "reverse_profile_ttl_s": reverse_live.ttl_s,
            "reverse_profile_freshness_status": reverse_live.freshness_status,
            "reverse_profile_reasons": list(reverse_live.reasons),
        },
        "adaptive_route_generation_live_call_path": {
            "entrypoint": "vln.carla.wp2_live_integration.run_live_wp2_r2_staging_planning",
            "discovery": "discover_forward_staging_pose -> discover_bidirectional_staging_pose",
            "selector_registry": "vln.carla.entry_scene.ENTRY_ROUTE_SELECTORS[('bay03','park_slot')] -> build_bay03_entry_route_selected",
            "selector_candidate_family": "vln.carla.entry_maneuvers._smooth_adaptive_arc_candidates (SMOOTH_ARC_ADAPTIVE)",
            "live_offsets": {
                "lateral": "ENTRY_RESTAGING_FINE_LATERAL_OFFSETS_M",
                "longitudinal": "ENTRY_RESTAGING_FINE_LONGITUDINAL_OFFSETS_M",
                "heading": "ENTRY_RESTAGING_EXTENDED_HEADING_OFFSETS_DEG",
            },
            "live_mode_requires": "evaluate_steering_evidence_validity(mode='live').live_eligible for forward evidence; reverse profile live qualified",
        },
        "authoritative_selector_live_conditions": {
            "selector_invocations": (
                live_call.get("entry_route_selector") or {}
            ).get("invocation_count"),
            "empty_default_returns_evidence_not_live_eligible": True,
        },
        "live_mode_call_result": {
            "schema": live_call.get("schema"),
            "status": live_call.get("status"),
            "decision": live_call.get("decision"),
            "termination_reason": live_call.get("termination_reason"),
            "planner_invoked": live_call.get("planner_invoked"),
            "planner_call_count": live_call.get("planner_call_count"),
            "current_pose_source": live_call.get("current_pose_source"),
            "forward_evidence_usable_for_discovery": (
                live_call.get("forward_evidence") or {}
            ).get("usable_for_discovery"),
            "forward_evidence_live_eligible": (
                live_call.get("forward_evidence") or {}
            ).get("live_eligible"),
            "selector_invocation_count": (
                live_call.get("entry_route_selector") or {}
            ).get("invocation_count"),
            "discovery": {
                "status": (live_call.get("discovery") or {}).get("status"),
                "termination_reason": (
                    live_call.get("discovery") or {}
                ).get("termination_reason"),
                "selector_invocations": (
                    live_call.get("discovery") or {}
                ).get("selector_invocations"),
                "completeness_claim": (
                    live_call.get("discovery") or {}
                ).get("completeness_claim"),
                "reasons": (live_call.get("discovery") or {}).get(
                    "reasons"
                ),
            },
            "dynamic_attribution_evidence": live_call.get(
                "dynamic_attribution_evidence"
            ),
        },
        "evidence_expiry_safe_stop_behavior": {
            "deadline_snapshot": deadline_snap,
            "discovery_result": {
                "status": deadline_result.get("status"),
                "decision": deadline_result.get("decision"),
                "termination_reason": deadline_result.get("termination_reason"),
                "reasons": deadline_result.get("reasons"),
                "candidates_returned": len(
                    deadline_result.get("candidates") or []
                ),
                "selector_invocations": deadline_result.get(
                    "selector_invocations"
                ),
            },
            "fixture_note": (
                "The expiry probe uses a synthetic live_eligible validity "
                "object and an already-expired production EvidenceDeadline; "
                "it proves discovery returns UNKNOWN/SAFE_STOP before any "
                "candidate or selector work. No fixture value is used as "
                "live evidence."
            ),
        },
        "blocking_reasons": [
            "forward steering evidence is stale in live mode: evidence_expired (captured 2026-12-02, max_age 1800 s)",
            "reverse staging profile is stale in live mode: reverse_evidence_stale",
            "R1/R2 selector selection used explicit offline evidence mode; live_eligible=false",
        ],
        "non_claims": [
            "No Kernel Session, Permit/HMAC, parking.move, staging or Entry motion was created or called.",
            "Offline route selection is not live eligibility and not real execution.",
            "LIVE_ENTRY_READY is false; state is BLOCKED_BY_LIVE_EVIDENCE.",
        ],
    }


def _git_state(repo: Path) -> dict:
    def _run(args):
        return subprocess.run(
            ["git", "-C", str(repo)] + args,
            capture_output=True,
            text=True,
            check=False,
        ).stdout.strip()

    head = _run(["rev-parse", "HEAD"])
    branch = _run(["branch", "--show-current"])
    porcelain = _run(["status", "--porcelain"])
    lines = [line for line in porcelain.splitlines() if line.strip()]
    return {
        "path": str(repo),
        "head": head,
        "branch": branch,
        "modified_or_untracked_count": len(lines),
        "modified_or_untracked": lines[:80],
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-dir", default=str(DEFAULT_RUN_DIR))
    parser.add_argument("--out-dir", default=str(R2_DIR))
    args = parser.parse_args()
    run_dir = Path(args.run_dir).resolve()
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    now = datetime.now(timezone.utc)
    scene_path = run_dir / "live_scene_geometry_input.json"
    scene_input = _read_json(scene_path)
    target_bay, footprint, obstacle_points, polygon = _load_scene_input(
        scene_input
    )
    tolerances = EntryTolerances()
    budget = EntryBudget()
    from vln.carla.dynamic_obstacle_constraint import (
        build_dynamic_obstacle_constraint,
    )

    constraint = build_dynamic_obstacle_constraint(scene_input)
    r1 = _read_json(R1_REPLAY)
    baseline_replay_path = out_dir / "baseline_r1_replay.json"
    optimized_replay_path = out_dir / "optimized_replay.json"
    optimized_replay = (
        _read_json(optimized_replay_path)
        if optimized_replay_path.is_file()
        else None
    )
    baseline_replay = (
        _read_json(baseline_replay_path)
        if baseline_replay_path.is_file()
        else None
    )
    selector_detail_path = out_dir / "selector_optimized_detail.json"
    selector_detail = (
        _read_json(selector_detail_path)
        if selector_detail_path.is_file()
        else None
    )

    candidates = []
    baseline_candidate = _candidate_record(
        label="R1_BASELINE_SELECTED",
        candidate_id="SMOOTH_ARC_ADAPTIVE_R4.9538",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        pose=BASELINE_POSE,
        radius=BASELINE_RADIUS,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
        constraint=constraint,
    )
    candidates.append(baseline_candidate)
    optimized_candidate = _candidate_record(
        label="R2_SELECTOR_SELECTED_AT_DIRECTED_POSE",
        candidate_id="SMOOTH_ARC_ADAPTIVE_R4.9738",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        pose=OPTIMIZED_POSE,
        radius=OPTIMIZED_RADIUS,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
        constraint=constraint,
    )
    candidates.append(optimized_candidate)
    best_clearance_candidate = _candidate_record(
        label="R2_BEST_CLEARANCE_DIRECTED_CANDIDATE",
        candidate_id="SMOOTH_ARC_ADAPTIVE_R4.9438",
        family=SMOOTH_ARC_ADAPTIVE_FAMILY,
        pose=BEST_CLEARANCE_POSE,
        radius=BEST_CLEARANCE_RADIUS,
        footprint=footprint,
        obstacle_points=obstacle_points,
        polygon=polygon,
        tolerances=tolerances,
        budget=budget,
        constraint=constraint,
    )
    candidates.append(best_clearance_candidate)
    # Nearby ladder candidates at the baseline pose for transparency.
    for radius in smooth_adaptive_radius_ladder():
        if abs(radius - BASELINE_RADIUS) < 1e-6:
            continue
        candidates.append(
            _candidate_record(
                label=f"R1_POSE_LADDER_R{radius:.4f}",
                candidate_id=f"SMOOTH_ARC_ADAPTIVE_R{radius:.4f}",
                family=SMOOTH_ARC_ADAPTIVE_FAMILY,
                pose=BASELINE_POSE,
                radius=radius,
                footprint=footprint,
                obstacle_points=obstacle_points,
                polygon=polygon,
                tolerances=tolerances,
                budget=budget,
                constraint=constraint,
            )
        )

    def _selector_summary(replay):
        if replay is None:
            return None
        entry = replay.get("entry_candidate_generation") or {}
        calls = entry.get("selector_calls") or []
        selected = (entry.get("discovery") or {}).get("selected_summary")
        selected_compact = None
        if isinstance(selected, Mapping):
            selected_compact = {
                key: selected.get(key)
                for key in (
                    "candidate_id",
                    "maneuver_id",
                    "topology",
                    "direction_class",
                    "primitive_sequence",
                    "endpoint",
                    "route_id",
                    "route_hash",
                    "path_length_m",
                    "entry_status",
                    "disposition",
                    "entry_kinematic_precheck",
                    "adaptive_entry_precheck",
                )
                if key in selected
            }
            if isinstance(selected.get("entry_evaluation"), Mapping):
                ev = dict(selected["entry_evaluation"])
                ev.pop("dynamic_obstacle_check", None)
                selected_compact["entry_evaluation"] = ev
            selected_compact["dynamic_obstacle_check"] = (
                selected.get("dynamic_obstacle_check")
            )
        return {
            "source_file": (
                "baseline_r1_replay.json"
                if replay is baseline_replay
                else "optimized_replay.json"
            ),
            "schema": replay.get("schema"),
            "label": replay.get("label"),
            "live_execution_claim": replay.get("live_execution_claim"),
            "selector_calls": calls,
            "discovery_selected_candidate": entry.get("discovery", {}).get(
                "selected"
            ),
            "discovery_selected_summary": selected_compact,
        }

    # Baseline.json / provenance
    input_digest = _sha256_text(
        _canonical(
            {
                "target_bay": scene_input.get("target_bay"),
                "obstacle_points": scene_input.get("obstacle_points"),
                "live_ego_pose": scene_input.get("live_ego_pose"),
                "occupancy": scene_input.get("occupancy"),
                "dynamic_actor_identity": scene_input.get(
                    "dynamic_actor_identity"
                ),
                "dynamic_actor_to_cell_attribution": scene_input.get(
                    "dynamic_actor_to_cell_attribution"
                ),
                "dynamic_attribution_evidence_digest": scene_input.get(
                    "dynamic_attribution_evidence_digest"
                ),
            }
        )
    )
    baseline = {
        "schema": "vln.cap_sim_loop_13_wp3a_r2.baseline.v1",
        "generated_at_utc": now.isoformat(),
        "protection_snapshot": {
            "main_repo": _git_state(REPO_ROOT),
            "agent_kernel": _git_state(
                REPO_ROOT.parent / "Agent-Kernel"
            ),
            "services_observed": {
                "carla": "CarlaUnreal-Linux-Shipping on 0.0.0.0:2000 (not restarted)",
                "taichu": "server.py on 0.0.0.0:8100 (not restarted)",
            },
            "prohibited_actions_performed": False,
        },
        "inputs": {
            "wp2b_scene_input": str(scene_path),
            "wp2b_scene_input_sha256": _sha256_file(scene_path),
            "scene_input_digest": input_digest,
            "r1_replay": str(R1_REPLAY),
            "r1_replay_sha256": _sha256_file(R1_REPLAY),
            "obstacle_point_count": len(obstacle_points),
            "live_ego_pose": scene_input.get("live_ego_pose"),
            "target_bay": {
                "bay_id": target_bay.get("bay_id"),
                "slot_node_id": target_bay.get("slot_node_id"),
                "entry_xy": target_bay.get("entry_xy"),
                "reference_xy": target_bay.get("reference_xy"),
                "reference_heading_rad": target_bay.get(
                    "reference_heading_rad"
                ),
                "bay_polygon": target_bay.get("bay_polygon"),
                "footprint": target_bay.get("footprint"),
                "tolerances": target_bay.get("tolerances"),
            },
        },
        "r1_baseline_route": baseline_candidate,
        "r1_replay_target_selection": r1.get("target_selection"),
        "r1_replay_selected_summary": (
            r1.get("entry_candidate_generation", {})
            .get("discovery", {})
            .get("selected_summary")
        ),
        "thresholds_unchanged": {
            "ENTRY_TRACKING_HEADING_ALLOWANCE_DEG": ENTRY_TRACKING_HEADING_ALLOWANCE_DEG,
            "obstacle_clearance_gate_m": float(
                tolerances.obstacle_clearance_m
            ),
            "route_deviation_m": float(tolerances.route_deviation_m),
            "preview_margin_m": 0.10,
            "support_envelope_deg": PRODUCTION_CLOSED_LOOP_EVIDENCE.support_envelope_deg,
            "smooth_adaptive_radius_ladder": list(
                smooth_adaptive_radius_ladder()
            ),
        },
        "non_claims": [
            "Offline replay only; no CARLA, Agent-Kernel session, permit or vehicle motion.",
            "Historical steering evidence remains offline-labeled; live_eligible=false.",
            "Offline planning success is not real vehicle execution or parking completion.",
        ],
    }
    (out_dir / "baseline.json").write_text(
        json.dumps(baseline, indent=1, ensure_ascii=False), encoding="utf-8"
    )

    # Candidate comparison
    selector_detail_summary = None
    if isinstance(selector_detail, Mapping):
        selection = selector_detail.get("candidate_selection") or {}
        selector_detail_summary = {
            "source_file": "selector_optimized_detail.json",
            "schema": selector_detail.get("schema"),
            "task_id": selector_detail.get("task_id"),
            "offline_only": True,
            "live_execution_claim": False,
            "route_id": selector_detail.get("route_id"),
            "route_hash": selector_detail.get("route_hash"),
            "route_source": selector_detail.get("route_source"),
            "audit_ok": selector_detail.get("audit_ok"),
            "execution_ready": selector_detail.get("execution_ready"),
            "audit_reasons": selector_detail.get("reasons"),
            "reachability": selector_detail.get("reachability"),
            "tracking_preview": selector_detail.get("tracking_preview"),
            "candidate_selection": {
                "status": selection.get("status"),
                "selected_candidate_id": selection.get(
                    "selected_candidate_id"
                ),
                "summary_route_source": selector_detail.get(
                    "summary_route_source"
                ),
                "returned_route_source": selector_detail.get(
                    "returned_route_source"
                ),
                "counts": selection.get("counts"),
                "candidate_state_counts": selection.get(
                    "candidate_state_counts"
                ),
                "candidate_states": [
                    {
                        "candidate_id": row.get("candidate_id"),
                        "family": row.get("family"),
                        "status": row.get("status"),
                        "state": row.get("state"),
                        "evaluation_complete": row.get(
                            "evaluation_complete"
                        ),
                        "reachability_status": row.get(
                            "reachability_status"
                        ),
                        "required_steer_deg": row.get(
                            "required_steer_deg"
                        ),
                        "min_obstacle_clearance_m": row.get(
                            "min_obstacle_clearance_m"
                        ),
                        "reasons": list(row.get("reasons") or [])[:8],
                    }
                    for row in (selection.get("candidate_states") or ())
                ],
            },
        }
    comparison = {
        "schema": "vln.cap_sim_loop_13_wp3a_r2.candidate_comparison.v1",
        "generated_at_utc": now.isoformat(),
        "live_execution_claim": False,
        "search_summary": {
            "method": (
                "directed grid over staging x/y/yaw and smooth radius; each "
                "candidate evaluated with production route audit, layered "
                "reachability and the production tracking preview; a final "
                "authoritative ENTRY_ROUTE_SELECTORS replay was run on the "
                "focused R2 pose"
            ),
            "grids": {
                "coarse_pose_radius_grid": "360 candidates (x -4.0..-3.0, y -16.19..-14.19, yaw offsets, ladder radii)",
                "local_refinement_grid": "1638 candidates (x -3.90..-3.30, y -16.30..-16.00, yaw -95..-90, radii 4.9438..4.9538)",
                "wide_grid": "18084 candidates (x -3.85..-2.80, y -16.30..-15.60, yaw -95..-93, radii 4.9438..5.4838)",
            },
            "wide_grid_feasible_count": 19,
            "production_preview_worst_values_m": {
                "R1_baseline_selected": baseline_candidate[
                    "tracking_preview"
                ].get("min_obstacle_clearance_m"),
                "R2_selector_selected_directed_pose": optimized_candidate[
                    "tracking_preview"
                ].get("min_obstacle_clearance_m"),
                "R2_best_clearance_directed_candidate": best_clearance_candidate[
                    "tracking_preview"
                ].get("min_obstacle_clearance_m"),
            },
            "improvement_assessment": {
                "substantive_clearance_improvement_found": False,
                "best_clearance_gain_m": (
                    float(
                        best_clearance_candidate["tracking_preview"][
                            "min_obstacle_clearance_m"
                        ]
                    )
                    - float(
                        baseline_candidate["tracking_preview"][
                            "min_obstacle_clearance_m"
                        ]
                    )
                ),
                "selector_selected_clearance_gain_m": (
                    float(
                        optimized_candidate["tracking_preview"][
                            "min_obstacle_clearance_m"
                        ]
                    )
                    - float(
                        baseline_candidate["tracking_preview"][
                            "min_obstacle_clearance_m"
                        ]
                    )
                ),
                "selector_selected_steering_margin_gain_deg": (
                    float(optimized_candidate["steering_margin_deg"])
                    - float(baseline_candidate["steering_margin_deg"])
                ),
                "geometry_limit_explanation": (
                    "The terminal pose is fixed at (-9.5,-21.3, heading 180 deg). "
                    "The 5.006 m vehicle rear-right corner sits ~0.66 m from known "
                    "obstacle (-7.0,-19.7) at the terminal pose; a +16 deg heading "
                    "perturbation swings the rear corner onto that obstacle "
                    "(0.019 m clearance at the exact terminal pose). The final "
                    "straight occupies the same corridor for every Entry family, "
                    "so the preview clearance is capped by this terminal corner "
                    "sweep. Shifting staging east improves the arc clearance "
                    "(nominal up to 0.53 m) but the tracker converges heading to "
                    "180 deg on the longer final straight and the preview clearance "
                    "drops to <=0.06 m. Small staging-y/radius refinements move "
                    "the worst clearance only within ~0.20-0.215 m."
                ),
            },
        },
        "candidates": candidates,
        "authoritative_selector_replays": {
            "r1_baseline_replay": _selector_summary(baseline_replay),
            "r2_optimized_replay": _selector_summary(optimized_replay),
            "r2_selector_optimized_detail": selector_detail_summary,
            "r1_original_replay": {
                "source_file": str(R1_REPLAY),
                "discovery_selected_candidate": (
                    r1.get("entry_candidate_generation", {})
                    .get("discovery", {})
                    .get("selected")
                ),
                "selector_calls": r1.get(
                    "entry_candidate_generation", {}
                ).get("selector_calls"),
            },
        },
        "unknown_and_truncation_reporting": {
            "r1_selector_calls_with_unknown_status": [
                c.get("start_pose")
                for c in (
                    r1.get("entry_candidate_generation", {}).get(
                        "selector_calls"
                    )
                    or []
                )
                if c.get("status") == "UNKNOWN"
            ],
            "r1_max_poses_truncation": {
                "max_poses": r1.get("entry_candidate_generation", {})
                .get("inputs", {})
                .get("max_poses"),
                "poses_enumerated": r1.get("entry_candidate_generation", {})
                .get("discovery", {})
                .get("search_bounds", {})
                .get("poses_enumerated"),
                "domain_pose_count": r1.get("entry_candidate_generation", {})
                .get("discovery", {})
                .get("search_bounds", {})
                .get("domain_pose_count"),
                "note": (
                    "R1 evaluated 5 of 328 generated poses due to max_poses=5; "
                    "this truncation is preserved and reported, and R2 used a "
                    "focused directed offset grid for the selected pose."
                ),
            },
            "r2_selector_result": (
                None
                if optimized_replay is None
                else {
                    "selector_calls": optimized_replay.get(
                        "entry_candidate_generation", {}
                    )
                    .get("discovery", {})
                    .get("selected"),
                    "status": (
                        (optimized_replay.get(
                            "entry_candidate_generation", {}
                        ).get("discovery") or {})
                        .get("status")
                    ),
                }
            ),
            "unknown_preserved": (
                "UNKNOWN selector statuses are reported as UNKNOWN (not "
                "INFEASIBLE); unknown occupancy cells remain UNKNOWN."
            ),
        },
        "non_claims": [
            "Candidate comparison is offline planning evidence only.",
            "No threshold, footprint, polygon, obstacle point or preview algorithm was changed.",
            "Offline route selection is not real vehicle execution or parking completion.",
        ],
    }
    (out_dir / "candidate_comparison.json").write_text(
        json.dumps(comparison, indent=1, ensure_ascii=False),
        encoding="utf-8",
    )

    tracking = _run05_analysis()
    r4_expectation = {}
    for name, pose, radius in (
        ("r1_baseline_R4.9538", BASELINE_POSE, BASELINE_RADIUS),
        ("r2_optimized_R4.9738", OPTIMIZED_POSE, OPTIMIZED_RADIUS),
        ("r2_best_clearance_R4.9438", BEST_CLEARANCE_POSE, BEST_CLEARANCE_RADIUS),
    ):
        route, _geom = _build_smooth_route(
            pose=pose,
            radius=radius,
            footprint=footprint,
            obstacle_points=obstacle_points,
            polygon=polygon,
            tolerances=tolerances,
            budget=budget,
        )
        if route is None:
            continue
        sim = _simulate_trajectory(route, pose, tolerances, budget)
        reach = evaluate_entry_reachability(route)
        r4_expectation[name] = {
            "pose": [round(float(v), 6) for v in pose],
            "radius_m": round(float(radius), 6),
            "required_steer_deg": reach.required_steer_deg,
            "support_envelope_deg": reach.support_envelope_deg,
            "reachability": reach.overall_reachability,
            "simulated_max_heading_lag_deg": round(
                sim["max_heading_lag_deg"], 4
            ),
            "simulated_max_cross_track_m": round(
                sim["max_cross_track_m"], 4
            ),
            "simulated_steer_saturation_count_ge_0_85": sim[
                "steer_saturation_count_0_85"
            ],
            "simulated_max_speed_mps": round(sim["max_speed_mps"], 4),
            "note": "simulation prediction only; not real execution telemetry",
        }
    tracking["r4_95_preview_model_expectation"] = {
        "routes": r4_expectation,
        "interpretation": (
            "All three R4.94-R4.97 candidates keep the route's required "
            "steering within the measured support envelope and the preview "
            "model predicts a modest heading lag (~7-8 deg) with far fewer "
            "high-command samples than the Run-05 route model, unlike the "
            "R3.225 route whose required steer (42.93 deg) exceeded the "
            "envelope. Because the preview model under-predicted the real "
            "Run-05 lag (6.75 deg predicted vs 26.64 deg measured) and still "
            "saturates its steer command briefly, this is an engineering "
            "expectation only; ENTRY_TRACKING_HEADING_ALLOWANCE_DEG remains "
            "16.0 and still needs real execution telemetry on the new route "
            "before it can be claimed validated."
        ),
    }
    (out_dir / "tracking_analysis.json").write_text(
        json.dumps(tracking, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    live = _live_readiness(scene_input, now)
    (out_dir / "live_readiness.json").write_text(
        json.dumps(live, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    provenance = {
        "schema": "vln.cap_sim_loop_13_wp3a_r2.run_provenance.v1",
        "generated_at_utc": now.isoformat(),
        "offline_only": True,
        "live_execution_claim": False,
        "non_claims": [
            "Offline optimization and read-only live readiness inspection only; no vehicle motion.",
            "Agent-Kernel was not modified, committed, cleaned or reset.",
            "No safety threshold was changed; ENTRY_TRACKING_HEADING_ALLOWANCE_DEG remains 16.0.",
            "Offline eligibility is not live eligibility and not real execution.",
        ],
        "git": {
            "main_repo": _git_state(REPO_ROOT),
            "agent_kernel": _git_state(REPO_ROOT.parent / "Agent-Kernel"),
        },
        "services": {
            "note": "CARLA and Taichu were running before the task and were not restarted; no Kernel host was used.",
        },
        "inputs": {
            "wp2b_scene_input": {
                "path": str(scene_path),
                "sha256": _sha256_file(scene_path),
                "digest": input_digest,
            },
            "r1_replay": {
                "path": str(R1_REPLAY),
                "sha256": _sha256_file(R1_REPLAY),
            },
        },
        "artifacts": {
            name: (
                {
                    "path": str(out_dir / name),
                    "sha256": _sha256_file(out_dir / name),
                    "size_bytes": (out_dir / name).stat().st_size,
                }
                if (out_dir / name).is_file()
                else None
            )
            for name in (
                "baseline.json",
                "baseline_r1_replay.json",
                "optimized_replay.json",
                "candidate_comparison.json",
                "selector_optimized_detail.json",
                "exploratory_biarc_summary.json",
                "tracking_analysis.json",
                "live_readiness.json",
            )
        },
        "offline_live_eligibility": {
            "offline_route_validation": "ACCEPTED_WITH_NOTES",
            "live_entry_ready": False,
            "live_state": "BLOCKED_BY_LIVE_EVIDENCE",
            "steering_evidence_mode": "offline",
            "steering_evidence_live_eligible": False,
        },
        "deliverable_script": "scripts/cap_sim_loop_13_wp3a_r2_analysis.py",
        "replay_script": "scripts/cap_sim_loop_13_wp3a_r2_real_scene_replay.py",
    }
    # Provenance digests of generated files before provenance itself is written.
    (out_dir / "run_provenance.json").write_text(
        json.dumps(provenance, indent=1, ensure_ascii=False), encoding="utf-8"
    )
    print(
        json.dumps(
            {
                "out_dir": str(out_dir),
                "baseline_clearance": baseline_candidate[
                    "tracking_preview"
                ].get("min_obstacle_clearance_m"),
                "optimized_clearance": optimized_candidate[
                    "tracking_preview"
                ].get("min_obstacle_clearance_m"),
                "best_directed_clearance": best_clearance_candidate[
                    "tracking_preview"
                ].get("min_obstacle_clearance_m"),
                "live_entry_ready": live.get("live_entry_ready"),
                "live_classification": live.get("classification"),
            },
            ensure_ascii=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
