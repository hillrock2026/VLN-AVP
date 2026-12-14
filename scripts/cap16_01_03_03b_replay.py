#!/usr/bin/env python3
"""CAP-16-01-03-03B: run-05 Entry tracking replay (read-only, no CARLA).

Both comparisons are grounded in the production controller code. After the
CAP-16-01-03-03B candidates were rejected, the Entry controller is back at the
accepted baseline; this script therefore reproduces run-05 and confirms the
production wrapper still issues the recorded command law.

1. **Recorded-pose replay** - the 329 real per-tick poses from run-05 are fed
   back through ``entry_segment_command`` and through the shared
   ``parking_track_command`` with the 1.5 / 0.1 and 2.5 / 0.3 gains.
2. **Tracking preview** - the production Entry kinematic preview (0.20 s
   steering lag, 1.5 m/s^2 acceleration, 3.0 m/s^2 braking, as in
   ``entry_maneuvers._tracking_preview``) is run from the measured start pose.
   It is a design/consistency instrument, not a CARLA result.

The CAP-16-01-03-03A directional boundary model is used to report the wall
penetration along each preview; the guard threshold itself is unchanged.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _path in (str(REPO_ROOT / "src"), str(REPO_ROOT / "scripts")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from vln.carla.bay_boundary import (  # noqa: E402
    entry_bay_boundary_for_route,
    evaluate_footprint_wall_penetration,
)
from vln.carla.entry_control import entry_segment_command  # noqa: E402
from vln.carla.entry_route import build_segments  # noqa: E402
from vln.carla.parking_control import parking_track_command  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.route_control import (  # noqa: E402
    project_to_path,
    wrap_angle,
)
from vln.parking.entry import (  # noqa: E402
    EntryBudget,
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)

RUN = REPO_ROOT / "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline"
OUT = REPO_ROOT / "docs/evidence/cap-16-01-03-03b"

DT = 0.05
STEER_LAG_S = 0.20
ACCEL_MPS2 = 1.5
BRAKE_MPS2 = 3.0
WHEELBASE = 3.0
MAX_STEER_EFF = math.radians(45.0)
SEGMENT_BOUNDARY_S = 4.2


def _load_route() -> EntryRoute:
    payload = json.loads((RUN / "entry/entry_route.json").read_text())
    points = tuple((float(p[0]), float(p[1])) for p in payload["points"])
    cumulative = [0.0]
    for index in range(1, len(points)):
        cumulative.append(
            cumulative[-1]
            + math.hypot(
                points[index][0] - points[index - 1][0],
                points[index][1] - points[index - 1][1],
            )
        )
    cumulative = tuple(cumulative)
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=4.2,
        target_heading_rad=math.pi,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap16-01-03-03b-replay",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=(
            float(payload["start_pose"]["x"]),
            float(payload["start_pose"]["y"]),
            math.radians(float(payload["start_pose"]["yaw_deg"])),
        ),
        points=points,
        cumulative=cumulative,
        segments=segments,
        target_pose=(-9.5, -21.3),
        target_heading_rad=math.pi,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id=f"bay03-entry-{route_hash[:12]}",
        source="run-05 recorded Entry route",
    )


def _records() -> list[dict]:
    payload = json.loads((RUN / "entry/entry_rounds.json").read_text())
    return payload["rounds"][0]["kernel"]["transaction"]["vehicle"]["records"]


def _nominal_command(route: EntryRoute, segment, *, x, y, yaw, speed, s, cross):
    tangent = route.tangent_at_s(s)
    px, py = route.point_at_s(s)
    signed = -((x - px) * math.sin(tangent) - (y - py) * math.cos(tangent))
    final_leg = segment.index == len(route.segments)
    distance_to_slot = math.hypot(route.target_pose[0] - x, route.target_pose[1] - y)
    speed_cap = 0.35
    approach = distance_to_slot if final_leg else max(0.0, segment.end_s - s)
    if approach < 1.0:
        speed_cap = min(speed_cap, max(0.10, speed_cap * max(approach, 0.05)))
    command, _info = parking_track_command(
        x=x,
        y=y,
        yaw_rad=yaw,
        speed_mps=speed,
        points=route.points,
        cumulative=route.cumulative,
        s=s,
        distance_to_slot_m=max(0.0, segment.end_s - s),
        signed_lateral_m=signed,
        speed_cap_mps=speed_cap,
        cross_gain=2.5 if final_leg else 1.5,
        heading_gain=0.3 if final_leg else 0.1,
    )
    return command.steer


def _recorded_replay(route: EntryRoute, records: list[dict]) -> dict:
    segment = route.segments[0]
    old: list[float] = []
    new: list[float] = []
    max_lag = 0.0
    for record in records:
        s = min(float(record["route_s"]), segment.end_s)
        yaw = math.radians(float(record["yaw_deg"]))
        x = float(record["x"])
        y = float(record["y"])
        old.append(record["command"]["steer"])
        command = entry_segment_command(
            route,
            segment,
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=float(record["speed"]),
            s=s,
            cross_track_m=float(record["cross_track_m"]),
        )
        new.append(command.command.steer)
        max_lag = max(
            max_lag,
            abs(math.degrees(wrap_angle(route.tangent_at_s(s) - yaw))),
        )
    tail = [index for index, record in enumerate(records) if record["route_s"] > 3.0]
    return {
        "samples": len(records),
        "recorded_max_heading_lag_deg": round(max_lag, 4),
        "old": {
            "max_abs_steer": round(max(abs(v) for v in old), 6),
            "mean_abs_steer": round(sum(abs(v) for v in old) / len(old), 6),
            "saturated_samples": sum(1 for v in old if abs(v) >= 0.85),
            "tail_s_gt_3_mean_steer": round(
                sum(old[i] for i in tail) / len(tail), 6
            ),
        },
        "new": {
            "max_abs_steer": round(max(abs(v) for v in new), 6),
            "mean_abs_steer": round(sum(abs(v) for v in new) / len(new), 6),
            "saturated_samples": sum(1 for v in new if abs(v) >= 0.85),
            "tail_s_gt_3_mean_steer": round(
                sum(new[i] for i in tail) / len(tail), 6
            ),
        },
        "tail_s_gt_3_mean_change": round(
            (sum(new[i] for i in tail) - sum(old[i] for i in tail)) / len(tail),
            6,
        ),
    }


def _heading_response_estimate(route: EntryRoute, records: list[dict]) -> dict:
    """Integrate yaw only, along the recorded speed/positions (design estimate).

    The run-05 recorded yaw follows the kinematic bicycle response to the
    *commanded* steer to within ~6 deg, so holding the recorded positions and
    feeding the old/new command through the same first-order steering lag
    isolates the command's heading effect. This is an estimate, not a CARLA
    result and not a replacement for a real run.
    """

    segment = route.segments[0]
    time = [float(record["t"]) for record in records]

    def integrate(steer_commands: list[float]) -> list[float]:
        yaw = math.radians(float(records[0]["yaw_deg"]))
        out = [yaw]
        actual = 0.0
        for index in range(len(records) - 1):
            dt = time[index + 1] - time[index]
            actual += (steer_commands[index] - actual) * min(
                1.0, dt / STEER_LAG_S
            )
            yaw += (
                float(records[index]["speed"])
                / WHEELBASE
                * math.tan(actual * MAX_STEER_EFF)
                * dt
            )
            out.append(yaw)
        return out

    old_commands: list[float] = []
    new_commands: list[float] = []
    for record in records:
        s = min(float(record["route_s"]), segment.end_s)
        old_commands.append(record["command"]["steer"])
        new_commands.append(
            entry_segment_command(
                route,
                segment,
                x=float(record["x"]),
                y=float(record["y"]),
                yaw_rad=math.radians(float(record["yaw_deg"])),
                speed_mps=float(record["speed"]),
                s=s,
                cross_track_m=float(record["cross_track_m"]),
            ).command.steer
        )

    recorded = [math.radians(float(record["yaw_deg"])) for record in records]
    old_yaw = integrate(old_commands)
    new_yaw = integrate(new_commands)
    last = len(records) - 1
    s_last = min(float(records[last]["route_s"]), segment.end_s)
    tangent = route.tangent_at_s(s_last)
    return {
        "model": {
            "steer_lag_s": STEER_LAG_S,
            "wheelbase_m": WHEELBASE,
            "max_steer_deg": math.degrees(MAX_STEER_EFF),
            "recorded_positions_held": True,
        },
        "recorded_final_heading_lag_deg": round(
            math.degrees(wrap_angle(tangent - recorded[last])), 4
        ),
        "recorded_command_estimate_final_lag_deg": round(
            math.degrees(wrap_angle(tangent - old_yaw[last])), 4
        ),
        "wrapper_command_estimate_final_lag_deg": round(
            math.degrees(wrap_angle(tangent - new_yaw[last])), 4
        ),
        "estimate_lag_reduction_deg": round(
            math.degrees(
                wrap_angle(old_yaw[last] - new_yaw[last])
            ),
            4,
        ),
    }


def _preview(route: EntryRoute, model, *, scheduled: bool) -> dict:
    """``scheduled`` selects the production wrapper; both paths share the law."""
    budget = EntryBudget()
    speed_cap = float(budget.speed_cap_mps)
    x, y, yaw = route.start_pose
    speed = 0.0
    steer = 0.0
    s = 0.0
    max_cross = 0.0
    max_lag = 0.0
    max_steer = 0.0
    saturated = 0
    boundary = None
    max_wall = 0.0
    steps = 0
    while steps < 20000:
        steps += 1
        s, _px, _py, cross = project_to_path(
            route.points, route.cumulative, x, y, s, window_m=30.0
        )
        max_cross = max(max_cross, abs(cross))
        segment = route.segment_for_s(s)
        if scheduled:
            command = entry_segment_command(
                route,
                segment,
                x=x,
                y=y,
                yaw_rad=yaw,
                speed_mps=speed,
                s=s,
                cross_track_m=abs(cross),
                speed_cap_mps=speed_cap,
            ).command
        else:
            tangent = route.tangent_at_s(s)
            px, py = route.point_at_s(s)
            signed = -((x - px) * math.sin(tangent) - (y - py) * math.cos(tangent))
            final_leg = segment.index == len(route.segments)
            distance_to_slot = math.hypot(
                route.target_pose[0] - x, route.target_pose[1] - y
            )
            approach = distance_to_slot if final_leg else max(0.0, segment.end_s - s)
            local_cap = speed_cap
            if approach < 1.0:
                local_cap = min(
                    local_cap, max(0.10, local_cap * max(approach, 0.05))
                )
            command, _info = parking_track_command(
                x=x,
                y=y,
                yaw_rad=yaw,
                speed_mps=speed,
                points=route.points,
                cumulative=route.cumulative,
                s=s,
                distance_to_slot_m=max(0.0, segment.end_s - s),
                signed_lateral_m=signed,
                speed_cap_mps=local_cap,
                cross_gain=2.5 if final_leg else 1.5,
                heading_gain=0.3 if final_leg else 0.1,
            )
        max_lag = max(
            max_lag, abs(math.degrees(wrap_angle(route.tangent_at_s(s) - yaw)))
        )
        max_steer = max(max_steer, abs(command.steer))
        saturated += 1 if abs(command.steer) >= 0.85 else 0
        penetration = evaluate_footprint_wall_penetration(
            x, y, yaw, route.footprint, model
        )
        # The reference starts north of the bay; the strict fallback is not a
        # meaningful wall depth until the preview has entered the bay.
        if penetration.reference_inside:
            max_wall = max(max_wall, penetration.depth_m)
        if boundary is None and s >= SEGMENT_BOUNDARY_S - 0.02:
            boundary = {
                "route_s": round(s, 4),
                "heading_lag_deg": round(
                    math.degrees(wrap_angle(route.tangent_at_s(s) - yaw)), 4
                ),
                "cross_track_m": round(abs(cross), 4),
                "steer": round(command.steer, 4),
                "wall_penetration_m": round(penetration.depth_m, 4),
            }
        if s >= route.length_m - 0.02:
            break
        steer += (command.steer - steer) * min(1.0, DT / STEER_LAG_S)
        if command.brake > 0.0:
            speed = max(0.0, speed - BRAKE_MPS2 * command.brake * DT)
        else:
            speed = min(
                speed_cap, speed + ACCEL_MPS2 * command.throttle * DT
            )
        yaw += speed / WHEELBASE * math.tan(steer * MAX_STEER_EFF) * DT
        x += speed * math.cos(yaw) * DT
        y += speed * math.sin(yaw) * DT
    return {
        "reached": s >= route.length_m - 0.02,
        "steps": steps,
        "max_cross_track_m": round(max_cross, 4),
        "max_heading_lag_deg": round(max_lag, 4),
        "max_abs_steer": round(max_steer, 4),
        "saturated_samples": saturated,
        "max_wall_penetration_m": round(max_wall, 4),
        "at_segment_boundary": boundary,
    }


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    route = _load_route()
    model = entry_bay_boundary_for_route(route)
    records = _records()
    payload = {
        "schema": "vln.cap16_01_03_03b.replay.v1",
        "head": "cb262ea",
        "source_evidence": {
            "route": str(RUN / "entry/entry_route.json"),
            "records": str(RUN / "entry/entry_rounds.json"),
        },
        "route": {
            "route_id": route.route_id,
            "route_hash": route.route_hash,
            "length_m": round(route.length_m, 4),
            "segments": [segment.to_metadata() for segment in route.segments],
        },
        "boundary_model": {
            "opening_edge_indices": list(model.opening_edge_indices),
            "wall_edge_indices": list(model.wall_edge_indices),
            "fail_closed_reason": model.fail_closed_reason,
        },
        "recorded_pose_replay": _recorded_replay(route, records),
        "heading_response_estimate": _heading_response_estimate(route, records),
        "preview_old_gains": _preview(route, model, scheduled=False),
        "preview_production": _preview(route, model, scheduled=True),
        "limits": {
            "route_deviation_m": EntryTolerances().route_deviation_m,
            "bay_boundary_penetration_m": 0.75,
            "max_steer_command": 0.9,
        },
    }
    (OUT / "run05-tracking-replay.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=1)
    )
    print(json.dumps(payload, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())