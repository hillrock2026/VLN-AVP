#!/usr/bin/env python3
"""Summarise a live Entry run for CAP-16-01-03-03B (read-only).

Reads ``entry_rounds.json`` / ``entry_route.json`` from one Entry output
directory and reports the per-segment steering, heading lag, cross-track,
saturation, wall penetration (CAP-16-01-03-03A model), collisions and Kernel
transaction status. It never connects to CARLA.
"""

from __future__ import annotations

import argparse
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
from vln.carla.entry_route import build_segments  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.route_control import wrap_angle  # noqa: E402
from vln.parking.entry import (  # noqa: E402
    EntryRoute,
    EntryTolerances,
    entry_route_hash,
)


def _load_route(run_dir: Path) -> EntryRoute:
    payload = json.loads((run_dir / "entry_route.json").read_text())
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
    target = (
        float(payload["target_pose"]["x"]),
        float(payload["target_pose"]["y"]),
    )
    heading = math.radians(float(payload["target_pose"]["heading_deg"]))
    segments = build_segments(
        points,
        cumulative,
        max_segment_distance_m=4.2,
        target_heading_rad=heading,
    )
    route_hash = entry_route_hash(
        points=points,
        segments=segments,
        target_pose=target,
        target_heading_rad=heading,
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
    )
    return EntryRoute(
        task_id="cap16-01-03-03b-live-report",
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
        target_pose=target,
        target_heading_rad=heading,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=EntryTolerances(),
        route_hash=route_hash,
        route_id=f"bay03-entry-{route_hash[:12]}",
        source="live Entry run",
    )


def _segment_summary(route: EntryRoute, model, records: list[dict]) -> dict:
    if not records:
        return {"records": 0}
    lags = []
    crosses = []
    steers = []
    walls = []
    wall_at_end = None
    for record in records:
        s = min(float(record["route_s"]), route.length_m)
        yaw = math.radians(float(record["yaw_deg"]))
        lag = math.degrees(wrap_angle(route.tangent_at_s(s) - yaw))
        lags.append(lag)
        if "cross_track_m" in record:
            crosses.append(float(record["cross_track_m"]))
        steer = (record.get("command") or {}).get("steer")
        if steer is not None:
            steers.append(float(steer))
        penetration = evaluate_footprint_wall_penetration(
            float(record["x"]),
            float(record["y"]),
            yaw,
            route.footprint,
            model,
        )
        if penetration.reference_inside:
            walls.append(penetration.depth_m)
            wall_at_end = penetration.depth_m
    return {
        "records": len(records),
        "start_route_s": round(float(records[0]["route_s"]), 4),
        "end_route_s": round(float(records[-1]["route_s"]), 4),
        "max_abs_heading_lag_deg": round(max(abs(v) for v in lags), 4),
        "final_heading_lag_deg": round(lags[-1], 4),
        "max_cross_track_m": round(max(crosses), 4) if crosses else None,
        "final_cross_track_m": round(crosses[-1], 4) if crosses else None,
        "max_abs_steer": round(max((abs(v) for v in steers), default=0.0), 4),
        "mean_abs_steer": round(
            sum(abs(v) for v in steers) / len(steers), 4
        )
        if steers
        else None,
        "saturated_samples": sum(1 for v in steers if abs(v) >= 0.85),
        "max_wall_penetration_m": round(max(walls), 4) if walls else None,
        "final_wall_penetration_m": (
            None if wall_at_end is None else round(wall_at_end, 4)
        ),
        "final_speed_mps": round(float(records[-1]["speed"]), 4),
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", required=True)
    parser.add_argument("--output", default=None)
    args = parser.parse_args(argv)
    run_dir = Path(args.run_dir)
    route = _load_route(run_dir)
    model = entry_bay_boundary_for_route(route)
    rounds = json.loads((run_dir / "entry_rounds.json").read_text())["rounds"]
    result = json.loads((run_dir / "result.json").read_text())
    segments = []
    for index, round_record in enumerate(rounds, start=1):
        records = (
            (round_record.get("kernel") or {})
            .get("transaction", {})
            .get("vehicle", {})
            .get("records", [])
        )
        segments.append(
            {
                "round": index,
                "phase": (round_record.get("segment") or {}).get("phase"),
                "segment_index": (round_record.get("segment") or {}).get("index"),
                "stop_reason": (round_record.get("execution") or {}).get(
                    "stop_reason"
                ),
                "moved_m": (round_record.get("execution") or {}).get("moved_m"),
                "kernel": {
                    "request_id": (round_record.get("kernel") or {}).get(
                        "request_id"
                    ),
                    "execution_status": (
                        round_record.get("kernel") or {}
                    ).get("execution_status"),
                    "request_ok": (round_record.get("kernel") or {}).get(
                        "request_ok"
                    ),
                },
                "metrics": _segment_summary(route, model, records),
            }
        )
    payload = {
        "schema": "vln.cap16_01_03_03b.live_report.v1",
        "run_dir": str(run_dir),
        "route_id": route.route_id,
        "route_hash": route.route_hash,
        "boundary_model": {
            "opening_edge_indices": list(model.opening_edge_indices),
            "wall_edge_indices": list(model.wall_edge_indices),
            "fail_closed_reason": model.fail_closed_reason,
        },
        "result": {
            "status": result.get("status"),
            "decision": result.get("decision"),
            "error": result.get("error"),
            "entry_completed": result.get("entry_completed"),
            "parking_completed": result.get("parking_completed"),
            "kernel_executions": result.get("kernel_executions"),
            "collision_count": len(result.get("collision_events") or []),
        },
        "segments": segments,
    }
    text = json.dumps(payload, ensure_ascii=False, indent=1)
    if args.output:
        Path(args.output).write_text(text)
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())