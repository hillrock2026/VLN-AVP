#!/usr/bin/env python3
"""CAP-16-01-04: baseline / tangent / improved Entry geometry comparison.

Read-only. Rebuilds the run-05 scene (measured start pose + obstacle probe),
runs the production candidate generator/selector, and reports the joint
geometry metrics for:

* BASELINE: the accepted ARC_INSERTION_s0.47 route used by run-05;
* TANGENT: the previous coarse-grid tangent candidate
  ``L0.80_s2.95_f0.35`` (validated but not selected in run-05);
* IMPROVED: the candidate the improved joint selector actually selects.

All wall values are the CAP-16-01-03-03A directional boundary model. The
tracking values are the deterministic production preview, not CARLA results.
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

from vln.carla.alignment_scene import bay03_alignment_target  # noqa: E402
from vln.carla.entry_maneuvers import (  # noqa: E402
    _bezier_samples,
    _planned_max_wall_penetration,
    _tracking_preview,
    build_entry_route_from_points,
    select_entry_route,
)
from vln.carla.entry_route import route_geometry_audit  # noqa: E402
from vln.carla.entry_scene import build_bay03_entry_route  # noqa: E402
from vln.carla.parking_verdict import (  # noqa: E402
    BAY03_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.route_control import (  # noqa: E402
    cumulative_lengths,
    wrap_angle,
)
from vln.carla.underground_carpark_parking import (  # noqa: E402
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
)
from vln.parking.entry import EntryBudget, EntryTolerances  # noqa: E402

RUN05_ROUTE = (
    REPO_ROOT
    / "docs/evidence/cap-16-01-03-02/carla/run-05-live-pipeline/entry/entry_route.json"
)
PROBE = REPO_ROOT / "docs/evidence/carla-07a/geometry_probe.json"
OUT = REPO_ROOT / "docs/evidence/cap-16-01-04"

START = (-4.0633, -17.1743, math.radians(-89.7109))


def _obstacles() -> tuple[tuple[float, float], ...]:
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(
        (float(point[0]), float(point[1]))
        for point in payload["obstacle_points"]
    )


def _tangent_route(production_points, lead: float, index: int, fraction: float):
    points = list(production_points)
    entry = PARKING_ENTRY_XY
    entry_index = min(
        range(len(points)),
        key=lambda i: math.hypot(
            points[i][0] - entry[0], points[i][1] - entry[1]
        ),
    )
    arc = points[entry_index:]
    cumulative = cumulative_lengths(arc)
    target_x, target_y = arc[index]
    if index >= len(arc) - 1:
        arc_heading = float(PARKING_SLOT_HEADING_RAD)
    else:
        nxt = arc[index + 1]
        arc_heading = math.atan2(nxt[1] - target_y, nxt[0] - target_x)
    heading = (math.cos(START[2]), math.sin(START[2]))
    lead_end = (
        START[0] + heading[0] * lead,
        START[1] + heading[1] * lead,
    )
    chord = math.hypot(target_x - lead_end[0], target_y - lead_end[1])
    reach = chord * fraction
    p1 = (lead_end[0] + reach * heading[0], lead_end[1] + reach * heading[1])
    p2 = (
        target_x - reach * math.cos(arc_heading),
        target_y - reach * math.sin(arc_heading),
    )
    connector = _bezier_samples(lead_end, p1, p2, (target_x, target_y), 40)
    path = [(START[0], START[1]), lead_end]
    path.extend(connector[1:])
    path.extend((float(x), float(y)) for x, y in arc[index + 1:])
    return build_entry_route_from_points(
        task_id="cap16-01-04",
        bay_id="bay03",
        slot_node_id="park_slot",
        approach_node_id="park_entry",
        start_pose=START,
        points=path,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=_obstacles(),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        source=(
            f"comparison tangent L{lead:.2f}_s{float(cumulative[index]):.2f}"
            f"_f{fraction:.2f}"
        ),
    )


def _metrics(name: str, label: str, route) -> dict:
    audit = route_geometry_audit(route)
    preview = _tracking_preview(
        route,
        START,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    turn = audit.get("turn") or {}
    final_chord = math.atan2(
        route.points[-1][1] - route.points[-2][1],
        route.points[-1][0] - route.points[-2][0],
    )
    return {
        "name": name,
        "label": label,
        "candidate_id": label,
        "route_id": route.route_id,
        "route_hash": route.route_hash,
        "source": route.source,
        "route_length_m": round(route.length_m, 4),
        "point_count": len(route.points),
        "max_tangent_discontinuity_deg": audit.get(
            "max_tangent_discontinuity_deg"
        ),
        "max_curvature_m1": audit.get("max_curvature_m1"),
        "min_curvature_radius_m": audit.get("min_curvature_radius_m"),
        "curvature_variation_m1": audit.get("curvature_variation_m1"),
        "local_curvature_required_steer_deg": audit.get(
            "local_curvature_required_steer_deg"
        ),
        "vertex_min_radius_m": turn.get("min_radius_m"),
        "max_required_steer_deg": turn.get("max_required_steer_deg"),
        "kinematically_feasible": turn.get("kinematically_feasible"),
        "audit_ok": audit.get("ok"),
        "audit_reasons": list(audit.get("reasons") or ()),
        "min_obstacle_clearance_m": audit.get("min_obstacle_clearance_m"),
        "planned_max_wall_penetration_m": _planned_max_wall_penetration(
            route
        ),
        "terminal_footprint_inside_bay": audit.get(
            "terminal_footprint_inside_bay"
        ),
        "terminal_boundary_clearance_m": audit.get(
            "terminal_boundary_clearance_m"
        ),
        "endpoint_position_error_m": round(
            math.hypot(
                route.points[-1][0] - route.target_pose[0],
                route.points[-1][1] - route.target_pose[1],
            ),
            6,
        ),
        "endpoint_heading_error_deg": round(
            math.degrees(
                wrap_angle(route.target_heading_rad - final_chord)
            ),
            6,
        ),
        "preview_ok": preview.get("ok"),
        "preview_reached_route_end": preview.get("reached_route_end"),
        "preview_max_cross_track_m": preview.get("max_cross_track_m"),
        "preview_max_wall_penetration_m": preview.get(
            "max_wall_penetration_m"
        ),
        "preview_max_abs_command_steer": preview.get("max_abs_command_steer"),
        "preview_end_position_error_m": preview.get("end_position_error_m"),
        "preview_end_heading_error_deg": preview.get(
            "end_heading_error_deg"
        ),
        "preview_sim_seconds": preview.get("sim_seconds"),
        "preview_semantics": preview.get("semantics"),
    }


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    obstacles = _obstacles()
    production, fixed_audit = build_bay03_entry_route(
        task_id="cap16-01-04",
        actual_pose=START,
        obstacle_points=obstacles,
    )
    target = bay03_alignment_target(
        task_id="cap16-01-04", obstacle_points=obstacles
    )
    selection = select_entry_route(
        task_id="cap16-01-04",
        start_pose=START,
        production_route=production,
        entry_xy=PARKING_ENTRY_XY,
        target_pose=PARKING_SLOT_XY,
        target_heading_rad=PARKING_SLOT_HEADING_RAD,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
        alignment_target=target,
        include_alignment_replan=True,
    )
    if selection.selected is None:
        print("selection did not select a candidate", selection.status)
        return 1
    baseline = next(
        candidate
        for candidate in selection.candidates
        if candidate.candidate_id == "ARC_INSERTION_s0.47"
    )
    tangent_route = _tangent_route(production.points, 0.80, 19, 0.35)
    improved = selection.selected
    payload = {
        "schema": "vln.cap16_01_04.candidate_comparison.v1",
        "scene": {
            "source": "CAP-16-01-03-02 run-05 measured start/obstacles",
            "start_pose": list(START),
            "obstacle_point_count": len(obstacles),
        },
        "fixed_profile_audit": {
            "ok": fixed_audit.get("ok"),
            "reasons": fixed_audit.get("reasons"),
            "min_radius_m": (fixed_audit.get("turn") or {}).get("min_radius_m"),
            "max_required_steer_deg": (fixed_audit.get("turn") or {}).get(
                "max_required_steer_deg"
            ),
        },
        "selection": {
            "status": selection.status,
            "counts": selection.counts(),
            "selected_candidate_id": improved.candidate_id,
            "selected_route_hash": improved.route.route_hash,
            "baseline_candidate_status": baseline.status,
            "baseline_candidate_reasons": list(baseline.reasons),
        },
        "candidates": [
            _metrics("BASELINE", baseline.candidate_id, baseline.route),
            _metrics("TANGENT", "ARC_INSERTION_TANGENT_L0.80_s2.95_f0.35", tangent_route),
            _metrics("IMPROVED", improved.candidate_id, improved.route),
        ],
        "limits": {
            "min_turning_radius_m": 3.0,
            "max_steering_deg": 45.0,
            "route_deviation_m": EntryTolerances().route_deviation_m,
            "wall_penetration_m": 0.75,
            "planner_preview_margin_m": 0.10,
        },
        "semantics": (
            "geometry and deterministic production-preview metrics; not a "
            "CARLA execution result"
        ),
    }
    (OUT / "offline-comparison.json").write_text(
        json.dumps(payload, ensure_ascii=False, indent=1)
    )
    print(json.dumps(payload, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())