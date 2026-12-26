"""CAP-SIM-LOOP-18-WP1 D: independent validation of the new best candidate.

Candidate: LALAL_LR_R3.60_4.50_d0.00_a+105.0_-15.0 (production run_search best
under the experimental LR grid; family LALAL_LR, arc1 R=3.60 +105 deg, arc2
R=4.50 -15 deg, no leading straight, start (-9.3,-18.5,-90 deg), staging
(-2.582828,-21.6,0 deg)).

Independence statement: the geometry/control/environment checks below are
re-implementations (analytic arc integration, SAT rect-cell intersection,
corner-to-segment clearance) that share no code with the production sampling
or audit. They cross-check the production `solve_lal_lal`/`evaluate_candidate`
verdict, they do not replace it.

The output candidate artifact deliberately uses a NON-execution schema
(`vln.carla.joint_connector_candidate.offline-v1`): the occupancy evidence is
stale (captured 2026-12-26T05:45:41Z, TTL 900 s) and execution would require
a fresh capture + re-bridge (which mints a new bay identity).
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from search_harness import (  # noqa: E402
    ENDPOINT_ID,
    HARNESS_PROVENANCE,
    STAGING,
    START,
    build_inputs,
    load_recorded_cells,
    recorded_plan,
)

from vln.carla.north_w6_connector_search import (  # noqa: E402
    COMMANDABLE_STEER_LIMIT_DEG,
    PathCandidate,
    Pose2D,
    SearchConfig,
    evaluate_candidate,
    sample_primitives,
    solve_lal_lal,
)
from vln.carla.route_control import (  # noqa: E402
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
)

CANDIDATE_ID = "LALAL_LR_R3.60_4.50_d0.00_a+105.0_-15.0_" + ENDPOINT_ID
NEW_IDENTITY = "cap18wp1-lr105-15-r36-45:offline-c1"
DELTA1_DEG, DELTA2_DEG = 105.0, -15.0
R1, R2 = 3.60, 4.50

_FOOT_HALF_LEN = 2.503
_FOOT_HALF_WID = 0.94
CELL_STEP = 0.4


# ---------------------------------------------------------------------------
# Independent geometry engine (no production code below this line except
# constants and the recorded grid/status data).


def _wrap(a: float) -> float:
    return math.remainder(a, 2.0 * math.pi)


def integrate_primitive(prim, start, step=0.005):
    """Dense analytic stations of one primitive, independent of production."""

    stations = [start]
    count = max(1, int(math.ceil(prim["length_m"] / step)))
    if prim["kind"] == "LINE":
        for i in range(1, count + 1):
            d = prim["length_m"] * i / count
            stations.append(
                (
                    start[0] + math.cos(start[2]) * d,
                    start[1] + math.sin(start[2]) * d,
                    start[2],
                )
            )
    else:
        radius = prim["radius_m"]
        delta = math.radians(prim["delta_psi_deg"])
        signed_r = radius if delta > 0 else -radius
        cx = start[0] - signed_r * math.sin(start[2])
        cy = start[1] + signed_r * math.cos(start[2])
        ox, oy = start[0] - cx, start[1] - cy
        for i in range(1, count + 1):
            d = delta * i / count
            c, s = math.cos(d), math.sin(d)
            stations.append(
                (
                    cx + ox * c - oy * s,
                    cy + ox * s + oy * c,
                    _wrap(start[2] + d),
                )
            )
    return stations


def footprint_corners(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for lx, ly in (
        (_FOOT_HALF_LEN, _FOOT_HALF_WID),
        (_FOOT_HALF_LEN, -_FOOT_HALF_WID),
        (-_FOOT_HALF_LEN, -_FOOT_HALF_WID),
        (-_FOOT_HALF_LEN, _FOOT_HALF_WID),
    ):
        out.append((x + lx * c - ly * s, y + lx * s + ly * c))
    return out


def _proj_sep(corners, axis):
    vals = [cx * axis[0] + cy * axis[1] for cx, cy in corners]
    return min(vals), max(vals)


def rects_intersect(a, b, extra_axes):
    axes = [(1.0, 0.0), (0.0, 1.0), *extra_axes]
    for axis in axes:
        a0, a1 = _proj_sep(a, axis)
        b0, b1 = _proj_sep(b, axis)
        if a1 < b0 - 1e-12 or b1 < a0 - 1e-12:
            return False
    return True


def cell_centers_near(corners, origin, nx, ny):
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    ix0 = max(0, int(math.floor((min(xs) - origin[0]) / CELL_STEP)) - 1)
    ix1 = min(nx - 1, int(math.ceil((max(xs) - origin[0]) / CELL_STEP)) + 1)
    iy0 = max(0, int(math.floor((min(ys) - origin[1]) / CELL_STEP)) - 1)
    iy1 = min(ny - 1, int(math.ceil((max(ys) - origin[1]) / CELL_STEP)) + 1)
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            yield ix, iy


def point_segment_distance(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    denom = dx * dx + dy * dy
    t = 0.0 if denom == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def main() -> int:
    inputs = build_inputs()
    start = Pose2D(*START)
    target = Pose2D(*STAGING)

    # --- production regeneration ------------------------------------------
    candidate, reason = solve_lal_lal(
        start,
        target,
        leading_straight_m=0.0,
        radius1_m=R1,
        delta1_rad=math.radians(DELTA1_DEG),
        radius2_m=R2,
        delta2_rad=math.radians(DELTA2_DEG),
        family="LALAL_LR",
    )
    assert candidate is not None, reason
    production_candidate = PathCandidate(
        candidate_id=CANDIDATE_ID,
        family="LALAL_LR",
        endpoint_id=ENDPOINT_ID,
        target=target,
        primitives=candidate.primitives,
    )
    production_eval = evaluate_candidate(
        inputs, production_candidate, SearchConfig(), store_poses=True
    )
    poses = sample_primitives(production_candidate.primitives, 0.10)

    prims = []
    for p in production_candidate.primitives:
        prims.append(
            {
                "kind": p.kind,
                "length_m": p.length_m,
                "radius_m": p.radius_m,
                "delta_psi_deg": math.degrees(p.delta_psi_rad),
                "signed_curvature_1pm": p.signed_curvature_1pm,
                "start": (p.start.x, p.start.y, p.start.yaw_rad),
                "end": (p.end.x, p.end.y, p.end.yaw_rad),
            }
        )

    # --- independent geometry ----------------------------------------------
    stations = []
    cursor = (START[0], START[1], START[2])
    joints = []
    for prim in prims:
        piece = integrate_primitive(prim, cursor)
        stations.extend(piece)
        joints.append(piece[-1])
        cursor = piece[-1]
    end_residual = math.hypot(cursor[0] - STAGING[0], cursor[1] - STAGING[1])
    end_heading_residual = abs(
        math.degrees(_wrap(cursor[2] - STAGING[2]))
    )
    geometry = {
        "station_count": len(stations),
        "integration_step_m": 0.005,
        "joint_position_gaps_m": [
            round(
                math.hypot(
                    prims[i]["end"][0] - prims[i + 1]["start"][0],
                    prims[i]["end"][1] - prims[i + 1]["start"][1],
                ),
                12,
            )
            for i in range(len(prims) - 1)
        ],
        "joint_heading_gaps_deg": [
            round(
                abs(
                    math.degrees(
                        _wrap(prims[i]["end"][2] - prims[i + 1]["start"][2])
                    )
                ),
                12,
            )
            for i in range(len(prims) - 1)
        ],
        "end_position_residual_m": end_residual,
        "end_heading_residual_deg": end_heading_residual,
        "arc_length_consistency": [
            {
                "index": i,
                "ok": abs(
                    p["length_m"]
                    - abs(math.radians(p["delta_psi_deg"])) * p["radius_m"]
                )
                < 1e-9,
            }
            for i, p in enumerate(prims)
            if p["kind"] == "ARC"
        ],
        "min_arc_radius_m": min(
            p["radius_m"] for p in prims if p["kind"] == "ARC"
        ),
        "total_length_m": sum(p["length_m"] for p in prims),
        "curvature_sequence_1pm": [
            p["signed_curvature_1pm"] for p in prims
        ],
        "max_station_spacing_m": max(
            math.hypot(
                stations[i + 1][0] - stations[i][0],
                stations[i + 1][1] - stations[i][1],
            )
            for i in range(len(stations) - 1)
        ),
        "path_bounds": {
            "x": [min(s[0] for s in stations), max(s[0] for s in stations)],
            "y": [min(s[1] for s in stations), max(s[1] for s in stations)],
        },
    }

    # --- independent control audit ----------------------------------------
    control = {
        "wheelbase_m": WHEELBASE,
        "model_max_steer_deg": math.degrees(MAX_STEER_EFF),
        "command_limit": STEER_COMMAND_LIMIT,
        "commandable_steer_deg": COMMANDABLE_STEER_LIMIT_DEG,
        "per_arc": [],
        "controller_model": (
            "pure pursuit / parking feedforward: command = "
            "atan(wheelbase*curvature)/MAX_STEER_EFF clamped to +/-0.9; "
            "40.5 deg is a software control-model bound, not a physically "
            "verified wheel-angle limit (CARLA physics records front-wheel "
            "max_steer_angle=70 deg for vehicle.dodge.charger)"
        ),
    }
    max_steer = 0.0
    for i, p in enumerate(prims):
        if p["kind"] != "ARC":
            continue
        steer = math.degrees(math.atan(WHEELBASE * abs(p["signed_curvature_1pm"])))
        command = math.atan(WHEELBASE * abs(p["signed_curvature_1pm"])) / MAX_STEER_EFF
        max_steer = max(max_steer, steer)
        control["per_arc"].append(
            {
                "index": i,
                "radius_m": p["radius_m"],
                "required_steer_deg": steer,
                "normalized_command": command,
                "within_command_clamp": command <= STEER_COMMAND_LIMIT + 1e-12,
            }
        )
    control["max_required_steer_deg"] = max_steer
    control["steering_margin_deg"] = COMMANDABLE_STEER_LIMIT_DEG - max_steer
    control["all_arcs_within_commandable_limit"] = max_steer <= (
        COMMANDABLE_STEER_LIMIT_DEG + 1e-9
    )

    # --- independent environment audit ------------------------------------
    cells = load_recorded_cells()
    origin = (cells.origin_x, cells.origin_y)
    clear = known = unknown = 0
    worst_boundary = None
    audit_stations = stations[::10] if len(stations) > 4000 else stations
    outside_coverage = 0
    for x, y, yaw in audit_stations:
        corners = footprint_corners(x, y, yaw)
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        cov = cells.coverage_bounds
        if (
            min(xs) < cov[0] - 1e-9
            or max(xs) > cov[1] + 1e-9
            or min(ys) < cov[2] - 1e-9
            or max(ys) > cov[3] + 1e-9
        ):
            outside_coverage += 1
            continue
        yaw_axes = (
            (math.cos(yaw), math.sin(yaw)),
            (-math.sin(yaw), math.cos(yaw)),
        )
        half = 0.5 * CELL_STEP
        for ix, iy in cell_centers_near(corners, origin, cells.nx, cells.ny):
            cx, cy = cells.center(ix, iy)
            cell_corners = (
                (cx - half, cy - half),
                (cx + half, cy - half),
                (cx + half, cy + half),
                (cx - half, cy + half),
            )
            if not rects_intersect(cell_corners, corners, yaw_axes):
                continue
            status = cells.status(ix, iy)
            if status == "KNOWN_CLEAR_AT_TESTED_QUERY":
                clear += 1
            elif status == "KNOWN_OBSTACLE":
                known += 1
            else:
                unknown += 1
        # boundary clearances: west wall x=-14.8 and wheel-stop east face
        # x=3.723 (both vertical), conservative corner distance.
        wall = min(min(cx for cx, _ in corners) - (-14.8), 0.0) + abs(
            min(min(cx for cx, _ in corners) - (-14.8), 0.0)
        )
        west = min(cx for cx, _ in corners) - (-14.8)
        east_stop = 3.723 - max(cx for cx, _ in corners)
        boundary = min(west, east_stop)
        if worst_boundary is None or boundary < worst_boundary:
            worst_boundary = boundary
    environment = {
        "audit_station_count": len(audit_stations),
        "audit_step_m": 0.05,
        "cells_clear": clear,
        "cells_known_obstacle": known,
        "cells_unknown": unknown,
        "outside_coverage_stations": outside_coverage,
        "min_boundary_clearance_m": worst_boundary,
        "boundary_ids": ["west_wall_x-14.8", "wheel_stop_x3.723"],
        "evidence_age_note": (
            "occupancy captured 2026-12-26T05:45:41Z; TTL 900 s; STALE at "
            "validation time — execution requires a fresh capture, re-bridge "
            "(new bay identity) and re-search"
        ),
        "min_known_clearance_m": None,
        "min_known_clearance_semantics": (
            "null: no known-obstacle polygons participate (obstacles only as "
            "occupancy cells); null is preserved, never reported as passed"
        ),
        "cell_audit_limitation": (
            "0.4 m cell-resolution footprint intersection audit over a stale "
            "capture; NOT a continuous collision/clearance proof"
        ),
    }

    # --- cross-check vs production evaluation ------------------------------
    cross_check = {
        "production_classification": production_eval.classification,
        "production_hard_failures": list(production_eval.hard_failures),
        "production_unknown_reasons": list(production_eval.unknown_reasons),
        "production_max_steer_deg": production_eval.max_required_steer_deg,
        "independent_max_steer_deg": control["max_required_steer_deg"],
        "steer_agreement_abs_deg": abs(
            production_eval.max_required_steer_deg - control["max_required_steer_deg"]
        ),
        "production_min_boundary_m": production_eval.min_boundary_clearance_m,
        "independent_min_boundary_m": worst_boundary,
        "production_sample_count": production_eval.sample_count,
        "production_unknown_pose_count": production_eval.unknown_pose_count,
        "agreement": (
            production_eval.classification == "FEASIBLE_UNDER_KNOWN_GEOMETRY"
            and control["all_arcs_within_commandable_limit"]
            and known == 0
            and unknown == 0
            and outside_coverage == 0
            and end_residual < 1e-6
            and end_heading_residual < 1e-6
        ),
    }

    plan = recorded_plan()
    identity = {
        "new_candidate_identity": NEW_IDENTITY,
        "production_search_candidate_id": CANDIDATE_ID,
        "endpoint_id": ENDPOINT_ID,
        "dynamic_bay_identity_of_evidence": "dyn-edd75145",
        "dynamic_target_source_id": "target:2d3122ee64c5c61690ece8d8",
        "snapshot_id": "ab03-scene-20261226T054510Z-f43128795",
        "scene_id": (
            "discovery:carla-maps-undergroundcarpark-923fb102a9:"
            "ab03-scene-20261226T054510Z-f43128795"
        ),
        "map_name": "Carla/Maps/UndergroundCarPark",
        "occupancy_capture": (
            "docs/evidence/cap-sim-loop-17/wp1-occupancy-validation/clusters/"
            "cluster-01/occupancy_capture.json"
        ),
        "occupancy_captured_at_utc": "2026-12-26T05:45:41.552174+00:00",
        "replaces_plan": plan["candidate_id"],
        "provenance_note": (
            "offline geometric successor study of dyn-edd75145:joint-c1; the "
            "staging endpoint identity is unchanged; NOT bound to a fresh "
            "bridge and NOT executable"
        ),
    }

    artifact = {
        "schema": "vln.carla.joint_connector_candidate.offline-v1",
        "candidate_id": NEW_IDENTITY,
        "endpoint_id": ENDPOINT_ID,
        "family": "LALAL_LR",
        "start_pose": {"x": START[0], "y": START[1], "yaw_rad": START[2]},
        "staging_pose": {
            "x": STAGING[0],
            "y": STAGING[1],
            "yaw_rad": STAGING[2],
        },
        "primitives": [
            {
                "kind": p["kind"],
                "length_m": round(p["length_m"], 9),
                "radius_m": p["radius_m"],
                "delta_psi_deg": round(p["delta_psi_deg"], 9),
                "signed_curvature_1pm": round(p["signed_curvature_1pm"], 9),
                "start": {
                    "x": round(p["start"][0], 6),
                    "y": round(p["start"][1], 6),
                    "yaw_deg": round(math.degrees(p["start"][2]), 6),
                },
                "end": {
                    "x": round(p["end"][0], 6),
                    "y": round(p["end"][1], 6),
                    "yaw_deg": round(math.degrees(p["end"][2]), 6),
                },
            }
            for p in prims
        ],
        "poses_0p10m": [
            [round(p.x, 6), round(p.y, 6), round(p.yaw_rad, 9)] for p in poses
        ],
        "identity": identity,
    }
    (HERE / "cap18wp1_best_candidate.json").write_text(
        json.dumps(artifact, indent=1), encoding="utf-8"
    )

    report = {
        "experiment": "CAP-SIM-LOOP-18-WP1-D-independent-validation",
        "harness_provenance": HARNESS_PROVENANCE,
        "candidate": CANDIDATE_ID,
        "geometry": geometry,
        "control": control,
        "environment": environment,
        "cross_check": cross_check,
        "identity": identity,
    }
    (HERE / "wp1d_independent_validation.json").write_text(
        json.dumps(report, indent=1), encoding="utf-8"
    )

    print("== WP1-D independent validation ==")
    print("end residuals:", end_residual, end_heading_residual)
    print("joint gaps:", geometry["joint_position_gaps_m"])
    print("max steer:", control["max_required_steer_deg"])
    print("cells clear/known/unknown:", clear, known, unknown)
    print("outside coverage:", outside_coverage)
    print("min boundary:", worst_boundary)
    print("cross-check agreement:", cross_check["agreement"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
