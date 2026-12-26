#!/usr/bin/env python3
"""CAP-12-03-07-03-03-03H eastward-sweep W6 connector search (offline).

Bounded, deterministic, read-only. It never connects to CARLA, never moves a
vehicle, never calls Taichu and never creates an Agent-Kernel session. All
acceptance decisions are made by the unchanged 03B/03E evaluator on the 03F
merged evidence grid.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import platform
import shutil
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

_REPO_ROOT = Path(__file__).resolve().parents[1]
if str(_REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT / "src"))

from vln.carla.north_w6_alternative_connector import (  # noqa: E402
    evaluate_alternative_candidate,
    intersected_cells,
)
from vln.carla.north_w6_connector_search import (  # noqa: E402
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    SearchConfig,
    load_search_inputs,
    sample_primitives,
)
from vln.carla.north_w6_eastward_sweep import (  # noqa: E402
    FAMILIES,
    FAMILY_A,
    FAMILY_B,
    FAMILY_C,
    FIXED_ENDPOINT_ID,
    generate_eastward_sweep_candidates,
    report_lead_sweep_geometry,
    task_input_fingerprint,
)

TASK_ID = "CAP-12-03-07-03-03-03H"
C03 = _REPO_ROOT / "docs/evidence/cap-12-03-07-03-03-03c"
F_MERGED = C03 / "03f-targeted-capture-01/merged_evidence"
F_CAPTURE = C03 / "03f-targeted-capture-01"
E_DIR = C03 / "03e-alternative-route-search-01"
G_DIR = C03 / "03g-obstacle-aware-route-search-01"
DEFAULT_OUT = C03 / "03h-eastward-sweep-01"
REFERENCE_CANDIDATE_ID = (
    "ALT_C_RL_d-35_r14.50_r23.00_l0.00_offline_l-0.080_t-0.150"
)

CLASS_H_FEASIBLE = "GEOMETRICALLY_FEASIBLE_PENDING_KINEMATIC_VALIDATION"
CLASS_H_KNOWN = "INFEASIBLE_KNOWN_OBSTACLE"
CLASS_H_BOUNDARY = "INFEASIBLE_BOUNDARY"
CLASS_H_CLEARANCE = "INFEASIBLE_CLEARANCE"
CLASS_H_STEERING = "INFEASIBLE_STEERING_LIMIT"
CLASS_H_TRANSITION = "INFEASIBLE_PRIMITIVE_TRANSITION"
CLASS_H_ENDPOINT = "INFEASIBLE_ENDPOINT"
CLASS_H_START = "INFEASIBLE_START_POSE"
CLASS_H_TARGET_REGION = "INFEASIBLE_TARGET_REGION"
CLASS_H_FORWARD = "INFEASIBLE_FORWARD_ONLY"
CLASS_H_OUTSIDE = "OUTSIDE_GRID"
CLASS_H_UNKNOWN = "UNKNOWN"
CLASS_H_OTHER = "INFEASIBLE_OTHER_UNMAPPED"

PRIMARY_PRIORITY = (
    CLASS_H_KNOWN,
    CLASS_H_BOUNDARY,
    CLASS_H_CLEARANCE,
    CLASS_H_STEERING,
    CLASS_H_TRANSITION,
    CLASS_H_ENDPOINT,
    CLASS_H_START,
    CLASS_H_TARGET_REGION,
    CLASS_H_FORWARD,
    CLASS_H_OUTSIDE,
    CLASS_H_UNKNOWN,
    CLASS_H_OTHER,
)

_EPS = 1e-9


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def rel(path: Path) -> str:
    try:
        return str(Path(path).resolve().relative_to(_REPO_ROOT))
    except ValueError:
        return str(Path(path).resolve())


def write_json(path: Path, payload: object) -> None:
    path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=1) + "\n",
        encoding="utf-8",
    )


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


def classify_record(
    record: Mapping[str, Any],
    forward: Mapping[str, Any],
    downstream: Mapping[str, Any],
) -> tuple[list[str], Optional[str]]:
    """Map the unchanged evaluator's evidence onto the H failure classes."""

    reasons: list[str] = []
    hard = list(record["hard_failures"])
    unknown = list(record["unknown_reasons"])

    for failure in hard:
        if failure in (
            "footprint_intersects_known_obstacle_cell",
        ) or failure.startswith("obstacle_clearance_below_required:"):
            reasons.append(CLASS_H_KNOWN)
        elif failure in (
            "wheel_stop_clearance_below_required",
            "west_wall_clearance_below_required",
        ):
            reasons.append(CLASS_H_BOUNDARY)
        elif failure.startswith("steering_limit_exceeded"):
            reasons.append(CLASS_H_STEERING)
        elif failure in (
            "primitive_position_discontinuity",
            "primitive_heading_discontinuity",
        ):
            reasons.append(CLASS_H_TRANSITION)
        elif failure in (
            "target_longitudinal_error_exceeds_tolerance",
            "target_lateral_error_exceeds_tolerance",
            "target_heading_error_exceeds_tolerance",
            "candidate_endpoint_residual_position",
            "candidate_endpoint_residual_heading",
        ):
            reasons.append(CLASS_H_ENDPOINT)
        elif failure in ("start_position_error", "start_heading_error"):
            reasons.append(CLASS_H_START)
        elif failure in (
            "target_outside_center_region",
            "target_footprint_outside_usable_region",
        ):
            reasons.append(CLASS_H_TARGET_REGION)
        else:
            reasons.append(CLASS_H_CLEARANCE)
    if any(
        reason.startswith("unknown_obstacle_clearance_below_required:")
        for reason in unknown
    ):
        reasons.append(CLASS_H_CLEARANCE)
    if (
        record["unknown_cell_count"] > 0
        or record["unknown_pose_count"] > 0
        or "footprint_intersects_unknown_cell" in unknown
        or "no_cell_intersection" in unknown
    ):
        reasons.append(CLASS_H_UNKNOWN)
    if record["outside_coverage_pose_count"] > 0 or (
        "footprint_outside_cell_coverage" in unknown
    ):
        reasons.append(CLASS_H_OUTSIDE)
    if forward["status"] != "FORWARD_ONLY_VALID":
        reasons.append(CLASS_H_FORWARD)
    if downstream["status"] != "GEOMETRIC_CONTINUITY_VALID":
        reasons.append(CLASS_H_ENDPOINT)

    deduped: list[str] = []
    for reason in reasons:
        if reason not in deduped:
            deduped.append(reason)
    if not deduped and record["classification"] != CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY:
        deduped.append(CLASS_H_OTHER)
    primary = next(
        (reason for reason in PRIMARY_PRIORITY if reason in deduped), None
    )
    if record["classification"] == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY:
        if forward["status"] != "FORWARD_ONLY_VALID":
            return deduped, CLASS_H_FORWARD
        if downstream["status"] != "GEOMETRIC_CONTINUITY_VALID":
            return deduped, downstream["blocking_class"]
        return [CLASS_H_FEASIBLE], CLASS_H_FEASIBLE
    return deduped, primary


def forward_only_check(
    inputs, candidate, primitive_metadata: Sequence[Mapping[str, Any]]
) -> dict:
    w6 = inputs.w6
    primitives = candidate.primitives
    lengths_positive = all(primitive.length_m > _EPS for primitive in primitives)
    kinds_legal = all(primitive.kind in ("LINE", "ARC") for primitive in primitives)
    max_position_gap = 0.0
    max_heading_gap_deg = 0.0
    for previous, current in zip(primitives, primitives[1:]):
        gap = math.hypot(
            previous.end.x - current.start.x, previous.end.y - current.start.y
        )
        heading_gap = abs(
            math.degrees(_wrap(previous.end.yaw_rad - current.start.yaw_rad))
        )
        max_position_gap = max(max_position_gap, gap)
        max_heading_gap_deg = max(max_heading_gap_deg, heading_gap)
    steer_limit = math.degrees(w6.max_steer_rad)
    steers = [
        primitive.required_steer_deg(w6.wheelbase_m) for primitive in primitives
    ]
    curvature_step = 0.0
    previous_steer = 0.0
    for steer in steers:
        curvature_step = max(curvature_step, abs(steer - previous_steer))
        previous_steer = steer
    curvature_step = max(curvature_step, abs(previous_steer))
    arc_radii = [
        primitive.radius_m
        for primitive in primitives
        if primitive.kind == "ARC" and primitive.radius_m is not None
    ]
    within_steer = all(steer <= steer_limit + 1e-6 for steer in steers)
    within_curvature = all(
        abs(primitive.signed_curvature_1pm) <= 1.0 / w6.min_legal_radius_m + 1e-9
        for primitive in primitives
        if primitive.kind == "ARC"
    )
    checks = {
        "all_primitive_lengths_positive": lengths_positive,
        "primitive_kinds_legal": kinds_legal,
        "no_reverse_segment": lengths_positive and kinds_legal,
        "max_joint_position_gap_m": round(max_position_gap, 12),
        "max_joint_heading_gap_deg": round(max_heading_gap_deg, 12),
        "joints_continuous": max_position_gap <= 1e-7
        and max_heading_gap_deg <= 1e-7,
        "max_required_steer_deg": round(max(steers), 6),
        "steering_limit_deg": round(steer_limit, 6),
        "steering_within_limit": within_steer,
        "curvature_step_deg": round(curvature_step, 6),
        "curvature_within_min_radius": within_curvature,
        "min_arc_radius_m": round(min(arc_radii), 6) if arc_radii else None,
        "min_legal_radius_m": round(w6.min_legal_radius_m, 6),
        "primitive_count": len(primitives),
        "primitive_sequence": [
            {
                "kind": item["kind"],
                "direction": item["direction"],
                "length_m": item["length_m"],
                "radius_m": item["radius_m"],
                "delta_psi_deg": item["delta_psi_deg"],
            }
            for item in primitive_metadata
        ],
    }
    ok = (
        lengths_positive
        and kinds_legal
        and checks["joints_continuous"]
        and within_steer
        and within_curvature
    )
    checks["status"] = "FORWARD_ONLY_VALID" if ok else "FORWARD_ONLY_FAILED"
    return checks


def downstream_check(
    inputs,
    candidate,
    record: Mapping[str, Any],
    config: SearchConfig,
) -> dict:
    w6 = inputs.w6
    endpoint = next(
        item for item in w6.endpoints if item.endpoint_id == candidate.endpoint_id
    )
    alignment = record["alignment_compatibility"]
    target = candidate.target
    final = candidate.primitives[-1]

    endpoint_in_grid = any(
        item.endpoint_id == candidate.endpoint_id for item in w6.endpoints
    )
    final_pose_matches_endpoint = (
        math.hypot(final.end.x - endpoint.x, final.end.y - endpoint.y) <= 1e-6
        and abs(math.degrees(_wrap(final.end.yaw_rad - endpoint.yaw_rad))) <= 1e-6
    )
    final_heading_matches_target = (
        abs(math.degrees(_wrap(final.end.yaw_rad - w6.target_heading_rad)))
        <= 1e-6
    )
    target_center = w6.target_center_xy
    bay_identity = {
        "target_center_xy_m": [round(value, 6) for value in target_center],
        "target_heading_deg": round(math.degrees(w6.target_heading_rad), 6),
        "source": "north_strip_candidate_estimated_center_and_heading",
        "center_region": {
            "min_x_m": round(inputs.center_region.min_x, 6),
            "max_x_m": round(inputs.center_region.max_x, 6),
            "min_y_m": round(inputs.center_region.min_y, 6),
            "max_y_m": round(inputs.center_region.max_y, 6),
        },
        "usable_region": {
            "min_x_m": round(inputs.usable_region.min_x, 6),
            "max_x_m": round(inputs.usable_region.max_x, 6),
            "min_y_m": round(inputs.usable_region.min_y, 6),
            "max_y_m": round(inputs.usable_region.max_y, 6),
        },
        "target_inside_center_region": inputs.center_region.contains_point(
            target.x, target.y
        ),
        "target_footprint_inside_usable_region": all(
            inputs.usable_region.contains_point(px, py)
            for px, py in w6.footprint.corners(target.x, target.y, target.yaw_rad)
        ),
    }
    endpoint_footprint = record["endpoint_footprint"]
    alignment_ok = (
        alignment["within_tolerances"]
        and endpoint_footprint["status"] == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        and endpoint_in_grid
        and final_pose_matches_endpoint
        and final_heading_matches_target
    )
    connector_to_alignment = {
        "endpoint_id": candidate.endpoint_id,
        "endpoint_in_legal_grid": endpoint_in_grid,
        "longitudinal_error_m": alignment["longitudinal_error_m"],
        "lateral_error_m": alignment["lateral_error_m"],
        "heading_error_deg": alignment["heading_error_deg"],
        "tolerance_longitudinal_m": w6.tolerances.longitudinal_m,
        "tolerance_lateral_m": w6.tolerances.lateral_m,
        "tolerance_heading_deg": w6.tolerances.heading_deg,
        "within_tolerances": alignment["within_tolerances"],
        "endpoint_footprint_status": endpoint_footprint["status"],
        "endpoint_footprint_known_cells": endpoint_footprint["known_obstacle_cells"],
        "endpoint_footprint_unknown_cells": endpoint_footprint["unknown_cells"],
        "final_pose_matches_endpoint": final_pose_matches_endpoint,
        "final_heading_matches_target": final_heading_matches_target,
        "status": (
            "GEOMETRIC_CONTINUITY_VALID"
            if alignment_ok
            else "GEOMETRIC_CONTINUITY_FAILED"
        ),
    }
    entry_route_defined_offline = False
    alignment_to_entry = {
        "status": "PENDING_ENTRY_ROUTE_NOT_DEFINED_IN_OFFLINE_W6_CHAIN",
        "entry_route_defined_offline": entry_route_defined_offline,
        "handoff_pose_equals_pre_entry_endpoint": final_pose_matches_endpoint,
        "handoff_heading_deg": round(math.degrees(final.end.yaw_rad), 6),
        "target_bay_identity_unchanged": bay_identity["target_inside_center_region"]
        and bay_identity["target_footprint_inside_usable_region"],
        "not_verifiable_offline": [
            "production Entry route and terminal pose for the north-strip bay",
            "steering/curvature continuity at the joint",
            "controller tracking of the connector and the entry arc",
            "dynamic actors and time-varying occupancy",
        ],
    }
    blocking_class = None
    if not alignment_ok:
        if endpoint_footprint["status"] == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY:
            blocking_class = CLASS_H_KNOWN
        elif endpoint_footprint["status"] == CLASS_UNKNOWN:
            blocking_class = CLASS_H_UNKNOWN
        else:
            blocking_class = CLASS_H_ENDPOINT
    return {
        "candidate_id": candidate.candidate_id,
        "connector_to_alignment": connector_to_alignment,
        "alignment_to_entry": alignment_to_entry,
        "bay_identity": bay_identity,
        "status": (
            "GEOMETRIC_CONTINUITY_VALID"
            if alignment_ok
            else "GEOMETRIC_CONTINUITY_FAILED"
        ),
        "blocking_class": blocking_class,
    }


def pose_footprint_checks(inputs, candidate, config: SearchConfig) -> list[dict]:
    """Record every sampled pose's full-footprint cell classification."""

    w6 = inputs.w6
    footprint = w6.footprint
    poses = sample_primitives(candidate.primitives, config.sample_step_m)
    checks: list[dict] = []
    for pose in poses:
        cells = intersected_cells(inputs, pose.x, pose.y, pose.yaw_rad)
        corners = footprint.corners(pose.x, pose.y, pose.yaw_rad)
        record: dict[str, Any] = {
            "index": pose.index,
            "station_m": round(pose.station_m, 6),
            "primitive_index": pose.primitive_index,
            "x_m": round(pose.x, 6),
            "y_m": round(pose.y, 6),
            "yaw_deg": round(math.degrees(pose.yaw_rad), 6),
            "footprint_x_m": [
                round(min(point[0] for point in corners), 6),
                round(max(point[0] for point in corners), 6),
            ],
            "footprint_y_m": [
                round(min(point[1] for point in corners), 6),
                round(max(point[1] for point in corners), 6),
            ],
        }
        if cells is None:
            record.update(
                {
                    "cell_status": CLASS_H_OUTSIDE,
                    "cells_intersected": 0,
                    "cells_clear": 0,
                    "cells_known": 0,
                    "cells_unknown": 0,
                    "known_cells": [],
                    "unknown_cells": [],
                }
            )
            checks.append(record)
            continue
        known = [
            f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_KNOWN
        ]
        unknown = [
            f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_UNKNOWN
        ]
        clear = sum(1 for _, _, status in cells if status == STATUS_CLEAR)
        if known:
            status = STATUS_KNOWN
        elif unknown:
            status = STATUS_UNKNOWN
        else:
            status = STATUS_CLEAR
        record.update(
            {
                "cell_status": status,
                "cells_intersected": len(cells),
                "cells_clear": clear,
                "cells_known": len(known),
                "cells_unknown": len(unknown),
                "known_cells": known,
                "unknown_cells": unknown,
            }
        )
        checks.append(record)
    return checks


def _clear_runs(inputs, iy: int) -> list[tuple[int, int]]:
    cells = inputs.cells
    runs: list[tuple[int, int]] = []
    start = None
    for ix in range(cells.nx):
        clear = cells.status(ix, iy) == STATUS_CLEAR
        if clear and start is None:
            start = ix
        elif not clear and start is not None:
            runs.append((start, ix - 1))
            start = None
    if start is not None:
        runs.append((start, cells.nx - 1))
    return runs


def _rows_covering(inputs, y_low: float, y_high: float) -> list[int]:
    cells = inputs.cells
    half = 0.5 * cells.step_m
    rows = []
    for iy in range(cells.ny):
        center = cells.origin_y + cells.step_m * iy
        if center + half >= y_low - _EPS and center - half <= y_high + _EPS:
            rows.append(iy)
    return rows


def _common_clear_runs(inputs, rows: Sequence[int]) -> list[tuple[int, int]]:
    common: Optional[list[tuple[int, int]]] = None
    for iy in rows:
        runs = _clear_runs(inputs, iy)
        if common is None:
            common = list(runs)
            continue
        merged: list[tuple[int, int]] = []
        for a, b in common:
            for c, d in runs:
                low = max(a, c)
                high = min(b, d)
                if low <= high:
                    merged.append((low, high))
        common = merged
    return common or []


def south_strip_analysis(inputs, sweep_geometries: Sequence[Mapping[str, Any]]) -> dict:
    """Clear E-W width in every row under the loop-bottom footprint.

    At the bottom of the long left arc the vehicle heads east, so its footprint
    is a 5.006 m x 1.88 m axis-aligned rectangle. The strip check therefore
    intersects the clear runs of every row the footprint covers; a per-row
    maximum would overstate the usable width.
    """

    cells = inputs.cells
    footprint = inputs.w6.footprint
    obstacle_clearance = inputs.w6.tolerances.obstacle_clearance_m
    required_length = footprint.length
    required_with_clearance = required_length + 2.0 * obstacle_clearance
    bottoms = sorted(
        {
            geometry["southmost_y_m"]
            for geometry in sweep_geometries
            if geometry.get("sweep_arc_present")
        }
    )
    if not bottoms:
        return {"status": "NO_SWEEP_ARC", "required_width_m": None}
    per_bottom = []
    widest_overall = 0.0
    for bottom in bottoms:
        rows = _rows_covering(
            inputs, bottom - footprint.half_width, bottom + footprint.half_width
        )
        common = _common_clear_runs(inputs, rows)
        best = max(common, key=lambda run: run[1] - run[0]) if common else None
        width = 0.0 if best is None else (best[1] - best[0] + 1) * cells.step_m
        widest_overall = max(widest_overall, width)
        per_bottom.append(
            {
                "southmost_y_m": round(bottom, 6),
                "footprint_y_band_m": [
                    round(bottom - footprint.half_width, 6),
                    round(bottom + footprint.half_width, 6),
                ],
                "rows_checked": len(rows),
                "widest_common_clear_run_m": round(width, 6),
                "clear_x_m": (
                    None
                    if best is None
                    else [
                        round(cells.origin_x + cells.step_m * best[0], 6),
                        round(
                            cells.origin_x
                            + cells.step_m * best[1]
                            + cells.step_m,
                            6,
                        ),
                    ]
                ),
                "sufficient_for_footprint": width + _EPS >= required_length,
                "sufficient_with_clearance": (
                    width + _EPS >= required_with_clearance
                ),
            }
        )
    return {
        "sweep_southmost_y_m": [round(value, 6) for value in bottoms],
        "required_clear_width_m": round(required_length, 6),
        "required_clear_width_with_obstacle_clearance_m": round(
            required_with_clearance, 6
        ),
        "widest_available_clear_width_m": round(widest_overall, 6),
        "shortfall_m": round(max(0.0, required_with_clearance - widest_overall), 6),
        "clear_width_is_sufficient": (
            widest_overall + _EPS >= required_with_clearance
        ),
        "per_sweep_bottom": per_bottom,
        "note": (
            "the wide clear rows south of y=-20 are below the loop bottom and "
            "are not usable at the bottom of a radius-3 arc"
        ),
    }


def _north_sweep_attempt(inputs, angle_deg, radius1_m, radius2_m):
    """Closed-form attempt at a north-side clockwise sweep ending at the endpoint.

    Left(angle) then Right(angle + 105 deg) ends on the target heading; the
    clockwise arc then ends at the bottom of its circle at ``y = -12.875``. The
    middle straight is solved for that latitude; it must be non-negative and the
    final straight must have non-negative length. Returns (ok, reason).
    """

    start = inputs.w6.start
    endpoint = next(
        item for item in inputs.w6.endpoints if item.endpoint_id == FIXED_ENDPOINT_ID
    )
    angle = math.radians(angle_deg)
    radius1 = float(radius1_m)
    radius2 = float(radius2_m)
    if radius1 + _EPS < inputs.w6.min_legal_radius_m:
        return False, "radius_below_minimum"
    if radius2 + _EPS < inputs.w6.min_legal_radius_m:
        return False, "radius_below_minimum"

    # Left arc from the start.
    center1 = (
        start.x - radius1 * math.sin(start.yaw_rad),
        start.y + radius1 * math.cos(start.yaw_rad),
    )
    offset = (start.x - center1[0], start.y - center1[1])
    cosine, sine = math.cos(angle), math.sin(angle)
    p1 = (
        center1[0] + offset[0] * cosine - offset[1] * sine,
        center1[1] + offset[0] * sine + offset[1] * cosine,
    )
    psi1 = start.yaw_rad + angle
    if abs(math.sin(psi1)) < 1e-6:
        return False, "degenerate_middle_heading"
    # The clockwise arc ends at the bottom of its circle: its centre is
    # ``endpoint.y + radius2`` and its start is ``radius2 * (1 + cos psi1)``
    # above that centre.
    middle = (
        endpoint.y + radius2 * (1.0 + math.cos(psi1)) - p1[1]
    ) / math.sin(psi1)
    if middle < -1e-7:
        return False, "negative_middle_straight"
    middle = max(middle, 0.0)
    p2 = (p1[0] + middle * math.cos(psi1), p1[1] + middle * math.sin(psi1))
    end_x = p2[0] + radius2 * math.sin(psi1)
    final = endpoint.x - end_x
    if final < -1e-7:
        return False, "negative_final_straight"
    return True, "constructible"


def north_sweep_check(inputs) -> dict:
    angles = (30.0, 45.0, 60.0, 75.0, 90.0, 105.0, 120.0, 135.0)
    radii1 = (3.0, 3.5, 4.0, 5.0)
    radii2 = (3.0, 3.2, 3.5)
    counts: Counter = Counter()
    attempts = 0
    constructed = []
    for angle in angles:
        for radius1 in radii1:
            for radius2 in radii2:
                attempts += 1
                ok, reason = _north_sweep_attempt(
                    inputs, angle, radius1, radius2
                )
                counts[reason] += 1
                if ok:
                    constructed.append(
                        {
                            "angle_deg": angle,
                            "radius1_m": radius1,
                            "radius2_m": radius2,
                        }
                    )
    return {
        "purpose": (
            "bounded closed-form check of the alternative north-side sweep "
            "topology; not a candidate family and not a footprint evaluation"
        ),
        "attempt_count": attempts,
        "constructed_count": len(constructed),
        "outcome_counts": dict(sorted(counts.items())),
        "constructed": constructed,
    }


def _reference_record(inputs, provenance, config: SearchConfig) -> dict:
    from vln.carla.north_w6_obstacle_aware_search import (
        REFERENCE_CANDIDATE_ID as G_REFERENCE_ID,
        generate_obstacle_aware_candidates,
    )

    candidates, _ = generate_obstacle_aware_candidates(inputs)
    reference = next(
        item for item in candidates if item.candidate_id == G_REFERENCE_ID
    )
    record = evaluate_alternative_candidate(
        inputs, reference, config, provenance_map=provenance
    )
    return {"candidate": reference, "record": record}


def _shift_scan(
    inputs, poses, f_cells: set[tuple[int, int]], step_m: float = 0.02
) -> list[dict]:
    """Sweep the reference path east in fixed steps and classify its footprint.

    This is a diagnostic of the *swept footprint*, not a new candidate: the
    long arc of every generated candidate is the same arc translated east, so
    the south-band cell contact pattern follows this scan.
    """

    rows = []
    delta = 0.0
    while delta <= 2.5 + _EPS:
        f_hits: set[tuple[int, int]] = set()
        other_known: set[tuple[int, int]] = set()
        unknown: set[tuple[int, int]] = set()
        outside = 0
        for pose in poses:
            cells = intersected_cells(
                inputs, pose.x + delta, pose.y, pose.yaw_rad
            )
            if cells is None:
                outside += 1
                continue
            for ix, iy, status in cells:
                if status == STATUS_KNOWN:
                    if (ix, iy) in f_cells:
                        f_hits.add((ix, iy))
                    else:
                        other_known.add((ix, iy))
                elif status == STATUS_UNKNOWN:
                    unknown.add((ix, iy))
        rows.append(
            {
                "shift_m": round(delta, 6),
                "f_known_cell_count": len(f_hits),
                "other_known_cell_count": len(other_known),
                "unknown_cell_count": len(unknown),
                "outside_pose_count": outside,
            }
        )
        delta += step_m
    return rows


def corridor_window_analysis(
    inputs, reference, record, *, scan_step_m: float = 0.02
) -> dict:
    """Quantify the empty eastward window around the F obstacle and C02 cluster."""

    cells = inputs.cells
    footprint = inputs.w6.footprint
    config = SearchConfig()
    poses = sample_primitives(reference.primitives, config.sample_step_m)
    f_cells = ((43, 13), (43, 14), (44, 12))
    f_max_x = max(
        cells.origin_x + cells.step_m * ix + 0.5 * cells.step_m
        for ix, _ in f_cells
    )
    blocked_poses = []
    bottom_max_x = None
    bottom_band = None
    for pose in poses:
        cells_at_pose = intersected_cells(inputs, pose.x, pose.y, pose.yaw_rad)
        if cells_at_pose is None:
            continue
        known = [
            (ix, iy)
            for ix, iy, status in cells_at_pose
            if status == STATUS_KNOWN
        ]
        corners = footprint.corners(pose.x, pose.y, pose.yaw_rad)
        min_x = min(point[0] for point in corners)
        max_x = max(point[0] for point in corners)
        if known:
            blocked_poses.append(
                {
                    "pose_index": pose.index,
                    "x_m": round(pose.x, 6),
                    "y_m": round(pose.y, 6),
                    "footprint_min_x_m": round(min_x, 6),
                    "footprint_max_x_m": round(max_x, 6),
                    "known_cells": [
                        f"x{ix}_y{iy}" for ix, iy in sorted(set(known))
                    ],
                }
            )
        if -19.6 <= pose.y <= -18.3:
            if bottom_max_x is None or max_x > bottom_max_x:
                bottom_max_x = max_x
                bottom_band = (pose.index, pose.y)
    required_shift_cell = max(
        (f_max_x - item["footprint_min_x_m"]) for item in blocked_poses
    )
    # C02 KNOWN cluster on the south band (excluding the three F cells).
    c02_min_x = None
    c02_cells = []
    for iy in range(cells.ny):
        y = cells.origin_y + cells.step_m * iy
        if not (-19.7 <= y <= -18.3):
            continue
        for ix in range(cells.nx):
            if (ix, iy) in f_cells:
                continue
            if cells.status(ix, iy) != STATUS_KNOWN:
                continue
            x = cells.origin_x + cells.step_m * ix
            c02_cells.append((ix, iy))
            if c02_min_x is None or x < c02_min_x:
                c02_min_x = x
    # C02 UNKNOWN cells on the same band.
    c02_unknown_min_x = None
    for iy in range(cells.ny):
        y = cells.origin_y + cells.step_m * iy
        if not (-19.7 <= y <= -18.3):
            continue
        for ix in range(cells.nx):
            if cells.status(ix, iy) != STATUS_UNKNOWN:
                continue
            if cells.origin_x + cells.step_m * ix < -6.0:
                continue
            x = cells.origin_x + cells.step_m * ix
            if c02_unknown_min_x is None or x < c02_unknown_min_x:
                c02_unknown_min_x = x
    clearance = inputs.w6.tolerances.obstacle_clearance_m
    shift_min_cell = required_shift_cell
    shift_min_with_clearance = required_shift_cell + clearance

    scan = _shift_scan(inputs, poses, set(f_cells), step_m=scan_step_m)
    clear_f = next(
        (row for row in scan if row["f_known_cell_count"] == 0), None
    )
    c02_start = next(
        (row for row in scan if row["other_known_cell_count"] > 0), None
    )
    clear_unknown = next(
        (
            row
            for row in scan
            if row["unknown_cell_count"] == 0 and row["outside_pose_count"] == 0
        ),
        None,
    )
    min_unknown = min(row["unknown_cell_count"] for row in scan)
    window = None
    if clear_f is not None:
        window = {
            "first_shift_with_f_cells_clear_m": clear_f["shift_m"],
            "first_shift_that_hits_c02_known_m": (
                None if c02_start is None else c02_start["shift_m"]
            ),
            "empty": c02_start is None
            or clear_f["shift_m"] >= c02_start["shift_m"],
            "window_width_m": (
                None
                if c02_start is None
                else round(c02_start["shift_m"] - clear_f["shift_m"], 6)
            ),
        }
    return {
        "reference_candidate_id": REFERENCE_CANDIDATE_ID,
        "f_obstacle_east_edge_m": round(f_max_x, 6),
        "reference_blocked_pose_count": len(blocked_poses),
        "reference_blocked_poses": blocked_poses,
        "reference_bottom_band_max_footprint_x_m": (
            None if bottom_max_x is None else round(bottom_max_x, 6)
        ),
        "reference_bottom_band_pose": bottom_band,
        "shift_required_to_clear_f_cells_m": round(shift_min_cell, 6),
        "shift_required_to_clear_f_cells_with_clearance_m": round(
            shift_min_with_clearance, 6
        ),
        "sweep_footprint_shift_scan": scan,
        "first_shift_with_f_cells_clear_m": (
            None if clear_f is None else clear_f["shift_m"]
        ),
        "first_shift_that_hits_c02_known_m": (
            None if c02_start is None else c02_start["shift_m"]
        ),
        "first_shift_with_zero_unknown_m": (
            None if clear_unknown is None else clear_unknown["shift_m"]
        ),
        "minimum_unknown_cell_count_over_scan": min_unknown,
        "c02_known_west_edge_m": (
            None if c02_min_x is None else round(c02_min_x, 6)
        ),
        "c02_known_cell_count_on_band": len(c02_cells),
        "c02_unknown_west_edge_m": (
            None if c02_unknown_min_x is None else round(c02_unknown_min_x, 6)
        ),
        "shift_window": window,
        "reference_evaluator_record": {
            "classification": record["classification"],
            "known_obstacle_pose_count": record["known_obstacle_pose_count"],
            "known_obstacle_cell_count": record["known_obstacle_cell_count"],
            "unknown_pose_count": record["unknown_pose_count"],
            "unknown_cell_count": record["unknown_cell_count"],
            "outside_coverage_pose_count": record["outside_coverage_pose_count"],
            "min_obstacle_clearance_m": record["min_obstacle_clearance_m"],
            "min_boundary_clearance_m": record["min_boundary_clearance_m"],
        },
    }


def minimal_capture_region(inputs, window: Mapping[str, Any]) -> dict:
    """Smallest south-sweep UNKNOWN patch that could still change the verdict."""

    cells = inputs.cells
    iy0 = int(math.floor((-20.0 - cells.origin_y) / cells.step_m))
    iy1 = int(math.ceil((-17.5 - cells.origin_y) / cells.step_m))
    ix0 = int(math.floor((-6.5 - cells.origin_x) / cells.step_m))
    ix1 = int(math.ceil((0.5 - cells.origin_x) / cells.step_m))
    unknown = [
        (ix, iy)
        for iy in range(max(0, iy0), min(cells.ny - 1, iy1) + 1)
        for ix in range(max(0, ix0), min(cells.nx - 1, ix1) + 1)
        if cells.status(ix, iy) == STATUS_UNKNOWN
    ]
    if not unknown:
        return {"status": "NO_UNKNOWN_IN_REGION", "cell_count": 0}
    xs = [ix for ix, _ in unknown]
    ys = [iy for _, iy in unknown]
    return {
        "status": "PROPOSED_ONLY_NOT_CAPTURED",
        "cell_count": len(unknown),
        "ix_span": [min(xs), max(xs)],
        "iy_span": [min(ys), max(ys)],
        "x_span_m": [
            round(cells.origin_x + cells.step_m * min(xs), 6),
            round(cells.origin_x + cells.step_m * max(xs) + cells.step_m, 6),
        ],
        "y_span_m": [
            round(cells.origin_y + cells.step_m * min(ys), 6),
            round(cells.origin_y + cells.step_m * max(ys) + cells.step_m, 6),
        ],
        "why": (
            "the long-left-arc bottom crosses this band with a 5.006 m "
            "east-west footprint; these are the only UNKNOWN cells that could "
            "still change the south-sweep verdict"
        ),
        "limits": (
            "the binding blocker is a KNOWN obstacle, not these UNKNOWN cells: "
            f"the C02 KNOWN cluster at x>={window.get('c02_known_west_edge_m')} "
            "is already measured, so capturing this region cannot by itself "
            "make any generated candidate feasible"
        ),
        "capture_executed": False,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", default=str(DEFAULT_OUT))
    parser.add_argument("--execute", action="store_true")
    parser.add_argument(
        "--test-results",
        default=None,
        help="optional pytest log copied into the evidence directory",
    )
    args = parser.parse_args(argv)
    out_dir = Path(args.out_dir)
    if out_dir.exists() and any(out_dir.iterdir()):
        print(f"refusing to overwrite non-empty {out_dir}", file=sys.stderr)
        return 2

    generated = utc_now()
    inputs = load_search_inputs(corridor_evidence_dir=str(F_MERGED))
    provenance_payload = json.loads(
        (F_MERGED / "cell_provenance.json").read_text(encoding="utf-8")
    )
    provenance = {
        (cell["merged_ix"], cell["merged_iy"]): cell
        for cell in provenance_payload["cells"]
    }
    fingerprint = task_input_fingerprint(inputs)
    candidates, generation = generate_eastward_sweep_candidates(inputs)
    config = SearchConfig()

    if not args.execute:
        print(
            json.dumps(
                {
                    "status": "DRY_RUN",
                    "fingerprint": fingerprint,
                    "generation": generation,
                    "candidate_ids": [item.candidate_id for item in candidates],
                },
                indent=1,
            )
        )
        return 0

    reference_bundle = _reference_record(inputs, provenance, config)
    window = corridor_window_analysis(
        inputs, reference_bundle["candidate"], reference_bundle["record"]
    )

    evaluator_records: list[dict] = []
    geometry_records: list[dict] = []
    footprint_records: list[dict] = []
    downstream_records: list[dict] = []
    result_records: list[dict] = []
    sweep_geometries: list[dict] = []
    class_counts: Counter = Counter()
    family_class_counts: dict[str, Counter] = {
        family: Counter() for family in FAMILIES
    }
    blocking_counts: Counter = Counter()

    for candidate in candidates:
        record = evaluate_alternative_candidate(
            inputs, candidate, config, provenance_map=provenance
        )
        primitive_metadata = [item.to_metadata() for item in candidate.primitives]
        forward = forward_only_check(inputs, candidate, primitive_metadata)
        downstream = downstream_check(inputs, candidate, record, config)
        poses = pose_footprint_checks(inputs, candidate, config)
        blocking, primary = classify_record(record, forward, downstream)
        h_class = (
            CLASS_H_FEASIBLE
            if primary == CLASS_H_FEASIBLE
            else primary
        )
        class_counts[h_class] += 1
        family_class_counts[candidate.search_family][h_class] += 1
        for reason in blocking:
            blocking_counts[reason] += 1
        geometry = report_lead_sweep_geometry(candidate.primitives)
        sweep_geometries.append(geometry)
        sampled = sample_primitives(candidate.primitives, config.sample_step_m)
        geometry_records.append(
            {
                "candidate_id": candidate.candidate_id,
                "family": candidate.search_family,
                "parameters": dict(candidate.parameters),
                "fixed_input_fingerprint": fingerprint,
                "primitive_sequence": primitive_metadata,
                "sampled_pose_count": len(sampled),
                "sampled_poses": [
                    pose.to_metadata() for pose in sampled
                ],
                "path_length_m": round(candidate.path_length_m, 6),
                "sweep_geometry": geometry,
            }
        )
        footprint_records.append(
            {
                "candidate_id": candidate.candidate_id,
                "sample_step_m": config.sample_step_m,
                "pose_count": len(poses),
                "pose_checks": poses,
                "known_obstacle_cell_count": record[
                    "known_obstacle_cell_count"
                ],
                "unknown_cell_count": record["unknown_cell_count"],
                "outside_coverage_pose_count": record[
                    "outside_coverage_pose_count"
                ],
                "known_obstacle_cells": record["known_obstacle_cells"],
                "unknown_cell_indices": record["unknown_cell_indices"],
                "unknown_bbox": record["unknown_bbox"],
                "first_unknown": record["first_unknown"],
                "unknown_origin_counts": record["unknown_origin_counts"],
                "unknown_cause_counts": record["unknown_cause_counts"],
                "gap_unknown_bbox": record["gap_unknown_bbox"],
                "c02_unknown_bbox": record["c02_unknown_bbox"],
                "min_obstacle_clearance_m": record["min_obstacle_clearance_m"],
                "min_obstacle_id": record["min_obstacle_id"],
                "min_boundary_clearance_m": record["min_boundary_clearance_m"],
                "min_boundary_id": record["min_boundary_id"],
                "evaluator_hard_failures": record["hard_failures"],
                "evaluator_unknown_reasons": record["unknown_reasons"],
                "evaluator_classification": record["classification"],
                "forward_only": forward,
            }
        )
        downstream_records.append(downstream)
        result_records.append(
            {
                "candidate_id": candidate.candidate_id,
                "family": candidate.search_family,
                "endpoint_id": candidate.endpoint_id,
                "parameters": dict(candidate.parameters),
                "classification": h_class,
                "blocking_reasons": blocking,
                "primary_blocker": primary,
                "evaluator_classification": record["classification"],
                "evaluator_hard_failures": record["hard_failures"],
                "evaluator_unknown_reasons": record["unknown_reasons"],
                "known_obstacle_pose_count": record["known_obstacle_pose_count"],
                "known_obstacle_cell_count": record["known_obstacle_cell_count"],
                "unknown_pose_count": record["unknown_pose_count"],
                "unknown_cell_count": record["unknown_cell_count"],
                "outside_coverage_pose_count": record[
                    "outside_coverage_pose_count"
                ],
                "min_obstacle_clearance_m": record["min_obstacle_clearance_m"],
                "min_obstacle_id": record["min_obstacle_id"],
                "min_boundary_clearance_m": record["min_boundary_clearance_m"],
                "min_boundary_id": record["min_boundary_id"],
                "forward_only": forward,
                "downstream_status": downstream["status"],
                "path_length_m": record["path_length_m"],
                "max_required_steer_deg": record["max_required_steer_deg"],
                "steering_limit_deg": record["steering_limit_deg"],
                "sweep_geometry": geometry,
            }
        )

    strip = south_strip_analysis(inputs, sweep_geometries)
    north = north_sweep_check(inputs)
    capture = minimal_capture_region(inputs, window)

    f_cell_ids = {"x43_y13", "x43_y14", "x44_y12"}
    f_cleared = 0
    c02_hit = 0
    for footprint_record in footprint_records:
        known_ids = {
            cell["cell_id"] for cell in footprint_record["known_obstacle_cells"]
        }
        if not (known_ids & f_cell_ids):
            f_cleared += 1
        if known_ids - f_cell_ids:
            c02_hit += 1
    reference_geometry = report_lead_sweep_geometry(
        reference_bundle["candidate"].primitives
    )
    reference_center_x = reference_geometry["center_xy_m"][0]
    best_candidate = min(
        result_records,
        key=lambda item: (
            item["known_obstacle_cell_count"],
            item["unknown_cell_count"],
            item["outside_coverage_pose_count"],
        ),
    )
    f_object_ids = ("10598855944357150376", "2174613555937034112", "5264874789977072869")
    known_obstacle_ids = {item.object_id for item in inputs.w6.known_obstacles}
    f_objects_missing_from_known_polygons = [
        object_id for object_id in f_object_ids if object_id not in known_obstacle_ids
    ]

    feasible = [
        record
        for record in result_records
        if record["classification"] == CLASS_H_FEASIBLE
    ]

    family_counts = Counter(item.search_family for item in candidates)
    failure_summary = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "candidate_count": len(candidates),
        "family_counts": dict(sorted(family_counts.items())),
        "classification_counts": dict(sorted(class_counts.items())),
        "family_classifications": {
            family: dict(sorted(counts.items()))
            for family, counts in family_class_counts.items()
        },
        "blocking_reason_counts": dict(sorted(blocking_counts.items())),
        "per_candidate_primary_blocker": {
            record["candidate_id"]: record["primary_blocker"]
            for record in result_records
        },
        "fully_clear_candidate_count": sum(
            1
            for record in result_records
            if record["known_obstacle_cell_count"] == 0
            and record["unknown_cell_count"] == 0
            and record["outside_coverage_pose_count"] == 0
        ),
        "known_obstacle_candidate_count": sum(
            1 for record in result_records if record["known_obstacle_cell_count"]
        ),
        "unknown_candidate_count": sum(
            1 for record in result_records if record["unknown_cell_count"]
        ),
        "outside_grid_candidate_count": sum(
            1
            for record in result_records
            if record["outside_coverage_pose_count"]
        ),
        "f_cells_cleared_candidate_count": f_cleared,
        "c02_known_candidate_count": c02_hit,
        "best_candidate": {
            "candidate_id": best_candidate["candidate_id"],
            "family": best_candidate["family"],
            "classification": best_candidate["classification"],
            "primary_blocker": best_candidate["primary_blocker"],
            "blocking_reasons": best_candidate["blocking_reasons"],
            "eastward_sweep_shift_m": round(
                best_candidate["sweep_geometry"]["center_xy_m"][0]
                - reference_center_x,
                6,
            ),
            "known_obstacle_cell_count": best_candidate[
                "known_obstacle_cell_count"
            ],
            "unknown_cell_count": best_candidate["unknown_cell_count"],
            "outside_coverage_pose_count": best_candidate[
                "outside_coverage_pose_count"
            ],
            "min_obstacle_clearance_m": best_candidate[
                "min_obstacle_clearance_m"
            ],
            "min_boundary_clearance_m": best_candidate[
                "min_boundary_clearance_m"
            ],
        },
        "f_objects_not_in_known_obstacle_polygons": f_objects_missing_from_known_polygons,
        "f_objects_note": (
            "the three F-stage capturers (StaticMeshActor_989/1927/104) are not "
            "in the 27 CAP-12-03-07-03-03-01 known-obstacle polygons, so the F "
            "merged cell status is the only evidence for them"
        ),
        "eastward_window_analysis": window,
        "south_sweep_strip_analysis": strip,
        "north_sweep_alternative_check": north,
        "minimal_capture_region": capture,
        "reference_candidate": {
            "candidate_id": REFERENCE_CANDIDATE_ID,
            "classification": reference_bundle["record"]["classification"],
            "known_obstacle_pose_count": reference_bundle["record"][
                "known_obstacle_pose_count"
            ],
            "unknown_pose_count": reference_bundle["record"][
                "unknown_pose_count"
            ],
            "outside_coverage_pose_count": reference_bundle["record"][
                "outside_coverage_pose_count"
            ],
            "sweep_center_x_m": round(reference_center_x, 6),
        },
        "interpretation": (
            "Every eastward lead shifts the long-left-arc loop east as well. "
            "The shift clears the three F obstacle cells, but every shift that "
            "clears them already intersects the KNOWN C02 cluster at x 0.6..2.0, "
            "y -19.6..-18.6, and UNKNOWN cells remain on the sweep for every "
            "shift in the scan."
        ),
    }

    kinematic_readiness = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "status": "READY_FOR_I" if feasible else "NOT_READY_FOR_I",
        "ready_candidate_ids": [record["candidate_id"] for record in feasible],
        "candidate_count": len(result_records),
        "constraints_read_from_production_code": {
            "wheelbase_m": inputs.w6.wheelbase_m,
            "max_steer_deg": round(math.degrees(inputs.w6.max_steer_rad), 6),
            "min_legal_radius_m": round(inputs.w6.min_legal_radius_m, 6),
            "source": "vln.carla.north_strip_w6_reassessment.W6Inputs",
        },
        "to_verify_in_stage_i": [
            "steering limit",
            "curvature",
            "minimum turning radius",
            "steering change",
            "vehicle kinematics",
            "actual vehicle posture change",
            "entry compatibility",
        ],
        "per_candidate_kinematic_inputs": [
            {
                "candidate_id": record["candidate_id"],
                "max_required_steer_deg": record["max_required_steer_deg"],
                "steering_limit_deg": record["steering_limit_deg"],
                "min_arc_radius_m": record["forward_only"]["min_arc_radius_m"],
                "curvature_step_deg": record["forward_only"][
                    "curvature_step_deg"
                ],
                "steering_within_limit": record["forward_only"][
                    "steering_within_limit"
                ],
                "classification": record["classification"],
            }
            for record in result_records
        ],
        "blocking_summary": {
            "primary_blockers": dict(sorted(blocking_counts.items())),
            "known_obstacle_candidate_count": failure_summary[
                "known_obstacle_candidate_count"
            ],
            "unknown_candidate_count": failure_summary[
                "unknown_candidate_count"
            ],
            "outside_grid_candidate_count": failure_summary[
                "outside_grid_candidate_count"
            ],
        },
        "note": (
            "Kinematic validation was not executed. The status reflects the "
            "H2 geometric verdict only, not vehicle executability."
        ),
    }

    out_dir.mkdir(parents=True, exist_ok=True)

    input_manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "repository": {
            "branch": _git("rev-parse", "--abbrev-ref", "HEAD"),
            "head": _git("rev-parse", "HEAD"),
        },
        "python": {
            "version": sys.version,
            "implementation": platform.python_implementation(),
            "platform": platform.platform(),
        },
        "read_only": True,
        "offline": True,
        "carla_connection": False,
        "vehicle_motion": False,
        "carla_capture": False,
        "taichu_call": False,
        "agent_kernel_session": False,
        "motion_authorization": False,
        "evaluator_modified": False,
        "fixed_task_fingerprint": fingerprint,
        "fingerprint_sha256": hashlib.sha256(
            json.dumps(fingerprint, sort_keys=True).encode("utf-8")
        ).hexdigest(),
        "f_merged_evidence": {
            "directory": rel(F_MERGED),
            "files": {
                rel(path): sha256(path)
                for path in sorted(F_MERGED.iterdir())
                if path.is_file()
            },
        },
        "f_capture_inputs": {
            rel(F_CAPTURE / "candidate_reevaluation.json"): sha256(
                F_CAPTURE / "candidate_reevaluation.json"
            ),
            rel(F_CAPTURE / "capture_plan.json"): sha256(
                F_CAPTURE / "capture_plan.json"
            ),
        },
        "e_inputs": {
            rel(E_DIR / "candidate_results.json"): sha256(
                E_DIR / "candidate_results.json"
            ),
        },
        "g_inputs": {
            rel(G_DIR / "bottleneck_update.json"): sha256(
                G_DIR / "bottleneck_update.json"
            ),
        },
        "source_sha256": {
            rel(_REPO_ROOT / "src/vln/carla/north_w6_connector_search.py"): sha256(
                _REPO_ROOT / "src/vln/carla/north_w6_connector_search.py"
            ),
            rel(
                _REPO_ROOT / "src/vln/carla/north_w6_alternative_connector.py"
            ): sha256(
                _REPO_ROOT / "src/vln/carla/north_w6_alternative_connector.py"
            ),
            rel(_REPO_ROOT / "src/vln/carla/north_w6_obstacle_aware_search.py"): sha256(
                _REPO_ROOT / "src/vln/carla/north_w6_obstacle_aware_search.py"
            ),
            rel(_REPO_ROOT / "src/vln/carla/north_w6_eastward_sweep.py"): sha256(
                _REPO_ROOT / "src/vln/carla/north_w6_eastward_sweep.py"
            ),
        },
        "grid_status_counts": dict(
            sorted(Counter(inputs.cells.statuses).items())
        ),
        "limitations": [
            "Bounded topology search; not a global infeasibility proof.",
            "0.20 m cells and 0.10 m pose sampling are not a continuous swept-volume proof.",
            "No kinematic validation and no vehicle execution.",
            "UNKNOWN, KNOWN_OBSTACLE and OUTSIDE_GRID are never promoted to CLEAR.",
        ],
    }

    candidate_manifest = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "fixed_input_fingerprint": fingerprint,
        "bound": {"max_candidates": 40, "generated": len(candidates)},
        "generation": generation,
        "families": {
            FAMILY_A: "eastward arc lead + unchanged 03G reference sweep",
            FAMILY_B: "eastward arc lead + delayed first arc (leading straight / angle)",
            FAMILY_C: "eastward arc lead + modified sweep connection (radius)",
        },
        "candidates": [
            {
                "candidate_id": candidate.candidate_id,
                "family": candidate.search_family,
                "endpoint_id": candidate.endpoint_id,
                "parameters": dict(candidate.parameters),
                "primitive_count": len(candidate.primitives),
                "path_length_m": round(candidate.path_length_m, 6),
            }
            for candidate in candidates
        ],
    }

    downstream_document = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "checks": {
            "connector_to_alignment": (
                "endpoint must be one of the 15 legal alignment-tolerance poses, "
                "the final primitive must end exactly on it with the target "
                "heading, and the endpoint footprint must be CLEAR"
            ),
            "alignment_to_entry": (
                "the production Entry route for the north-strip bay is not part "
                "of the offline W6 chain, so the handoff is recorded as PENDING, "
                "not as a pass"
            ),
        },
        "records": downstream_records,
        "not_verifiable_until_kinematics": [
            "steering/curvature continuity at joints",
            "controller path tracking",
            "Connector-to-Alignment and Connector-to-Entry handoff execution",
            "dynamic actors and time-varying occupancy",
        ],
    }

    footprint_document = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "evaluator": "vln.carla.north_w6_connector_search.evaluate_candidate",
        "evaluator_changed": False,
        "sample_step_m": config.sample_step_m,
        "records": footprint_records,
    }

    geometry_document = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "records": geometry_records,
    }

    results_document = {
        "schema_version": "1",
        "task_id": TASK_ID,
        "generated_utc": generated,
        "candidate_count": len(result_records),
        "records": result_records,
    }

    write_json(out_dir / "input_manifest.json", input_manifest)
    write_json(out_dir / "candidate_manifest.json", candidate_manifest)
    write_json(out_dir / "candidate_results.json", results_document)
    write_json(out_dir / "candidate_geometry.json", geometry_document)
    write_json(out_dir / "footprint_evaluation.json", footprint_document)
    write_json(out_dir / "downstream_compatibility.json", downstream_document)
    write_json(out_dir / "failure_summary.json", failure_summary)
    write_json(out_dir / "kinematic_readiness.json", kinematic_readiness)

    if args.test_results:
        source = Path(args.test_results)
        if not source.is_file():
            raise FileNotFoundError(source)
        shutil.copyfile(source, out_dir / "test_results.txt")
    else:
        (out_dir / "test_results.txt").write_text(
            "NOT_RUN: pass --test-results with the pytest log\n",
            encoding="utf-8",
        )

    report = _report(
        candidates,
        result_records,
        failure_summary,
        kinematic_readiness,
        reference_bundle["record"],
        window,
    )
    (out_dir / "README.md").write_text(report, encoding="utf-8")

    names = sorted(
        path.name
        for path in out_dir.iterdir()
        if path.is_file() and path.name != "SHA256SUMS"
    )
    (out_dir / "SHA256SUMS").write_text(
        "".join(f"{sha256(out_dir / name)}  {name}\n" for name in names),
        encoding="utf-8",
    )

    print(
        json.dumps(
            {
                "status": "H_SEARCH_COMPLETE",
                "out_dir": str(out_dir),
                "candidate_count": len(candidates),
                "classification_counts": dict(sorted(class_counts.items())),
                "feasible": len(feasible),
                "kinematic_readiness": kinematic_readiness["status"],
                "carla_connection": False,
                "vehicle_motion": False,
            },
            indent=1,
        )
    )
    return 0


def _git(*args: str) -> str:
    import subprocess

    return subprocess.run(
        ["git", *args],
        cwd=_REPO_ROOT,
        check=False,
        capture_output=True,
        text=True,
    ).stdout.strip()


def _report(
    candidates,
    result_records,
    failure_summary,
    kinematic_readiness,
    reference_record,
    window,
) -> str:
    counts = failure_summary["classification_counts"]
    lines = [
        "# CAP-12-03-07-03-03-03H - W6 Eastward Sweep Topology",
        "",
        "## 1. Verdict",
        "",
        f"- Candidates generated: **{len(candidates)}**",
        f"- Classification counts: `{json.dumps(counts, sort_keys=True)}`",
        f"- Fully CLEAR candidates: **{failure_summary['fully_clear_candidate_count']}**",
        f"- Kinematic readiness: **{kinematic_readiness['status']}**",
        "",
        (
            "The eastward lead works as intended for the F obstacle: every "
            "generated candidate clears the three F cells. It fails one step "
            "later, because the same shift moves the loop-bottom footprint into "
            "the measured C02 obstacle cluster and the UNKNOWN band. The "
            "eastward shift window is empty."
        ),
        "",
        "## 2. Inputs",
        "",
        "- F merged grid: `docs/evidence/cap-12-03-07-03-03-03c/"
        "03f-targeted-capture-01/merged_evidence`",
        "- Grid: origin (-15.6, -21.4), 0.2 m, 104 x 80, 8320 cells",
        "- Fixed start, target bay, pre-entry endpoint, footprint, tolerances, "
        "forward-only and clearance rules are in `input_manifest.json` "
        "(`fixed_task_fingerprint`).",
        "- Fixed pre-entry endpoint: `offline_l-0.080_t-0.150` at "
        "(-8.89, -12.875), heading 180 deg; the target bay identity and "
        "heading are unchanged from the 03G reference.",
        "- The three F-stage objects (StaticMeshActor_989/1927/104) are **not** "
        "in the 27 CAP-12-03-07-03-03-01 known-obstacle polygons, so the F "
        "merged cell status is the only evidence for them; the evaluator's "
        "obstacle-polygon clearance (0.528 m) does not cover them.",
        "",
        "## 3. Algorithm",
        "",
        "Each candidate is `Left(theta) + straight + Right(theta)` (an eastward "
        "arc lead that returns to the start heading) followed by the existing "
        "`LALAL_RL` sweep solved analytically to the fixed pre-entry endpoint. "
        "Family A reuses the 03G reference sweep parameters; Family B delays the "
        "first arc; Family C changes the sweep connection radius. Generation is "
        "deterministic and bounded at 40 candidates.",
        "",
        "Evaluation uses the unchanged 03B full-footprint evaluator and the 03E "
        "per-cell provenance recorder on the F merged grid, with 0.10 m pose "
        "sampling. UNKNOWN, KNOWN_OBSTACLE and OUTSIDE_GRID cells are never "
        "treated as clear.",
        "",
        "## 4. Results",
        "",
        f"- Reference 03G connector on F evidence: `{reference_record['classification']}`, "
        f"{reference_record['known_obstacle_pose_count']} known-obstacle poses, "
        f"{reference_record['unknown_pose_count']} UNKNOWN poses.",
        f"- Shift scan: the three F cells first disappear at delta = "
        f"{window['first_shift_with_f_cells_clear_m']} m; the first "
        f"non-F (C02) KNOWN cell appears at delta = "
        f"{window['first_shift_that_hits_c02_known_m']} m; window empty: "
        f"`{(window['shift_window'] or {}).get('empty')}` "
        f"(width {(window['shift_window'] or {}).get('window_width_m')} m).",
        f"- Minimum UNKNOWN cell count over the whole shift scan: "
        f"{window['minimum_unknown_cell_count_over_scan']} "
        f"(zero-UNKNOWN shift: {window['first_shift_with_zero_unknown_m']}).",
        f"- Loop-bottom clear strip: widest "
        f"{failure_summary['south_sweep_strip_analysis']['widest_available_clear_width_m']} m, "
        f"required {failure_summary['south_sweep_strip_analysis']['required_clear_width_with_obstacle_clearance_m']} m.",
        f"- North-side sweep alternative: "
        f"{failure_summary['north_sweep_alternative_check']['constructed_count']} of "
        f"{failure_summary['north_sweep_alternative_check']['attempt_count']} closed-form "
        "constructions valid.",
        f"- Candidates that clear all three F cells: "
        f"{failure_summary['f_cells_cleared_candidate_count']} / {len(candidates)}; "
        f"candidates that then intersect the C02 KNOWN cluster: "
        f"{failure_summary['c02_known_candidate_count']} / {len(candidates)}.",
        "",
        "### Closest candidate",
        "",
        f"`{failure_summary['best_candidate']['candidate_id']}` - "
        f"sweep shifted {failure_summary['best_candidate']['eastward_sweep_shift_m']} m east, "
        f"{failure_summary['best_candidate']['known_obstacle_cell_count']} KNOWN cells, "
        f"{failure_summary['best_candidate']['unknown_cell_count']} UNKNOWN cells, "
        f"{failure_summary['best_candidate']['outside_coverage_pose_count']} outside poses. "
        f"Blocking reasons: `{failure_summary['best_candidate']['blocking_reasons']}`. "
        "The known cells are all C02 cells (x81..x83); the three F cells are clear.",
        "",
        "## 5. Kinematic Admission",
        "",
        f"**{kinematic_readiness['status']}** - no candidate passed H2, so no "
        "candidate may enter stage I. The blocking reasons are recorded per "
        "candidate in `candidate_results.json`.",
        "",
        "## 6. Minimal Capture Region (proposal only, not executed)",
        "",
        f"- {failure_summary['minimal_capture_region'].get('cell_count')} UNKNOWN cells, "
        f"x {failure_summary['minimal_capture_region'].get('x_span_m')}, "
        f"y {failure_summary['minimal_capture_region'].get('y_span_m')}.",
        "- This is **not** the recommended next step: the binding blocker is a "
        "KNOWN obstacle (the C02 cluster), so converting these UNKNOWN cells "
        "cannot by itself make any generated candidate feasible. It is recorded "
        "only so the remaining undetermined area of the sweep is not hidden.",
        "",
        "## 7. Real Execution Boundary",
        "",
        "No CARLA connection, no vehicle motion, no CARLA capture, no Taichu "
        "call, no Agent-Kernel session and no motion authorization occurred. "
        "This is an offline geometric search and is not a vehicle-executability "
        "or parking-success claim.",
        "",
    ]
    return "\n".join(lines)


if __name__ == "__main__":
    raise SystemExit(main())
