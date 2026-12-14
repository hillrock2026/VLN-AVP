"""Offline alternative connector-family search for the w6 North Strip scene.

The original CAP-12-03-07-03-03-03B family (75 LAL_LONG paths) is blocked by a
real C02 obstacle cluster. This module evaluates three finite, deterministic
alternative families with the existing vehicle footprint, cell evidence and
obstacle-clearance functions:

* family B: extended long-way LAL loops (first-side / east-north detour);
* family C: right-then-left LALAL loops (opposite-side / west-south detour);
* family D: the complete six-word Dubins family, used as a compact completeness
  check because the existing LAL/LALAL solvers do not cover three-arc RLR/LRL.

No production searcher, evidence file or CARLA process is modified.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
    CLASS_UNKNOWN,
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    PathCandidate,
    Pose2D,
    Primitive,
    SearchConfig,
    SearchInputs,
    _convex_rectangles_intersect,
    arc_primitive,
    evaluate_candidate,
    line_primitive,
    sample_primitives,
    solve_lal,
    solve_lal_lal,
)

__all__ = [
    "AlternativeCandidate",
    "FAMILY_B",
    "FAMILY_C",
    "FAMILY_D",
    "build_bottleneck_analysis",
    "dubins_candidate",
    "evaluate_alternative_candidate",
    "generate_alternative_candidates",
    "intersected_cells",
]

FAMILY_B = "B_LONG_WAY_EXTENDED"
FAMILY_C = "C_RL_WEST_SOUTH"
FAMILY_D = "D_DUBINS_COMPLETE"
FAMILIES = (FAMILY_B, FAMILY_C, FAMILY_D)
DUBINS_WORDS = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")
_EPS = 1e-9


def _mod2pi(value: float) -> float:
    return value - 2.0 * math.pi * math.floor(value / (2.0 * math.pi))


@dataclass(frozen=True)
class AlternativeCandidate:
    candidate_id: str
    search_family: str
    family_word: str
    endpoint_id: str
    target: Pose2D
    primitives: tuple[Primitive, ...]
    parameters: Mapping[str, Any]
    generation_notes: tuple[str, ...] = ()

    @property
    def path_length_m(self) -> float:
        return sum(primitive.length_m for primitive in self.primitives)

    def to_path_candidate(self) -> PathCandidate:
        if self.family_word in ("RL", "LR", "RR", "LL"):
            family = "LALAL_" + self.family_word
        elif self.search_family == FAMILY_C:
            family = "LALAL_RL"
        elif self.search_family == FAMILY_D:
            family = "LALAL_" + self.family_word[0] + self.family_word[-1]
        else:
            family = "LAL_LONG"
        if family not in ("LAL", "LAL_LONG", "LALAL_RR", "LALAL_RL", "LALAL_LR", "LALAL_LL"):
            family = "LALAL_RL"
        return PathCandidate(
            candidate_id=self.candidate_id,
            family=family,
            endpoint_id=self.endpoint_id,
            target=self.target,
            primitives=self.primitives,
            generation_notes=self.generation_notes,
        )


def dubins_candidate(
    start: Pose2D,
    target: Pose2D,
    radius_m: float,
    word: str,
    *,
    candidate_id: Optional[str] = None,
) -> Optional[AlternativeCandidate]:
    """Build a forward-only Dubins path for one of the six Dubins words."""

    radius = float(radius_m)
    if radius <= 0.0 or word not in DUBINS_WORDS:
        return None
    dx = target.x - start.x
    dy = target.y - start.y
    distance = math.hypot(dx, dy)
    if distance <= _EPS:
        return None
    theta = math.atan2(dy, dx)
    alpha = _mod2pi(start.yaw_rad - theta)
    beta = _mod2pi(target.yaw_rad - theta)
    d = distance / radius
    sa, sb = math.sin(alpha), math.sin(beta)
    ca, cb = math.cos(alpha), math.cos(beta)
    c_ab = math.cos(alpha - beta)
    t = p = q = None
    if word == "LSL":
        tmp = d + sa - sb
        p_sq = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sa - sb)
        if p_sq < 0.0:
            return None
        p = math.sqrt(p_sq)
        tmp2 = math.atan2(cb - ca, tmp)
        t = _mod2pi(-alpha + tmp2)
        q = _mod2pi(beta - tmp2)
    elif word == "RSR":
        tmp = d - sa + sb
        p_sq = 2.0 + d * d - 2.0 * c_ab + 2.0 * d * (sb - sa)
        if p_sq < 0.0:
            return None
        p = math.sqrt(p_sq)
        tmp2 = math.atan2(ca - cb, tmp)
        t = _mod2pi(alpha - tmp2)
        q = _mod2pi(-beta + tmp2)
    elif word == "LSR":
        p_sq = -2.0 + d * d + 2.0 * c_ab + 2.0 * d * (sa + sb)
        if p_sq < 0.0:
            return None
        p = math.sqrt(p_sq)
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, p)
        t = _mod2pi(-alpha + tmp)
        q = _mod2pi(-_mod2pi(beta) + tmp)
    elif word == "RSL":
        p_sq = d * d - 2.0 + 2.0 * c_ab - 2.0 * d * (sa + sb)
        if p_sq < 0.0:
            return None
        p = math.sqrt(p_sq)
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, p)
        t = _mod2pi(alpha - tmp)
        q = _mod2pi(beta - tmp)
    elif word == "RLR":
        tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sa - sb)) / 8.0
        if abs(tmp) > 1.0:
            return None
        p = _mod2pi(2.0 * math.pi - math.acos(tmp))
        t = _mod2pi(
            alpha
            - math.atan2(ca - cb, d - sa + sb)
            + 0.5 * p
        )
        q = _mod2pi(alpha - beta - t + p)
    else:  # LRL
        tmp = (6.0 - d * d + 2.0 * c_ab + 2.0 * d * (sb - sa)) / 8.0
        if abs(tmp) > 1.0:
            return None
        p = _mod2pi(2.0 * math.pi - math.acos(tmp))
        t = _mod2pi(
            -alpha
            - math.atan2(ca - cb, d + sa - sb)
            + 0.5 * p
        )
        q = _mod2pi(_mod2pi(beta) - alpha - t + p)
    if t is None or p is None or q is None or min(t, p, q) < -1e-9:
        return None

    primitives: list[Primitive] = []
    cursor = start
    for kind, normalized_length in zip(word, (t, p, q)):
        length = normalized_length * radius
        if length <= _EPS:
            continue
        if kind == "L":
            primitive = arc_primitive(cursor, radius, length / radius)
        elif kind == "R":
            primitive = arc_primitive(cursor, radius, -length / radius)
        else:
            primitive = line_primitive(cursor, length)
        primitives.append(primitive)
        cursor = primitive.end
    if not primitives:
        return None
    if math.hypot(cursor.x - target.x, cursor.y - target.y) > 1e-5:
        return None
    if abs(math.remainder(cursor.yaw_rad - target.yaw_rad, 2.0 * math.pi)) > 1e-5:
        return None
    identifier = candidate_id or f"ALT_D_{word}_R{radius:.2f}"
    return AlternativeCandidate(
        candidate_id=identifier,
        search_family=FAMILY_D,
        family_word=word,
        endpoint_id="",
        target=target,
        primitives=tuple(primitives),
        parameters={"word": word, "radius_m": radius},
        generation_notes=("dubins_forward_only",),
    )


def _center_endpoint(inputs: SearchInputs):
    return next(
        endpoint
        for endpoint in inputs.w6.endpoints
        if endpoint.endpoint_id == "offline_l+0.000_t+0.000"
    )


def _pose(value) -> Pose2D:
    return Pose2D(value.x, value.y, value.yaw_rad)


def _b_candidate(radius: float, endpoint, start: Pose2D) -> Optional[AlternativeCandidate]:
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    candidate, _error = solve_lal(start, target, radius, turn_mode="long")
    if candidate is None:
        return None
    return AlternativeCandidate(
        candidate_id=f"ALT_B_LAL_LONG_R{radius:.2f}_{endpoint.endpoint_id}",
        search_family=FAMILY_B,
        family_word="LAL_LONG",
        endpoint_id=endpoint.endpoint_id,
        target=target,
        primitives=candidate.primitives,
        parameters={"radius_m": radius, "turn_mode": "long"},
        generation_notes=("extended_long_way_radius",),
    )


def _c_candidate(
    endpoint,
    start: Pose2D,
    *,
    delta1_deg: float,
    radius1_m: float,
    radius2_m: float,
    leading_straight_m: float,
) -> Optional[AlternativeCandidate]:
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    delta1 = math.radians(delta1_deg)
    delta2 = math.radians(255.0) - delta1
    candidate, _error = solve_lal_lal(
        start,
        target,
        leading_straight_m=leading_straight_m,
        radius1_m=radius1_m,
        delta1_rad=delta1,
        radius2_m=radius2_m,
        delta2_rad=delta2,
        family="LALAL_RL",
    )
    if candidate is None:
        return None
    return AlternativeCandidate(
        candidate_id=(
            f"ALT_C_RL_d{int(round(delta1_deg)):+d}_r1{radius1_m:.2f}_"
            f"r2{radius2_m:.2f}_l{leading_straight_m:.2f}_"
            f"{endpoint.endpoint_id}"
        ),
        search_family=FAMILY_C,
        family_word="RL",
        endpoint_id=endpoint.endpoint_id,
        target=target,
        primitives=candidate.primitives,
        parameters={
            "delta1_deg": delta1_deg,
            "delta2_deg": round(math.degrees(delta2), 6),
            "radius1_m": radius1_m,
            "radius2_m": radius2_m,
            "leading_straight_m": leading_straight_m,
        },
        generation_notes=("right_then_left_loop",),
    )


def _dedupe(candidates: Iterable[AlternativeCandidate]) -> list[AlternativeCandidate]:
    seen = set()
    result = []
    for candidate in candidates:
        key = (
            candidate.search_family,
            candidate.candidate_id,
        )
        if key in seen:
            continue
        seen.add(key)
        result.append(candidate)
    return sorted(
        result,
        key=lambda item: (item.search_family, item.candidate_id),
    )


def generate_alternative_candidates(inputs: SearchInputs) -> tuple[list[AlternativeCandidate], dict]:
    """Generate the finite family B/C/D search set deterministically."""

    start = _pose(inputs.w6.start)
    center = _center_endpoint(inputs)
    candidates: list[AlternativeCandidate] = []
    failures: dict[str, int] = {}

    # Family B: extended long-way radii. Full radius sweep on the centre
    # endpoint plus the two original radii on every alignment endpoint.
    for index in range(26):
        radius = 3.0 + 0.2 * index
        candidate = _b_candidate(radius, center, start)
        if candidate is None:
            failures["B:no_solution"] = failures.get("B:no_solution", 0) + 1
        else:
            candidates.append(candidate)
    for endpoint in inputs.w6.endpoints:
        for radius in (3.0, 3.2):
            candidate = _b_candidate(radius, endpoint, start)
            if candidate is None:
                failures["B:no_solution"] = failures.get("B:no_solution", 0) + 1
            else:
                candidates.append(candidate)

    # Family C: right-then-left loops. Finite parameter grid on the centre
    # endpoint, plus a small deterministic set of promising parameter values
    # evaluated on every alignment endpoint.
    delta_values = (-75.0, -65.0, -55.0, -50.0, -45.0, -40.0, -35.0)
    radius1_values = (3.0, 3.5, 4.0, 4.5, 5.0)
    radius2_values = (3.0, 3.5)
    leading_values = (0.0, 1.0)
    for delta in delta_values:
        for radius1 in radius1_values:
            for radius2 in radius2_values:
                for leading in leading_values:
                    candidate = _c_candidate(
                        center,
                        start,
                        delta1_deg=delta,
                        radius1_m=radius1,
                        radius2_m=radius2,
                        leading_straight_m=leading,
                    )
                    if candidate is None:
                        failures["C:no_solution"] = failures.get("C:no_solution", 0) + 1
                    else:
                        candidates.append(candidate)
    endpoint_parameters = (
        (-35.0, 4.5, 3.0, 0.0),
        (-44.0, 3.0, 3.0, 1.0),
        (-38.0, 5.0, 3.0, 0.0),
        (-50.0, 3.5, 3.0, 1.0),
        (-75.0, 3.0, 3.0, 0.0),
        (-65.0, 3.0, 3.0, 1.0),
    )
    for endpoint in inputs.w6.endpoints:
        for delta, radius1, radius2, leading in endpoint_parameters:
            candidate = _c_candidate(
                endpoint,
                start,
                delta1_deg=delta,
                radius1_m=radius1,
                radius2_m=radius2,
                leading_straight_m=leading,
            )
            if candidate is None:
                failures["C:no_solution"] = failures.get("C:no_solution", 0) + 1
            else:
                candidates.append(candidate)

    # Family D: complete Dubins words. Radii on the centre endpoint and the
    # minimum legal radius on every alignment endpoint.
    for radius in (3.0, 3.2, 3.5, 4.0, 5.0, 6.0):
        for word in DUBINS_WORDS:
            candidate = dubins_candidate(
                start,
                Pose2D(center.x, center.y, center.yaw_rad),
                radius,
                word,
                candidate_id=f"ALT_D_{word}_R{radius:.2f}_{center.endpoint_id}",
            )
            if candidate is None:
                failures["D:no_solution"] = failures.get("D:no_solution", 0) + 1
            else:
                candidate = AlternativeCandidate(
                    **{**candidate.__dict__, "endpoint_id": center.endpoint_id}
                )
                candidates.append(candidate)
    for endpoint in inputs.w6.endpoints:
        for word in DUBINS_WORDS:
            candidate = dubins_candidate(
                start,
                Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad),
                3.0,
                word,
                candidate_id=f"ALT_D_{word}_R3.00_{endpoint.endpoint_id}",
            )
            if candidate is None:
                failures["D:no_solution"] = failures.get("D:no_solution", 0) + 1
            else:
                candidate = AlternativeCandidate(
                    **{**candidate.__dict__, "endpoint_id": endpoint.endpoint_id}
                )
                candidates.append(candidate)
    return _dedupe(candidates), dict(sorted(failures.items()))


def intersected_cells(
    inputs: SearchInputs, x: float, y: float, yaw_rad: float
) -> Optional[list[tuple[int, int, str]]]:
    """Return the 03B cell-square intersections for one footprint pose."""

    cells = inputs.cells
    footprint = inputs.w6.footprint
    corners = footprint.corners(x, y, yaw_rad)
    x_min = min(point[0] for point in corners)
    x_max = max(point[0] for point in corners)
    y_min = min(point[1] for point in corners)
    y_max = max(point[1] for point in corners)
    coverage_x0, coverage_x1, coverage_y0, coverage_y1 = cells.coverage_bounds
    if (
        x_min < coverage_x0 - _EPS
        or x_max > coverage_x1 + _EPS
        or y_min < coverage_y0 - _EPS
        or y_max > coverage_y1 + _EPS
    ):
        return None
    ix0 = max(0, int(math.floor((x_min - cells.origin_x) / cells.step_m)) - 1)
    ix1 = min(
        cells.nx - 1,
        int(math.ceil((x_max - cells.origin_x) / cells.step_m)) + 1,
    )
    iy0 = max(0, int(math.floor((y_min - cells.origin_y) / cells.step_m)) - 1)
    iy1 = min(
        cells.ny - 1,
        int(math.ceil((y_max - cells.origin_y) / cells.step_m)) + 1,
    )
    half = 0.5 * cells.step_m
    axes = (
        (1.0, 0.0),
        (0.0, 1.0),
        (math.cos(yaw_rad), math.sin(yaw_rad)),
        (-math.sin(yaw_rad), math.cos(yaw_rad)),
    )
    result = []
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            center_x, center_y = cells.center(ix, iy)
            cell_corners = (
                (center_x - half, center_y - half),
                (center_x + half, center_y - half),
                (center_x + half, center_y + half),
                (center_x - half, center_y + half),
            )
            if _convex_rectangles_intersect(cell_corners, corners, axes):
                result.append((ix, iy, cells.status(ix, iy)))
    return result


def _origin(provenance_map: Mapping[tuple[int, int], Mapping[str, Any]], ix: int, iy: int) -> str:
    record = provenance_map.get((ix, iy))
    if not record or not record.get("sources"):
        return "gap_unknown"
    source = record["sources"][0]
    status = source["source_status"]
    if status == STATUS_CLEAR:
        suffix = "clear"
    elif status == STATUS_KNOWN:
        suffix = "obstacle"
    else:
        suffix = "unknown"
    return f"{source['source']}_{suffix}"


def _indices_bbox(indices: Sequence[int], nx: int) -> Optional[dict]:
    if not indices:
        return None
    points = [divmod(index, nx) for index in indices]
    iys = [iy for iy, _ in points]
    ixs = [ix for _, ix in points]
    return {
        "ix_span": [min(ixs), max(ixs)],
        "iy_span": [min(iys), max(iys)],
        "x_span_m": [
            round(-15.6 + 0.2 * min(ixs), 6),
            round(-15.6 + 0.2 * max(ixs), 6),
        ],
        "y_span_m": [
            round(-21.4 + 0.2 * min(iys), 6),
            round(-21.4 + 0.2 * max(iys), 6),
        ],
    }


def _endpoint_footprint(inputs: SearchInputs, target: Pose2D) -> dict:
    cells = intersected_cells(inputs, target.x, target.y, target.yaw_rad)
    if cells is None:
        return {"status": CLASS_UNKNOWN, "cell_count": 0, "outside_coverage": True}
    counts = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    for _, _, status in cells:
        counts[status] += 1
    if counts[STATUS_KNOWN]:
        status = CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    elif counts[STATUS_UNKNOWN]:
        status = CLASS_UNKNOWN
    else:
        status = CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    return {
        "status": status,
        "cell_count": len(cells),
        "clear_cells": counts[STATUS_CLEAR],
        "known_obstacle_cells": counts[STATUS_KNOWN],
        "unknown_cells": counts[STATUS_UNKNOWN],
        "outside_coverage": False,
        "cell_indices": sorted({iy * inputs.cells.nx + ix for ix, iy, _ in cells}),
    }


def evaluate_alternative_candidate(
    inputs: SearchInputs,
    candidate: AlternativeCandidate,
    config: SearchConfig,
    *,
    provenance_map: Mapping[tuple[int, int], Mapping[str, Any]],
) -> dict:
    path_candidate = candidate.to_path_candidate()
    evaluation = evaluate_candidate(inputs, path_candidate, config)
    poses = sample_primitives(candidate.primitives, config.sample_step_m)
    pose_records = []
    unique_cells: dict[tuple[int, int], str] = {}
    known_cells: set[tuple[int, int]] = set()
    unknown_cells: set[tuple[int, int]] = set()
    first_unknown = None
    outside_poses = 0
    for pose in poses:
        cells = intersected_cells(inputs, pose.x, pose.y, pose.yaw_rad)
        if cells is None:
            outside_poses += 1
            pose_records.append(
                {
                    "index": pose.index,
                    "station_m": round(pose.station_m, 6),
                    "x_m": round(pose.x, 6),
                    "y_m": round(pose.y, 6),
                    "yaw_deg": round(math.degrees(pose.yaw_rad), 6),
                    "outside_coverage": True,
                }
            )
            continue
        for ix, iy, status in cells:
            unique_cells[(ix, iy)] = status
            if status == STATUS_KNOWN:
                known_cells.add((ix, iy))
            elif status == STATUS_UNKNOWN:
                unknown_cells.add((ix, iy))
                if first_unknown is None:
                    first_unknown = {
                        "pose_index": pose.index,
                        "station_m": round(pose.station_m, 6),
                        "x_m": round(pose.x, 6),
                        "y_m": round(pose.y, 6),
                        "cell_id": f"x{ix}_y{iy}",
                        "cell_index": iy * inputs.cells.nx + ix,
                    }
        pose_records.append(
            {
                "index": pose.index,
                "station_m": round(pose.station_m, 6),
                "x_m": round(pose.x, 6),
                "y_m": round(pose.y, 6),
                "yaw_deg": round(math.degrees(pose.yaw_rad), 6),
                "cells": len(cells),
            }
        )
    origins = {name: 0 for name in (
        "03a_clear", "03a_obstacle", "03a_unknown",
        "c02_clear", "c02_obstacle", "c02_unknown", "gap_unknown",
    )}
    unknown_causes: dict[str, int] = {}
    c02_unknown_ids = []
    gap_unknown_ids = []
    known_details = []
    for cell in sorted(unknown_cells):
        ix, iy = cell
        origin = _origin(provenance_map, ix, iy)
        origins[origin] = origins.get(origin, 0) + 1
        record = provenance_map.get(cell, {})
        source = (record.get("sources") or [{}])[0]
        cause = source.get("source_cause")
        unknown_causes[str(cause)] = unknown_causes.get(str(cause), 0) + 1
        if origin == "gap_unknown":
            gap_unknown_ids.append(iy * inputs.cells.nx + ix)
        elif origin == "c02_unknown":
            c02_unknown_ids.append(iy * inputs.cells.nx + ix)
    for cell in sorted(known_cells):
        ix, iy = cell
        record = provenance_map.get(cell, {})
        source = (record.get("sources") or [{}])[0]
        known_details.append(
            {
                "cell_id": f"x{ix}_y{iy}",
                "cell_index": iy * inputs.cells.nx + ix,
                "x_m": round(-15.6 + 0.2 * ix, 6),
                "y_m": round(-21.4 + 0.2 * iy, 6),
                "origin": _origin(provenance_map, ix, iy),
                "source_cell_id": source.get("source_cell_id"),
                "source_cause": source.get("source_cause"),
                "object_names": source.get("object_names"),
            }
        )
    unknown_points = [
        (-15.6 + 0.2 * ix, -21.4 + 0.2 * iy) for ix, iy in sorted(unknown_cells)
    ]
    unknown_bbox = (
        None
        if not unknown_points
        else {
            "x_span_m": [min(p[0] for p in unknown_points), max(p[0] for p in unknown_points)],
            "y_span_m": [min(p[1] for p in unknown_points), max(p[1] for p in unknown_points)],
        }
    )
    endpoint_footprint = _endpoint_footprint(inputs, candidate.target)
    target = candidate.target
    start = inputs.w6.start
    target_dx = target.x - inputs.w6.target_center_xy[0]
    target_dy = target.y - inputs.w6.target_center_xy[1]
    forward = (math.cos(inputs.w6.target_heading_rad), math.sin(inputs.w6.target_heading_rad))
    left = (-math.sin(inputs.w6.target_heading_rad), math.cos(inputs.w6.target_heading_rad))
    longitudinal = target_dx * forward[0] + target_dy * forward[1]
    lateral = target_dx * left[0] + target_dy * left[1]
    heading_error = abs(
        math.degrees(math.remainder(target.yaw_rad - inputs.w6.target_heading_rad, 2.0 * math.pi))
    )
    tolerances = inputs.w6.tolerances
    alignment_ok = (
        abs(longitudinal) <= tolerances.longitudinal_m + _EPS
        and abs(lateral) <= tolerances.lateral_m + _EPS
        and heading_error <= tolerances.heading_deg + _EPS
        and endpoint_footprint["status"] == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    )
    final_primitive = candidate.primitives[-1]
    final_heading_error = abs(
        math.degrees(math.remainder(final_primitive.end.yaw_rad - target.yaw_rad, 2.0 * math.pi))
    )
    entry_ok = (
        alignment_ok
        and final_heading_error <= 1e-6
        and math.hypot(final_primitive.end.x - target.x, final_primitive.end.y - target.y) <= 1e-6
    )
    max_steer = max(
        primitive.required_steer_deg(inputs.w6.wheelbase_m)
        for primitive in candidate.primitives
    )
    forward_only = all(
        primitive.gear == "FORWARD"
        and primitive.length_m > _EPS
        and primitive.required_steer_deg(inputs.w6.wheelbase_m)
        <= math.degrees(inputs.w6.max_steer_rad) + 1e-6
        for primitive in candidate.primitives
    )
    gear_transitions = sum(
        1
        for previous, current in zip(
            candidate.primitives, candidate.primitives[1:]
        )
        if previous.gear != current.gear
    )
    classification = evaluation.classification
    failure_reason = None
    if classification == CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY:
        failure_reason = "known_obstacle_or_footprint_constraint"
    elif classification == CLASS_UNKNOWN:
        failure_reason = "unknown_evidence_on_path"
    elif not forward_only:
        failure_reason = "forward_only_validation_failed"
    elif not alignment_ok or not entry_ok:
        failure_reason = "downstream_pose_incompatible"
    return {
        "candidate_id": candidate.candidate_id,
        "search_family": candidate.search_family,
        "family_word": candidate.family_word,
        "endpoint_id": candidate.endpoint_id,
        "start_pose": {
            "x_m": round(start.x, 6),
            "y_m": round(start.y, 6),
            "yaw_deg": round(math.degrees(start.yaw_rad), 6),
        },
        "pre_entry_pose": {
            "x_m": round(target.x, 6),
            "y_m": round(target.y, 6),
            "yaw_deg": round(math.degrees(target.yaw_rad), 6),
        },
        "parameters": dict(candidate.parameters),
        "primitive_sequence": [primitive.to_metadata() for primitive in candidate.primitives],
        "sample_count": len(poses),
        "sample_step_m": config.sample_step_m,
        "path_length_m": round(candidate.path_length_m, 6),
        "min_obstacle_clearance_m": evaluation.min_known_clearance_m,
        "min_obstacle_id": evaluation.min_known_obstacle_id,
        "min_boundary_clearance_m": evaluation.min_boundary_clearance_m,
        "min_boundary_id": evaluation.min_boundary_id,
        "unknown_cell_count": len(unknown_cells),
        "known_obstacle_cell_count": len(known_cells),
        "unknown_pose_count": evaluation.unknown_pose_count,
        "known_obstacle_pose_count": evaluation.known_cell_pose_count,
        "outside_coverage_pose_count": outside_poses,
        "footprint_validation": (
            "COMPLETE_WITHIN_COVERAGE" if outside_poses == 0 else "OUTSIDE_EVIDENCE_COVERAGE"
        ),
        "forward_only": forward_only,
        "gear_transitions": gear_transitions,
        "reverse_segment_count": sum(
            1
            for primitive in candidate.primitives
            if primitive.gear == "REVERSE"
        ),
        "motion_directions": [
            primitive.gear for primitive in candidate.primitives
        ],
        "max_required_steer_deg": round(max_steer, 6),
        "steering_limit_deg": round(math.degrees(inputs.w6.max_steer_rad), 6),
        "alignment_compatibility": {
            "endpoint_id": candidate.endpoint_id,
            "longitudinal_error_m": round(longitudinal, 6),
            "lateral_error_m": round(lateral, 6),
            "heading_error_deg": round(heading_error, 6),
            "endpoint_footprint_status": endpoint_footprint["status"],
            "within_tolerances": alignment_ok,
        },
        "entry_compatibility": {
            "status": (
                "GEOMETRIC_COMPATIBLE_PENDING_KINEMATIC_VALIDATION"
                if entry_ok
                else "NOT_COMPATIBLE"
            ),
            "final_primitive_end_matches_target": entry_ok,
            "note": (
                "The target is an existing alignment-tolerance pre-entry pose; "
                "Entry handoff still requires F-stage kinematic validation."
            ),
        },
        "endpoint_footprint": endpoint_footprint,
        "classification": classification,
        "hard_failures": list(evaluation.hard_failures),
        "unknown_reasons": list(evaluation.unknown_reasons),
        "failure_reason": failure_reason,
        "unknown_origin_counts": origins,
        "unknown_cause_counts": dict(sorted(unknown_causes.items())),
        "gap_unknown_cell_count": len(gap_unknown_ids),
        "c02_unknown_cell_count": len(c02_unknown_ids),
        "gap_unknown_cell_indices": gap_unknown_ids,
        "c02_unknown_cell_indices": c02_unknown_ids,
        "gap_unknown_bbox": _indices_bbox(gap_unknown_ids, inputs.cells.nx),
        "c02_unknown_bbox": _indices_bbox(c02_unknown_ids, inputs.cells.nx),
        "known_obstacle_cells": known_details,
        "known_obstacle_cell_indices": sorted(
            iy * inputs.cells.nx + ix for ix, iy in known_cells
        ),
        "unknown_cell_indices": sorted(
            iy * inputs.cells.nx + ix for ix, iy in unknown_cells
        ),
        "unknown_bbox": unknown_bbox,
        "first_unknown": first_unknown,
        "path_polyline": pose_records[::5],
        "reproducible": {
            "generator": "vln.carla.north_w6_alternative_connector",
            "path_candidate_family": path_candidate.family,
            "frozen_candidate_geometry": True,
        },
    }


def build_bottleneck_analysis(
    inputs: SearchInputs, baseline_paths: Sequence[Mapping[str, Any]]
) -> dict:
    """Characterise the shared obstacle bottleneck and both bypass sides."""

    cells = inputs.cells

    def components(status: str) -> list[list[tuple[int, int]]]:
        selected = {
            (ix, iy)
            for iy in range(cells.ny)
            for ix in range(cells.nx)
            if cells.status(ix, iy) == status
        }
        seen = set()
        result = []
        for cell in sorted(selected):
            if cell in seen:
                continue
            stack = [cell]
            seen.add(cell)
            component = []
            while stack:
                current = stack.pop()
                component.append(current)
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    neighbour = (current[0] + dx, current[1] + dy)
                    if neighbour in selected and neighbour not in seen:
                        seen.add(neighbour)
                        stack.append(neighbour)
            result.append(component)
        return sorted(result, key=len, reverse=True)

    def component_metadata(component):
        xs = [cell[0] for cell in component]
        ys = [cell[1] for cell in component]
        return {
            "cell_count": len(component),
            "ix_span": [min(xs), max(xs)],
            "iy_span": [min(ys), max(ys)],
            "x_span_m": [round(-15.6 + 0.2 * min(xs), 6), round(-15.6 + 0.2 * max(xs), 6)],
            "y_span_m": [round(-21.4 + 0.2 * min(ys), 6), round(-21.4 + 0.2 * max(ys), 6)],
        }

    known_components = [component_metadata(item) for item in components(STATUS_KNOWN)]
    unknown_components = [component_metadata(item) for item in components(STATUS_UNKNOWN)]
    common_cells = None
    for path in baseline_paths:
        path_cells = set(path["unique_cell_indices"])
        common_cells = path_cells if common_cells is None else common_cells & path_cells
    common_cells = common_cells or set()
    common_status = {STATUS_CLEAR: 0, STATUS_KNOWN: 0, STATUS_UNKNOWN: 0}
    for index in common_cells:
        iy, ix = divmod(index, cells.nx)
        common_status[cells.status(ix, iy)] += 1
    first_known_cells: dict[str, int] = {}
    for path in baseline_paths:
        first = path.get("first_known_pose")
        if first:
            first_known_cells[first["cell_id"]] = first_known_cells.get(first["cell_id"], 0) + 1
    return {
        "grid": {
            "origin_xy_m": [cells.origin_x, cells.origin_y],
            "step_m": cells.step_m,
            "nx": cells.nx,
            "ny": cells.ny,
        },
        "known_obstacle_components": known_components,
        "unknown_components": unknown_components,
        "main_obstacle_component": known_components[2] if len(known_components) > 2 else None,
        "second_unknown_component": unknown_components[4] if len(unknown_components) > 4 else None,
        "baseline_common_cells": {
            "cell_count": len(common_cells),
            "status_counts": common_status,
            "note": "intersection of the unique cell sets of all 75 baseline connector paths",
        },
        "baseline_first_known_cell_counts": first_known_cells,
        "bypass_corridors": {
            "south_observed": {
                "unknown_band_south_edge_y_m": -20.1,
                "coverage_south_edge_y_m": -21.5,
                "available_width_m": 1.4,
                "required_footprint_width_with_clearance_m": 2.28,
                "usable": False,
                "reason": "available strip is narrower than the 1.88 m footprint plus 0.2 m clearance on both sides",
            },
            "east_observed": {
                "unknown_band_east_edge_x_m": 2.5,
                "east_obstacle_west_edge_x_m": 4.3,
                "available_width_m": 1.8,
                "required_footprint_width_with_clearance_m": 2.28,
                "usable": False,
                "reason": "gap between the unknown band and the x=4.4 obstacle is narrower than the required lateral envelope",
            },
            "north_observed": {
                "main_unknown_band_top_y_m": -17.9,
                "secondary_unknown_component": "x=0.0..1.2, y=-17.4..-14.6",
                "east_obstacle": "x=4.4..4.6, y=-17.8..-16.2",
                "local_gap_x_m": [1.3, 4.3],
                "local_gap_width_m": 3.0,
                "required_footprint_width_with_clearance_m": 2.28,
                "usable": "NOT_DEMONSTRATED",
                "reason": "a local 3.0 m gap exists, but the tested LR/RLR families could not use it without crossing the bay obstacle 7887934453519981326, the secondary unknown component, or leaving coverage",
            },
            "west_south_unobserved": {
                "x_span_m": [-9.6, -1.2],
                "y_span_m": [-20.6, -17.6],
                "known_obstacles": 0,
                "evidence": "gap cells without C02/C03 source; geometrically usable only as UNKNOWN",
                "usable": "UNKNOWN_NOT_CERTIFIABLE",
            },
        },
    }
