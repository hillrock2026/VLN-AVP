"""CAP-12-03-07-03-03-03H bounded eastward-sweep W6 connector search.

The 03G reference connector is a right-then-left loop whose 290 deg left arc
sweeps through three real F-stage obstacle cells at ``x -7.1..-6.7,
y -19.1..-18.5``. 03G recommended a bounded topology change instead of another
radius tweak: keep the start pose, the target bay, the legal pre-entry endpoint
and every safety tolerance, and insert a finite eastward lead before the long
arc so the sweep enters from the east side of those cells.

This module only generates candidates. It does not re-implement the geometric
evaluator: the 03B full-footprint evaluator (``evaluate_candidate``) and the
03E per-cell provenance recorder (``evaluate_alternative_candidate``) remain the
only acceptance path. Nothing here connects to CARLA, calls Taichu, creates an
Agent-Kernel session or moves a vehicle.

Three bounded topology families are generated:

* ``A_EASTWARD_LEAD_ORIGINAL_SWEEP`` - arc lead, then the unchanged 03G
  reference sweep parameters (delta1 -35 deg, r1 4.5 m, r2 3.0 m, no leading
  straight).
* ``B_EASTWARD_LEAD_DELAYED_SWEEP`` - arc lead plus a delayed first arc
  (leading straight and/or a different first-arc angle) so the long arc starts
  later along the path.
* ``C_EASTWARD_LEAD_MODIFIED_SWEEP_CONNECTION`` - arc lead plus a finite change
  to the sweep radius or first-arc radius, keeping the endpoint exact.

The lead is a symmetric ``Left(theta) + straight + Right(theta)`` manoeuvre that
returns to the original start heading while displacing the vehicle east. Every
segment is an existing analytic ``Primitive``; the post-lead sweep is solved by
the existing ``solve_lal_lal`` solver, so primitive transitions stay exact.
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Optional, Sequence

from vln.carla.north_w6_alternative_connector import AlternativeCandidate
from vln.carla.north_w6_connector_search import (
    Pose2D,
    Primitive,
    SearchInputs,
    arc_primitive,
    line_primitive,
    solve_lal_lal,
)

__all__ = [
    "FAMILIES",
    "FAMILY_A",
    "FAMILY_B",
    "FAMILY_C",
    "FIXED_ENDPOINT_ID",
    "LEAD_SWEEP_TOTAL_HEADING_DEG",
    "MAX_CANDIDATES",
    "build_eastward_lead",
    "generate_eastward_sweep_candidates",
    "report_lead_sweep_geometry",
    "task_input_fingerprint",
]

FAMILY_A = "A_EASTWARD_LEAD_ORIGINAL_SWEEP"
FAMILY_B = "B_EASTWARD_LEAD_DELAYED_SWEEP"
FAMILY_C = "C_EASTWARD_LEAD_MODIFIED_SWEEP_CONNECTION"
FAMILIES = (FAMILY_A, FAMILY_B, FAMILY_C)

#: The legal pre-entry endpoint used by the 03E/03G reference connector.
FIXED_ENDPOINT_ID = "offline_l-0.080_t-0.150"
#: The 03G reference sweep turns right by delta1 and then left by
#: ``LEAD_SWEEP_TOTAL_HEADING_DEG - delta1`` (255 deg total, wrapped -105 deg).
LEAD_SWEEP_TOTAL_HEADING_DEG = 255.0
#: Hard bound on the deterministic candidate set for this bounded search.
MAX_CANDIDATES = 40
_EPS = 1e-9


def _start_pose(inputs: SearchInputs) -> Pose2D:
    start = inputs.w6.start
    return Pose2D(start.x, start.y, start.yaw_rad)


def _endpoint(inputs: SearchInputs, endpoint_id: str):
    for endpoint in inputs.w6.endpoints:
        if endpoint.endpoint_id == endpoint_id:
            return endpoint
    raise ValueError(f"fixed endpoint {endpoint_id!r} is not in the W6 inputs")


def build_eastward_lead(
    start: Pose2D,
    *,
    angle_deg: float,
    straight_m: float,
    radius_m: float,
    min_radius_m: float,
) -> tuple[tuple[Primitive, ...], Pose2D]:
    """Build ``Left(angle) + straight + Right(angle)`` and return its end pose.

    The manoeuvre returns to the start heading. The lateral component of the
    end pose is ``straight_m * sin(angle)`` on the left side of the start
    heading, which is the east/north side for the measured w6 start heading.
    The forward component is ``2 * radius * sin(angle) + straight * cos(angle)``
    and is never removed: the vehicle may not reverse.
    """

    angle = float(angle_deg)
    straight = float(straight_m)
    radius = float(radius_m)
    if not math.isfinite(angle) or not (0.0 < angle < 90.0):
        raise ValueError("lead angle must be a finite value within (0, 90) deg")
    if not math.isfinite(straight) or straight < 0.0:
        raise ValueError("lead straight must be finite and non-negative")
    if not math.isfinite(radius) or radius <= 0.0:
        raise ValueError("lead radius must be finite and positive")
    if radius + _EPS < min_radius_m:
        raise ValueError("lead radius is below the legal minimum radius")

    theta = math.radians(angle)
    primitives: list[Primitive] = []
    cursor = start
    left = arc_primitive(cursor, radius, theta)
    primitives.append(left)
    cursor = left.end
    if straight > _EPS:
        run = line_primitive(cursor, straight)
        primitives.append(run)
        cursor = run.end
    right = arc_primitive(cursor, radius, -theta)
    primitives.append(right)
    cursor = right.end
    if abs(math.remainder(cursor.yaw_rad - start.yaw_rad, 2.0 * math.pi)) > 1e-9:
        raise ValueError("eastward lead does not return to the start heading")
    return tuple(primitives), cursor


def _lead_displacement(start: Pose2D, end: Pose2D) -> dict:
    dx = end.x - start.x
    dy = end.y - start.y
    return {
        "dx_m": round(dx, 9),
        "dy_m": round(dy, 9),
        "distance_m": round(math.hypot(dx, dy), 9),
        "eastward_m": round(dx, 9),
        "northward_m": round(dy, 9),
    }


def _long_left_arc(primitives: Sequence[Primitive]) -> Optional[Primitive]:
    candidates = [
        primitive
        for primitive in primitives
        if primitive.kind == "ARC" and primitive.delta_psi_rad > 0.0
    ]
    if not candidates:
        return None
    return max(candidates, key=lambda item: item.length_m)


def report_lead_sweep_geometry(primitives: Sequence[Primitive]) -> dict:
    """Describe the long left arc that forms the loop sweep."""

    arc = _long_left_arc(primitives)
    if arc is None:
        return {
            "sweep_arc_present": False,
            "note": "no left arc in the candidate",
        }
    # A left arc has positive signed curvature, so its centre is on the left of
    # the start heading: centre = start - r * (sin yaw) on x, + r * cos yaw on y.
    radius = arc.radius_m or 0.0
    center_x = arc.start.x - radius * math.sin(arc.start.yaw_rad)
    center_y = arc.start.y + radius * math.cos(arc.start.yaw_rad)
    end_angle_deg = math.degrees(arc.start.yaw_rad + arc.delta_psi_rad)
    return {
        "sweep_arc_present": True,
        "radius_m": round(radius, 6),
        "start_xy_m": [round(arc.start.x, 6), round(arc.start.y, 6)],
        "end_xy_m": [round(arc.end.x, 6), round(arc.end.y, 6)],
        "center_xy_m": [round(center_x, 6), round(center_y, 6)],
        "delta_psi_deg": round(math.degrees(arc.delta_psi_rad), 6),
        "start_heading_deg": round(math.degrees(arc.start.yaw_rad), 6),
        "end_heading_deg": round(end_angle_deg, 6),
        "arc_length_m": round(arc.length_m, 6),
        "circle_bounds_xy_m": {
            "x_m": [round(center_x - radius, 6), round(center_x + radius, 6)],
            "y_m": [round(center_y - radius, 6), round(center_y + radius, 6)],
        },
        "southmost_y_m": round(center_y - radius, 6),
    }


def _candidate_id(
    family: str,
    *,
    angle_deg: float,
    straight_m: float,
    radius_m: float,
    delta1_deg: float,
    radius1_m: float,
    radius2_m: float,
    leading_straight_m: float,
) -> str:
    letter = family[0]
    return (
        f"H_{letter}_lead{angle_deg:.0f}_d{straight_m:.2f}_rl{radius_m:.2f}_"
        f"d1{int(delta1_deg):+d}_r1{radius1_m:.2f}_r2{radius2_m:.2f}_"
        f"s{leading_straight_m:.2f}_{FIXED_ENDPOINT_ID}"
    )


def _build_candidate(
    inputs: SearchInputs,
    *,
    family: str,
    endpoint_id: str,
    angle_deg: float,
    straight_m: float,
    lead_radius_m: float,
    delta1_deg: float,
    radius1_m: float,
    radius2_m: float,
    leading_straight_m: float,
) -> tuple[Optional[AlternativeCandidate], Optional[str]]:
    start = _start_pose(inputs)
    endpoint = _endpoint(inputs, endpoint_id)
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    min_radius = inputs.w6.min_legal_radius_m
    if radius1_m + _EPS < min_radius or radius2_m + _EPS < min_radius:
        return None, "sweep_radius_below_minimum"
    try:
        lead, lead_end = build_eastward_lead(
            start,
            angle_deg=angle_deg,
            straight_m=straight_m,
            radius_m=lead_radius_m,
            min_radius_m=min_radius,
        )
    except ValueError as error:
        return None, f"lead:{error}"
    if lead_end.x - start.x <= _EPS:
        return None, "lead_is_not_eastward"

    delta1 = math.radians(delta1_deg)
    delta2 = math.radians(LEAD_SWEEP_TOTAL_HEADING_DEG) - delta1
    sweep, error = solve_lal_lal(
        lead_end,
        target,
        leading_straight_m=leading_straight_m,
        radius1_m=radius1_m,
        delta1_rad=delta1,
        radius2_m=radius2_m,
        delta2_rad=delta2,
        family="LALAL_RL",
    )
    if sweep is None:
        return None, f"sweep:{error}"

    primitives = tuple(lead) + sweep.primitives
    geometry = report_lead_sweep_geometry(primitives)
    candidate = AlternativeCandidate(
        candidate_id=_candidate_id(
            family,
            angle_deg=angle_deg,
            straight_m=straight_m,
            radius_m=lead_radius_m,
            delta1_deg=delta1_deg,
            radius1_m=radius1_m,
            radius2_m=radius2_m,
            leading_straight_m=leading_straight_m,
        ),
        search_family=family,
        family_word="RL",
        endpoint_id=endpoint_id,
        target=target,
        primitives=primitives,
        parameters={
            "lead_angle_deg": angle_deg,
            "lead_straight_m": straight_m,
            "lead_radius_m": lead_radius_m,
            "lead_displacement": _lead_displacement(start, lead_end),
            "lead_end_pose": lead_end.to_metadata(),
            "delta1_deg": delta1_deg,
            "delta2_deg": round(math.degrees(delta2), 6),
            "radius1_m": radius1_m,
            "radius2_m": radius2_m,
            "leading_straight_m": leading_straight_m,
            "total_sweep_heading_deg": LEAD_SWEEP_TOTAL_HEADING_DEG,
            "sweep_geometry": geometry,
        },
        generation_notes=(
            "fixed_start_endpoint_target",
            "analytic_primitives_only",
            "eastward_lead_before_long_arc",
        ),
    )
    return candidate, None


def _grid() -> tuple[tuple, ...]:
    """Return the bounded deterministic parameter grid for the three families."""

    grid: list[tuple] = []

    # Family A: the unchanged 03G reference sweep behind an arc lead.
    for angle in (5.0, 10.0, 15.0, 20.0, 25.0):
        grid.append((FAMILY_A, angle, 0.0, 3.0, -35.0, 4.5, 3.0, 0.0))
    for angle in (10.0, 15.0, 20.0):
        grid.append((FAMILY_A, angle, 0.5, 3.0, -35.0, 4.5, 3.0, 0.0))

    # Family B: lead plus a delayed first arc (leading straight and/or angle).
    for angle in (10.0, 15.0):
        for delta1 in (-30.0, -35.0, -40.0):
            for leading in (0.5, 1.0):
                grid.append(
                    (FAMILY_B, angle, 0.0, 3.0, delta1, 4.5, 3.0, leading)
                )

    # Family C: lead plus a modified sweep-to-endpoint connection (radius).
    for angle in (10.0, 15.0, 20.0):
        for radius2 in (3.2, 3.5):
            grid.append(
                (FAMILY_C, angle, 0.0, 3.0, -35.0, 4.5, radius2, 0.0)
            )
    for angle in (10.0, 15.0):
        for radius1 in (4.0, 5.0):
            grid.append(
                (FAMILY_C, angle, 0.0, 3.0, -35.0, radius1, 3.0, 0.0)
            )
    return tuple(grid)


def generate_eastward_sweep_candidates(
    inputs: SearchInputs,
    *,
    endpoint_id: str = FIXED_ENDPOINT_ID,
) -> tuple[list[AlternativeCandidate], dict]:
    """Generate the bounded, deterministic eastward-sweep candidate set."""

    if endpoint_id != FIXED_ENDPOINT_ID:
        raise ValueError("this bounded search fixes a single pre-entry endpoint")
    candidates: list[AlternativeCandidate] = []
    failures: dict[str, int] = {}
    attempts = 0
    for (
        family,
        angle,
        straight,
        lead_radius,
        delta1,
        radius1,
        radius2,
        leading,
    ) in _grid():
        attempts += 1
        candidate, error = _build_candidate(
            inputs,
            family=family,
            endpoint_id=endpoint_id,
            angle_deg=angle,
            straight_m=straight,
            lead_radius_m=lead_radius,
            delta1_deg=delta1,
            radius1_m=radius1,
            radius2_m=radius2,
            leading_straight_m=leading,
        )
        if candidate is None:
            key = f"{family[0]}:{error}"
            failures[key] = failures.get(key, 0) + 1
            continue
        candidates.append(candidate)
    deduped = {candidate.candidate_id: candidate for candidate in candidates}
    ordered = [deduped[key] for key in sorted(deduped)]
    if len(ordered) > MAX_CANDIDATES:
        raise ValueError(
            f"generated {len(ordered)} candidates, above the bound {MAX_CANDIDATES}"
        )
    metadata = {
        "attempt_count": attempts,
        "generated_count": len(ordered),
        "generation_failures": dict(sorted(failures.items())),
        "families": dict(
            sorted(
                (
                    family,
                    sum(1 for item in ordered if item.search_family == family),
                )
                for family in FAMILIES
            )
        ),
    }
    return ordered, metadata


def task_input_fingerprint(inputs: SearchInputs) -> dict[str, Any]:
    """Return the fixed task geometry shared by every candidate."""

    w6 = inputs.w6
    endpoint = _endpoint(inputs, FIXED_ENDPOINT_ID)
    return {
        "start_pose": w6.start.to_metadata(),
        "target_center_xy_m": [round(value, 6) for value in w6.target_center_xy],
        "target_heading_rad": round(w6.target_heading_rad, 9),
        "fixed_endpoint": {
            "endpoint_id": endpoint.endpoint_id,
            "x_m": round(endpoint.x, 6),
            "y_m": round(endpoint.y, 6),
            "yaw_rad": round(endpoint.yaw_rad, 9),
            "standoff_m": round(endpoint.standoff_m, 6),
            "lateral_m": round(endpoint.lateral_m, 6),
        },
        "footprint": w6.footprint.to_metadata(),
        "alignment_tolerances": w6.tolerances.to_metadata(),
        "wheelbase_m": round(w6.wheelbase_m, 6),
        "max_steer_deg": round(math.degrees(w6.max_steer_rad), 6),
        "min_legal_radius_m": round(w6.min_legal_radius_m, 6),
        "cell_grid": inputs.cells.to_metadata(),
        "source_hashes": dict(sorted(inputs.source_hashes.items())),
        "evidence_dir": str(w6.evidence_dir),
    }
