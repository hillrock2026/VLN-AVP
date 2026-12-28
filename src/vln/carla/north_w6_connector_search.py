"""Bounded analytic connector search for the w6 North Strip scene.

This is an offline feasibility study. It generates forward-only paths made of
straight lines and constant-curvature arcs from the measured w6 start to the
15 alignment-tolerance poses around the bay centre. Every primitive is
analytic: a line is generated from its length and heading, and an arc is
generated from a signed radius and a signed heading change. No arbitrary
polyline is used to pretend to be a kinematic path.

Validation uses the existing ``Footprint`` and ``footprint_obstacle_clearance``
helpers from the w6 reassessment, plus the measured 0.20 m corridor cells from
CAP-12-03-07-03-03-03A. A footprint is only accepted when every 0.20 m cell it
intersects is ``KNOWN_CLEAR_AT_TESTED_QUERY``. ``UNKNOWN`` cells and the
UNKNOWN obstacle envelope are never treated as clear.

The search is deliberately finite. It does not claim global completeness, and
it does not claim that curvature steps at line/arc joints are executable by the
production controller. It only reports ``FEASIBLE_UNDER_KNOWN_GEOMETRY`` when a
candidate passes the stated geometric, kinematic and clearance checks.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

from vln.carla.north_strip_w6_reassessment import (
    W6Inputs,
    footprint_boundary_clearance,
    footprint_obstacle_clearance,
    load_evidence,
)
from vln.carla.route_control import MAX_STEER_EFF, STEER_COMMAND_LIMIT
from vln.carla.target_slot_geometry import NORTH_STRIP_CANDIDATE
from vln.carla.target_slot_usability import assess_north_strip_usability

__all__ = [
    "CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY",
    "CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY",
    "CLASS_UNKNOWN",
    "COMMANDABLE_STEER_LIMIT_DEG",
    "DEFAULT_CORRIDOR_EVIDENCE_DIR",
    "DEFAULT_REASSESSMENT_EVIDENCE_DIR",
    "GEARS",
    "GEAR_FORWARD",
    "GEAR_REVERSE",
    "CellGrid",
    "Pose2D",
    "Primitive",
    "PathCandidate",
    "SearchConfig",
    "SearchInputs",
    "CandidateEvaluation",
    "SearchResult",
    "load_cell_grid",
    "load_search_inputs",
    "line_primitive",
    "arc_primitive",
    "sample_primitives",
    "solve_lal",
    "solve_lal_lal",
    "evaluate_candidate",
    "run_search",
]

_REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_CORRIDOR_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-03a" / "run-01"
)
DEFAULT_REASSESSMENT_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-02" / "run-01"
)
DEFAULT_INVENTORY_EVIDENCE_DIR = (
    _REPO_ROOT / "docs" / "evidence" / "cap-12-03-07-03-03-01" / "run-01"
)

CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY = "FEASIBLE_UNDER_KNOWN_GEOMETRY"
CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY = "INFEASIBLE_WITHIN_SEARCHED_FAMILY"
CLASS_UNKNOWN = "UNKNOWN"
#: Effective steering limit the production command laws can actually request:
#: every controller clamps its normalized command to
#: ``STEER_COMMAND_LIMIT`` of ``MAX_STEER_EFF``, so an arc needing more than
#: this wheel angle cannot be commanded without saturation. The evaluator
#: enforces ``min(w6.max_steer_rad, this)`` -- it can only tighten a scene's
#: model limit, never widen the commandable limit.
COMMANDABLE_STEER_LIMIT_DEG = (
    math.degrees(MAX_STEER_EFF) * STEER_COMMAND_LIMIT
)
CLASSIFICATIONS = frozenset(
    {
        CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
        CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY,
        CLASS_UNKNOWN,
    }
)

STATUS_CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
STATUS_KNOWN = "KNOWN_OBSTACLE"
STATUS_UNKNOWN = "UNKNOWN"
GEAR_FORWARD = "FORWARD"
GEAR_REVERSE = "REVERSE"
GEARS = frozenset({GEAR_FORWARD, GEAR_REVERSE})
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _distance(a: "Pose2D", b: "Pose2D") -> float:
    return math.hypot(a.x - b.x, a.y - b.y)


def _cross(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[1] - a[1] * b[0]


def _dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw_rad: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "x", _finite(self.x, "x"))
        object.__setattr__(self, "y", _finite(self.y, "y"))
        object.__setattr__(self, "yaw_rad", _finite(self.yaw_rad, "yaw_rad"))

    def to_metadata(self) -> dict:
        return {
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "yaw_deg": round(math.degrees(self.yaw_rad), 6),
        }


@dataclass(frozen=True)
class Primitive:
    kind: str
    start: Pose2D
    end: Pose2D
    length_m: float
    signed_curvature_1pm: float
    radius_m: Optional[float]
    delta_psi_rad: float
    #: Motion direction. The geometric path is identical for both gears; the
    #: gear only says whether the vehicle drives it forwards or backwards.
    gear: str = GEAR_FORWARD

    def __post_init__(self) -> None:
        if self.kind not in ("LINE", "ARC"):
            raise ValueError(f"unknown primitive kind {self.kind!r}")
        if self.gear not in GEARS:
            raise ValueError(f"unknown gear {self.gear!r}")
        _finite(self.length_m, "length_m")
        _finite(self.signed_curvature_1pm, "signed_curvature_1pm")
        _finite(self.delta_psi_rad, "delta_psi_rad")
        if self.length_m <= 0.0:
            raise ValueError("primitive length must be positive")
        if self.kind == "LINE":
            if abs(self.signed_curvature_1pm) > _EPS:
                raise ValueError("a line must have zero curvature")
            if self.radius_m is not None:
                raise ValueError("a line must not have a radius")
            if abs(self.delta_psi_rad) > _EPS:
                raise ValueError("a line must not change heading")
        else:
            if self.radius_m is None or self.radius_m <= 0.0:
                raise ValueError("an arc needs a positive radius")
            if abs(self.signed_curvature_1pm) <= _EPS:
                raise ValueError("an arc needs non-zero curvature")
            if abs(self.length_m - abs(self.delta_psi_rad) * self.radius_m) > 1e-7:
                raise ValueError("arc length does not match radius and heading change")

    def required_steer_deg(self, wheelbase_m: float) -> float:
        return math.degrees(
            math.atan(wheelbase_m * abs(self.signed_curvature_1pm))
        )

    @property
    def direction(self) -> str:
        """World path turn (left/right), independent of gear."""

        if self.kind == "LINE":
            return "STRAIGHT"
        return "LEFT" if self.delta_psi_rad > 0.0 else "RIGHT"

    @property
    def steer_direction(self) -> str:
        """Steering direction in the forward-driving convention."""

        if self.kind == "LINE":
            return "STRAIGHT"
        return "LEFT" if self.signed_curvature_1pm > 0.0 else "RIGHT"

    def to_metadata(self) -> dict:
        return {
            "kind": self.kind,
            "direction": self.direction,
            "steer_direction": self.steer_direction,
            "gear": self.gear,
            "start": self.start.to_metadata(),
            "end": self.end.to_metadata(),
            "length_m": round(self.length_m, 6),
            "signed_curvature_1pm": round(self.signed_curvature_1pm, 9),
            "radius_m": None if self.radius_m is None else round(self.radius_m, 6),
            "delta_psi_deg": round(math.degrees(self.delta_psi_rad), 6),
        }


def line_primitive(
    start: Pose2D, length_m: float, *, gear: str = GEAR_FORWARD
) -> Primitive:
    length = _finite(length_m, "length_m")
    if length <= _EPS:
        raise ValueError("line length must be positive")
    if gear not in GEARS:
        raise ValueError(f"unknown gear {gear!r}")
    sign = 1.0 if gear == GEAR_FORWARD else -1.0
    cosine, sine = math.cos(start.yaw_rad), math.sin(start.yaw_rad)
    end = Pose2D(
        start.x + sign * cosine * length,
        start.y + sign * sine * length,
        start.yaw_rad,
    )
    return Primitive(
        kind="LINE",
        start=start,
        end=end,
        length_m=length,
        signed_curvature_1pm=0.0,
        radius_m=None,
        delta_psi_rad=0.0,
        gear=gear,
    )


def arc_primitive(
    start: Pose2D,
    radius_m: float,
    delta_psi_rad: float,
    *,
    gear: str = GEAR_FORWARD,
) -> Primitive:
    """Constant-curvature arc.

    ``delta_psi_rad`` is the **actual world heading change**.  For reverse
    motion the caller passes the opposite sign of the steering input, because
    a left-steering car driving backwards turns clockwise.  The stored
    ``signed_curvature_1pm`` is always the forward-driving steering curvature,
    so ``required_steer_deg`` is gear-independent.
    """

    radius = _finite(radius_m, "radius_m")
    delta = _finite(delta_psi_rad, "delta_psi_rad")
    if gear not in GEARS:
        raise ValueError(f"unknown gear {gear!r}")
    if radius <= 0.0:
        raise ValueError("arc radius must be positive")
    if abs(delta) <= _EPS:
        raise ValueError("arc heading change must be non-zero")
    signed_radius = radius if delta > 0.0 else -radius
    center_x = start.x - signed_radius * math.sin(start.yaw_rad)
    center_y = start.y + signed_radius * math.cos(start.yaw_rad)
    offset_x = start.x - center_x
    offset_y = start.y - center_y
    cosine, sine = math.cos(delta), math.sin(delta)
    end = Pose2D(
        center_x + offset_x * cosine - offset_y * sine,
        center_y + offset_x * sine + offset_y * cosine,
        _wrap(start.yaw_rad + delta),
    )
    gear_sign = 1.0 if gear == GEAR_FORWARD else -1.0
    return Primitive(
        kind="ARC",
        start=start,
        end=end,
        length_m=abs(delta) * radius,
        signed_curvature_1pm=(1.0 / radius) * (1.0 if delta > 0.0 else -1.0)
        * gear_sign,
        radius_m=radius,
        delta_psi_rad=delta,
        gear=gear,
    )


def _arc_displacement(
    start: Pose2D, radius_m: float, delta_psi_rad: float
) -> tuple[float, float]:
    signed_radius = radius_m if delta_psi_rad > 0.0 else -radius_m
    center_x = start.x - signed_radius * math.sin(start.yaw_rad)
    center_y = start.y + signed_radius * math.cos(start.yaw_rad)
    offset_x = start.x - center_x
    offset_y = start.y - center_y
    cosine, sine = math.cos(delta_psi_rad), math.sin(delta_psi_rad)
    return (
        center_x + offset_x * cosine - offset_y * sine - start.x,
        center_y + offset_x * sine + offset_y * cosine - start.y,
    )


@dataclass(frozen=True)
class PathCandidate:
    candidate_id: str
    family: str
    endpoint_id: str
    target: Pose2D
    primitives: tuple[Primitive, ...]
    generation_notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not self.primitives:
            raise ValueError("candidate needs at least one primitive")
        if self.family not in (
            "LAL",
            "LAL_LONG",
            "LALAL_RR",
            "LALAL_RL",
            "LALAL_LR",
            "LALAL_LL",
            # Label-only addition for the I-03 bounded Hybrid A* connector. The
            # evaluator never reads ``family``; no threshold or check changed.
            "HYBRID_ASTAR",
            # Label-only addition for the generic same-heading straight
            # connector family; the evaluator still audits every primitive.
            "STRAIGHT",
        ):
            raise ValueError(f"unknown family {self.family!r}")

    @property
    def path_length_m(self) -> float:
        return sum(primitive.length_m for primitive in self.primitives)

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "family": self.family,
            "endpoint_id": self.endpoint_id,
            "target": self.target.to_metadata(),
            "primitives": [primitive.to_metadata() for primitive in self.primitives],
            "path_length_m": round(self.path_length_m, 6),
            "generation_notes": list(self.generation_notes),
        }


def _finish_candidate(
    candidate_id: str,
    family: str,
    endpoint_id: str,
    target: Pose2D,
    start: Pose2D,
    primitives: list[Primitive],
    notes: Sequence[str] = (),
) -> PathCandidate:
    if not primitives:
        raise ValueError("empty primitive list")
    if _distance(primitives[0].start, start) > 1e-7:
        raise ValueError("first primitive does not start at the start pose")
    for previous, current in zip(primitives, primitives[1:]):
        if _distance(previous.end, current.start) > 1e-7:
            raise ValueError("primitive position discontinuity")
        if abs(_wrap(previous.end.yaw_rad - current.start.yaw_rad)) > 1e-7:
            raise ValueError("primitive heading discontinuity")
    if _distance(primitives[-1].end, target) > 1e-6:
        raise ValueError("candidate does not end at its target")
    if abs(_wrap(primitives[-1].end.yaw_rad - target.yaw_rad)) > 1e-6:
        raise ValueError("candidate does not end at the target heading")
    return PathCandidate(
        candidate_id=candidate_id,
        family=family,
        endpoint_id=endpoint_id,
        target=target,
        primitives=tuple(primitives),
        generation_notes=tuple(notes),
    )


def solve_lal(
    start: Pose2D,
    target: Pose2D,
    radius_m: float,
    *,
    turn_mode: str = "short",
) -> tuple[Optional[PathCandidate], Optional[str]]:
    """Solve a line-arc-line family with exactly one radius.

    The final straight is along the target heading. The leading straight is
    solved analytically so that the final straight's lateral offset is zero.
    """

    radius = _finite(radius_m, "radius_m")
    if radius <= 0.0:
        return None, "non_positive_radius"
    if turn_mode not in ("short", "long"):
        raise ValueError("turn_mode must be 'short' or 'long'")
    short_delta = _wrap(target.yaw_rad - start.yaw_rad)
    if turn_mode == "long":
        if abs(short_delta) <= _EPS:
            return None, "long_turn_not_defined_for_aligned_headings"
        delta = (
            short_delta + 2.0 * math.pi
            if short_delta < 0.0
            else short_delta - 2.0 * math.pi
        )
    else:
        delta = short_delta
    if abs(delta) <= _EPS:
        along = (
            (target.x - start.x) * math.cos(start.yaw_rad)
            + (target.y - start.y) * math.sin(start.yaw_rad)
        )
        lateral = _cross(
            (math.cos(start.yaw_rad), math.sin(start.yaw_rad)),
            (target.x - start.x, target.y - start.y),
        )
        if along < -_EPS:
            return None, "target_behind_start"
        if abs(lateral) > 1e-6:
            return None, "lateral_offset_without_turn"
        return (
            _finish_candidate(
                f"LAL_R{radius:.3f}",
                "LAL",
                "",
                target,
                start,
                [line_primitive(start, along)],
            ),
            None,
        )

    displacement = _arc_displacement(start, radius, delta)
    u0 = (math.cos(start.yaw_rad), math.sin(start.yaw_rad))
    u2 = (math.cos(target.yaw_rad), math.sin(target.yaw_rad))
    denominator = _cross(u2, u0)
    if abs(denominator) <= 1e-12:
        return None, "parallel_headings_without_lateral_solution"
    d1 = _cross(
        u2,
        (
            target.x - start.x - displacement[0],
            target.y - start.y - displacement[1],
        ),
    ) / denominator
    if d1 < -1e-7:
        return None, "negative_leading_straight"
    if d1 < 0.0:
        d1 = 0.0
    p1 = Pose2D(
        start.x + u0[0] * d1,
        start.y + u0[1] * d1,
        start.yaw_rad,
    )
    arc = arc_primitive(p1, radius, delta)
    d3 = _dot(u2, (target.x - arc.end.x, target.y - arc.end.y))
    if d3 < -1e-7:
        return None, "negative_final_straight"
    if d3 < 0.0:
        d3 = 0.0
    primitives: list[Primitive] = []
    if d1 > _EPS:
        primitives.append(line_primitive(start, d1))
    primitives.append(arc)
    if d3 > _EPS:
        primitives.append(line_primitive(arc.end, d3))
    return _finish_candidate("LAL", "LAL", "", target, start, primitives), None


def solve_lal_lal(
    start: Pose2D,
    target: Pose2D,
    *,
    leading_straight_m: float,
    radius1_m: float,
    delta1_rad: float,
    radius2_m: float,
    delta2_rad: float,
    family: str,
) -> tuple[Optional[PathCandidate], Optional[str]]:
    """Solve a line-arc-line-arc-line family analytically.

    The two arc angles are fixed by the family grid and must sum to the target
    heading change. The middle straight is solved so that the final straight is
    exactly on the target heading line; the final straight is then solved for
    the remaining longitudinal distance.
    """

    d1 = _finite(leading_straight_m, "leading_straight_m")
    radius1 = _finite(radius1_m, "radius1_m")
    radius2 = _finite(radius2_m, "radius2_m")
    delta1 = _finite(delta1_rad, "delta1_rad")
    delta2 = _finite(delta2_rad, "delta2_rad")
    if min(d1, radius1, radius2) < 0.0:
        return None, "negative_parameter"
    if radius1 <= 0.0 or radius2 <= 0.0:
        return None, "non_positive_radius"
    if abs(delta1) <= _EPS or abs(delta2) <= _EPS:
        return None, "zero_arc_angle"
    total = _wrap(target.yaw_rad - start.yaw_rad)
    if abs(_wrap(delta1 + delta2 - total)) > 1e-7:
        return None, "arc_angles_do_not_match_target_heading"

    primitives: list[Primitive] = []
    cursor = start
    if d1 > _EPS:
        first = line_primitive(start, d1)
        primitives.append(first)
        cursor = first.end
    arc1 = arc_primitive(cursor, radius1, delta1)
    primitives.append(arc1)
    after_arc1 = arc1.end
    u1 = (math.cos(after_arc1.yaw_rad), math.sin(after_arc1.yaw_rad))
    u2 = (math.cos(target.yaw_rad), math.sin(target.yaw_rad))
    displacement2 = _arc_displacement(after_arc1, radius2, delta2)
    denominator = _cross(u2, u1)
    if abs(denominator) <= 1e-12:
        return None, "parallel_middle_and_final_headings"
    d2 = _cross(
        u2,
        (
            target.x - after_arc1.x - displacement2[0],
            target.y - after_arc1.y - displacement2[1],
        ),
    ) / denominator
    if d2 < -1e-7:
        return None, "negative_middle_straight"
    if d2 < 0.0:
        d2 = 0.0
    if d2 > _EPS:
        middle = line_primitive(after_arc1, d2)
        primitives.append(middle)
        after_arc1_for_arc2 = middle.end
    else:
        after_arc1_for_arc2 = after_arc1
    arc2 = arc_primitive(after_arc1_for_arc2, radius2, delta2)
    primitives.append(arc2)
    d3 = _dot(u2, (target.x - arc2.end.x, target.y - arc2.end.y))
    if d3 < -1e-7:
        return None, "negative_final_straight"
    if d3 < 0.0:
        d3 = 0.0
    if d3 > _EPS:
        primitives.append(line_primitive(arc2.end, d3))
    try:
        candidate = _finish_candidate("LALAL", family, "", target, start, primitives)
    except ValueError as error:
        return None, f"final_pose_residual:{error}"
    return candidate, None


@dataclass(frozen=True)
class CellGrid:
    origin_x: float
    origin_y: float
    step_m: float
    nx: int
    ny: int
    statuses: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.step_m <= 0.0:
            raise ValueError("cell step must be positive")
        if len(self.statuses) != self.nx * self.ny:
            raise ValueError("cell status count does not match grid size")
        for status in self.statuses:
            if status not in (STATUS_CLEAR, STATUS_KNOWN, STATUS_UNKNOWN):
                raise ValueError(f"unknown cell status {status!r}")

    def index(self, ix: int, iy: int) -> int:
        return iy * self.nx + ix

    def center(self, ix: int, iy: int) -> tuple[float, float]:
        return (
            self.origin_x + self.step_m * ix,
            self.origin_y + self.step_m * iy,
        )

    def status(self, ix: int, iy: int) -> str:
        return self.statuses[self.index(ix, iy)]

    @property
    def coverage_bounds(self) -> tuple[float, float, float, float]:
        half = 0.5 * self.step_m
        return (
            self.origin_x - half,
            self.origin_x + (self.nx - 1) * self.step_m + half,
            self.origin_y - half,
            self.origin_y + (self.ny - 1) * self.step_m + half,
        )

    def to_metadata(self) -> dict:
        return {
            "origin_xy_m": [round(self.origin_x, 6), round(self.origin_y, 6)],
            "step_m": round(self.step_m, 6),
            "nx": self.nx,
            "ny": self.ny,
            "cell_count": len(self.statuses),
            "coverage_xy_m": [round(value, 6) for value in self.coverage_bounds],
        }


def load_cell_grid(path: str | Path) -> CellGrid:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    cells = payload.get("cells")
    if not isinstance(cells, list) or not cells:
        raise ValueError("cell evidence has no cells")
    xs: dict[int, float] = {}
    ys: dict[int, float] = {}
    nx = ny = 0
    for cell in cells:
        ix, iy = int(cell["ix"]), int(cell["iy"])
        x, y = float(cell["x_m"]), float(cell["y_m"])
        if ix < 0 or iy < 0:
            raise ValueError("negative cell index")
        if ix in xs and abs(xs[ix] - x) > 1e-9:
            raise ValueError("non-uniform x coordinate for cell column")
        if iy in ys and abs(ys[iy] - y) > 1e-9:
            raise ValueError("non-uniform y coordinate for cell row")
        xs[ix], ys[iy] = x, y
        nx, ny = max(nx, ix + 1), max(ny, iy + 1)
    if len(xs) != nx or len(ys) != ny or len(cells) != nx * ny:
        raise ValueError("cell grid is not rectangular")
    ordered_x = [xs[index] for index in range(nx)]
    ordered_y = [ys[index] for index in range(ny)]
    step_x = ordered_x[1] - ordered_x[0] if nx > 1 else 0.0
    step_y = ordered_y[1] - ordered_y[0] if ny > 1 else 0.0
    if step_x <= 0.0 or step_y <= 0.0 or abs(step_x - step_y) > 1e-9:
        raise ValueError("cell grid step is not a positive uniform square")
    statuses = [STATUS_UNKNOWN] * (nx * ny)
    seen: set[tuple[int, int]] = set()
    for cell in cells:
        ix, iy = int(cell["ix"]), int(cell["iy"])
        if (ix, iy) in seen:
            raise ValueError("duplicate cell index")
        seen.add((ix, iy))
        statuses[iy * nx + ix] = str(cell["status"])
    return CellGrid(
        origin_x=ordered_x[0],
        origin_y=ordered_y[0],
        step_m=step_x,
        nx=nx,
        ny=ny,
        statuses=tuple(statuses),
    )


@dataclass(frozen=True)
class SearchInputs:
    w6: W6Inputs
    cells: CellGrid
    corridor_geometry: Mapping[str, Any]
    source_hashes: Mapping[str, str]
    center_region: Any = None
    usable_region: Any = None

    def to_metadata(self) -> dict:
        return {
            "reassessment": self.w6.to_metadata(),
            "cells": self.cells.to_metadata(),
            "corridor_geometry": {
                "required_region": self.corridor_geometry.get(
                    "required_footprint_region"
                ),
                "scan_region": self.corridor_geometry.get("scan_region"),
                "grid": self.corridor_geometry.get("grid"),
            },
            "source_hashes": dict(self.source_hashes),
        }


def load_search_inputs(
    corridor_evidence_dir: str | Path = DEFAULT_CORRIDOR_EVIDENCE_DIR,
    inventory_evidence_dir: str | Path = DEFAULT_INVENTORY_EVIDENCE_DIR,
    reassessment_evidence_dir: str | Path = DEFAULT_REASSESSMENT_EVIDENCE_DIR,
) -> SearchInputs:
    corridor_dir = Path(corridor_evidence_dir)
    inventory_dir = Path(inventory_evidence_dir)
    reassessment_dir = Path(reassessment_evidence_dir)
    cell_path = corridor_dir / "path_corridor_classification.json"
    geometry_path = corridor_dir / "corridor_geometry.json"
    obstacle_path = reassessment_dir / "obstacle_input.json"
    inventory_geometry_path = inventory_dir / "object_geometry.json"
    inventory_config_path = inventory_dir / "measurement_config.json"
    for path in (
        cell_path,
        geometry_path,
        obstacle_path,
        inventory_geometry_path,
        inventory_config_path,
    ):
        if not path.is_file():
            raise FileNotFoundError(path)
    cells = load_cell_grid(cell_path)
    geometry = json.loads(geometry_path.read_text(encoding="utf-8"))
    w6 = load_evidence(inventory_dir)
    usability = assess_north_strip_usability(NORTH_STRIP_CANDIDATE)
    source_paths = (
        cell_path,
        geometry_path,
        obstacle_path,
        inventory_geometry_path,
        inventory_config_path,
    )
    source_hashes = {
        str(path.relative_to(_REPO_ROOT)): _sha256(path)
        for path in source_paths
    }
    return SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry=geometry,
        source_hashes=source_hashes,
        center_region=usability.center_region,
        usable_region=usability.usable_region_candidate,
    )


@dataclass(frozen=True)
class SearchConfig:
    sample_step_m: float = 0.10
    lal_radii_m: tuple[float, ...] = (3.00, 3.05, 3.10, 3.15, 3.20)
    lal_turn_modes: tuple[str, ...] = ("short", "long")
    lal_lal_radii_m: tuple[float, ...] = (3.00, 3.50, 4.50, 6.00)
    lal_lal_leading_straight_m: tuple[float, ...] = (0.0, 0.50, 1.50, 2.50)
    lal_lal_angle_sets_deg: tuple[tuple[str, float, float], ...] = (
        ("LALAL_RR", -30.0, -75.0),
        ("LALAL_RR", -50.0, -55.0),
        ("LALAL_RR", -70.0, -35.0),
        ("LALAL_RL", -120.0, 15.0),
        ("LALAL_RL", -140.0, 35.0),
        ("LALAL_RL", -155.0, 50.0),
        ("LALAL_LR", 20.0, -125.0),
        ("LALAL_LR", 40.0, -145.0),
        ("LALAL_LR", 55.0, -160.0),
        ("LALAL_LL", 105.0, 150.0),
        ("LALAL_LL", 127.5, 127.5),
        ("LALAL_LL", 150.0, 105.0),
    )
    # Cells covered by the ego's own collision footprint at its current (start)
    # pose are the vehicle itself, not environment obstacles. When True, the
    # connector cell audit drops UNKNOWN cells that the start-pose footprint
    # intersects (rect-rect, the same test the moving footprint uses); KNOWN
    # cells are never dropped. Default False keeps all offline/replay callers
    # byte-identical; enabled only on the live scene-derived planning path.
    ego_self_exclusion: bool = False
    #: EXP-04-WP3-B: opt-in straight-family generation. When True, a target
    #: that is ALREADY aligned with the start (same heading within the
    #: endpoint heading tolerance, on the start ray within the endpoint
    #: position tolerance, ahead along the ray) additionally gets a single
    #: straight-segment candidate. No tolerance is widened to manufacture
    #: alignment; every audit gate applies to the straight candidate
    #: unchanged. Default False keeps legacy callers byte-identical.
    straight_family: bool = False
    #: EXP-05: bounded S-curve angles/radii for the aligned-target S family
    #: (steering-excitation variants of the straight connector). Empty radii
    #: or angles disable the family.
    s_family_angles_deg: tuple[float, ...] = ()
    s_family_radii_m: tuple[float, ...] = ()
    #: Connector end-pose residual acceptance. Default 1e-6 keeps every existing
    #: analytic family byte-identical; the scene approach planner may widen it
    #: for the STRAIGHT family only, where the line cannot bend to a staging
    #: pose and the production Alignment stage measures the real pose.
    endpoint_position_tolerance_m: float = 1e-6
    endpoint_heading_tolerance_rad: float = 1e-6

    def __post_init__(self) -> None:
        _finite(self.sample_step_m, "sample_step_m")
        if not 0.02 <= self.sample_step_m <= 0.50:
            raise ValueError("sample step must be within [0.02, 0.50] m")
        for name in ("endpoint_position_tolerance_m", "endpoint_heading_tolerance_rad"):
            value = getattr(self, name)
            if not math.isfinite(float(value)) or float(value) < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        if not self.lal_radii_m:
            raise ValueError("lal radii must not be empty")
        if not self.lal_turn_modes or any(
            mode not in ("short", "long") for mode in self.lal_turn_modes
        ):
            raise ValueError("lal turn modes must be a non-empty subset of short/long")
        if not self.lal_lal_radii_m:
            raise ValueError("lal-lal radii must not be empty")
        if not self.lal_lal_leading_straight_m:
            raise ValueError("lal-lal leading distances must not be empty")
        for radius in self.lal_radii_m + self.lal_lal_radii_m:
            if radius <= 0.0:
                raise ValueError("search radii must be positive")
        for name, first, second in self.lal_lal_angle_sets_deg:
            if name not in ("LALAL_RR", "LALAL_RL", "LALAL_LR", "LALAL_LL"):
                raise ValueError(f"unknown angle-set family {name!r}")
            _finite(first, "first_angle")
            _finite(second, "second_angle")

    def to_metadata(self) -> dict:
        return {
            "sample_step_m": self.sample_step_m,
            "lal_radii_m": list(self.lal_radii_m),
            "lal_turn_modes": list(self.lal_turn_modes),
            "lal_candidate_count_per_endpoint": (
                len(self.lal_radii_m) * len(self.lal_turn_modes)
            ),
            "lal_lal_radii_m": list(self.lal_lal_radii_m),
            "lal_lal_leading_straight_m": list(self.lal_lal_leading_straight_m),
            "lal_lal_angle_sets_deg": [
                {"family": name, "delta1_deg": first, "delta2_deg": second}
                for name, first, second in self.lal_lal_angle_sets_deg
            ],
        }


@dataclass(frozen=True)
class SampledPose:
    index: int
    station_m: float
    x: float
    y: float
    yaw_rad: float
    primitive_index: int
    gear: str = GEAR_FORWARD

    def to_metadata(self, extras: Optional[Mapping[str, Any]] = None) -> dict:
        record = {
            "index": self.index,
            "station_m": round(self.station_m, 6),
            "x_m": round(self.x, 6),
            "y_m": round(self.y, 6),
            "yaw_deg": round(math.degrees(self.yaw_rad), 6),
            "primitive_index": self.primitive_index,
            "gear": self.gear,
        }
        if extras:
            record.update(extras)
        return record


def sample_primitives(
    primitives: Sequence[Primitive], step_m: float
) -> tuple[SampledPose, ...]:
    if not primitives:
        raise ValueError("no primitives to sample")
    step = _finite(step_m, "step_m")
    if step <= 0.0:
        raise ValueError("sample step must be positive")
    poses: list[SampledPose] = [
        SampledPose(
            index=0,
            station_m=0.0,
            x=primitives[0].start.x,
            y=primitives[0].start.y,
            yaw_rad=primitives[0].start.yaw_rad,
            primitive_index=0,
            gear=primitives[0].gear,
        )
    ]
    station = 0.0
    for primitive_index, primitive in enumerate(primitives):
        count = max(1, int(math.ceil(primitive.length_m / step)))
        for step_index in range(1, count + 1):
            fraction = step_index / count
            travelled = primitive.length_m * fraction
            if primitive.kind == "LINE":
                sign = 1.0 if primitive.gear == GEAR_FORWARD else -1.0
                x = (
                    primitive.start.x
                    + sign * math.cos(primitive.start.yaw_rad) * travelled
                )
                y = (
                    primitive.start.y
                    + sign * math.sin(primitive.start.yaw_rad) * travelled
                )
                yaw = primitive.start.yaw_rad
            else:
                delta = primitive.delta_psi_rad * fraction
                signed_radius = (
                    primitive.radius_m
                    if primitive.delta_psi_rad > 0.0
                    else -primitive.radius_m
                )
                center_x = (
                    primitive.start.x
                    - signed_radius * math.sin(primitive.start.yaw_rad)
                )
                center_y = (
                    primitive.start.y
                    + signed_radius * math.cos(primitive.start.yaw_rad)
                )
                offset_x = primitive.start.x - center_x
                offset_y = primitive.start.y - center_y
                cosine, sine = math.cos(delta), math.sin(delta)
                x = center_x + offset_x * cosine - offset_y * sine
                y = center_y + offset_x * sine + offset_y * cosine
                yaw = _wrap(primitive.start.yaw_rad + delta)
            station += primitive.length_m / count
            poses.append(
                SampledPose(
                    index=len(poses),
                    station_m=station,
                    x=x,
                    y=y,
                    yaw_rad=yaw,
                    primitive_index=primitive_index,
                    gear=primitive.gear,
                )
            )
    return tuple(poses)


def _footprint_cell_indices(
    cells: CellGrid,
    footprint: Any,
    x: float,
    y: float,
    yaw_rad: float,
) -> set[tuple[int, int]]:
    """Cells whose square the footprint rectangle intersects (rect-rect)."""

    corners = footprint.corners(x, y, yaw_rad)
    x_min = min(point[0] for point in corners)
    x_max = max(point[0] for point in corners)
    y_min = min(point[1] for point in corners)
    y_max = max(point[1] for point in corners)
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
    found: set[tuple[int, int]] = set()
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
                found.add((ix, iy))
    return found


def _ego_self_cells(inputs: SearchInputs, config: SearchConfig) -> frozenset[tuple[int, int]]:
    """Cells covered by the ego's own current (start) footprint, when enabled."""

    if not getattr(config, "ego_self_exclusion", False):
        return frozenset()
    w6 = inputs.w6
    start = getattr(w6, "start", None)
    if start is None:
        return frozenset()
    return frozenset(
        _footprint_cell_indices(
            inputs.cells, w6.footprint, start.x, start.y, start.yaw_rad
        )
    )


def _cell_intersection_summary(
    cells: CellGrid,
    footprint: Any,
    x: float,
    y: float,
    yaw_rad: float,
    ego_self_cells: frozenset[tuple[int, int]] = frozenset(),
) -> dict:
    corners = footprint.corners(x, y, yaw_rad)
    x_min = min(point[0] for point in corners)
    x_max = max(point[0] for point in corners)
    y_min = min(point[1] for point in corners)
    y_max = max(point[1] for point in corners)
    coverage_x0, coverage_x1, coverage_y0, coverage_y1 = cells.coverage_bounds
    outside = (
        x_min < coverage_x0 - _EPS
        or x_max > coverage_x1 + _EPS
        or y_min < coverage_y0 - _EPS
        or y_max > coverage_y1 + _EPS
    )
    if outside:
        return {
            "intersected": 0,
            "clear": 0,
            "known": 0,
            "unknown": 0,
            "ego_self": 0,
            "outside_cell_coverage": True,
        }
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
    clear = known = unknown = ego_self = 0
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            center_x, center_y = cells.center(ix, iy)
            cell_corners = (
                (center_x - half, center_y - half),
                (center_x + half, center_y - half),
                (center_x + half, center_y + half),
                (center_x - half, center_y + half),
            )
            if not _convex_rectangles_intersect(cell_corners, corners, axes):
                continue
            status = cells.status(ix, iy)
            if status == STATUS_KNOWN:
                known += 1
            elif status == STATUS_UNKNOWN:
                if (ix, iy) in ego_self_cells:
                    ego_self += 1
                else:
                    unknown += 1
            else:
                clear += 1
    return {
        "intersected": clear + known + unknown + ego_self,
        "clear": clear,
        "known": known,
        "unknown": unknown,
        "ego_self": ego_self,
        "outside_cell_coverage": False,
    }


def _convex_rectangles_intersect(
    first: Sequence[tuple[float, float]],
    second: Sequence[tuple[float, float]],
    axes: Sequence[tuple[float, float]],
) -> bool:
    for axis_x, axis_y in axes:
        first_projection = [
            point[0] * axis_x + point[1] * axis_y for point in first
        ]
        second_projection = [
            point[0] * axis_x + point[1] * axis_y for point in second
        ]
        if max(first_projection) < min(second_projection) - _EPS:
            return False
        if max(second_projection) < min(first_projection) - _EPS:
            return False
    return True


def _dedupe(values: Iterable[str]) -> tuple[str, ...]:
    return tuple(dict.fromkeys(values))


@dataclass(frozen=True)
class CandidateEvaluation:
    candidate: PathCandidate
    classification: str
    hard_failures: tuple[str, ...]
    unknown_reasons: tuple[str, ...]
    start_position_error_m: float
    start_heading_error_deg: float
    target_position_error_m: float
    target_longitudinal_error_m: float
    target_lateral_error_m: float
    target_heading_error_deg: float
    path_length_m: float
    sample_count: int
    sample_step_m: float
    max_required_steer_deg: float
    steering_margin_deg: float
    min_arc_radius_m: Optional[float]
    min_known_clearance_m: Optional[float]
    min_known_obstacle_id: Optional[str]
    min_unknown_clearance_m: Optional[float]
    min_unknown_obstacle_id: Optional[str]
    min_boundary_clearance_m: Optional[float]
    min_boundary_id: Optional[str]
    worst_known_pose: Optional[Mapping[str, Any]]
    worst_boundary_pose: Optional[Mapping[str, Any]]
    unknown_pose_count: int
    known_cell_pose_count: int
    footprint_outside_cell_coverage_poses: int
    east_visual_boundary_crossed_poses: int
    max_footprint_x_m: float
    curvature_step_deg: float
    max_primitive_position_gap_m: float
    max_primitive_heading_gap_deg: float
    poses: tuple[Mapping[str, Any], ...] = ()
    notes: tuple[str, ...] = ()

    def to_metadata(self, include_poses: bool = False) -> dict:
        record = {
            "candidate_id": self.candidate.candidate_id,
            "family": self.candidate.family,
            "endpoint_id": self.candidate.endpoint_id,
            "target": self.candidate.target.to_metadata(),
            "classification": self.classification,
            "hard_failures": list(self.hard_failures),
            "unknown_reasons": list(self.unknown_reasons),
            "start_position_error_m": round(self.start_position_error_m, 9),
            "start_heading_error_deg": round(self.start_heading_error_deg, 9),
            "target_position_error_m": round(self.target_position_error_m, 9),
            "target_longitudinal_error_m": round(
                self.target_longitudinal_error_m, 9
            ),
            "target_lateral_error_m": round(self.target_lateral_error_m, 9),
            "target_heading_error_deg": round(self.target_heading_error_deg, 9),
            "path_length_m": round(self.path_length_m, 6),
            "sample_count": self.sample_count,
            "sample_step_m": self.sample_step_m,
            "max_required_steer_deg": round(self.max_required_steer_deg, 6),
            "steering_margin_deg": round(self.steering_margin_deg, 6),
            "min_arc_radius_m": (
                None if self.min_arc_radius_m is None
                else round(self.min_arc_radius_m, 6)
            ),
            "min_known_clearance_m": (
                None
                if self.min_known_clearance_m is None
                else round(self.min_known_clearance_m, 6)
            ),
            "min_known_obstacle_id": self.min_known_obstacle_id,
            "min_unknown_clearance_m": (
                None
                if self.min_unknown_clearance_m is None
                else round(self.min_unknown_clearance_m, 6)
            ),
            "min_unknown_obstacle_id": self.min_unknown_obstacle_id,
            "min_boundary_clearance_m": (
                None
                if self.min_boundary_clearance_m is None
                else round(self.min_boundary_clearance_m, 6)
            ),
            "min_boundary_id": self.min_boundary_id,
            "worst_known_pose": (
                None if self.worst_known_pose is None
                else dict(self.worst_known_pose)
            ),
            "worst_boundary_pose": (
                None if self.worst_boundary_pose is None
                else dict(self.worst_boundary_pose)
            ),
            "unknown_pose_count": self.unknown_pose_count,
            "known_cell_pose_count": self.known_cell_pose_count,
            "footprint_outside_cell_coverage_poses": (
                self.footprint_outside_cell_coverage_poses
            ),
            "east_visual_boundary_crossed_poses": (
                self.east_visual_boundary_crossed_poses
            ),
            "max_footprint_x_m": round(self.max_footprint_x_m, 6),
            "curvature_step_deg": round(self.curvature_step_deg, 6),
            "max_primitive_position_gap_m": round(
                self.max_primitive_position_gap_m, 9
            ),
            "max_primitive_heading_gap_deg": round(
                self.max_primitive_heading_gap_deg, 9
            ),
            "steering_continuity": {
                "max_joint_steer_step_deg": round(self.curvature_step_deg, 6),
                "status": (
                    "CONTINUOUS"
                    if self.curvature_step_deg <= 1e-6
                    else "DISCONTINUOUS_CURVATURE_STEP"
                ),
                "note": (
                    "geometric curvature steps at line/arc joints are not a "
                    "claim that the production controller can execute them"
                ),
            },
            "primitives": [p.to_metadata() for p in self.candidate.primitives],
            "notes": list(self.notes),
        }
        if include_poses:
            record["poses"] = list(self.poses)
        return record


def evaluate_candidate(
    inputs: SearchInputs,
    candidate: PathCandidate,
    config: SearchConfig,
    *,
    store_poses: bool = False,
    target_reference_xy: Optional[tuple[float, float]] = None,
    target_reference_heading_rad: Optional[float] = None,
    check_target_region: bool = True,
) -> CandidateEvaluation:
    w6 = inputs.w6
    footprint = w6.footprint
    tolerances = w6.tolerances
    # EXP-04-WP3-A reference unification: the planned path poses are
    # ACTOR-ORIGIN reference - the production motion loop reads the live ego
    # (actor-origin) state and drives it onto the planned poses, so the
    # nominal execution position of the vehicle geometry IS the path pose.
    # The footprint/clearance audit below therefore ALWAYS places the
    # footprint at the path pose (the WP2 "P + offset * heading" audit
    # placement was a systematic misplacement of the audited vehicle and is
    # removed). The declared origin-to-rear-axle offset applies ONLY to the
    # steering-demand gate: the origin cannot follow an arc of curvature k
    # without a larger rear-axle curvature k/sqrt(1-(d*k)^2), so the
    # classic atan(L*k) demand would understate the real command (the
    # EXP-02 root cause). None/0 keeps the classic rear-referenced demand
    # for legacy callers (byte-identical behaviour).
    vehicle_origin_offset = getattr(w6, "vehicle_origin_offset_m", None)
    if vehicle_origin_offset is None:
        vehicle_origin_offset = 0.0
    ego_self_cells = _ego_self_cells(inputs, config)
    hard_failures: list[str] = []
    unknown_reasons: list[str] = []

    start_pose = candidate.primitives[0].start
    start_position_error = math.hypot(
        start_pose.x - w6.start.x, start_pose.y - w6.start.y
    )
    start_heading_error = abs(
        math.degrees(_wrap(start_pose.yaw_rad - w6.start.yaw_rad))
    )
    if start_position_error > 1e-6:
        hard_failures.append("start_position_error")
    if start_heading_error > 1e-6:
        hard_failures.append("start_heading_error")

    target = candidate.target
    reference_x, reference_y = (
        w6.target_center_xy
        if target_reference_xy is None
        else target_reference_xy
    )
    reference_heading = (
        w6.target_heading_rad
        if target_reference_heading_rad is None
        else target_reference_heading_rad
    )
    dx = target.x - reference_x
    dy = target.y - reference_y
    forward = (
        math.cos(reference_heading),
        math.sin(reference_heading),
    )
    left = (-math.sin(reference_heading), math.cos(reference_heading))
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    target_position_error = math.hypot(dx, dy)
    target_heading_error = abs(
        math.degrees(_wrap(target.yaw_rad - reference_heading))
    )
    if abs(longitudinal) > tolerances.longitudinal_m + _EPS:
        hard_failures.append("target_longitudinal_error_exceeds_tolerance")
    if abs(lateral) > tolerances.lateral_m + _EPS:
        hard_failures.append("target_lateral_error_exceeds_tolerance")
    if target_heading_error > tolerances.heading_deg + _EPS:
        hard_failures.append("target_heading_error_exceeds_tolerance")

    if (
        check_target_region
        and inputs.center_region is not None
        and inputs.usable_region is not None
    ):
        if not inputs.center_region.contains_point(target.x, target.y):
            hard_failures.append("target_outside_center_region")
        if not all(
            inputs.usable_region.contains_point(px, py)
            for px, py in footprint.corners(
                target.x, target.y, target.yaw_rad
            )
        ):
            hard_failures.append("target_footprint_outside_usable_region")

    max_position_gap = 0.0
    max_heading_gap_deg = 0.0
    for previous, current in zip(
        candidate.primitives, candidate.primitives[1:]
    ):
        position_gap = _distance(previous.end, current.start)
        heading_gap = abs(
            math.degrees(_wrap(previous.end.yaw_rad - current.start.yaw_rad))
        )
        max_position_gap = max(max_position_gap, position_gap)
        max_heading_gap_deg = max(max_heading_gap_deg, heading_gap)
        if position_gap > 1e-7:
            hard_failures.append("primitive_position_discontinuity")
        if heading_gap > 1e-7:
            hard_failures.append("primitive_heading_discontinuity")
    if _distance(candidate.primitives[-1].end, target) > (
        config.endpoint_position_tolerance_m + _EPS
    ):
        hard_failures.append("candidate_endpoint_residual_position")
    if (
        abs(_wrap(candidate.primitives[-1].end.yaw_rad - target.yaw_rad))
        > config.endpoint_heading_tolerance_rad + _EPS
    ):
        hard_failures.append("candidate_endpoint_residual_heading")

    max_steer_deg = 0.0
    min_radius: Optional[float] = None
    # CAP-SIM-LOOP-18-WP1: the hard steering gate is the effective commandable
    # limit (MAX_STEER_EFF * STEER_COMMAND_LIMIT = 40.5 deg), because the
    # production Pure-Pursuit/parking command laws clamp the normalized steer
    # command at STEER_COMMAND_LIMIT; a path needing more than this cannot be
    # tracked without command saturation. A scene-provided max_steer_rad below
    # the commandable limit still rules.
    steering_cap_deg = min(
        math.degrees(w6.max_steer_rad), COMMANDABLE_STEER_LIMIT_DEG
    )

    def _origin_tracking_steer_deg(primitive) -> float:
        """Rear-axle steering demand for the ORIGIN to track ``primitive``.

        The path poses are actor-origin reference (the production motion
        loop drives the vehicle origin onto them). An origin arc of
        curvature ``k`` needs the rear axle to follow the rigid-body
        curvature ``k / sqrt(1 - (d*k)^2)`` (EXP-03/WP3-A), so the demand is
        ``atan(L * k / sqrt(1 - (d*k)^2))``. ``d == 0`` degenerates to the
        classic rear-referenced ``atan(L*k)`` (legacy callers). An arc
        radius below the origin offset cannot be followed at any rear
        steering and returns infinity (fail-closed at the gate below).
        """

        base = primitive.required_steer_deg(w6.wheelbase_m)
        if vehicle_origin_offset > 0.0 and primitive.radius_m is not None:
            k = 1.0 / primitive.radius_m
            radical = 1.0 - (vehicle_origin_offset * k) ** 2
            if radical <= 1e-9:
                return float("inf")
            return math.degrees(
                math.atan(w6.wheelbase_m * k / math.sqrt(radical))
            )
        return base

    for primitive in candidate.primitives:
        steer = _origin_tracking_steer_deg(primitive)
        max_steer_deg = max(max_steer_deg, steer)
        if primitive.radius_m is not None:
            min_radius = (
                primitive.radius_m
                if min_radius is None
                else min(min_radius, primitive.radius_m)
            )
        if steer > steering_cap_deg + _EPS:
            hard_failures.append(
                "steering_limit_exceeded:"
                f"{steer:.3f}deg>"
                f"{steering_cap_deg:.3f}deg"
            )
    curvature_step = 0.0
    previous_steer = 0.0
    for primitive in candidate.primitives:
        current_steer = _origin_tracking_steer_deg(primitive)
        curvature_step = max(
            curvature_step, abs(current_steer - previous_steer)
        )
        previous_steer = current_steer
    curvature_step = max(curvature_step, abs(previous_steer))

    poses = sample_primitives(candidate.primitives, config.sample_step_m)
    min_known: Optional[float] = None
    min_known_id: Optional[str] = None
    worst_known_pose: Optional[dict] = None
    min_unknown: Optional[float] = None
    min_unknown_id: Optional[str] = None
    min_boundary: Optional[float] = None
    min_boundary_id: Optional[str] = None
    worst_boundary_pose: Optional[dict] = None
    unknown_pose_count = 0
    known_cell_pose_count = 0
    outside_coverage_poses = 0
    east_crossed_poses = 0
    max_footprint_x = -float("inf")
    pose_records: list[dict] = []

    for pose in poses:
        # EXP-04-WP3-A: the footprint audit places the vehicle geometry AT
        # the path pose - the nominal execution position (the controller
        # drives the actor origin onto the planned poses). The former
        # "pose + offset * heading" placement audited a position the real
        # vehicle never occupies and is removed.
        cell_summary = _cell_intersection_summary(
            inputs.cells, footprint, pose.x, pose.y, pose.yaw_rad, ego_self_cells
        )
        pose_status = "CLEAR"
        pose_unknown: list[str] = []
        if cell_summary["outside_cell_coverage"]:
            outside_coverage_poses += 1
            pose_status = STATUS_UNKNOWN
            pose_unknown.append("footprint_outside_cell_coverage")
        if cell_summary["known"]:
            known_cell_pose_count += 1
            pose_status = STATUS_KNOWN
            hard_failures.append("footprint_intersects_known_obstacle_cell")
        if cell_summary["unknown"]:
            pose_status = STATUS_UNKNOWN
            pose_unknown.append("footprint_intersects_unknown_cell")
        if cell_summary["intersected"] == 0:
            pose_status = STATUS_UNKNOWN
            pose_unknown.append("no_cell_intersection")
        if pose_status == STATUS_UNKNOWN:
            unknown_pose_count += 1
            unknown_reasons.extend(pose_unknown)

        pose_min_known = None
        pose_min_known_id = None
        for obstacle in w6.known_obstacles:
            distance, _ = footprint_obstacle_clearance(
                pose.x,
                pose.y,
                pose.yaw_rad,
                footprint,
                obstacle.polygon,
            )
            if pose_min_known is None or distance < pose_min_known:
                pose_min_known = distance
                pose_min_known_id = obstacle.object_id
            if min_known is None or distance < min_known:
                min_known = distance
                min_known_id = obstacle.object_id
                worst_known_pose = {
                    "pose_index": pose.index,
                    "station_m": round(pose.station_m, 6),
                    "x_m": round(pose.x, 6),
                    "y_m": round(pose.y, 6),
                    "yaw_deg": round(math.degrees(pose.yaw_rad), 6),
                    "obstacle_id": obstacle.object_id,
                    "clearance_m": round(distance, 6),
                }
            if distance + _EPS < tolerances.obstacle_clearance_m:
                hard_failures.append(
                    f"obstacle_clearance_below_required:{obstacle.object_id}"
                )
        for obstacle in w6.unknown_obstacles:
            distance, _ = footprint_obstacle_clearance(
                pose.x,
                pose.y,
                pose.yaw_rad,
                footprint,
                obstacle.polygon,
            )
            if min_unknown is None or distance < min_unknown:
                min_unknown = distance
                min_unknown_id = obstacle.object_id
            if distance + _EPS < tolerances.obstacle_clearance_m:
                unknown_reasons.append(
                    f"unknown_obstacle_clearance_below_required:"
                    f"{obstacle.object_id}"
                )
        wheel_distance = footprint_obstacle_clearance(
            pose.x,
            pose.y,
            pose.yaw_rad,
            footprint,
            w6.wheel_stop_polygon,
        )[0]
        west_distance = footprint_boundary_clearance(
            pose.x,
            pose.y,
            pose.yaw_rad,
            footprint,
            w6.west_wall.start,
            w6.west_wall.end,
        )
        boundary_distance = min(wheel_distance, west_distance)
        if min_boundary is None or boundary_distance < min_boundary:
            min_boundary = boundary_distance
            min_boundary_id = (
                "wheel_stop" if wheel_distance <= west_distance else "west_wall"
            )
            worst_boundary_pose = {
                "pose_index": pose.index,
                "station_m": round(pose.station_m, 6),
                "x_m": round(pose.x, 6),
                "y_m": round(pose.y, 6),
                "yaw_deg": round(math.degrees(pose.yaw_rad), 6),
                "constraint_id": min_boundary_id,
                "clearance_m": round(boundary_distance, 6),
            }
        if wheel_distance + _EPS < tolerances.obstacle_clearance_m:
            hard_failures.append("wheel_stop_clearance_below_required")
        if west_distance + _EPS < tolerances.obstacle_clearance_m:
            hard_failures.append("west_wall_clearance_below_required")

        for corner_x, _ in footprint.corners(pose.x, pose.y, pose.yaw_rad):
            max_footprint_x = max(max_footprint_x, corner_x)
        if max(
            corner_x for corner_x, _ in footprint.corners(
                pose.x, pose.y, pose.yaw_rad
            )
        ) > -3.0 + _EPS:
            east_crossed_poses += 1

        if store_poses:
            pose_records.append(
                pose.to_metadata(
                    {
                        "cell_status": pose_status,
                        "cells_intersected": cell_summary["intersected"],
                        "cells_clear": cell_summary["clear"],
                        "cells_known": cell_summary["known"],
                        "cells_unknown": cell_summary["unknown"],
                        "cells_ego_self_excluded": cell_summary["ego_self"],
                        "min_known_clearance_m": (
                            None
                            if pose_min_known is None
                            else round(pose_min_known, 6)
                        ),
                        "min_known_obstacle_id": pose_min_known_id,
                    }
                )
            )

    hard_failures = list(_dedupe(hard_failures))
    unknown_reasons = list(_dedupe(unknown_reasons))
    if hard_failures:
        classification = CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY
    elif unknown_reasons:
        classification = CLASS_UNKNOWN
    else:
        classification = CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY

    notes = list(candidate.generation_notes)
    if curvature_step > 1e-6:
        notes.append(
            "curvature step at a line/arc joint; geometry continuity does not "
            "prove controller-executable steering continuity"
        )
    if east_crossed_poses:
        notes.append(
            "footprint crosses the x=-3.0 painted/visual boundary; cells east "
            "of it are measured clear, but the boundary is not a verified curb"
        )

    return CandidateEvaluation(
        candidate=candidate,
        classification=classification,
        hard_failures=tuple(hard_failures),
        unknown_reasons=tuple(unknown_reasons),
        start_position_error_m=start_position_error,
        start_heading_error_deg=start_heading_error,
        target_position_error_m=target_position_error,
        target_longitudinal_error_m=longitudinal,
        target_lateral_error_m=lateral,
        target_heading_error_deg=target_heading_error,
        path_length_m=candidate.path_length_m,
        sample_count=len(poses),
        sample_step_m=config.sample_step_m,
        max_required_steer_deg=max_steer_deg,
        steering_margin_deg=steering_cap_deg - max_steer_deg,
        min_arc_radius_m=min_radius,
        min_known_clearance_m=min_known,
        min_known_obstacle_id=min_known_id,
        min_unknown_clearance_m=min_unknown,
        min_unknown_obstacle_id=min_unknown_id,
        min_boundary_clearance_m=min_boundary,
        min_boundary_id=min_boundary_id,
        worst_known_pose=worst_known_pose,
        worst_boundary_pose=worst_boundary_pose,
        unknown_pose_count=unknown_pose_count,
        known_cell_pose_count=known_cell_pose_count,
        footprint_outside_cell_coverage_poses=outside_coverage_poses,
        east_visual_boundary_crossed_poses=east_crossed_poses,
        max_footprint_x_m=max_footprint_x,
        curvature_step_deg=curvature_step,
        max_primitive_position_gap_m=max_position_gap,
        max_primitive_heading_gap_deg=max_heading_gap_deg,
        poses=tuple(pose_records),
        notes=tuple(notes),
    )


@dataclass(frozen=True)
class SearchResult:
    inputs: SearchInputs
    config: SearchConfig
    candidates: tuple[CandidateEvaluation, ...]
    best: Optional[CandidateEvaluation]
    best_exact_center: Optional[CandidateEvaluation]
    representative: Optional[CandidateEvaluation]
    generation_rejections: Mapping[str, int]
    classification: str
    searched_families: tuple[str, ...]

    def to_summary(self) -> dict:
        counts: dict[str, int] = {}
        family_counts: dict[str, int] = {}
        family_classifications: dict[str, dict[str, int]] = {}
        for candidate in self.candidates:
            counts[candidate.classification] = counts.get(
                candidate.classification, 0
            ) + 1
            family = candidate.candidate.family
            family_counts[family] = family_counts.get(family, 0) + 1
            bucket = family_classifications.setdefault(family, {})
            bucket[candidate.classification] = (
                bucket.get(candidate.classification, 0) + 1
            )
        return {
            "classification": self.classification,
            "generated_candidate_count": len(self.candidates),
            "classification_counts": counts,
            "family_counts": dict(sorted(family_counts.items())),
            "family_classifications": {
                key: dict(sorted(value.items()))
                for key, value in sorted(family_classifications.items())
            },
            "generation_rejection_counts": dict(
                sorted(self.generation_rejections.items())
            ),
            "searched_families": list(self.searched_families),
            "best_candidate_id": None if self.best is None else self.best.candidate.candidate_id,
            "best_endpoint_id": None if self.best is None else self.best.candidate.endpoint_id,
            "best_exact_center_candidate_id": (
                None
                if self.best_exact_center is None
                else self.best_exact_center.candidate.candidate_id
            ),
            "representative_candidate_id": (
                None
                if self.representative is None
                else self.representative.candidate.candidate_id
            ),
        }


def _candidate_sort_key(candidate: CandidateEvaluation) -> tuple:
    return (
        -candidate.steering_margin_deg,
        -(candidate.min_known_clearance_m or -1.0),
        candidate.path_length_m,
        candidate.candidate.candidate_id,
    )


def run_search(
    inputs: SearchInputs,
    config: Optional[SearchConfig] = None,
) -> SearchResult:
    config = config or SearchConfig()
    w6 = inputs.w6
    start = Pose2D(w6.start.x, w6.start.y, w6.start.yaw_rad)
    minimum_radius = w6.min_legal_radius_m
    for radius in config.lal_radii_m + config.lal_lal_radii_m:
        if radius + 1e-9 < minimum_radius:
            raise ValueError(
                f"search radius {radius} is below the legal minimum {minimum_radius}"
            )

    candidates: list[PathCandidate] = []
    rejections: dict[str, int] = {}

    def reject(key: str) -> None:
        rejections[key] = rejections.get(key, 0) + 1

    for endpoint in w6.endpoints:
        target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
        if config.straight_family:
            heading_gap = abs(_wrap(target.yaw_rad - start.yaw_rad))
            forward = (math.cos(start.yaw_rad), math.sin(start.yaw_rad))
            displacement = (target.x - start.x, target.y - start.y)
            along = _dot(forward, displacement)
            lateral = _cross(forward, displacement)
            if (
                heading_gap <= config.endpoint_heading_tolerance_rad
                and abs(lateral) <= config.endpoint_position_tolerance_m
                and along > 0.0
            ):
                candidates.append(
                    PathCandidate(
                        candidate_id=(
                            f"STRAIGHT_L{along:.3f}_{endpoint.endpoint_id}"
                        ),
                        family="STRAIGHT",
                        endpoint_id=endpoint.endpoint_id,
                        target=target,
                        primitives=(line_primitive(start, along),),
                    )
                )
                # EXP-05: bounded three-arc S variants of the aligned
                # connector: L(+a) -> R(-2a) -> L(+a) returns to the axis
                # with the original heading (mirror-symmetric, net offset
                # exactly zero), then the final straight reaches the target.
                # The Entry stage demands fresh closed-loop high-command
                # steering evidence; a pure straight exercises none and
                # forces a forward calibration maneuver that is geometrically
                # impossible at a nose-in staging. Every S goes through the
                # same audit, steering and boundary gates as any other
                # family - only the family space is widened.
                for angle_deg in config.s_family_angles_deg:
                    for radius in config.s_family_radii_m:
                        delta = math.radians(angle_deg)
                        east = 4.0 * radius * math.sin(delta)
                        # The final straight carries the coarse/fine
                        # hand-off window: the coarse stops INSIDE it (see
                        # the live staging-offset refinement), so it must be
                        # long enough to both straighten the arc-tracking
                        # residual before the stop and leave the terminal
                        # fine a straight window.
                        if east + 1.5 >= along:
                            continue
                        try:
                            arc1 = arc_primitive(start, radius, delta)
                            arc2 = arc_primitive(arc1.end, radius, -2.0 * delta)
                            arc3 = arc_primitive(arc2.end, radius, delta)
                            gap = _dot(
                                forward,
                                (target.x - arc3.end.x, target.y - arc3.end.y),
                            )
                            cross = _cross(
                                forward,
                                (target.x - arc3.end.x, target.y - arc3.end.y),
                            )
                            if (
                                gap <= 1e-6
                                or abs(cross) > config.endpoint_position_tolerance_m
                            ):
                                continue
                            primitives = [arc1, arc2, arc3]
                            if gap > _EPS:
                                primitives.append(
                                    line_primitive(arc3.end, gap)
                                )
                            candidates.append(
                                PathCandidate(
                                    candidate_id=(
                                        f"S_R{radius:.2f}_a{angle_deg:.0f}_"
                                        f"{endpoint.endpoint_id}"
                                    ),
                                    family="LALAL_RL",
                                    endpoint_id=endpoint.endpoint_id,
                                    target=target,
                                    primitives=tuple(primitives),
                                )
                            )
                        except ValueError:
                            continue
        for turn_mode in config.lal_turn_modes:
            for radius in config.lal_radii_m:
                candidate, reason = solve_lal(
                    start, target, radius, turn_mode=turn_mode
                )
                if candidate is None:
                    reject(f"lal_{turn_mode}:{reason}")
                    continue
                prefix = "LAL" if turn_mode == "short" else "LAL_LONG"
                candidate = PathCandidate(
                    candidate_id=(
                        f"{prefix}_R{radius:.2f}_{endpoint.endpoint_id}"
                    ),
                    family=prefix,
                    endpoint_id=endpoint.endpoint_id,
                    target=target,
                    primitives=candidate.primitives,
                )
                candidates.append(candidate)

        for radius1 in config.lal_lal_radii_m:
            for radius2 in config.lal_lal_radii_m:
                for leading in config.lal_lal_leading_straight_m:
                    for family, first_deg, second_deg in (
                        config.lal_lal_angle_sets_deg
                    ):
                        candidate, reason = solve_lal_lal(
                            start,
                            target,
                            leading_straight_m=leading,
                            radius1_m=radius1,
                            delta1_rad=math.radians(first_deg),
                            radius2_m=radius2,
                            delta2_rad=math.radians(second_deg),
                            family=family,
                        )
                        if candidate is None:
                            reject(f"{family.lower()}:{reason}")
                            continue
                        candidate = PathCandidate(
                            candidate_id=(
                                f"{family}_R{radius1:.2f}_{radius2:.2f}"
                                f"_d{leading:.2f}_a{first_deg:+.1f}_{second_deg:+.1f}"
                                f"_{endpoint.endpoint_id}"
                            ),
                            family=family,
                            endpoint_id=endpoint.endpoint_id,
                            target=target,
                            primitives=candidate.primitives,
                        )
                        candidates.append(candidate)

    evaluations = tuple(
        evaluate_candidate(inputs, candidate, config)
        for candidate in candidates
    )
    feasible = [
        evaluation
        for evaluation in evaluations
        if evaluation.classification == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    ]
    if feasible:
        best = min(feasible, key=_candidate_sort_key)
        overall = CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    elif any(
        evaluation.classification == CLASS_UNKNOWN for evaluation in evaluations
    ):
        best = None
        overall = CLASS_UNKNOWN
    else:
        best = None
        overall = CLASS_INFEASIBLE_WITHIN_SEARCHED_FAMILY

    exact_center = [
        evaluation
        for evaluation in feasible
        if evaluation.candidate.endpoint_id == "offline_l+0.000_t+0.000"
    ]
    best_exact = (
        min(exact_center, key=_candidate_sort_key) if exact_center else None
    )
    representative = None
    if evaluations and best is None:
        representative = min(
            evaluations,
            key=lambda item: (
                item.footprint_outside_cell_coverage_poses,
                item.unknown_pose_count,
                item.path_length_m,
                item.candidate.candidate_id,
            ),
        )
    if best is not None:
        best = evaluate_candidate(
            inputs, best.candidate, config, store_poses=True
        )
    if best_exact is not None:
        best_exact = evaluate_candidate(
            inputs, best_exact.candidate, config, store_poses=True
        )
    if representative is not None:
        representative = evaluate_candidate(
            inputs, representative.candidate, config, store_poses=True
        )
    return SearchResult(
        inputs=inputs,
        config=config,
        candidates=evaluations,
        best=best,
        best_exact_center=best_exact,
        representative=representative,
        generation_rejections=dict(sorted(rejections.items())),
        classification=overall,
        searched_families=(
            "LAL",
            "LAL_LONG",
            "LALAL_RR",
            "LALAL_RL",
            "LALAL_LR",
            "LALAL_LL",
        ),
    )
