"""Scene-driven approach-line and pre-entry endpoint planning.

CAP-12-03-07-03-03-03G/H showed that fixing one pre-entry endpoint and one
connector family is not enough: the planner has to derive the legal endpoint
envelope from the *scene* (target bay geometry, vehicle footprint, alignment
tolerances and - when it exists - the Entry handoff) and then search every
endpoint with a bounded, deterministic connector family.

This module is the reusable planning layer. It does not introduce a new
runtime, a new state machine or a second evaluator:

* endpoint poses come from the measured bay centre / heading and the production
  ``AlignmentTolerances`` acceptance envelope, or from a declared Entry handoff;
* connector primitives come from the existing analytic line/arc solvers and the
  existing six-word Dubins solver;
* acceptance is decided by the unchanged 03B ``evaluate_candidate`` full-footprint
  evaluator on the scene's own occupancy grid;
* downstream compatibility reuses the production Alignment measurement rules and
  - for scenes that have one - the production staging-scene Alignment/Entry
  audit in :mod:`vln.carla.approach_feasibility`.

Two handoff modes are explicit:

``in_bay_alignment``
    The connector ends inside the target bay at the alignment-acceptance pose.
    This is the only mode the north-strip scene supports, because that scene has
    no measured Entry/Alignment geometry (see
    :mod:`vln.carla.target_slot_usability`).

``staging_entry``
    The connector ends at a staging pose outside the bay and a separate Entry
    stage follows. This mode requires a declared :class:`EntryHandoff`; nothing
    is guessed. When the handoff carries the production ``AlignmentTarget`` the
    downstream Entry verdict is the real production audit; otherwise it is
    ``PENDING`` and can never be reported as a pass.

Nothing here imports CARLA, starts a session, asks for authorization or moves a
vehicle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import (
    APPROACH_AREA_RADIUS_M,
    MAX_ALIGNMENT_ROUNDS,
    ApproachEndpoint,
    evaluate_approach_endpoint,
    predict_alignment,
)
from vln.carla.entry_clearance import _grid_rank, _swept_pair_cells
from vln.carla.entry_route import ENTRY_STEP_M
from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS
from vln.carla.north_w6_alternative_connector import (
    DUBINS_WORDS,
    dubins_candidate,
    intersected_cells,
)
from vln.carla.kinodynamic_connector_search import (
    ConnectorSearchConfig,
    plan_kinodynamic_connector,
)
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    GEAR_FORWARD,
    GEAR_REVERSE,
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
    evaluate_candidate,
    line_primitive,
    sample_primitives,
    solve_lal,
    solve_lal_lal,
)
from vln.carla.scene_entry_maneuvers import (
    DIRECTION_FORWARD,
    MANEUVER_PRODUCTION_ROUTE,
    build_entry_maneuver_route,
    derive_entry_maneuvers,
    maneuver_geometry_hash,
    maneuver_poses,
)
from vln.parking.entry import (
    EntryBudget,
    EntryGeometryError,
    EntryTolerances,
)

__all__ = [
    "CLASS_ALIGNMENT_INCOMPATIBLE",
    "CLASS_DOWNSTREAM_INCOMPATIBLE",
    "CLASS_ENTRY_INCOMPATIBLE",
    "CLASS_FEASIBLE",
    "CLASS_FEASIBLE_WITHIN_CHECKED_CONSTRAINTS",
    "CLASS_GEOMETRY",
    "CLASS_INVALID_ENTRY_DIRECTION",
    "CLASS_INVALID_TARGET_GEOMETRY",
    "CLASS_KINEMATICS",
    "CLASS_KNOWN_OBSTACLE",
    "CLASS_OUTSIDE_GRID",
    "CLASS_PENDING_BOUNDARY",
    "CLASS_PENDING_DOWNSTREAM",
    "CLASS_SEARCH_LIMIT",
    "CLASS_UNKNOWN",
    "CLASS_UNKNOWN_OCCUPANCY",
    "HANDOFF_IN_BAY_ALIGNMENT",
    "HANDOFF_MODES",
    "HANDOFF_STAGING_ENTRY",
    "ApproachScene",
    "ConnectorCandidate",
    "ConnectorFamily",
    "EndpointPlan",
    "EntryHandoff",
    "SceneApproachPlan",
    "audit_staging_endpoints",
    "build_connector_candidates",
    "default_connector_families",
    "derive_approach_endpoints",
    "evaluate_connector",
    "plan_scene_approach",
    "rank_feasible_candidates",
    "scene_from_alignment_target",
    "scene_from_search_inputs",
    "scene_snapshot",
    "select_search_endpoints",
    "validate_scene_consistency",
]

HANDOFF_IN_BAY_ALIGNMENT = "in_bay_alignment"
HANDOFF_STAGING_ENTRY = "staging_entry"
HANDOFF_MODES = (HANDOFF_IN_BAY_ALIGNMENT, HANDOFF_STAGING_ENTRY)

CLASS_FEASIBLE = "FEASIBLE"
#: Alias matching the requested planning vocabulary. The enum values are the
#: existing 03H/I-01 contract; the aliases document the mapping.
CLASS_FEASIBLE_WITHIN_CHECKED_CONSTRAINTS = CLASS_FEASIBLE
CLASS_KNOWN_OBSTACLE = "INFEASIBLE_KNOWN_OBSTACLE"
CLASS_UNKNOWN = "UNKNOWN"
#: Alias matching the requested planning vocabulary.
CLASS_UNKNOWN_OCCUPANCY = CLASS_UNKNOWN
CLASS_OUTSIDE_GRID = "OUTSIDE_GRID"
CLASS_GEOMETRY = "INFEASIBLE_GEOMETRY"
CLASS_KINEMATICS = "INFEASIBLE_KINEMATICS"
#: Kept for the 03H/I-01 contract; the finer classes below are used now.
CLASS_DOWNSTREAM_INCOMPATIBLE = "DOWNSTREAM_INCOMPATIBLE"
CLASS_ALIGNMENT_INCOMPATIBLE = "ALIGNMENT_INCOMPATIBLE"
CLASS_ENTRY_INCOMPATIBLE = "ENTRY_INCOMPATIBLE"
CLASS_INVALID_TARGET_GEOMETRY = "INVALID_TARGET_GEOMETRY"
CLASS_INVALID_ENTRY_DIRECTION = "INVALID_ENTRY_DIRECTION"
CLASS_SEARCH_LIMIT = "SEARCH_LIMIT_REACHED"
CLASS_PENDING_DOWNSTREAM = "PENDING_DOWNSTREAM"
CLASS_PENDING_BOUNDARY = "PENDING_BOUNDARY_VERIFICATION"

#: Hard bound on one planning call. The caller can lower it, never raise it.
MAX_CANDIDATES = 80
#: Default number of scene endpoints that receive a connector search.
MAX_SEARCH_ENDPOINTS = 5
#: Radius factor for the optional short-connector Dubins family. The legal
#: minimum radius requires the full 45 deg steering range; 1.1x keeps a real
#: steering margin (about 2.7 deg at the 3.0 m wheelbase) without changing the
#: legality threshold, which the evaluator still enforces.
SHORT_DUBINS_RADIUS_FACTOR = 1.1
#: A pure straight connector is only generated when the measured end pose is
#: on the start heading line.  The endpoint builder still requires an exact
#: terminal residual; these tolerances only decide whether the family is worth
#: trying, so a lateral/heading offset keeps the Dubins/arc/cusp families.
STRAIGHT_HEADING_TOL_RAD = math.radians(0.5)
STRAIGHT_LATERAL_TOL_M = 0.01
#: The staging endpoint is an acceptance envelope, not an exact pose.  A pure
#: straight can only meet it within the production Alignment lateral tolerance;
#: the downstream Alignment/Entry audit measures the actual pose.  Keep this
#: far tighter than the production 0.15 m lateral tolerance.
STRAIGHT_ENDPOINT_TOL_M = 0.02
STRAIGHT_MIN_LENGTH_M = 0.10
_EPS = 1e-9


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _wrap(value: float) -> float:
    return math.remainder(value, 2.0 * math.pi)


@dataclass(frozen=True)
class EntryHandoff:
    """Declared Entry handoff for a staging-entry scene.

    ``alignment_target`` is the production Alignment target when one exists; it
    is only consumed to run the real downstream audit. It is never used to
    invent a staging pose.
    """

    entry_xy: tuple[float, float]
    approach_heading_rad: float
    standoffs_m: tuple[float, ...]
    lateral_offsets_m: tuple[float, ...]
    source: str
    production_route_defined: bool
    alignment_target: Any = None
    note: str = ""
    reference_xy: Optional[tuple[float, float]] = None
    geometry_status: str = "production_route"
    entry_evaluator: Any = None

    def __post_init__(self) -> None:
        if len(self.entry_xy) != 2:
            raise ValueError("entry_xy must be an (x, y) pair")
        _finite(self.entry_xy[0], "entry_xy.x")
        _finite(self.entry_xy[1], "entry_xy.y")
        _finite(self.approach_heading_rad, "approach_heading_rad")
        if not self.standoffs_m or not self.lateral_offsets_m:
            raise ValueError("handoff standoffs/lateral offsets must not be empty")
        for standoff in self.standoffs_m:
            if _finite(standoff, "standoff") <= 0.0:
                raise ValueError("handoff standoffs must be positive")
        for lateral in self.lateral_offsets_m:
            _finite(lateral, "lateral_offset")
        if not self.source.strip():
            raise ValueError("handoff source must be non-blank")
        if self.reference_xy is not None:
            if len(self.reference_xy) != 2:
                raise ValueError("reference_xy must be an (x, y) pair")
            _finite(self.reference_xy[0], "reference_xy.x")
            _finite(self.reference_xy[1], "reference_xy.y")
        if self.entry_evaluator is not None and not callable(self.entry_evaluator):
            raise ValueError("entry_evaluator must be callable")
        if not self.geometry_status.strip():
            raise ValueError("geometry_status must be non-blank")

    def to_metadata(self) -> dict:
        return {
            "entry_xy_m": [round(value, 6) for value in self.entry_xy],
            "approach_heading_deg": round(
                math.degrees(_wrap(self.approach_heading_rad)), 6
            ),
            "standoffs_m": [round(value, 6) for value in self.standoffs_m],
            "lateral_offsets_m": [
                round(value, 6) for value in self.lateral_offsets_m
            ],
            "source": self.source,
            "production_route_defined": self.production_route_defined,
            "has_production_alignment_target": self.alignment_target is not None,
            "has_entry_evaluator": self.entry_evaluator is not None,
            "reference_xy_m": (
                None
                if self.reference_xy is None
                else [round(value, 6) for value in self.reference_xy]
            ),
            "geometry_status": self.geometry_status,
            "note": self.note,
        }


@dataclass(frozen=True)
class ApproachScene:
    """The measured scene the planner is allowed to reason about."""

    scene_id: str
    inputs: Optional[SearchInputs]
    bay_center_xy: tuple[float, float]
    bay_heading_rad: float
    footprint: Any
    tolerances: Any
    wheelbase_m: float
    max_steer_rad: float
    mode: str
    source: str
    handoff: Optional[EntryHandoff] = None
    entry_reference_xy: Optional[tuple[float, float]] = None
    entry_reference_source: str = ""
    alignment_reference_xy: Optional[tuple[float, float]] = None
    alignment_reference_heading_rad: Optional[float] = None
    #: CAP-15-07-02B: derive and evaluate a scene Entry maneuver family per
    #: endpoint instead of accepting or rejecting the one profile route.
    entry_maneuver_search: bool = False

    def __post_init__(self) -> None:
        if not self.scene_id.strip():
            raise ValueError("scene_id must be non-blank")
        if self.mode not in HANDOFF_MODES:
            raise ValueError(f"unknown handoff mode {self.mode!r}")
        if self.mode == HANDOFF_STAGING_ENTRY and self.handoff is None:
            raise ValueError("staging_entry mode requires an EntryHandoff")
        if self.mode == HANDOFF_IN_BAY_ALIGNMENT and self.handoff is not None:
            raise ValueError("in_bay_alignment mode must not carry a handoff")
        _finite(self.bay_center_xy[0], "bay_center_xy.x")
        _finite(self.bay_center_xy[1], "bay_center_xy.y")
        _finite(self.bay_heading_rad, "bay_heading_rad")
        if self.wheelbase_m <= 0.0 or self.max_steer_rad <= 0.0:
            raise ValueError("kinematic constants must be positive")
        if self.mode == HANDOFF_STAGING_ENTRY:
            if self.handoff is None or self.handoff.reference_xy is None:
                raise ValueError(
                    "staging_entry mode requires the declared alignment reference"
                )
            object.__setattr__(
                self, "entry_reference_xy", self.handoff.entry_xy
            )
            object.__setattr__(
                self,
                "entry_reference_source",
                "declared EntryHandoff entry_xy",
            )
            object.__setattr__(
                self, "alignment_reference_xy", self.handoff.reference_xy
            )
            object.__setattr__(
                self,
                "alignment_reference_heading_rad",
                self.handoff.approach_heading_rad,
            )
        if self.entry_reference_xy is None:
            raise ValueError(
                "the scene needs an entry reference (the boundary the vehicle "
                "crosses to enter the bay)"
            )
        if len(self.entry_reference_xy) != 2:
            raise ValueError("entry_reference_xy must be an (x, y) pair")
        _finite(self.entry_reference_xy[0], "entry_reference_xy.x")
        _finite(self.entry_reference_xy[1], "entry_reference_xy.y")
        if self.alignment_reference_xy is None:
            object.__setattr__(self, "alignment_reference_xy", self.bay_center_xy)
        if self.alignment_reference_heading_rad is None:
            object.__setattr__(
                self, "alignment_reference_heading_rad", self.bay_heading_rad
            )
        _finite(self.alignment_reference_xy[0], "alignment_reference_xy.x")
        _finite(self.alignment_reference_xy[1], "alignment_reference_xy.y")
        _finite(
            self.alignment_reference_heading_rad,
            "alignment_reference_heading_rad",
        )

    @property
    def forward(self) -> tuple[float, float]:
        return (
            math.cos(self.bay_heading_rad),
            math.sin(self.bay_heading_rad),
        )

    @property
    def left(self) -> tuple[float, float]:
        return (
            -math.sin(self.bay_heading_rad),
            math.cos(self.bay_heading_rad),
        )

    @property
    def min_radius_m(self) -> float:
        return self.wheelbase_m / math.tan(self.max_steer_rad)

    def to_metadata(self) -> dict:
        return {
            "scene_id": self.scene_id,
            "mode": self.mode,
            "source": self.source,
            "bay_center_xy_m": [
                round(value, 6) for value in self.bay_center_xy
            ],
            "bay_heading_deg": round(
                math.degrees(_wrap(self.bay_heading_rad)), 6
            ),
            "entry_reference_xy_m": [
                round(value, 6) for value in self.entry_reference_xy
            ],
            "entry_reference_source": self.entry_reference_source,
            "alignment_reference_xy_m": [
                round(value, 6) for value in self.alignment_reference_xy
            ],
            "alignment_reference_heading_deg": round(
                math.degrees(_wrap(self.alignment_reference_heading_rad)), 6
            ),
            "footprint": self.footprint.to_metadata(),
            "alignment_tolerances": self.tolerances.to_metadata(),
            "wheelbase_m": round(self.wheelbase_m, 6),
            "max_steer_deg": round(math.degrees(self.max_steer_rad), 6),
            "min_legal_radius_m": round(self.min_radius_m, 6),
            "occupancy_grid_available": self.inputs is not None,
            "entry_maneuver_search": self.entry_maneuver_search,
            "handoff": None if self.handoff is None else self.handoff.to_metadata(),
        }


def _ray_aabb_exit(
    origin: tuple[float, float],
    direction: tuple[float, float],
    bounds: tuple[float, float, float, float],
) -> tuple[float, float]:
    """Exit point of a ray from ``origin`` along ``direction`` out of an AABB."""

    x_min, x_max, y_min, y_max = bounds
    best_t = math.inf
    for axis in (0, 1):
        o = origin[axis]
        d = direction[axis]
        lo = (x_min, y_min)[axis]
        hi = (x_max, y_max)[axis]
        if abs(d) <= 1e-12:
            continue
        for t in ((lo - o) / d, (hi - o) / d):
            if t <= 1e-9:
                continue
            px = origin[0] + direction[0] * t
            py = origin[1] + direction[1] * t
            if (
                x_min - 1e-6 <= px <= x_max + 1e-6
                and y_min - 1e-6 <= py <= y_max + 1e-6
            ):
                best_t = min(best_t, t)
    if not math.isfinite(best_t):
        raise ValueError("the approach axis does not exit the measured envelope")
    return (
        origin[0] + direction[0] * best_t,
        origin[1] + direction[1] * best_t,
    )


def validate_scene_consistency(scene: ApproachScene) -> dict:
    """Fail closed if the scene diverges from its authoritative inputs.

    The scene object must never carry a different footprint, tolerance set,
    kinematic constant or bay pose from ``inputs.w6``; otherwise two silent
    evaluation parameter sets would produce two different verdicts.
    """

    if scene.inputs is None:
        return {"checked": False, "reason": "scene has no occupancy-grid inputs"}
    w6 = scene.inputs.w6
    problems: list[str] = []
    if scene.footprint != w6.footprint:
        problems.append("footprint_mismatch")
    if scene.tolerances != w6.tolerances:
        problems.append("tolerances_mismatch")
    if abs(scene.wheelbase_m - w6.wheelbase_m) > 1e-12:
        problems.append("wheelbase_mismatch")
    if abs(scene.max_steer_rad - w6.max_steer_rad) > 1e-12:
        problems.append("max_steer_mismatch")
    if (
        abs(scene.bay_center_xy[0] - w6.target_center_xy[0]) > 1e-9
        or abs(scene.bay_center_xy[1] - w6.target_center_xy[1]) > 1e-9
    ):
        problems.append("bay_center_mismatch")
    if abs(_wrap(scene.bay_heading_rad - w6.target_heading_rad)) > 1e-12:
        problems.append("bay_heading_mismatch")
    if problems:
        raise ValueError(
            "scene evaluation parameters diverge from inputs.w6: "
            + ", ".join(problems)
        )
    return {"checked": True, "problems": []}


def scene_from_search_inputs(
    inputs: SearchInputs,
    *,
    scene_id: str = "occupancy_scene",
    handoff: Optional[EntryHandoff] = None,
) -> ApproachScene:
    """Build a scene from an occupancy-grid scene contract.

    Only measured scene fields are read. No scene-specific coordinate, bay id or
    candidate id is referenced.
    """

    w6 = inputs.w6
    mode = (
        HANDOFF_STAGING_ENTRY
        if handoff is not None
        else HANDOFF_IN_BAY_ALIGNMENT
    )
    envelope = w6.envelope
    bounds = (envelope.min_x, envelope.max_x, envelope.min_y, envelope.max_y)
    forward = (math.cos(w6.target_heading_rad), math.sin(w6.target_heading_rad))
    entry_reference = _ray_aabb_exit(
        (w6.target_center_xy[0], w6.target_center_xy[1]),
        (-forward[0], -forward[1]),
        bounds,
    )
    scene = ApproachScene(
        scene_id=scene_id,
        inputs=inputs,
        bay_center_xy=(w6.target_center_xy[0], w6.target_center_xy[1]),
        bay_heading_rad=w6.target_heading_rad,
        footprint=w6.footprint,
        tolerances=w6.tolerances,
        wheelbase_m=w6.wheelbase_m,
        max_steer_rad=w6.max_steer_rad,
        mode=mode,
        source="SearchInputs measured bay centre/heading + production tolerances",
        handoff=handoff,
        entry_reference_xy=entry_reference,
        entry_reference_source=(
            "measured envelope boundary on the approach side of the bay centre"
        ),
    )
    validate_scene_consistency(scene)
    return scene


def scene_from_alignment_target(
    target: Any,
    *,
    scene_id: str,
    inputs: Optional[SearchInputs] = None,
    wheelbase_m: float,
    max_steer_rad: float,
) -> ApproachScene:
    """Build a staging-entry scene from a production ``AlignmentTarget``."""

    forward = (
        math.cos(target.reference_heading_rad),
        math.sin(target.reference_heading_rad),
    )
    tolerance = target.tolerances
    standoffs = (
        target.standoff_m - tolerance.longitudinal_m,
        target.standoff_m,
        target.standoff_m + tolerance.longitudinal_m,
    )
    laterals = (
        -tolerance.lateral_m,
        -0.5 * tolerance.lateral_m,
        0.0,
        0.5 * tolerance.lateral_m,
        tolerance.lateral_m,
    )
    handoff = EntryHandoff(
        entry_xy=(float(target.entry_xy[0]), float(target.entry_xy[1])),
        approach_heading_rad=float(target.reference_heading_rad),
        standoffs_m=tuple(sorted(standoffs)),
        lateral_offsets_m=tuple(sorted(laterals)),
        source=(
            "production AlignmentTarget entry_xy + standoff + "
            "AlignmentTolerances envelope"
        ),
        production_route_defined=True,
        alignment_target=target,
        note=(
            f"staging pose is {target.standoff_m} m before entry_xy along the "
            f"measured approach heading ({forward[0]:.3f}, {forward[1]:.3f})"
        ),
        reference_xy=(
            float(target.reference_xy[0]),
            float(target.reference_xy[1]),
        ),
        # ``AlignmentTarget.geometry_status`` is a validity flag ("valid"), not
        # the Entry-geometry vocabulary. A valid measured target in this table
        # carries the production Entry route; anything else stays estimated.
        geometry_status=(
            "production_route"
            if str(getattr(target, "geometry_status", "")).strip().lower()
            in ("valid", "production", "production_route")
            else str(getattr(target, "geometry_status", "")).strip()
            or "derived_from_measured_geometry_estimated_boundary"
        ),
    )
    scene = ApproachScene(
        scene_id=scene_id,
        inputs=inputs,
        bay_center_xy=(float(target.bay_center[0]), float(target.bay_center[1])),
        bay_heading_rad=float(target.reference_heading_rad),
        footprint=target.footprint,
        tolerances=tolerance,
        wheelbase_m=float(wheelbase_m),
        max_steer_rad=float(max_steer_rad),
        mode=HANDOFF_STAGING_ENTRY,
        source="production AlignmentTarget",
        handoff=handoff,
    )
    if inputs is not None:
        validate_scene_consistency(scene)
    return scene


def _alignment_acceptance_offsets(tolerances) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """The production Alignment acceptance envelope (same grid as 03B)."""

    longitudinal = (
        -tolerances.longitudinal_m,
        0.0,
        tolerances.longitudinal_m,
    )
    lateral = (
        -tolerances.lateral_m,
        -0.5 * tolerances.lateral_m,
        0.0,
        0.5 * tolerances.lateral_m,
        tolerances.lateral_m,
    )
    return longitudinal, lateral


def _entry_axis_distance(
    scene: ApproachScene,
    x: float,
    y: float,
    heading_rad: float,
    *,
    expect_inside_bay: bool,
    label: str,
) -> float:
    """Unified ``standoff_m``: distance from the Entry boundary along the axis.

    ``ApproachEndpoint.standoff_m`` is non-negative, so this is the *unsigned*
    distance from the scene's entry reference. The signed side is validated
    explicitly: an in-bay acceptance pose must be past the boundary (inside the
    bay), a staging pose must be before it. Production
    ``measure_alignment(...).standoff_m`` is the signed value and is only used
    for staging poses; it is never copied onto this field.
    """

    forward = (math.cos(heading_rad), math.sin(heading_rad))
    offset = (x - scene.entry_reference_xy[0]) * forward[0] + (
        y - scene.entry_reference_xy[1]
    ) * forward[1]
    inside = offset >= -1e-9
    if expect_inside_bay != inside:
        side = "inside" if inside else "before"
        expected = "inside" if expect_inside_bay else "before"
        raise ValueError(
            f"{label} is {abs(offset):.3f} m {side} the Entry boundary; "
            f"expected {expected}"
        )
    return abs(offset)


def derive_approach_endpoints(
    scene: ApproachScene,
) -> tuple[ApproachEndpoint, ...]:
    """Derive the legal pre-entry endpoints from the scene, not from a list."""

    tolerance = scene.tolerances
    forward = scene.forward
    left = scene.left
    if scene.mode == HANDOFF_IN_BAY_ALIGNMENT:
        center_x, center_y = scene.bay_center_xy
        longitudinal, lateral = _alignment_acceptance_offsets(tolerance)
        endpoints = []
        for l in longitudinal:
            for t in lateral:
                x = center_x + forward[0] * l + left[0] * t
                y = center_y + forward[1] * l + left[1] * t
                endpoints.append(
                    ApproachEndpoint(
                        endpoint_id=f"offline_l{l:+.3f}_t{t:+.3f}",
                        x=x,
                        y=y,
                        yaw_rad=scene.bay_heading_rad,
                        standoff_m=_entry_axis_distance(
                            scene,
                            x,
                            y,
                            scene.bay_heading_rad,
                            expect_inside_bay=True,
                            label="in-bay acceptance pose",
                        ),
                        lateral_m=t,
                        source="scene_alignment_acceptance_envelope",
                    )
                )
        return tuple(endpoints)

    handoff = scene.handoff
    assert handoff is not None
    heading = handoff.approach_heading_rad
    reference = handoff.reference_xy
    assert reference is not None
    forward = (math.cos(heading), math.sin(heading))
    left = (-math.sin(heading), math.cos(heading))
    endpoints = []
    for standoff in handoff.standoffs_m:
        for lateral in handoff.lateral_offsets_m:
            x = handoff.entry_xy[0] - forward[0] * standoff + left[0] * lateral
            y = handoff.entry_xy[1] - forward[1] * standoff + left[1] * lateral
            measured = _entry_axis_distance(
                scene,
                x,
                y,
                heading,
                expect_inside_bay=False,
                label="staging pose",
            )
            if abs(measured - standoff) > 1e-6:
                raise ValueError(
                    "declared staging standoff does not match the entry "
                    f"reference geometry: declared {standoff:.6f}, "
                    f"measured {measured:.6f}"
                )
            endpoints.append(
                ApproachEndpoint(
                    endpoint_id=f"staging_s{standoff:.3f}_l{lateral:+.3f}",
                    x=x,
                    y=y,
                    yaw_rad=heading,
                    standoff_m=measured,
                    lateral_m=lateral,
                    source="scene_entry_handoff",
                )
            )
    return tuple(endpoints)


def select_search_endpoints(
    scene: ApproachScene,
    endpoints: Sequence[ApproachEndpoint],
    *,
    max_endpoints: int = MAX_SEARCH_ENDPOINTS,
) -> tuple[ApproachEndpoint, ...]:
    """Pick the acceptance-envelope corners plus the nearest-to-centre pose.

    Corners are taken in the bay frame ``(along-axis, lateral)`` so the full
    longitudinal *and* lateral extent of the envelope is covered; the fifth pose
    is the one closest to the axis centre. Every derived endpoint is still
    reported; this selection only keeps the search inside its candidate cap.
    """

    if max_endpoints < 1:
        raise ValueError("max_endpoints must be positive")
    if len(endpoints) <= max_endpoints:
        return tuple(sorted(endpoints, key=lambda item: item.endpoint_id))
    reference_heading = scene.alignment_reference_heading_rad
    forward = (math.cos(reference_heading), math.sin(reference_heading))
    left = (-math.sin(reference_heading), math.cos(reference_heading))
    # The acceptance envelope is centred on the declared alignment reference.
    # In staging-entry mode that is the pre-Entry pose, not the in-bay centre.
    center_x, center_y = scene.alignment_reference_xy

    def along(item: ApproachEndpoint) -> float:
        return (item.x - center_x) * forward[0] + (item.y - center_y) * forward[1]

    def lateral(item: ApproachEndpoint) -> float:
        return (item.x - center_x) * left[0] + (item.y - center_y) * left[1]

    along_values = sorted({round(along(item), 9) for item in endpoints})
    lateral_values = sorted({round(lateral(item), 9) for item in endpoints})
    low_a, high_a = along_values[0], along_values[-1]
    low_l, high_l = lateral_values[0], lateral_values[-1]
    corners: list[ApproachEndpoint] = []
    for a in (low_a, high_a):
        for l in (low_l, high_l):
            candidate = min(
                endpoints,
                key=lambda item: (
                    abs(along(item) - a) + abs(lateral(item) - l),
                    item.endpoint_id,
                ),
            )
            if candidate not in corners:
                corners.append(candidate)
    middle = min(
        endpoints,
        key=lambda item: (
            abs(lateral(item)),
            abs(along(item) - 0.5 * (low_a + high_a)),
            item.endpoint_id,
        ),
    )
    selected = corners[:max_endpoints]
    if middle not in selected and len(selected) < max_endpoints:
        selected.append(middle)
    return tuple(sorted(selected, key=lambda item: item.endpoint_id))


@dataclass(frozen=True)
class ConnectorFamily:
    """One bounded analytic connector family."""

    family_id: str
    kind: str
    parameters: Mapping[str, float]
    word: str = ""

    def __post_init__(self) -> None:
        if self.kind not in (
            "LAL_SHORT",
            "LAL_LONG",
            "DUBINS",
            "STRAIGHT",
            "LALAL_RL",
            "LALAL_LR",
        ):
            raise ValueError(f"unknown connector kind {self.kind!r}")
        if self.kind == "DUBINS" and self.word not in DUBINS_WORDS:
            raise ValueError(f"unknown Dubins word {self.word!r}")
        if self.kind == "STRAIGHT" and self.word not in (GEAR_FORWARD, GEAR_REVERSE):
            raise ValueError(f"unknown straight gear {self.word!r}")

    def to_metadata(self) -> dict:
        return {
            "family_id": self.family_id,
            "kind": self.kind,
            "word": self.word,
            "parameters": {key: round(value, 9) for key, value in self.parameters.items()},
        }


def default_connector_families(
    scene: ApproachScene,
    endpoint: ApproachEndpoint,
    *,
    start_yaw_rad: Optional[float] = None,
    include_short_dubins: bool = False,
    include_lead_in_families: bool = False,
) -> tuple[ConnectorFamily, ...]:
    """Derive a bounded family set from the scene's kinematics and heading change.

    ``radii`` are multiples of the scene's legal minimum radius. The LALAL
    first-arc angle is one third of the short-way heading change, and the second
    arc is the remaining long-way turn, so the split is a property of the
    geometry rather than a tuned constant.

    ``include_short_dubins`` adds the complete six-word Dubins family at
    ``SHORT_DUBINS_RADIUS_FACTOR`` times the legal minimum radius (1.1x, so
    the selected path keeps a real steering margin). It is a completeness
    extension for short connectors, where one-arc LAL and the 1.5x-radius
    Dubins families have no forward solution; every added candidate is audited
    by the same evaluator and the legal steering limit is unchanged.
    """

    rmin = scene.min_radius_m
    if start_yaw_rad is None:
        if scene.inputs is None:
            raise ValueError("start_yaw_rad is required when the scene has no inputs")
        start_yaw_rad = scene.inputs.w6.start.yaw_rad
    delta = _wrap(endpoint.yaw_rad - start_yaw_rad)
    long_turn = delta + (2.0 * math.pi if delta < 0.0 else -2.0 * math.pi)
    delta1 = delta / 3.0
    delta2 = long_turn - delta1
    families: list[ConnectorFamily] = []
    if scene.inputs is not None:
        start = scene.inputs.w6.start
        dx = endpoint.x - start.x
        dy = endpoint.y - start.y
        heading_delta = _wrap(endpoint.yaw_rad - start.yaw_rad)
        longitudinal = dx * math.cos(start.yaw_rad) + dy * math.sin(start.yaw_rad)
        lateral = -dx * math.sin(start.yaw_rad) + dy * math.cos(start.yaw_rad)
        if (
            abs(heading_delta) <= STRAIGHT_HEADING_TOL_RAD
            and abs(lateral) <= STRAIGHT_LATERAL_TOL_M
            and abs(longitudinal) >= STRAIGHT_MIN_LENGTH_M
        ):
            gear = GEAR_FORWARD if longitudinal > 0.0 else GEAR_REVERSE
            families.append(
                ConnectorFamily(
                    family_id=f"STRAIGHT_{gear}",
                    kind="STRAIGHT",
                    parameters={"length_m": abs(longitudinal)},
                    word=gear,
                )
            )
    families.extend([

        ConnectorFamily(
            family_id=f"LAL_LONG_r{1.5 * rmin:.2f}",
            kind="LAL_LONG",
            parameters={"radius_m": 1.5 * rmin},
        ),
        ConnectorFamily(
            family_id=f"LAL_LONG_r{2.0 * rmin:.2f}",
            kind="LAL_LONG",
            parameters={"radius_m": 2.0 * rmin},
        ),
        ConnectorFamily(
            family_id=f"LAL_SHORT_r{rmin:.2f}",
            kind="LAL_SHORT",
            parameters={"radius_m": rmin},
        ),
    ])
    if include_short_dubins:
        short_radius = SHORT_DUBINS_RADIUS_FACTOR * rmin
        for word in DUBINS_WORDS:
            families.append(
                ConnectorFamily(
                    family_id=f"DUBINS_{word}_r{short_radius:.2f}",
                    kind="DUBINS",
                    parameters={"radius_m": short_radius},
                    word=word,
                )
            )
    if include_lead_in_families:
        # Short-way LALAL (arc-line-arc-line) with a final straight. The
        # first-arc angle is a small fraction of the short-way heading change
        # with the opposite sign, so the second arc does the remaining turn and
        # the solved final straight is a real terminal lead-in. Every
        # candidate is audited by the unchanged evaluator.
        for fraction in (0.25, 1.0 / 3.0, 0.5):
            delta1 = -delta * fraction
            delta2 = delta - delta1
            for radius1, radius2 in (
                (rmin, rmin),
                (rmin, 1.5 * rmin),
                (1.5 * rmin, rmin),
                (1.5 * rmin, 1.5 * rmin),
            ):
                families.append(
                    ConnectorFamily(
                        family_id=(
                            f"LALAL_LR_d1{math.degrees(delta1):+.1f}_"
                            f"r1{radius1:.2f}_r2{radius2:.2f}_s0.00"
                        ),
                        kind="LALAL_LR",
                        parameters={
                            "radius1_m": radius1,
                            "radius2_m": radius2,
                            "delta1_rad": delta1,
                            "delta2_rad": delta2,
                            "leading_straight_m": 0.0,
                        },
                    )
                )
    for word in DUBINS_WORDS:
        families.append(
            ConnectorFamily(
                family_id=f"DUBINS_{word}_r{1.5 * rmin:.2f}",
                kind="DUBINS",
                parameters={"radius_m": 1.5 * rmin},
                word=word,
            )
        )
    for leading in (0.0, 0.5 * rmin):
        families.append(
            ConnectorFamily(
                family_id=(
                    f"LALAL_RL_d1{math.degrees(delta1):+.1f}_"
                    f"r1{1.5 * rmin:.2f}_r2{rmin:.2f}_s{leading:.2f}"
                ),
                kind="LALAL_RL",
                parameters={
                    "radius1_m": 1.5 * rmin,
                    "radius2_m": rmin,
                    "delta1_rad": delta1,
                    "delta2_rad": delta2,
                    "leading_straight_m": leading,
                },
            )
        )
    return tuple(families)


@dataclass(frozen=True)
class ConnectorCandidate:
    """One analytic connector from the measured start pose to one endpoint."""

    candidate_id: str
    family_id: str
    start_pose: Pose2D
    endpoint_id: str
    target: Pose2D
    primitives: tuple[Primitive, ...]
    parameters: Mapping[str, Any] = field(default_factory=dict)

    @property
    def path_length_m(self) -> float:
        return sum(primitive.length_m for primitive in self.primitives)

    def to_path_candidate(self) -> PathCandidate:
        # The PathCandidate family label is a legacy enum used only for
        # metadata; the real family is ``family_id``.
        if self.family_id.startswith("HYBRID"):
            family = "HYBRID_ASTAR"
        elif self.family_id.startswith("LALAL_LR"):
            family = "LALAL_LR"
        elif self.family_id.startswith("LALAL_RL"):
            family = "LALAL_RL"
        elif self.family_id.startswith("LAL_SHORT"):
            family = "LAL"
        elif self.family_id.startswith("DUBINS_"):
            word = self.family_id.split("_")[1]
            family = "LALAL_" + word[0] + word[-1]
        elif self.family_id.startswith("STRAIGHT"):
            family = "STRAIGHT"
        else:
            family = "LAL_LONG"
        return PathCandidate(
            candidate_id=self.candidate_id,
            family=family,
            endpoint_id=self.endpoint_id,
            target=self.target,
            primitives=self.primitives,
        )


def build_connector_candidates(
    scene: ApproachScene,
    endpoint: ApproachEndpoint,
    families: Sequence[ConnectorFamily],
) -> tuple[list[ConnectorCandidate], dict[str, int]]:
    """Build the bounded analytic connectors for one endpoint."""

    if scene.inputs is None:
        raise ValueError("connector generation requires the scene occupancy grid")
    start_record = scene.inputs.w6.start
    start = Pose2D(start_record.x, start_record.y, start_record.yaw_rad)
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    candidates: list[ConnectorCandidate] = []
    failures: dict[str, int] = {}
    for family in families:
        candidate: Optional[ConnectorCandidate] = None
        error: Optional[str] = None
        primitives: tuple[Primitive, ...] = ()
        if family.kind in ("LAL_SHORT", "LAL_LONG"):
            solved, solve_error = solve_lal(
                start,
                target,
                float(family.parameters["radius_m"]),
                turn_mode="short" if family.kind == "LAL_SHORT" else "long",
            )
            if solved is None:
                error = solve_error
            else:
                primitives = solved.primitives
        elif family.kind == "DUBINS":
            dubins = dubins_candidate(
                start,
                target,
                float(family.parameters["radius_m"]),
                family.word,
            )
            if dubins is None:
                error = "no_dubins_solution"
            else:
                primitives = dubins.primitives
        elif family.kind == "STRAIGHT":
            primitives = (
                line_primitive(
                    start,
                    float(family.parameters["length_m"]),
                    gear=family.word,
                ),
            )
        else:
            solved, solve_error = solve_lal_lal(
                start,
                target,
                leading_straight_m=float(
                    family.parameters["leading_straight_m"]
                ),
                radius1_m=float(family.parameters["radius1_m"]),
                delta1_rad=float(family.parameters["delta1_rad"]),
                radius2_m=float(family.parameters["radius2_m"]),
                delta2_rad=float(family.parameters["delta2_rad"]),
                family=(
                    "LALAL_LR"
                    if family.kind == "LALAL_LR"
                    else "LALAL_RL"
                ),
            )
            if solved is None:
                error = solve_error
            else:
                primitives = solved.primitives
        if not primitives:
            failures[f"{family.kind}:{error}"] = (
                failures.get(f"{family.kind}:{error}", 0) + 1
            )
            continue
        position_residual = math.hypot(
            primitives[-1].end.x - target.x, primitives[-1].end.y - target.y
        )
        heading_residual = abs(
            _wrap(primitives[-1].end.yaw_rad - target.yaw_rad)
        )
        if family.kind == "STRAIGHT":
            # A straight line cannot bend to an off-line staging pose.  Accept
            # only the production Alignment lateral band; the downstream
            # Alignment/Entry audit still measures the real final pose.
            residual_ok = (
                position_residual <= STRAIGHT_ENDPOINT_TOL_M
                and heading_residual <= STRAIGHT_HEADING_TOL_RAD
            )
        else:
            residual_ok = position_residual <= 1e-6 and heading_residual <= 1e-6
        if not residual_ok:
            failures[f"{family.kind}:endpoint_residual"] = (
                failures.get(f"{family.kind}:endpoint_residual", 0) + 1
            )
            continue
        candidate = ConnectorCandidate(
            candidate_id=f"I_{endpoint.endpoint_id}_{family.family_id}",
            family_id=family.family_id,
            start_pose=start,
            endpoint_id=endpoint.endpoint_id,
            target=target,
            primitives=primitives,
            parameters={
                **dict(family.parameters),
                "kind": family.kind,
                "word": family.word,
                "endpoint_standoff_m": endpoint.standoff_m,
                "endpoint_lateral_m": endpoint.lateral_m,
            },
        )
        candidates.append(candidate)
    return candidates, dict(sorted(failures.items()))


MAX_ROUTE_GEAR_TRANSITIONS = 4


def _forward_only_check(scene: ApproachScene, candidate: ConnectorCandidate) -> dict:
    """Kinematic check for forward or bidirectional primitive chains.

    The name is kept for compatibility; the record now reports gear state.  A
    forward-only chain keeps ``FORWARD_ONLY_VALID``; a chain with reverse
    segments is ``BIDIRECTIONAL_VALID`` only when every cusp is continuous,
    within the steering/min-radius limits and within the bounded gear
    transition count.
    """

    primitives = candidate.primitives
    lengths_positive = all(primitive.length_m > _EPS for primitive in primitives)
    max_position_gap = 0.0
    max_heading_gap_deg = 0.0
    gear_transitions = 0
    reverse_count = 0
    reverse_length = 0.0
    motion_directions: list[str] = []
    cusp_poses: list[dict] = []
    previous: Optional[Primitive] = None
    for primitive in primitives:
        motion_directions.append(primitive.gear)
        if primitive.gear == "REVERSE":
            reverse_count += 1
            reverse_length += primitive.length_m
        if previous is not None:
            gap = math.hypot(
                previous.end.x - primitive.start.x,
                previous.end.y - primitive.start.y,
            )
            heading_gap = abs(
                math.degrees(_wrap(previous.end.yaw_rad - primitive.start.yaw_rad))
            )
            max_position_gap = max(max_position_gap, gap)
            max_heading_gap_deg = max(max_heading_gap_deg, heading_gap)
            if primitive.gear != previous.gear:
                gear_transitions += 1
                cusp_poses.append(
                    {
                        "from_gear": previous.gear,
                        "to_gear": primitive.gear,
                        "pose": primitive.start.to_metadata(),
                    }
                )
        previous = primitive
    steer_limit = math.degrees(scene.max_steer_rad)
    steers = [
        primitive.required_steer_deg(scene.wheelbase_m) for primitive in primitives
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
    within_radius = all(
        abs(primitive.signed_curvature_1pm) <= 1.0 / scene.min_radius_m + 1e-9
        for primitive in primitives
        if primitive.kind == "ARC"
    )
    transitions_within_limit = gear_transitions <= MAX_ROUTE_GEAR_TRANSITIONS
    bidirectional = reverse_count > 0
    ok = (
        lengths_positive
        and max_position_gap <= 1e-7
        and max_heading_gap_deg <= 1e-7
        and within_steer
        and within_radius
        and transitions_within_limit
    )
    if ok:
        status = "BIDIRECTIONAL_VALID" if bidirectional else "FORWARD_ONLY_VALID"
    else:
        status = "BIDIRECTIONAL_FAILED" if bidirectional else "FORWARD_ONLY_FAILED"
    return {
        "status": status,
        "all_primitive_lengths_positive": lengths_positive,
        "no_reverse_segment": reverse_count == 0,
        "reverse_segment_count": reverse_count,
        "reverse_length_m": round(reverse_length, 6),
        "gear_transitions": gear_transitions,
        "motion_directions": motion_directions,
        "cusp_poses": cusp_poses,
        "max_gear_transitions": MAX_ROUTE_GEAR_TRANSITIONS,
        "gear_transitions_within_limit": transitions_within_limit,
        "joints_continuous": max_position_gap <= 1e-7
        and max_heading_gap_deg <= 1e-7,
        "max_joint_position_gap_m": round(max_position_gap, 12),
        "max_joint_heading_gap_deg": round(max_heading_gap_deg, 12),
        "max_required_steer_deg": round(max(steers), 6),
        "steering_limit_deg": round(steer_limit, 6),
        "steering_within_limit": within_steer,
        "curvature_step_deg": round(curvature_step, 6),
        "curvature_within_min_radius": within_radius,
        "min_arc_radius_m": round(min(arc_radii), 6) if arc_radii else None,
        "min_legal_radius_m": round(scene.min_radius_m, 6),
        "primitive_count": len(primitives),
    }


def _cell_audit(
    scene: ApproachScene,
    poses: Any,
    config: SearchConfig,
) -> dict:
    """Per-pose full-footprint cell classification via the production helper.

    ``poses`` is a sampled pose sequence; a ``ConnectorCandidate`` is accepted
    as before and sampled with the search step.
    """

    assert scene.inputs is not None
    footprint = scene.footprint
    if hasattr(poses, "primitives"):
        poses = sample_primitives(poses.primitives, config.sample_step_m)
    known_cells: set[tuple[int, int]] = set()
    unknown_cells: set[tuple[int, int]] = set()
    known_poses = 0
    unknown_poses = 0
    outside_poses = 0
    first_known: Optional[dict] = None
    first_unknown: Optional[dict] = None
    pose_records: list[dict] = []
    # The vehicle's own current (start) pose is collision-free by definition:
    # the footprint at ``w6.start`` is exactly where the ego is now. When the
    # caller opts in, UNKNOWN cells that this stationary footprint intersects
    # are the ego itself, not environment evidence, and are dropped from the
    # connector's unknown set (KNOWN cells are never dropped). This is the same
    # rect-rect intersection test the moving footprint uses; it never invents a
    # CLEAR measurement for any cell outside the ego's own body.
    ego_self_enabled = bool(getattr(config, "ego_self_exclusion", False))
    ego_self_cells: set[tuple[int, int]] = set()
    if ego_self_enabled:
        start = getattr(scene.inputs.w6, "start", None)
        if start is not None:
            start_cells = intersected_cells(
                scene.inputs, start.x, start.y, start.yaw_rad
            )
            if start_cells is not None:
                ego_self_cells = {
                    (ix, iy) for ix, iy, _status in start_cells
                }
    ego_self_excluded_unknown_poses = 0
    for pose in poses:
        cells = intersected_cells(
            scene.inputs, pose.x, pose.y, pose.yaw_rad
        )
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
            outside_poses += 1
            record.update(
                {
                    "cell_status": CLASS_OUTSIDE_GRID,
                    "cells_intersected": 0,
                    "cells_known": 0,
                    "cells_unknown": 0,
                    "known_cells": [],
                    "unknown_cells": [],
                }
            )
            pose_records.append(record)
            continue
        known = [
            f"x{ix}_y{iy}" for ix, iy, status in cells if status == STATUS_KNOWN
        ]
        unknown_pairs = [
            (ix, iy)
            for ix, iy, status in cells
            if status == STATUS_UNKNOWN
            and not (ego_self_cells and (ix, iy) in ego_self_cells)
        ]
        ego_self_dropped = [
            (ix, iy)
            for ix, iy, status in cells
            if status == STATUS_UNKNOWN and (ix, iy) in ego_self_cells
        ]
        if ego_self_dropped:
            ego_self_excluded_unknown_poses += 1
        unknown = [f"x{ix}_y{iy}" for ix, iy in unknown_pairs]
        for ix, iy, status in cells:
            if status == STATUS_KNOWN:
                known_cells.add((ix, iy))
        for ix, iy in unknown_pairs:
            unknown_cells.add((ix, iy))
        clear = sum(1 for _, _, status in cells if status == STATUS_CLEAR)
        if known:
            known_poses += 1
            pose_status = STATUS_KNOWN
            if first_known is None:
                first_known = {
                    "pose_index": pose.index,
                    "x_m": round(pose.x, 6),
                    "y_m": round(pose.y, 6),
                    "cells": known,
                }
        elif unknown:
            unknown_poses += 1
            pose_status = STATUS_UNKNOWN
            if first_unknown is None:
                first_unknown = {
                    "pose_index": pose.index,
                    "x_m": round(pose.x, 6),
                    "y_m": round(pose.y, 6),
                    "cells": unknown,
                }
        else:
            pose_status = STATUS_CLEAR
        record.update(
            {
                "cell_status": pose_status,
                "cells_intersected": len(cells),
                "cells_known": len(known),
                "cells_unknown": len(unknown),
                "cells_clear": clear,
                "known_cells": known,
                "unknown_cells": unknown,
                "ego_self_excluded_cells": [
                    f"x{ix}_y{iy}" for ix, iy in ego_self_dropped
                ],
            }
        )
        pose_records.append(record)
    return {
        "pose_count": len(poses),
        "pose_checks": pose_records,
        "known_obstacle_cell_count": len(known_cells),
        "unknown_cell_count": len(unknown_cells),
        "known_obstacle_pose_count": known_poses,
        "unknown_pose_count": unknown_poses,
        "outside_coverage_pose_count": outside_poses,
        "known_obstacle_cells": [
            f"x{ix}_y{iy}" for ix, iy in sorted(known_cells)
        ],
        "unknown_cell_indices": [
            iy * scene.inputs.cells.nx + ix for ix, iy in sorted(unknown_cells)
        ],
        "first_known_pose": first_known,
        "first_unknown_pose": first_unknown,
        "ego_self_exclusion_enabled": ego_self_enabled,
        "ego_self_cell_count": len(ego_self_cells),
        "ego_self_cells": [
            f"x{ix}_y{iy}" for ix, iy in sorted(ego_self_cells)
        ],
        "ego_self_excluded_unknown_pose_count": (
            ego_self_excluded_unknown_poses
        ),
    }


# --------------------------------------------------------------------------- #
# CAP-15-07-02B: scene-derived Entry maneuver evaluation
# --------------------------------------------------------------------------- #

#: The production Entry execution budget. A maneuver that needs more distance
#: or more segments than the existing Entry stage is allowed can not be
#: executed and is rejected instead of being reported feasible.
ENTRY_MANEUVER_BUDGET_M = EntryBudget().max_total_distance_m
ENTRY_MANEUVER_MAX_SEGMENTS = EntryBudget().max_segments
#: Reason codes kept in the entry-level record (per-maneuver records keep the
#: full lists).
_MAX_ENTRY_REASONS = 12

#: Motion directions the existing production Entry executor can drive.
#: ``scripts/carla_cap07b04_entry.py:_drive_entry_segment`` commands forward
#: motion only (``entry_control.entry_segment_command`` -> ``VehicleControl``
#: without ``reverse``); the production ``EntryRouteSegment`` carries no
#: direction. Reverse actuation exists in the same CARLA adapter
#: (``_drive_terminal_phase`` / ``entry_terminal.terminal_phase_command``) and
#: is already used by the Refinement stage through the same Agent-Kernel
#: ``parking.move`` single-use permit, but no reverse *path-tracking* Entry
#: driver exists. Until one is validated, reverse maneuvers are generated and
#: audited but can never be selected as executable.
ENTRY_EXECUTABLE_DIRECTIONS = frozenset({DIRECTION_FORWARD})


def _swept_entry_audit(
    scene: ApproachScene,
    maneuver: Any,
) -> dict:
    """Classify the swept cell union of one maneuver with the Entry sweep query.

    This is :func:`vln.carla.entry_clearance._swept_pair_cells` - the exact
    conservative query the production ENTRY clearance uses - evaluated against
    the measured grid, using the *vehicle* pose at every sample (a reverse
    section is sampled with ``yaw + pi``, so the footprint is never taken in a
    direction the vehicle would not have). It is a grid question only: per-cell
    evidence and the final trusted-clear decision stay in ``entry_clearance``.
    """

    assert scene.inputs is not None
    try:
        poses = maneuver_poses(maneuver, step_m=ENTRY_STEP_M)
    except ValueError as error:
        return {
            "evaluated": False,
            "error": str(error),
            "pose_count": 0,
            "sampled_pair_count": 0,
            "cell_count": 0,
            "known_cell_ids": [],
            "unknown_cell_ids": [],
            "outside_coverage_pair_count": 0,
        }
    cells: dict[tuple[int, int], str] = {}
    outside_pairs = 0
    for first, second in zip(poses, poses[1:]):
        result = _swept_pair_cells(
            scene.footprint,
            scene.inputs.cells,
            (first.x, first.y, first.yaw_rad),
            (second.x, second.y, second.yaw_rad),
        )
        if result is None:
            outside_pairs += 1
            continue
        for ix, iy, status in result:
            previous = cells.get((ix, iy))
            if previous is None or _grid_rank(status) > _grid_rank(previous):
                cells[(ix, iy)] = status
    known = sorted(
        f"x{ix}_y{iy}"
        for (ix, iy), status in cells.items()
        if status == STATUS_KNOWN
    )
    unknown = sorted(
        f"x{ix}_y{iy}"
        for (ix, iy), status in cells.items()
        if status == STATUS_UNKNOWN
    )
    return {
        "evaluated": True,
        "pose_count": len(poses),
        "sampled_pair_count": max(0, len(poses) - 1),
        "cell_count": len(cells),
        "known_cell_ids": known,
        "unknown_cell_ids": unknown,
        "outside_coverage_pair_count": outside_pairs,
    }


def _entry_maneuver_status(
    *,
    route_audit: dict,
    swept: Optional[Mapping[str, Any]],
    budget_ok: bool,
    budget_reason: Optional[str],
) -> tuple[str, list[str]]:
    """Hard-reject first, then evidence-unknown, else OK. Never clears UNKNOWN."""

    reasons: list[str] = []
    hard = False
    if not budget_ok:
        hard = True
        reasons.append(budget_reason or "entry_route_exceeds_production_budget")
    if not route_audit.get("ok"):
        hard = True
        reasons.extend(
            f"route:{reason}"
            for reason in list(route_audit.get("reasons") or ())[:6]
        )
    if swept is not None:
        known = list(swept.get("known_cell_ids") or ())
        if known:
            hard = True
            reasons.append(f"entry_known_obstacle_cells={len(known)}")
        outside = int(swept.get("outside_coverage_pair_count") or 0)
        if outside:
            reasons.append(f"entry_outside_coverage_pairs={outside}")
        unknown = list(swept.get("unknown_cell_ids") or ())
        if unknown:
            reasons.append(f"entry_unknown_cells={len(unknown)}")
    if hard:
        return "ENTRY_ROUTE_REJECTED", reasons
    if swept is None:
        reasons.append("entry_sweep_not_evaluated")
        return "ENTRY_ROUTE_UNKNOWN", reasons
    if reasons:
        return "ENTRY_ROUTE_UNKNOWN", reasons
    return "ENTRY_AUDIT_OK", []


def entry_direction_execution_supported(maneuver: Any) -> bool:
    """Can the existing production Entry executor drive this gear sequence?

    ``ENTRY_EXECUTABLE_DIRECTIONS`` is the single capability declaration; it
    contains ``FORWARD`` only because the production Entry segment driver has
    no reverse path-tracking mode (see the constant's comment).
    """

    return all(
        direction in ENTRY_EXECUTABLE_DIRECTIONS
        for direction in maneuver.motion_directions
    )


def _gate_maneuver_direction(
    status: str,
    reasons: Sequence[str],
    maneuver: Any,
) -> tuple[str, list[str], bool]:
    """Fail closed on a gear sequence the Entry executor can not drive."""

    supported = entry_direction_execution_supported(maneuver)
    if status != "ENTRY_AUDIT_OK" or supported:
        return status, list(reasons), supported
    return (
        "ENTRY_ROUTE_REJECTED",
        [
            "entry_direction_execution_unsupported:"
            + "+".join(maneuver.motion_directions)
        ],
        False,
    )


def _entry_maneuver_rank_key(record: Mapping[str, Any]) -> tuple:
    """Rank legal maneuvers: larger steering/boundary margin, then shorter."""

    margin = record.get("steering_margin_deg")
    boundary = record.get("terminal_boundary_clearance_m")
    return (
        -float("inf") if margin is None else -float(margin),
        -float("inf") if boundary is None else -float(boundary),
        float(record.get("path_length_m") or float("inf")),
        int(record.get("gear_transitions") or 0),
        str(record.get("maneuver_id")),
    )


def _entry_maneuver_evaluation(
    scene: ApproachScene,
    endpoint: ApproachEndpoint,
) -> Optional[dict]:
    """Generate and gate the scene-derived Entry maneuver family for ``endpoint``.

    The manoeuvres start from the *predicted post-Alignment Entry start pose*,
    target the production route's own measured final pose, and are audited by
    (a) the production Entry route audit and (b) the production swept-cell
    query against the measured grid. No threshold is introduced here.
    """

    if scene.handoff is None or scene.handoff.alignment_target is None:
        return None
    if scene.inputs is None:
        return None
    target = scene.handoff.alignment_target
    builder = ENTRY_ROUTE_BUILDERS.get(
        (str(target.bay_id), str(target.slot_node_id))
    )
    if builder is None:
        return None
    base = {
        "maneuver_count": 0,
        "maneuvers": [],
        "selected_maneuver": None,
        "feasible_maneuver_ids": [],
        "budget_m": ENTRY_MANEUVER_BUDGET_M,
        "max_segments": ENTRY_MANEUVER_MAX_SEGMENTS,
    }
    prediction = predict_alignment(
        endpoint,
        target=target,
        max_alignment_rounds=MAX_ALIGNMENT_ROUNDS,
        approach_area_radius_m=APPROACH_AREA_RADIUS_M,
        # Scene planning is executed as an evaluated fixed trajectory that
        # ends at the staging pose. The standard Approach terminal-area gate
        # applies to the endpoint-plan executor, not to this trajectory mode.
        enforce_approach_area=False,
    )
    if not prediction.ok:
        return {
            **base,
            "status": "ALIGNMENT_REJECTED",
            "ok": False,
            "alignment_status": prediction.status,
            "entry_start_pose": list(prediction.predicted_pose),
            "reasons": [
                f"alignment:{reason}" for reason in prediction.reasons
            ],
        }
    entry_start = prediction.predicted_pose
    task_id = f"{scene.scene_id}:{endpoint.endpoint_id}:scene-entry"
    try:
        production_route, production_audit = builder(
            task_id=task_id,
            actual_pose=entry_start,
            obstacle_points=tuple(getattr(target, "obstacle_points", ()) or ()),
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
        )
    except (EntryGeometryError, TypeError, ValueError) as error:
        return {
            **base,
            "status": "ENTRY_ROUTE_REJECTED",
            "ok": False,
            "alignment_status": prediction.status,
            "entry_start_pose": list(entry_start),
            "reasons": [
                "production_entry_route_unavailable:"
                f"{type(error).__name__}:{error}"
            ],
        }
    terminal = (
        float(production_route.target_pose[0]),
        float(production_route.target_pose[1]),
        float(production_route.target_heading_rad),
    )
    maneuvers = derive_entry_maneuvers(
        entry_start_pose=entry_start,
        terminal_pose=terminal[:2],
        terminal_heading_rad=terminal[2],
        bay_polygon=tuple(getattr(target, "bay_polygon")),
        entry_xy=tuple(getattr(target, "entry_xy")),
        wheelbase_m=scene.wheelbase_m,
        max_steer_rad=scene.max_steer_rad,
        production_points=production_route.points,
    )
    records: list[dict] = []
    full_records: dict[str, dict] = {}
    for maneuver in maneuvers:
        if maneuver.strategy == MANEUVER_PRODUCTION_ROUTE:
            route = production_route
            route_audit = production_audit
        elif maneuver.path_length_m > ENTRY_MANEUVER_BUDGET_M + 1e-6:
            # The geometry is already longer than the production Entry budget;
            # nothing downstream can make it executable, so it is rejected
            # without the (expensive) route/sweep audits.
            records.append(
                {
                    "maneuver_id": maneuver.maneuver_id,
                    "strategy": maneuver.strategy,
                    "word": maneuver.word,
                    "radius_m": (
                        None
                        if maneuver.radius_m is None
                        else round(maneuver.radius_m, 4)
                    ),
                    "status": "ENTRY_ROUTE_REJECTED",
                    "ok": False,
                    "reasons": [
                        "entry_route_length_exceeds_budget:"
                        f"{maneuver.path_length_m:.3f}>"
                        f"{ENTRY_MANEUVER_BUDGET_M:.3f}"
                    ],
                    "path_length_m": round(maneuver.path_length_m, 4),
                    "route_hash": None,
                    "steering_margin_deg": None,
                    "max_required_steer_deg": None,
                    "terminal_boundary_clearance_m": None,
                    "known_obstacle_cell_count": None,
                    "unknown_cell_count": None,
                    "outside_coverage_pair_count": None,
                    "segment_count": None,
                    "budget_ok": False,
                    "sweep_evaluated": False,
                    "directions": list(maneuver.motion_directions),
                    "gear_transitions": maneuver.gear_transitions,
                    "execution_supported": False,
                    "geometry_hash": maneuver_geometry_hash(maneuver),
                }
            )
            continue
        else:
            try:
                route, route_audit = build_entry_maneuver_route(
                    target, maneuver, task_id=task_id
                )
            except (EntryGeometryError, TypeError, ValueError) as error:
                records.append(
                    {
                        "maneuver_id": maneuver.maneuver_id,
                        "strategy": maneuver.strategy,
                        "word": maneuver.word,
                        "radius_m": maneuver.radius_m,
                        "status": "ENTRY_ROUTE_REJECTED",
                        "ok": False,
                        "reasons": [
                            "entry_route_build_failed:"
                            f"{type(error).__name__}:{error}"
                        ],
                        "path_length_m": round(maneuver.path_length_m, 4),
                        "route_hash": None,
                        "steering_margin_deg": None,
                        "max_required_steer_deg": None,
                        "terminal_boundary_clearance_m": None,
                        "known_obstacle_cell_count": None,
                        "unknown_cell_count": None,
                        "outside_coverage_pair_count": None,
                        "segment_count": None,
                        "budget_ok": None,
                        "sweep_evaluated": False,
                        "directions": list(maneuver.motion_directions),
                        "gear_transitions": maneuver.gear_transitions,
                        "execution_supported": False,
                        "geometry_hash": maneuver_geometry_hash(maneuver),
                    }
                )
                continue
        budget_reason = None
        budget_ok = True
        if route.length_m > ENTRY_MANEUVER_BUDGET_M + 1e-9:
            budget_ok = False
            budget_reason = (
                f"entry_route_length_exceeds_budget:"
                f"{route.length_m:.3f}>{ENTRY_MANEUVER_BUDGET_M:.3f}"
            )
        elif len(route.segments) > ENTRY_MANEUVER_MAX_SEGMENTS:
            budget_ok = False
            budget_reason = (
                f"entry_route_segments_exceed_budget:"
                f"{len(route.segments)}>{ENTRY_MANEUVER_MAX_SEGMENTS}"
            )
        swept: Optional[dict] = None
        if budget_ok and route_audit.get("ok"):
            swept = _swept_entry_audit(scene, maneuver)
        status, reasons = _entry_maneuver_status(
            route_audit=route_audit,
            swept=swept,
            budget_ok=budget_ok,
            budget_reason=budget_reason,
        )
        geometry_status = status
        status, reasons, execution_supported = _gate_maneuver_direction(
            status, reasons, maneuver
        )
        turn = dict(route_audit.get("turn") or {})
        required = turn.get("max_required_steer_deg")
        max_steer = turn.get("max_steer_deg")
        record = {
            "maneuver_id": maneuver.maneuver_id,
            "strategy": maneuver.strategy,
            "word": maneuver.word,
            "radius_m": (
                None
                if maneuver.radius_m is None
                else round(maneuver.radius_m, 4)
            ),
            "status": status,
            "geometry_status": geometry_status,
            "direction_execution_supported": execution_supported,
            "ok": status == "ENTRY_AUDIT_OK",
            "reasons": reasons[:6],
            "path_length_m": round(route.length_m, 4),
            "route_hash": route.route_hash if execution_supported else None,
            "directions": list(maneuver.motion_directions),
            "gear_transitions": maneuver.gear_transitions,
            "execution_supported": execution_supported,
            "geometry_hash": maneuver_geometry_hash(maneuver),
            "steering_margin_deg": (
                None
                if required is None or max_steer is None
                else round(float(max_steer) - float(required), 3)
            ),
            "max_required_steer_deg": required,
            "terminal_boundary_clearance_m": route_audit.get(
                "terminal_boundary_clearance_m"
            ),
            "known_obstacle_cell_count": (
                None
                if swept is None
                else len(swept.get("known_cell_ids") or ())
            ),
            "unknown_cell_count": (
                None
                if swept is None
                else len(swept.get("unknown_cell_ids") or ())
            ),
            "outside_coverage_pair_count": (
                None
                if swept is None
                else swept.get("outside_coverage_pair_count")
            ),
            "segment_count": len(route.segments),
            "budget_ok": budget_ok,
            "sweep_evaluated": swept is not None,
        }
        records.append(record)
        if status == "ENTRY_AUDIT_OK":
            sampled = maneuver_poses(maneuver, step_m=ENTRY_STEP_M)
            sampled_directions = (
                tuple(
                    maneuver.directions[sample.primitive_index]
                    for sample in sampled
                )
                if maneuver.primitives
                else (DIRECTION_FORWARD,) * len(sampled)
            )
            sections: list[dict] = []
            for index, direction in enumerate(sampled_directions):
                if not sections or sections[-1]["direction"] != direction:
                    sections.append(
                        {
                            "start_index": index,
                            "end_index": index,
                            "direction": direction,
                        }
                    )
                else:
                    sections[-1]["end_index"] = index
            full_records[maneuver.maneuver_id] = {
                **record,
                "poses": [
                    [
                        round(sample.x, 6),
                        round(sample.y, 6),
                        round(sample.yaw_rad, 9),
                    ]
                    for sample in sampled
                ],
                "direction_sections": sections,
                "primitive_directions": list(maneuver.directions),
                "cusp_poses": [
                    [round(value, 6) for value in pose]
                    for pose in maneuver.cusp_poses
                ],
                "start_pose": {
                    "x_m": round(maneuver.start_pose[0], 6),
                    "y_m": round(maneuver.start_pose[1], 6),
                    "yaw_rad": maneuver.start_pose[2],
                },
                "terminal_pose": {
                    "x_m": round(terminal[0], 6),
                    "y_m": round(terminal[1], 6),
                    "yaw_rad": terminal[2],
                },
                "via_pose": maneuver.via_pose,
                "route_id": route.route_id,
                "target_heading_rad": terminal[2],
                "turn": {
                    "max_required_steer_deg": required,
                    "max_steer_deg": max_steer,
                    "min_radius_m": turn.get("min_radius_m"),
                },
                "terminal_footprint_inside_bay": route_audit.get(
                    "terminal_footprint_inside_bay"
                ),
                "points": [
                    [round(x, 6), round(y, 6)] for x, y in maneuver.points
                ],
            }

    feasible = [record for record in records if record["ok"]]
    forward_records = [
        record for record in records if record["directions"] == ["FORWARD"]
    ]
    reverse_records = [
        record for record in records if record["directions"] == ["REVERSE"]
    ]
    mixed_records = [
        record
        for record in records
        if len(record["directions"]) > 1
    ]
    selected_maneuver: Optional[dict] = None
    if feasible:
        production = next(
            (
                record
                for record in feasible
                if record["maneuver_id"] == MANEUVER_PRODUCTION_ROUTE
            ),
            None,
        )
        chosen = (
            production
            if production is not None
            else min(feasible, key=_entry_maneuver_rank_key)
        )
        selected_maneuver = full_records[chosen["maneuver_id"]]
        status = "ENTRY_AUDIT_OK"
        reasons: list[str] = []
    elif any(record["status"] == "ENTRY_ROUTE_UNKNOWN" for record in records):
        status = "ENTRY_ROUTE_UNKNOWN"
        reasons = [
            "entry_maneuver_evidence_insufficient",
            f"maneuver_count={len(records)}",
        ]
        for record in records[: _MAX_ENTRY_REASONS]:
            for reason in record["reasons"][:2]:
                reasons.append(f"{record['maneuver_id']}:{reason}")
    else:
        status = "ENTRY_ROUTE_REJECTED"
        reasons = [
            "all_entry_maneuvers_rejected",
            f"maneuver_count={len(records)}",
        ]
        for record in records[: _MAX_ENTRY_REASONS]:
            for reason in record["reasons"][:2]:
                reasons.append(f"{record['maneuver_id']}:{reason}")
    return {
        **base,
        "status": status,
        "ok": bool(feasible),
        "alignment_status": prediction.status,
        "entry_start_pose": list(entry_start),
        "maneuver_count": len(records),
        "maneuvers": records,
        "forward_maneuver_count": len(forward_records),
        "reverse_maneuver_count": len(reverse_records),
        "mixed_gear_maneuver_count": len(mixed_records),
        "executable_maneuver_count": sum(
            1 for record in records if record.get("execution_supported")
        ),
        "executable_directions": sorted(ENTRY_EXECUTABLE_DIRECTIONS),
        "feasible_maneuver_ids": [
            record["maneuver_id"] for record in feasible
        ],
        "selected_maneuver": selected_maneuver,
        "reasons": list(dict.fromkeys(reasons))[:_MAX_ENTRY_REASONS],
    }


def _entry_maneuver_summary(value: Mapping[str, Any]) -> dict:
    return {
        "status": value.get("status"),
        "ok": bool(value.get("ok")),
        "alignment_status": value.get("alignment_status"),
        "entry_start_pose": value.get("entry_start_pose"),
        "maneuver_count": value.get("maneuver_count"),
        "forward_maneuver_count": value.get("forward_maneuver_count"),
        "reverse_maneuver_count": value.get("reverse_maneuver_count"),
        "mixed_gear_maneuver_count": value.get("mixed_gear_maneuver_count"),
        "executable_maneuver_count": value.get("executable_maneuver_count"),
        "executable_directions": list(value.get("executable_directions") or ()),
        "feasible_maneuver_ids": list(value.get("feasible_maneuver_ids") or ()),
        "selected_maneuver_id": (
            None
            if value.get("selected_maneuver") is None
            else value["selected_maneuver"].get("maneuver_id")
        ),
        "reasons": list(value.get("reasons") or ())[:6],
    }


def _downstream(
    scene: ApproachScene,
    endpoint: ApproachEndpoint,
    candidate: ConnectorCandidate,
    record: Mapping[str, Any],
    *,
    entry_maneuvers: Optional[Mapping[str, Any]] = None,
) -> dict:
    tolerance = scene.tolerances
    # Alignment is measured against the declared staging reference, not the bay
    # centre: production Alignment compares the vehicle to its target reference.
    reference_x, reference_y = scene.alignment_reference_xy
    reference_heading = scene.alignment_reference_heading_rad
    forward = (math.cos(reference_heading), math.sin(reference_heading))
    left = (-math.sin(reference_heading), math.cos(reference_heading))
    dx = endpoint.x - reference_x
    dy = endpoint.y - reference_y
    longitudinal = dx * forward[0] + dy * forward[1]
    lateral = dx * left[0] + dy * left[1]
    heading_error = abs(
        math.degrees(_wrap(endpoint.yaw_rad - reference_heading))
    )
    final = candidate.primitives[-1].end
    final_matches_endpoint = (
        math.hypot(final.x - endpoint.x, final.y - endpoint.y) <= 1e-6
        and abs(math.degrees(_wrap(final.yaw_rad - endpoint.yaw_rad))) <= 1e-6
    )
    final_heading_matches_target = (
        abs(math.degrees(_wrap(final.yaw_rad - reference_heading))) <= 1e-6
    )
    endpoint_footprint = record["endpoint_footprint"]
    within_tolerance = (
        abs(longitudinal) <= tolerance.longitudinal_m + _EPS
        and abs(lateral) <= tolerance.lateral_m + _EPS
        and heading_error <= tolerance.heading_deg + _EPS
    )
    alignment_ok = (
        within_tolerance
        and endpoint_footprint["status"] == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
        and final_matches_endpoint
        and final_heading_matches_target
    )
    entry: dict[str, Any]
    if scene.handoff is not None and scene.handoff.entry_evaluator is not None:
        result = scene.handoff.entry_evaluator(endpoint)
        entry = {
            "status": result["status"],
            "source": "scene-declared Entry evaluator (production Alignment/Entry)",
            "ok": result["ok"],
            "reasons": list(result.get("reasons", [])),
            "geometry_status": result.get("geometry_status"),
            "unresolved": list(result.get("unresolved", [])),
            "details": result,
        }
    elif scene.handoff is not None and scene.handoff.alignment_target is not None:
        evaluation = evaluate_approach_endpoint(
            endpoint,
            target=scene.handoff.alignment_target,
            task_id=f"{scene.scene_id}:{endpoint.endpoint_id}",
            enforce_approach_area=False,
        )
        entry = {
            "status": "ENTRY_AUDIT_OK" if evaluation.ok else "ENTRY_AUDIT_FAILED",
            "source": "production approach_feasibility.evaluate_approach_endpoint",
            "ok": evaluation.ok,
            "reasons": list(evaluation.reasons),
            "geometry_status": scene.handoff.geometry_status,
            "unresolved": [],
            "alignment_status": evaluation.alignment_status,
            "metrics": dict(evaluation.metrics),
        }
        if (
            scene.entry_maneuver_search
            and entry_maneuvers is not None
            and entry_maneuvers.get("status") != "ALIGNMENT_REJECTED"
        ):
            # CAP-15-07-02B: the production Entry record above is the
            # single-profile verdict. The scene-derived maneuver family (which
            # includes that same production route) is the real gate; its
            # production-route record is retained below for comparison.
            entry = {
                "status": entry_maneuvers["status"],
                "source": (
                    "scene-derived Entry maneuvers: production route + "
                    "forward-only Dubins family from measured geometry"
                ),
                "ok": bool(entry_maneuvers.get("ok")),
                "reasons": list(entry_maneuvers.get("reasons") or ()),
                "geometry_status": "production_route",
                "unresolved": [],
                "alignment_status": evaluation.alignment_status,
                "metrics": dict(evaluation.metrics),
                "production_route": {
                    "status": "ENTRY_AUDIT_OK" if evaluation.ok else "ENTRY_AUDIT_FAILED",
                    "ok": evaluation.ok,
                    "reasons": list(evaluation.reasons),
                },
                "maneuver_summary": _entry_maneuver_summary(entry_maneuvers),
                "maneuver_count": entry_maneuvers.get("maneuver_count"),
                "maneuvers": list(entry_maneuvers.get("maneuvers") or ()),
                "selected_maneuver": entry_maneuvers.get("selected_maneuver"),
            }
    else:
        entry = {
            "status": "PENDING_ENTRY_GEOMETRY_UNDEFINED",
            "source": "no production Entry/Alignment geometry for this scene",
            "ok": None,
            "reasons": [],
            "geometry_status": None,
            "unresolved": [],
            "alignment_status": "NOT_EVALUATED",
            "metrics": {},
        }
    if not alignment_ok:
        status = "CONNECTOR_TO_ALIGNMENT_FAILED"
    elif entry["status"] in (
        "ENTRY_AUDIT_FAILED",
        "ENTRY_ROUTE_REJECTED",
        "ALIGNMENT_REJECTED",
        # The Entry maneuver search itself failed (it raised). That is a hard
        # rejection, not an estimated-boundary success: mapping it here keeps
        # it in the CLASS_ENTRY_INCOMPATIBLE branch so it can never be
        # reclassified as FEASIBLE downstream.
        "ENTRY_MANEUVER_SEARCH_FAILED",
    ):
        status = "ENTRY_AUDIT_FAILED"
    elif entry["status"] == "ALIGNMENT_BOUNDARY_UNRESOLVED":
        status = "ENTRY_BOUNDARY_UNRESOLVED"
    elif entry["status"] in (
        "PENDING_ENTRY_GEOMETRY_UNDEFINED",
        "ENTRY_ROUTE_UNKNOWN",
    ):
        status = (
            "CONNECTOR_TO_ALIGNMENT_OK_ENTRY_PENDING"
            if entry["status"] == "PENDING_ENTRY_GEOMETRY_UNDEFINED"
            else "ENTRY_EVIDENCE_UNKNOWN"
        )
    elif entry.get("geometry_status") == "production_route":
        status = "FULL_CHAIN_GEOMETRIC_OK_PENDING_KINEMATICS"
    else:
        status = "CONNECTOR_TO_ALIGNMENT_OK_ENTRY_OK_ESTIMATED_BOUNDARY"
    return {
        "connector_to_alignment": {
            "endpoint_id": endpoint.endpoint_id,
            "alignment_reference_xy_m": [
                round(reference_x, 6),
                round(reference_y, 6),
            ],
            "longitudinal_error_m": round(longitudinal, 9),
            "lateral_error_m": round(lateral, 9),
            "heading_error_deg": round(heading_error, 9),
            "tolerance_longitudinal_m": tolerance.longitudinal_m,
            "tolerance_lateral_m": tolerance.lateral_m,
            "tolerance_heading_deg": tolerance.heading_deg,
            "within_tolerances": within_tolerance,
            "endpoint_footprint_status": endpoint_footprint["status"],
            "final_pose_matches_endpoint": final_matches_endpoint,
            "final_heading_matches_target": final_heading_matches_target,
            "status": "GEOMETRIC_CONTINUITY_VALID"
            if alignment_ok
            else "GEOMETRIC_CONTINUITY_FAILED",
        },
        "alignment_to_entry": entry,
        "status": status,
    }


def evaluate_connector(
    scene: ApproachScene,
    candidate: ConnectorCandidate,
    endpoint: ApproachEndpoint,
    config: Optional[SearchConfig] = None,
    *,
    store_poses: bool = True,
    entry_maneuvers: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Evaluate one connector with the production evaluator and the full chain."""

    if scene.inputs is None:
        raise ValueError("connector evaluation requires the scene occupancy grid")
    config = config or SearchConfig()
    if candidate.family_id.startswith("STRAIGHT"):
        config = replace(
            config,
            endpoint_position_tolerance_m=STRAIGHT_ENDPOINT_TOL_M,
            endpoint_heading_tolerance_rad=STRAIGHT_HEADING_TOL_RAD,
        )
    path_candidate = candidate.to_path_candidate()
    # In staging-entry mode the connector target is the pre-Entry staging pose,
    # so the target tolerance is checked against the scene's declared alignment
    # reference, not the in-bay slot centre. The slot's usable region describes
    # the final bay, not the staging pose, so it is not applied here; the Entry
    # audit below is the downstream check for the bay itself.
    evaluation = evaluate_candidate(
        scene.inputs,
        path_candidate,
        config,
        store_poses=False,
        target_reference_xy=scene.alignment_reference_xy,
        target_reference_heading_rad=scene.alignment_reference_heading_rad,
        check_target_region=(scene.mode == HANDOFF_IN_BAY_ALIGNMENT),
    )
    forward = _forward_only_check(scene, candidate)
    audit = _cell_audit(
        scene,
        sample_primitives(candidate.primitives, config.sample_step_m),
        config,
    )
    endpoint_footprint = _endpoint_footprint(scene, candidate.target)
    record_for_downstream = {"endpoint_footprint": endpoint_footprint}
    downstream = _downstream(
        scene,
        endpoint,
        candidate,
        record_for_downstream,
        entry_maneuvers=entry_maneuvers,
    )

    reasons: list[str] = []
    hard = list(evaluation.hard_failures)
    if any(
        failure == "footprint_intersects_known_obstacle_cell"
        or failure.startswith("obstacle_clearance_below_required:")
        for failure in hard
    ):
        reasons.append(CLASS_KNOWN_OBSTACLE)
    if any(
        failure
        in (
            "wheel_stop_clearance_below_required",
            "west_wall_clearance_below_required",
        )
        for failure in hard
    ):
        reasons.append(CLASS_GEOMETRY)
    if any(
        failure
        in (
            "primitive_position_discontinuity",
            "primitive_heading_discontinuity",
            "candidate_endpoint_residual_position",
            "candidate_endpoint_residual_heading",
            "start_position_error",
            "start_heading_error",
            "target_longitudinal_error_exceeds_tolerance",
            "target_lateral_error_exceeds_tolerance",
            "target_heading_error_exceeds_tolerance",
            "target_outside_center_region",
            "target_footprint_outside_usable_region",
        )
        for failure in hard
    ):
        reasons.append(CLASS_GEOMETRY)
    if any(failure.startswith("steering_limit_exceeded") for failure in hard) or (
        forward["status"] not in ("FORWARD_ONLY_VALID", "BIDIRECTIONAL_VALID")
    ):
        reasons.append(CLASS_KINEMATICS)
    if audit["unknown_cell_count"] or audit["unknown_pose_count"]:
        reasons.append(CLASS_UNKNOWN)
    if audit["outside_coverage_pose_count"]:
        reasons.append(CLASS_OUTSIDE_GRID)
    if downstream["status"] == "CONNECTOR_TO_ALIGNMENT_FAILED":
        reasons.append(CLASS_DOWNSTREAM_INCOMPATIBLE)
    if downstream["status"] == "ENTRY_EVIDENCE_UNKNOWN":
        reasons.append(CLASS_UNKNOWN)
    elif downstream["status"] == "CONNECTOR_TO_ALIGNMENT_FAILED":
        reasons.append(CLASS_ALIGNMENT_INCOMPATIBLE)
    elif downstream["status"] == "ENTRY_AUDIT_FAILED":
        reasons.append(CLASS_ENTRY_INCOMPATIBLE)
    if downstream["status"] == "ENTRY_BOUNDARY_UNRESOLVED":
        reasons.append(CLASS_PENDING_BOUNDARY)
    deduped = list(dict.fromkeys(reasons))

    if CLASS_KNOWN_OBSTACLE in deduped:
        classification = CLASS_KNOWN_OBSTACLE
    elif CLASS_GEOMETRY in deduped:
        classification = CLASS_GEOMETRY
    elif CLASS_KINEMATICS in deduped:
        classification = CLASS_KINEMATICS
    elif CLASS_ALIGNMENT_INCOMPATIBLE in deduped:
        classification = CLASS_ALIGNMENT_INCOMPATIBLE
    elif CLASS_ENTRY_INCOMPATIBLE in deduped:
        classification = CLASS_ENTRY_INCOMPATIBLE
    elif CLASS_OUTSIDE_GRID in deduped:
        classification = CLASS_OUTSIDE_GRID
    elif CLASS_UNKNOWN in deduped:
        classification = CLASS_UNKNOWN
    elif downstream["status"] == "CONNECTOR_TO_ALIGNMENT_OK_ENTRY_PENDING":
        classification = CLASS_PENDING_DOWNSTREAM
        deduped = [CLASS_PENDING_DOWNSTREAM]
    elif (
        downstream["status"]
        == "CONNECTOR_TO_ALIGNMENT_OK_ENTRY_OK_ESTIMATED_BOUNDARY"
    ):
        classification = CLASS_PENDING_BOUNDARY
        deduped = [CLASS_PENDING_BOUNDARY]
    elif CLASS_PENDING_BOUNDARY in deduped:
        classification = CLASS_PENDING_BOUNDARY
    else:
        classification = CLASS_FEASIBLE
        deduped = [CLASS_FEASIBLE]

    execution_samples = sample_primitives(
        candidate.primitives, config.sample_step_m
    )
    return {
        "candidate_id": candidate.candidate_id,
        "family_id": candidate.family_id,
        "endpoint_id": candidate.endpoint_id,
        "parameters": dict(candidate.parameters),
        "classification": classification,
        "blocking_reasons": deduped,
        "evaluator_classification": evaluation.classification,
        "evaluator_hard_failures": list(evaluation.hard_failures),
        "evaluator_unknown_reasons": list(evaluation.unknown_reasons),
        "known_obstacle_cell_count": audit["known_obstacle_cell_count"],
        "known_obstacle_pose_count": audit["known_obstacle_pose_count"],
        "unknown_cell_count": audit["unknown_cell_count"],
        "unknown_pose_count": audit["unknown_pose_count"],
        "outside_coverage_pose_count": audit["outside_coverage_pose_count"],
        "known_obstacle_cells": audit["known_obstacle_cells"],
        "unknown_cell_indices": audit["unknown_cell_indices"],
        "first_known_pose": audit["first_known_pose"],
        "first_unknown_pose": audit["first_unknown_pose"],
        "min_obstacle_clearance_m": evaluation.min_known_clearance_m,
        "min_obstacle_id": evaluation.min_known_obstacle_id,
        "min_boundary_clearance_m": evaluation.min_boundary_clearance_m,
        "min_boundary_id": evaluation.min_boundary_id,
        "path_length_m": evaluation.path_length_m,
        "sample_count": evaluation.sample_count,
        "max_required_steer_deg": evaluation.max_required_steer_deg,
        "steering_limit_deg": math.degrees(scene.max_steer_rad),
        "forward_only": forward,
        "gear_transitions": forward["gear_transitions"],
        "reverse_segment_count": forward["reverse_segment_count"],
        "reverse_length_m": forward["reverse_length_m"],
        "motion_directions": list(forward["motion_directions"]),
        "steering_profile_deg": [
            round(item.required_steer_deg(scene.wheelbase_m), 6)
            for item in candidate.primitives
        ],
        "cusp_poses": list(forward["cusp_poses"]),
        "bidirectional": forward["reverse_segment_count"] > 0,
        "endpoint_footprint": endpoint_footprint,
        "downstream": downstream,
        "primitive_sequence": [item.to_metadata() for item in candidate.primitives],
        # The exact sampled trajectory the execution entry consumes. It is
        # derived from the same primitives the evaluator just audited; no
        # second planner runs before execution.
        "execution_poses": [
            [round(pose.x, 6), round(pose.y, 6), round(pose.yaw_rad, 9)]
            for pose in execution_samples
        ],
        "execution_gears": [pose.gear for pose in execution_samples],
        "pose_checks": audit["pose_checks"] if store_poses else None,
    }


def _endpoint_footprint(scene: ApproachScene, target: Pose2D) -> dict:
    assert scene.inputs is not None
    cells = intersected_cells(scene.inputs, target.x, target.y, target.yaw_rad)
    if cells is None:
        return {
            "status": CLASS_UNKNOWN,
            "cell_count": 0,
            "outside_coverage": True,
            "known_obstacle_cells": 0,
            "unknown_cells": 0,
        }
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
        "outside_coverage": False,
        "known_obstacle_cells": counts[STATUS_KNOWN],
        "unknown_cells": counts[STATUS_UNKNOWN],
    }


@dataclass(frozen=True)
class EndpointPlan:
    endpoint: ApproachEndpoint
    candidates: tuple[ConnectorCandidate, ...]
    generation_failures: Mapping[str, int]

    def to_metadata(self) -> dict:
        return {
            "endpoint": self.endpoint.to_metadata(),
            "generated_candidate_count": len(self.candidates),
            "candidate_ids": [item.candidate_id for item in self.candidates],
            "generation_failures": dict(sorted(self.generation_failures.items())),
        }


@dataclass(frozen=True)
class SceneApproachPlan:
    scene: ApproachScene
    endpoints: tuple[ApproachEndpoint, ...]
    searched_endpoints: tuple[ApproachEndpoint, ...]
    endpoint_plans: tuple[EndpointPlan, ...]
    evaluations: tuple[Mapping[str, Any], ...]
    classification_counts: Mapping[str, int]
    feasible_candidate_ids: tuple[str, ...]
    truncated: bool = False
    topology_search: bool = False
    topology_results: tuple[Mapping[str, Any], ...] = ()
    #: CAP-15-07-02B: per-endpoint scene-derived Entry maneuver set.
    entry_maneuvers: Mapping[str, Any] = field(default_factory=dict)

    @property
    def search_telemetry(self) -> dict:
        """Aggregated bounded-search termination evidence.

        A budget-limited search is never reported as exhaustive.  Only an
        invocation that ended with an empty open set can support the
        ``SEARCH_COMPLETED_NO_PATH`` claim.
        """

        results = [dict(item) for item in self.topology_results]
        reasons: dict[str, int] = {}
        for item in results:
            termination = item.get("termination") or {}
            reason = str(termination.get("reason") or "SEARCH_FAILED")
            reasons[reason] = reasons.get(reason, 0) + 1
        reasons = dict(sorted(reasons.items()))
        expansions_total = sum(int(item.get("expansions") or 0) for item in results)
        budget_total = sum(
            int(item.get("expansion_budget") or 0) for item in results
        )
        budget_exhausted = sum(
            1
            for item in results
            if (item.get("termination") or {}).get("budget_exhausted")
        )
        open_set_empty = sum(
            1
            for item in results
            if (item.get("termination") or {}).get("open_set_empty")
        )
        route_found = sum(
            1
            for item in results
            if (item.get("termination") or {}).get("route_found")
        )
        gear_transitions_total = sum(
            int((item.get("gear") or {}).get("transitions") or 0)
            for item in results
        )
        reverse_segments_total = sum(
            int((item.get("gear") or {}).get("reverse_segment_count") or 0)
            for item in results
        )
        reverse_length_total = sum(
            float((item.get("gear") or {}).get("reverse_length_m") or 0.0)
            for item in results
        )
        exhaustive = bool(results) and all(
            reason == "SEARCH_COMPLETED_NO_PATH" for reason in reasons
        )
        return {
            "invocation_count": len(results),
            "expansions_total": expansions_total,
            "expansion_budget_total": budget_total,
            "termination_counts": reasons,
            "route_found_count": route_found,
            "gear_transitions_total": gear_transitions_total,
            "reverse_segments_total": reverse_segments_total,
            "reverse_length_total_m": round(reverse_length_total, 6),
            "budget_exhausted_count": budget_exhausted,
            "open_set_empty_count": open_set_empty,
            "search_exhaustive_no_path": exhaustive,
            "not_exhaustive_reason": (
                None
                if exhaustive
                else (
                    "no_search_invoked"
                    if not results
                    else "one or more searches were budget-limited, "
                    "blocked, closure-limited or failed"
                )
            ),
        }

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.scene_approach_planning.v1",
            "scene": self.scene.to_metadata(),
            "derived_endpoint_count": len(self.endpoints),
            "searched_endpoint_count": len(self.searched_endpoints),
            "searched_endpoint_ids": [
                item.endpoint_id for item in self.searched_endpoints
            ],
            "candidate_count": len(self.evaluations),
            "truncated": self.truncated,
            "topology_search": self.topology_search,
            "topology_results": [dict(item) for item in self.topology_results],
            "search_telemetry": self.search_telemetry,
            "entry_maneuvers": {
                key: _entry_maneuver_summary(value)
                for key, value in self.entry_maneuvers.items()
            },
            "classification_counts": dict(sorted(self.classification_counts.items())),
            "feasible_candidate_ids": list(self.feasible_candidate_ids),
            "endpoint_generation_failures": {
                plan.endpoint.endpoint_id: dict(sorted(plan.generation_failures.items()))
                for plan in self.endpoint_plans
            },
        }


def _search_evaluator(scene: ApproachScene, endpoint: ApproachEndpoint):
    """Evaluator callback injected into the bounded topology search.

    It builds the real ``ConnectorCandidate`` and runs the unchanged
    ``evaluate_connector``; a closure is accepted only when the candidate
    classification is not a hard rejection.
    """

    rejected = {
        CLASS_KNOWN_OBSTACLE,
        CLASS_GEOMETRY,
        CLASS_KINEMATICS,
        CLASS_OUTSIDE_GRID,
        CLASS_ALIGNMENT_INCOMPATIBLE,
        CLASS_ENTRY_INCOMPATIBLE,
    }

    def evaluate(primitives):
        candidate = ConnectorCandidate(
            candidate_id=f"K_{endpoint.endpoint_id}_preview",
            family_id="HYBRID_ASTAR",
            start_pose=primitives[0].start,
            endpoint_id=endpoint.endpoint_id,
            target=Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad),
            primitives=tuple(primitives),
            parameters={"kind": "HYBRID_ASTAR"},
        )
        record = evaluate_connector(scene, candidate, endpoint)
        return {
            "accepted": record["classification"] not in rejected,
            "classification": record["classification"],
            "blocking_reasons": list(record["blocking_reasons"]),
            "known_obstacle_cell_count": record["known_obstacle_cell_count"],
            "unknown_cell_count": record["unknown_cell_count"],
            "outside_coverage_pose_count": record["outside_coverage_pose_count"],
        }

    return evaluate


def plan_scene_approach(
    scene: ApproachScene,
    *,
    config: Optional[SearchConfig] = None,
    max_endpoints: int = MAX_SEARCH_ENDPOINTS,
    max_candidates: int = MAX_CANDIDATES,
    store_poses: bool = True,
    topology_search: bool = False,
    topology_config: Optional[ConnectorSearchConfig] = None,
    include_short_dubins: bool = False,
    include_lead_in_families: bool = False,
    endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    ego_self_exclusion: bool = False,
    entry_maneuver_search: bool = False,
    bidirectional: bool = False,
) -> SceneApproachPlan:
    """Derive endpoints, build bounded connectors and evaluate the full chain."""

    if scene.inputs is None:
        raise ValueError("plan_scene_approach requires the scene occupancy grid")
    if max_candidates < 1 or max_candidates > MAX_CANDIDATES:
        raise ValueError(
            f"max_candidates must be within [1, {MAX_CANDIDATES}]"
        )
    config = config or SearchConfig()
    if ego_self_exclusion and not config.ego_self_exclusion:
        config = replace(config, ego_self_exclusion=True)
    if entry_maneuver_search and not scene.entry_maneuver_search:
        scene = replace(scene, entry_maneuver_search=True)
    if topology_config is not None and bidirectional and not topology_config.allow_reverse:
        topology_config = replace(topology_config, allow_reverse=True)
    derived = derive_approach_endpoints(scene)
    if endpoints is not None:
        searched = tuple(endpoints)
        if not searched or any(
            not isinstance(item, ApproachEndpoint) for item in searched
        ):
            raise ValueError("endpoints must contain ApproachEndpoint records")
    else:
        searched = select_search_endpoints(
            scene, derived, max_endpoints=max_endpoints
        )
    endpoint_plans: list[EndpointPlan] = []
    pairs: list[tuple[ApproachEndpoint, ConnectorCandidate]] = []
    truncated = False
    entry_maneuver_sets: dict[str, Any] = {}
    if scene.entry_maneuver_search:
        # One Entry maneuver set per endpoint: it depends only on the endpoint
        # and the predicted post-Alignment Entry start pose, not on the
        # connector that reaches it.
        for endpoint in searched:
            try:
                result = _entry_maneuver_evaluation(scene, endpoint)
            except Exception as error:  # noqa: BLE001 - recorded, fail closed
                result = {
                    "status": "ENTRY_MANEUVER_SEARCH_FAILED",
                    "ok": False,
                    "alignment_status": "NOT_EVALUATED",
                    "maneuver_count": 0,
                    "maneuvers": [],
                    "selected_maneuver": None,
                    "feasible_maneuver_ids": [],
                    "reasons": [f"{type(error).__name__}:{error}"],
                }
            if result is not None:
                entry_maneuver_sets[endpoint.endpoint_id] = result
    for endpoint in searched:
        families = default_connector_families(
            scene,
            endpoint,
            include_short_dubins=include_short_dubins,
            include_lead_in_families=include_lead_in_families,
        )
        generated, failures = build_connector_candidates(scene, endpoint, families)
        endpoint_plans.append(
            EndpointPlan(
                endpoint=endpoint,
                candidates=tuple(generated),
                generation_failures=failures,
            )
        )
        for candidate in generated:
            if len(pairs) >= max_candidates:
                truncated = True
                break
            pairs.append((endpoint, candidate))
        if truncated:
            break
    topology_results: list[dict] = []
    if topology_search:
        for endpoint in searched:
            search = plan_kinodynamic_connector(
                scene,
                endpoint,
                topology_config
                or ConnectorSearchConfig(
                    allow_reverse=bidirectional,
                    goal_trigger_heading_deg=180.0 if bidirectional else 35.0,
                    goal_trigger_distance_m=5.0 if bidirectional else 3.0,
                    max_closure_nodes=24 if bidirectional else 8,
                    continue_after_closure_budget=bidirectional,
                ),
                evaluate=_search_evaluator(scene, endpoint),
            )
            metadata = search.to_metadata(include_primitives=False)
            metadata["endpoint_id"] = endpoint.endpoint_id
            topology_results.append(metadata)
            if search.status == "PATH_FOUND" and search.primitives:
                pairs.append(
                    (
                        endpoint,
                        ConnectorCandidate(
                            candidate_id=(
                                f"K_{endpoint.endpoint_id}_HYBRID_ASTAR"
                            ),
                            family_id="HYBRID_ASTAR",
                            start_pose=search.primitives[0].start,
                            endpoint_id=endpoint.endpoint_id,
                            target=Pose2D(
                                endpoint.x, endpoint.y, endpoint.yaw_rad
                            ),
                            primitives=tuple(search.primitives),
                            parameters={
                                "kind": "HYBRID_ASTAR",
                                "search_status": search.status,
                                "search_expansions": search.expansions,
                                "allow_reverse": bool(
                                    (topology_config or ConnectorSearchConfig()).allow_reverse
                                ),
                                "gear_transitions": search.gear_transitions,
                                "reverse_segment_count": search.reverse_segment_count,
                                "reverse_length_m": round(search.reverse_length_m, 6),
                                "motion_directions": list(search.motion_directions),
                                "cusp_poses": [
                                    dict(item) for item in search.cusp_poses
                                ],
                                "search_termination": search.termination_metadata(),
                            },
                        ),
                    )
                )
    evaluations = tuple(
        evaluate_connector(
            scene,
            candidate,
            endpoint,
            config,
            store_poses=store_poses,
            entry_maneuvers=entry_maneuver_sets.get(endpoint.endpoint_id),
        )
        for endpoint, candidate in pairs
    )
    counts: dict[str, int] = {}
    for item in evaluations:
        counts[item["classification"]] = counts.get(item["classification"], 0) + 1
    feasible = tuple(
        item["candidate_id"]
        for item in evaluations
        if item["classification"] == CLASS_FEASIBLE
    )
    return SceneApproachPlan(
        scene=scene,
        endpoints=derived if endpoints is None else tuple(endpoints),
        searched_endpoints=searched,
        endpoint_plans=tuple(endpoint_plans),
        evaluations=evaluations,
        classification_counts=dict(sorted(counts.items())),
        feasible_candidate_ids=feasible,
        truncated=truncated,
        topology_search=topology_search,
        topology_results=tuple(topology_results),
        entry_maneuvers=entry_maneuver_sets,
    )


def audit_staging_endpoints(
    scene: ApproachScene,
    *,
    task_id: str,
) -> tuple[dict, ...]:
    """Run the production Alignment/Entry audit for every derived endpoint.

    This is the downstream layer on its own; it is used for scenes whose
    connector stage has no occupancy grid. It never claims a connector result.
    """

    if scene.mode != HANDOFF_STAGING_ENTRY or scene.handoff is None:
        raise ValueError("staging endpoint audit requires staging_entry mode")
    target = scene.handoff.alignment_target
    if target is None:
        raise ValueError("the handoff carries no production AlignmentTarget")
    records = []
    for endpoint in derive_approach_endpoints(scene):
        evaluation = evaluate_approach_endpoint(
            endpoint,
            target=target,
            task_id=f"{task_id}:{endpoint.endpoint_id}",
        )
        records.append(
            {
                "endpoint": endpoint.to_metadata(),
                "audit_ok": evaluation.ok,
                "reasons": list(evaluation.reasons),
                "alignment_status": evaluation.alignment_status,
                "alignment_phase": evaluation.alignment_phase,
                "metrics": dict(evaluation.metrics),
                "entry_audit": evaluation.entry_audit,
                "connector_stage": "PENDING_NO_OCCUPANCY_GRID",
            }
        )
    return tuple(records)


def rank_feasible_candidates(
    evaluations: Sequence[Mapping[str, Any]],
) -> list[dict]:
    """Rank only hard-feasible candidates, lexicographically.

    A soft cost must never override a hard constraint, so every candidate is
    first filtered on the hard-feasible classification. The keys are ordered and
    unweighted: larger steering margin, larger minimum obstacle clearance,
    larger minimum boundary clearance, shorter path, then candidate id.
    """

    feasible = [
        item for item in evaluations if item["classification"] == CLASS_FEASIBLE
    ]

    def key(item: Mapping[str, Any]) -> tuple:
        steering_margin = item["steering_limit_deg"] - item["forward_only"][
            "max_required_steer_deg"
        ]
        obstacle = item["min_obstacle_clearance_m"]
        boundary = item["min_boundary_clearance_m"]
        return (
            -steering_margin,
            -obstacle if obstacle is not None else math.inf,
            -boundary if boundary is not None else math.inf,
            item["path_length_m"],
            item["candidate_id"],
        )

    return [
        {
            "rank": index + 1,
            "candidate_id": item["candidate_id"],
            "family_id": item["family_id"],
            "endpoint_id": item["endpoint_id"],
            "path_length_m": item["path_length_m"],
            "steering_margin_deg": round(
                item["steering_limit_deg"]
                - item["forward_only"]["max_required_steer_deg"],
                6,
            ),
            "min_obstacle_clearance_m": item["min_obstacle_clearance_m"],
            "min_boundary_clearance_m": item["min_boundary_clearance_m"],
        }
        for index, item in enumerate(sorted(feasible, key=key))
    ]


def scene_snapshot(scene: ApproachScene) -> dict:
    """Compact scene fingerprint used to prove the planner is scene-driven."""

    snapshot = scene.to_metadata()
    snapshot["start_pose"] = (
        None
        if scene.inputs is None
        else scene.inputs.w6.start.to_metadata()
    )
    snapshot["endpoints"] = [
        item.to_metadata() for item in derive_approach_endpoints(scene)
    ]
    return snapshot
