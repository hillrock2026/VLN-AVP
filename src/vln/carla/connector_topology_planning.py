"""Obstacle-aware connector topology planning.

The analytic connector families decide a topology from the goal pose alone and
consult obstacles afterwards; the bounded Hybrid A* starts from the start pose
and has no notion of *which* manoeuvre it is building. This module adds the
missing layer: it enumerates a small, deterministic set of connector
**topologies** derived from the scene, and pushes every candidate through the
same staged evidence pipeline before anything downstream may use it.

Topologies
    ``DIRECT_ANALYTIC``
        the existing analytic LAL / Dubins / LALAL families from
        :mod:`vln.carla.scene_approach_planning`;
    ``EASTWARD_SWEEP``
        a lateral lead (left arc, optional straight, right arc) followed by a
        long-way ``LALAL_RL`` sweep into the endpoint, parameterised by the
        scene geometry rather than a fixed cell set;
    ``OBSTACLE_AWARE_LATTICE``
        the bounded Hybrid A* from :mod:`vln.carla.kinodynamic_connector_search`,
        used as an escape hatch when no analytic topology is clear.

Staged evidence pipeline (each stage fails closed)
    1. *closure* - the merged primitive chain must end exactly on the endpoint
       pose; otherwise the candidate is ``EXACT_CLOSURE_BLOCKED``, which is a
       search outcome, never a proof of infeasibility;
    2. *geometry* - every sampled pose is checked with the complete vehicle
       footprint via the production ``intersected_cells`` helper. The result is
       exactly one of ``CLEAR``, ``UNKNOWN``, ``OUTSIDE`` or ``INFEASIBLE``;
       KNOWN cells are INFEASIBLE, leaving the measured coverage is OUTSIDE,
       UNKNOWN cells are UNKNOWN, and CLEAR requires all three to be absent;
    3. *kinematics* - only a geometrically CLEAR candidate is asked whether it
       is forward-only, joint-continuous and inside the steering limit;
    4. *downstream* - only then does the unchanged production
       ``evaluate_connector`` run, which adds clearance/polygon evidence and the
       Alignment/Entry compatibility verdict.

Only a candidate whose final classification is ``FEASIBLE`` is executable;
``PENDING_DOWNSTREAM`` (no production Entry geometry), ``UNKNOWN``, ``OUTSIDE``
and every search status stay non-executable. Search exhaustion and closure
failure are reported as their own statuses and are never collapsed into
``INFEASIBLE``.

Nothing here imports CARLA, starts a session, asks for authorization or moves a
vehicle.
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.kinodynamic_connector_search import (
    STATUS_EXACT_CLOSURE_BLOCKED,
    STATUS_NO_PATH,
    STATUS_PATH_FOUND,
    STATUS_SEARCH_LIMIT,
    ConnectorSearchConfig,
    plan_kinodynamic_connector,
)
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    Pose2D,
    Primitive,
    SearchConfig,
    sample_primitives,
    solve_lal_lal,
)
from vln.carla.north_w6_eastward_sweep import build_eastward_lead
from vln.carla.scene_approach_planning import (
    CLASS_ALIGNMENT_INCOMPATIBLE,
    CLASS_ENTRY_INCOMPATIBLE,
    CLASS_FEASIBLE,
    CLASS_GEOMETRY,
    CLASS_INVALID_ENTRY_DIRECTION,
    CLASS_INVALID_TARGET_GEOMETRY,
    CLASS_KINEMATICS,
    CLASS_KNOWN_OBSTACLE,
    CLASS_OUTSIDE_GRID,
    CLASS_PENDING_BOUNDARY,
    CLASS_PENDING_DOWNSTREAM,
    CLASS_UNKNOWN,
    ApproachEndpoint,
    ApproachScene,
    ConnectorCandidate,
    build_connector_candidates,
    default_connector_families,
    derive_approach_endpoints,
    evaluate_connector,
    rank_feasible_candidates,
    select_search_endpoints,
)

__all__ = [
    "CLASS_EXACT_CLOSURE_BLOCKED",
    "CLASS_INFEASIBLE_OTHER",
    "CLOSURE_EXACT",
    "DEFAULT_SWEEP_ARC_FRACTIONS",
    "DEFAULT_SWEEP_LEAD_ANGLES_DEG",
    "DEFAULT_SWEEP_LEAD_STRAIGHTS_M",
    "DEFAULT_SWEEP_RADIUS_FACTORS",
    "GEOMETRY_CLEAR",
    "GEOMETRY_INFEASIBLE",
    "GEOMETRY_OUTSIDE",
    "GEOMETRY_UNKNOWN",
    "MAX_TOPOLOGY_CANDIDATES",
    "SCHEMA",
    "TOPOLOGIES",
    "TOPOLOGY_DIRECT_ANALYTIC",
    "TOPOLOGY_EASTWARD_SWEEP",
    "TOPOLOGY_OBSTACLE_AWARE_LATTICE",
    "TopologyCandidateResult",
    "TopologyConfig",
    "TopologyPlan",
    "check_connector_kinematics",
    "check_exact_closure",
    "plan_connector_topology",
    "rank_executable_candidates",
    "scan_connector_geometry",
]

SCHEMA = "vln.carla.connector_topology_planning.v1"

TOPOLOGY_DIRECT_ANALYTIC = "DIRECT_ANALYTIC"
TOPOLOGY_EASTWARD_SWEEP = "EASTWARD_SWEEP"
TOPOLOGY_OBSTACLE_AWARE_LATTICE = "OBSTACLE_AWARE_LATTICE"
TOPOLOGIES = (
    TOPOLOGY_DIRECT_ANALYTIC,
    TOPOLOGY_EASTWARD_SWEEP,
    TOPOLOGY_OBSTACLE_AWARE_LATTICE,
)

GEOMETRY_CLEAR = "CLEAR"
GEOMETRY_UNKNOWN = "UNKNOWN"
GEOMETRY_OUTSIDE = "OUTSIDE"
GEOMETRY_INFEASIBLE = "INFEASIBLE"

CLOSURE_EXACT = "EXACT"
CLASS_EXACT_CLOSURE_BLOCKED = STATUS_EXACT_CLOSURE_BLOCKED
CLASS_INFEASIBLE_OTHER = "INFEASIBLE_OTHER"

#: Hard bound on one planning call. A caller can lower it, never raise it.
MAX_TOPOLOGY_CANDIDATES = 96
MAX_ENDPOINTS = 5

DEFAULT_SWEEP_LEAD_ANGLES_DEG = (5.0, 10.0, 15.0, 20.0)
DEFAULT_SWEEP_LEAD_STRAIGHTS_M = (0.0, 0.5)
#: ``(radius1_factor, radius2_factor)`` multiples of the legal minimum radius.
DEFAULT_SWEEP_RADIUS_FACTORS = ((1.5, 1.0), (1.0, 1.5))
#: Fractions of the long-way heading change taken by the first sweep arc. A
#: negative fraction makes the first arc turn against the sweep (counter-first).
DEFAULT_SWEEP_ARC_FRACTIONS = (1.0 / 3.0, 0.5, -1.0 / 6.0)

_EPS = 1e-9
_GEOMETRY_PRIORITY = {
    GEOMETRY_CLEAR: 0,
    GEOMETRY_UNKNOWN: 1,
    GEOMETRY_OUTSIDE: 2,
    GEOMETRY_INFEASIBLE: 3,
}
_EVALUATOR_TO_FINAL = {
    CLASS_FEASIBLE: CLASS_FEASIBLE,
    CLASS_PENDING_DOWNSTREAM: CLASS_PENDING_DOWNSTREAM,
    CLASS_PENDING_BOUNDARY: CLASS_PENDING_BOUNDARY,
    CLASS_UNKNOWN: CLASS_UNKNOWN,
    CLASS_OUTSIDE_GRID: CLASS_OUTSIDE_GRID,
    CLASS_KNOWN_OBSTACLE: CLASS_KNOWN_OBSTACLE,
    CLASS_GEOMETRY: CLASS_GEOMETRY,
    CLASS_KINEMATICS: CLASS_KINEMATICS,
    CLASS_ALIGNMENT_INCOMPATIBLE: CLASS_ALIGNMENT_INCOMPATIBLE,
    CLASS_ENTRY_INCOMPATIBLE: CLASS_ENTRY_INCOMPATIBLE,
    CLASS_INVALID_TARGET_GEOMETRY: CLASS_INVALID_TARGET_GEOMETRY,
    CLASS_INVALID_ENTRY_DIRECTION: CLASS_INVALID_ENTRY_DIRECTION,
}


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
class TopologyConfig:
    """Deterministic, bounded topology search configuration."""

    max_candidates: int = 48
    max_candidates_per_endpoint: int = 24
    max_endpoints: int = 3
    sample_step_m: float = 0.10
    topologies: tuple[str, ...] = (
        TOPOLOGY_DIRECT_ANALYTIC,
        TOPOLOGY_EASTWARD_SWEEP,
    )
    lead_angles_deg: tuple[float, ...] = DEFAULT_SWEEP_LEAD_ANGLES_DEG
    lead_straights_m: tuple[float, ...] = DEFAULT_SWEEP_LEAD_STRAIGHTS_M
    sweep_radius_factors: tuple[tuple[float, float], ...] = (
        DEFAULT_SWEEP_RADIUS_FACTORS
    )
    sweep_arc_fractions: tuple[float, ...] = DEFAULT_SWEEP_ARC_FRACTIONS
    max_cell_records: int = 40
    store_pose_checks: bool = False
    lattice: ConnectorSearchConfig = field(default_factory=ConnectorSearchConfig)

    def __post_init__(self) -> None:
        if type(self.max_candidates) is not int or self.max_candidates < 1:
            raise ValueError("max_candidates must be a positive int")
        if self.max_candidates > MAX_TOPOLOGY_CANDIDATES:
            raise ValueError(
                f"max_candidates must not exceed {MAX_TOPOLOGY_CANDIDATES}"
            )
        if (
            type(self.max_candidates_per_endpoint) is not int
            or self.max_candidates_per_endpoint < 1
        ):
            raise ValueError("max_candidates_per_endpoint must be a positive int")
        if self.max_candidates_per_endpoint > self.max_candidates:
            raise ValueError(
                "max_candidates_per_endpoint must not exceed max_candidates"
            )
        if type(self.max_endpoints) is not int or self.max_endpoints < 1:
            raise ValueError("max_endpoints must be a positive int")
        if self.max_endpoints > MAX_ENDPOINTS:
            raise ValueError(f"max_endpoints must not exceed {MAX_ENDPOINTS}")
        if not 0.02 - _EPS <= self.sample_step_m <= 0.10 + _EPS:
            raise ValueError("sample_step_m must be within [0.02, 0.10]")
        if not self.topologies:
            raise ValueError("at least one topology must be enabled")
        if len(set(self.topologies)) != len(self.topologies):
            raise ValueError("topologies must not repeat")
        for topology in self.topologies:
            if topology not in TOPOLOGIES:
                raise ValueError(f"unknown topology {topology!r}")
        if not self.lead_angles_deg:
            raise ValueError("lead_angles_deg must not be empty")
        for angle in self.lead_angles_deg:
            value = _finite(angle, "lead_angle_deg")
            if not 0.0 < value < 90.0:
                raise ValueError("lead angles must be within (0, 90) deg")
        if not self.lead_straights_m:
            raise ValueError("lead_straights_m must not be empty")
        for straight in self.lead_straights_m:
            if _finite(straight, "lead_straight_m") < 0.0:
                raise ValueError("lead straights must be non-negative")
        if not self.sweep_radius_factors:
            raise ValueError("sweep_radius_factors must not be empty")
        for pair in self.sweep_radius_factors:
            if len(pair) != 2:
                raise ValueError("sweep radius factors must be (r1, r2) pairs")
            for factor in pair:
                if _finite(factor, "sweep_radius_factor") < 1.0 - _EPS:
                    raise ValueError(
                        "sweep radii must not go below the legal minimum radius"
                    )
        if not self.sweep_arc_fractions:
            raise ValueError("sweep_arc_fractions must not be empty")
        for fraction in self.sweep_arc_fractions:
            value = _finite(fraction, "sweep_arc_fraction")
            if abs(value) <= _EPS or abs(value) >= 1.0 - _EPS:
                raise ValueError(
                    "sweep arc fractions must be within (-1, 1) and non-zero"
                )
        if type(self.max_cell_records) is not int or self.max_cell_records < 1:
            raise ValueError("max_cell_records must be a positive int")
        if not isinstance(self.lattice, ConnectorSearchConfig):
            raise ValueError("lattice must be a ConnectorSearchConfig")

    def to_metadata(self) -> dict:
        return {
            "max_candidates": self.max_candidates,
            "max_candidates_per_endpoint": self.max_candidates_per_endpoint,
            "max_endpoints": self.max_endpoints,
            "sample_step_m": self.sample_step_m,
            "topologies": list(self.topologies),
            "lead_angles_deg": [round(value, 6) for value in self.lead_angles_deg],
            "lead_straights_m": [
                round(value, 6) for value in self.lead_straights_m
            ],
            "sweep_radius_factors": [
                [round(first, 6), round(second, 6)]
                for first, second in self.sweep_radius_factors
            ],
            "sweep_arc_fractions": [
                round(value, 9) for value in self.sweep_arc_fractions
            ],
            "max_cell_records": self.max_cell_records,
            "store_pose_checks": self.store_pose_checks,
            "lattice": self.lattice.to_metadata(),
        }


def _pose_metadata(pose: Pose2D) -> dict:
    return {
        "x_m": round(pose.x, 6),
        "y_m": round(pose.y, 6),
        "yaw_deg": round(math.degrees(_wrap(pose.yaw_rad)), 6),
    }


def check_exact_closure(
    primitives: Sequence[Primitive],
    target: Pose2D,
    *,
    position_tolerance_m: float = 1e-6,
    heading_tolerance_deg: float = 1e-6,
) -> dict:
    """Require the merged chain to end exactly on the requested pose.

    A near miss is reported as ``EXACT_CLOSURE_BLOCKED``; it is a property of
    the generated chain, not evidence that the endpoint is unreachable.
    """

    if not primitives:
        return {
            "status": CLASS_EXACT_CLOSURE_BLOCKED,
            "reason": "empty_primitive_chain",
            "position_residual_m": None,
            "heading_residual_deg": None,
            "target": _pose_metadata(target),
        }
    end = primitives[-1].end
    position_residual = math.hypot(end.x - target.x, end.y - target.y)
    heading_residual = abs(
        math.degrees(_wrap(end.yaw_rad - target.yaw_rad))
    )
    exact = (
        position_residual <= position_tolerance_m + _EPS
        and heading_residual <= heading_tolerance_deg + _EPS
    )
    return {
        "status": CLOSURE_EXACT if exact else CLASS_EXACT_CLOSURE_BLOCKED,
        "reason": None if exact else "endpoint_pose_residual",
        "position_residual_m": round(position_residual, 9),
        "heading_residual_deg": round(heading_residual, 9),
        "target": _pose_metadata(target),
        "final_pose": _pose_metadata(end),
    }


def check_connector_kinematics(
    scene: ApproachScene,
    primitives: Sequence[Primitive],
) -> dict:
    """Forward-only, joint-continuity and steering checks for a merged chain."""

    if not primitives:
        return {
            "status": "FORWARD_ONLY_FAILED",
            "reasons": ["empty_primitive_chain"],
            "primitive_count": 0,
        }
    reasons: list[str] = []
    if any(primitive.length_m <= _EPS for primitive in primitives):
        reasons.append("non_positive_primitive_length")
    if any(primitive.kind not in ("LINE", "ARC") for primitive in primitives):
        reasons.append("illegal_primitive_kind")
    max_position_gap = 0.0
    max_heading_gap_deg = 0.0
    for previous, current in zip(primitives, primitives[1:]):
        max_position_gap = max(
            max_position_gap,
            math.hypot(
                previous.end.x - current.start.x,
                previous.end.y - current.start.y,
            ),
        )
        max_heading_gap_deg = max(
            max_heading_gap_deg,
            abs(
                math.degrees(
                    _wrap(previous.end.yaw_rad - current.start.yaw_rad)
                )
            ),
        )
    if max_position_gap > 1e-7:
        reasons.append("primitive_position_discontinuity")
    if max_heading_gap_deg > 1e-7:
        reasons.append("primitive_heading_discontinuity")
    gear_transitions = 0
    reverse_count = 0
    reverse_length = 0.0
    cusp_poses: list[dict] = []
    previous_primitive = None
    for primitive in primitives:
        if primitive.gear == "REVERSE":
            reverse_count += 1
            reverse_length += primitive.length_m
        if (
            previous_primitive is not None
            and primitive.gear != previous_primitive.gear
        ):
            gear_transitions += 1
            cusp_poses.append(
                {
                    "from_gear": previous_primitive.gear,
                    "to_gear": primitive.gear,
                    "pose": primitive.start.to_metadata(),
                }
            )
        previous_primitive = primitive
    if gear_transitions > 4:
        reasons.append("gear_transition_budget_exceeded")
    steer_limit = math.degrees(scene.max_steer_rad)
    steers = [
        primitive.required_steer_deg(scene.wheelbase_m)
        for primitive in primitives
    ]
    if any(steer > steer_limit + 1e-6 for steer in steers):
        reasons.append("steering_limit_exceeded")
    min_radius = scene.min_radius_m
    if any(
        abs(primitive.signed_curvature_1pm) > 1.0 / min_radius + 1e-9
        for primitive in primitives
        if primitive.kind == "ARC"
    ):
        reasons.append("radius_below_legal_minimum")
    return {
        "status": (
            "BIDIRECTIONAL_VALID"
            if not reasons and reverse_count
            else (
                "FORWARD_ONLY_VALID"
                if not reasons
                else (
                    "BIDIRECTIONAL_FAILED"
                    if reverse_count
                    else "FORWARD_ONLY_FAILED"
                )
            )
        ),
        "reasons": reasons,
        "primitive_count": len(primitives),
        "reverse_segment_count": reverse_count,
        "reverse_length_m": round(reverse_length, 6),
        "gear_transitions": gear_transitions,
        "cusp_poses": cusp_poses,
        "max_joint_position_gap_m": round(max_position_gap, 12),
        "max_joint_heading_gap_deg": round(max_heading_gap_deg, 12),
        "max_required_steer_deg": round(max(steers), 6),
        "steering_limit_deg": round(steer_limit, 6),
        "min_legal_radius_m": round(min_radius, 6),
    }


def scan_connector_geometry(
    scene: ApproachScene,
    primitives: Sequence[Primitive],
    *,
    sample_step_m: float = 0.10,
    max_cell_records: int = 40,
) -> dict:
    """Full-footprint cell status over the whole chain.

    Priority is KNOWN (INFEASIBLE) > OUTSIDE > UNKNOWN > CLEAR. A candidate is
    CLEAR only when every sampled pose is inside the measured coverage and
    every intersected cell is measured clear; UNKNOWN is never promoted.
    """

    if scene.inputs is None:
        raise ValueError("geometry scanning requires the scene occupancy grid")
    poses = sample_primitives(primitives, sample_step_m)
    known_cells: set[tuple[int, int]] = set()
    unknown_cells: set[tuple[int, int]] = set()
    known_poses = unknown_poses = outside_poses = 0
    first_known: Optional[dict] = None
    first_unknown: Optional[dict] = None
    first_outside: Optional[dict] = None
    for pose in poses:
        cells = intersected_cells(
            scene.inputs, pose.x, pose.y, pose.yaw_rad
        )
        record = {
            "pose_index": pose.index,
            "x_m": round(pose.x, 6),
            "y_m": round(pose.y, 6),
            "yaw_deg": round(math.degrees(_wrap(pose.yaw_rad)), 6),
        }
        if cells is None:
            outside_poses += 1
            if first_outside is None:
                first_outside = dict(record)
            continue
        pose_known = [
            (ix, iy) for ix, iy, status in cells if status == STATUS_KNOWN
        ]
        pose_unknown = [
            (ix, iy) for ix, iy, status in cells if status == STATUS_UNKNOWN
        ]
        if pose_known:
            known_poses += 1
            known_cells.update(pose_known)
            if first_known is None:
                first_known = {
                    **record,
                    "cells": [f"x{ix}_y{iy}" for ix, iy in pose_known],
                }
        if pose_unknown:
            unknown_poses += 1
            unknown_cells.update(pose_unknown)
            if first_unknown is None:
                first_unknown = {
                    **record,
                    "cells": [f"x{ix}_y{iy}" for ix, iy in pose_unknown],
                }
    if known_poses:
        status = GEOMETRY_INFEASIBLE
    elif outside_poses:
        status = GEOMETRY_OUTSIDE
    elif unknown_poses:
        status = GEOMETRY_UNKNOWN
    else:
        status = GEOMETRY_CLEAR

    def ordered(values: set[tuple[int, int]]) -> list[str]:
        return [
            f"x{ix}_y{iy}" for ix, iy in sorted(values)[:max_cell_records]
        ]

    return {
        "status": status,
        "pose_count": len(poses),
        "known_pose_count": known_poses,
        "unknown_pose_count": unknown_poses,
        "outside_pose_count": outside_poses,
        "known_cell_count": len(known_cells),
        "unknown_cell_count": len(unknown_cells),
        "known_cells": ordered(known_cells),
        "unknown_cells": ordered(unknown_cells),
        "first_known_pose": first_known,
        "first_unknown_pose": first_unknown,
        "first_outside_pose": first_outside,
        "sample_step_m": sample_step_m,
    }


@dataclass(frozen=True)
class _GeneratedCandidate:
    topology: str
    candidate_id: str
    family_id: str
    endpoint_id: str
    target: Pose2D
    primitives: tuple[Primitive, ...]
    parameters: Mapping[str, Any]

    @property
    def path_length_m(self) -> float:
        return sum(primitive.length_m for primitive in self.primitives)


def _direct_candidates(
    scene: ApproachScene, endpoint: ApproachEndpoint
) -> tuple[list[_GeneratedCandidate], dict[str, int]]:
    families = default_connector_families(scene, endpoint)
    candidates, failures = build_connector_candidates(scene, endpoint, families)
    generated = [
        _GeneratedCandidate(
            topology=TOPOLOGY_DIRECT_ANALYTIC,
            candidate_id=candidate.candidate_id,
            family_id=candidate.family_id,
            endpoint_id=endpoint.endpoint_id,
            target=candidate.target,
            primitives=tuple(candidate.primitives),
            parameters={
                **dict(candidate.parameters),
                "topology": TOPOLOGY_DIRECT_ANALYTIC,
            },
        )
        for candidate in candidates
    ]
    return generated, dict(failures)


def _sweep_candidates(
    scene: ApproachScene,
    endpoint: ApproachEndpoint,
    config: TopologyConfig,
) -> tuple[list[_GeneratedCandidate], dict[str, int]]:
    """Lead-then-sweep topology parameterised by the scene geometry."""

    assert scene.inputs is not None
    start_record = scene.inputs.w6.start
    start = Pose2D(start_record.x, start_record.y, start_record.yaw_rad)
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    delta = _wrap(target.yaw_rad - start.yaw_rad)
    if abs(delta) <= 1e-9:
        return [], {"sweep:aligned_headings": 1}
    long_total = delta + 2.0 * math.pi if delta < 0.0 else delta - 2.0 * math.pi
    min_radius = scene.min_radius_m
    generated: list[_GeneratedCandidate] = []
    failures: dict[str, int] = {}

    def fail(key: str) -> None:
        failures[key] = failures.get(key, 0) + 1

    for angle in config.lead_angles_deg:
        for straight in config.lead_straights_m:
            try:
                lead, lead_end = build_eastward_lead(
                    start,
                    angle_deg=float(angle),
                    straight_m=float(straight),
                    radius_m=min_radius,
                    min_radius_m=min_radius,
                )
            except ValueError as error:
                fail(f"lead:{error}")
                continue
            lateral = (
                (lead_end.x - start.x) * scene.left[0]
                + (lead_end.y - start.y) * scene.left[1]
            )
            if lateral <= _EPS:
                fail("lead:no_lateral_displacement")
                continue
            for radius1_factor, radius2_factor in config.sweep_radius_factors:
                radius1 = radius1_factor * min_radius
                radius2 = radius2_factor * min_radius
                for fraction in config.sweep_arc_fractions:
                    delta1 = long_total * fraction
                    delta2 = long_total - delta1
                    sweep, error = solve_lal_lal(
                        lead_end,
                        target,
                        leading_straight_m=0.0,
                        radius1_m=radius1,
                        delta1_rad=delta1,
                        radius2_m=radius2,
                        delta2_rad=delta2,
                        family="LALAL_RL",
                    )
                    if sweep is None:
                        fail(f"sweep:{error}")
                        continue
                    primitives = tuple(lead) + tuple(sweep.primitives)
                    candidate_id = (
                        f"TS_{endpoint.endpoint_id}"
                        f"_a{float(angle):g}"
                        f"_d{float(straight):.2f}"
                        f"_r{radius1_factor:g}x{radius2_factor:g}"
                        f"_f{fraction:+.3f}"
                    )
                    generated.append(
                        _GeneratedCandidate(
                            topology=TOPOLOGY_EASTWARD_SWEEP,
                            candidate_id=candidate_id,
                            family_id="LALAL_RL",
                            endpoint_id=endpoint.endpoint_id,
                            target=target,
                            primitives=primitives,
                            parameters={
                                "topology": TOPOLOGY_EASTWARD_SWEEP,
                                "kind": "LALAL_RL",
                                "lead_angle_deg": float(angle),
                                "lead_straight_m": float(straight),
                                "lead_radius_m": round(min_radius, 6),
                                "lead_end_pose": _pose_metadata(lead_end),
                                "lead_lateral_displacement_m": round(lateral, 9),
                                "radius1_m": round(radius1, 6),
                                "radius2_m": round(radius2, 6),
                                "delta1_deg": round(
                                    math.degrees(delta1), 6
                                ),
                                "delta2_deg": round(
                                    math.degrees(delta2), 6
                                ),
                                "long_way_heading_change_deg": round(
                                    math.degrees(long_total), 6
                                ),
                                "arc_fraction": round(fraction, 9),
                                "endpoint_standoff_m": endpoint.standoff_m,
                                "endpoint_lateral_m": endpoint.lateral_m,
                            },
                        )
                    )
    return generated, dict(sorted(failures.items()))


def _lattice_candidate(
    scene: ApproachScene,
    endpoint: ApproachEndpoint,
    config: TopologyConfig,
) -> tuple[Optional[_GeneratedCandidate], Optional[dict]]:
    result = plan_kinodynamic_connector(scene, endpoint, config.lattice)
    if result.status != STATUS_PATH_FOUND or not result.primitives:
        return None, {
            "topology": TOPOLOGY_OBSTACLE_AWARE_LATTICE,
            "endpoint_id": endpoint.endpoint_id,
            "kind": "search",
            "status": result.status,
            "reason": result.reason,
            "search": result.to_metadata(include_primitives=False),
        }
    target = Pose2D(endpoint.x, endpoint.y, endpoint.yaw_rad)
    return (
        _GeneratedCandidate(
            topology=TOPOLOGY_OBSTACLE_AWARE_LATTICE,
            candidate_id=f"TL_{endpoint.endpoint_id}_HYBRID_ASTAR",
            family_id="HYBRID_ASTAR",
            endpoint_id=endpoint.endpoint_id,
            target=target,
            primitives=tuple(result.primitives),
            parameters={
                "topology": TOPOLOGY_OBSTACLE_AWARE_LATTICE,
                "kind": "HYBRID_ASTAR",
                "search_status": result.status,
                "search_expansions": result.expansions,
                "search_mode": result.mode,
                "gear_transitions": result.gear_transitions,
                "reverse_segment_count": result.reverse_segment_count,
                "reverse_length_m": round(result.reverse_length_m, 6),
                "motion_directions": list(result.motion_directions),
                "cusp_poses": [dict(item) for item in result.cusp_poses],
                "search_termination": result.termination_metadata(),
            },
        ),
        None,
    )


def _round_robin(
    lists: Sequence[Sequence[_GeneratedCandidate]],
) -> list[_GeneratedCandidate]:
    ordered: list[_GeneratedCandidate] = []
    indexes = [0] * len(lists)
    while True:
        progressed = False
        for position, items in enumerate(lists):
            if indexes[position] < len(items):
                ordered.append(items[indexes[position]])
                indexes[position] += 1
                progressed = True
        if not progressed:
            return ordered


@dataclass(frozen=True)
class TopologyCandidateResult:
    candidate_id: str
    topology: str
    endpoint_id: str
    family_id: str
    target: Pose2D
    primitives: tuple[Primitive, ...]
    parameters: Mapping[str, Any]
    closure: Mapping[str, Any]
    geometry: Mapping[str, Any]
    kinematics: Mapping[str, Any]
    evaluation: Optional[Mapping[str, Any]]
    classification: str
    blocking_reasons: tuple[str, ...]
    executable: bool
    path_length_m: float

    def to_metadata(self, include_primitives: bool = False) -> dict:
        record = {
            "candidate_id": self.candidate_id,
            "topology": self.topology,
            "endpoint_id": self.endpoint_id,
            "family_id": self.family_id,
            "target": _pose_metadata(self.target),
            "parameters": dict(self.parameters),
            "closure": dict(self.closure),
            "geometry": dict(self.geometry),
            "kinematics": dict(self.kinematics),
            "classification": self.classification,
            "blocking_reasons": list(self.blocking_reasons),
            "executable": self.executable,
            "path_length_m": round(self.path_length_m, 6),
            "evaluation": self.evaluation,
        }
        if include_primitives:
            record["primitives"] = [
                primitive.to_metadata() for primitive in self.primitives
            ]
        return record


def _map_evaluator_classification(classification: str) -> str:
    mapped = _EVALUATOR_TO_FINAL.get(classification)
    if mapped is not None:
        return mapped
    if classification.startswith("INFEASIBLE"):
        return CLASS_INFEASIBLE_OTHER
    # An unknown verdict can never become FEASIBLE.
    return CLASS_UNKNOWN


def _evaluate_generated(
    scene: ApproachScene,
    generated: _GeneratedCandidate,
    endpoint: ApproachEndpoint,
    config: TopologyConfig,
    evaluator: Callable[[ApproachScene, ConnectorCandidate, ApproachEndpoint], dict],
) -> TopologyCandidateResult:
    geometry = scan_connector_geometry(
        scene,
        generated.primitives,
        sample_step_m=config.sample_step_m,
        max_cell_records=config.max_cell_records,
    )
    closure = check_exact_closure(generated.primitives, generated.target)
    reasons: list[str] = []
    evaluation: Optional[Mapping[str, Any]] = None
    kinematics: Mapping[str, Any]

    if closure["status"] != CLOSURE_EXACT:
        classification = CLASS_EXACT_CLOSURE_BLOCKED
        reasons.append("closure_not_exact")
        kinematics = {
            "status": "NOT_CHECKED",
            "reasons": ["closure_not_exact"],
        }
    elif geometry["status"] == GEOMETRY_INFEASIBLE:
        classification = CLASS_KNOWN_OBSTACLE
        reasons.extend([CLASS_KNOWN_OBSTACLE, "geometry_known_obstacle_cells"])
        kinematics = {
            "status": "NOT_CHECKED",
            "reasons": ["geometry_not_clear"],
        }
    elif geometry["status"] == GEOMETRY_OUTSIDE:
        classification = CLASS_OUTSIDE_GRID
        reasons.extend([CLASS_OUTSIDE_GRID, "geometry_outside_coverage"])
        kinematics = {
            "status": "NOT_CHECKED",
            "reasons": ["geometry_not_clear"],
        }
    elif geometry["status"] == GEOMETRY_UNKNOWN:
        classification = CLASS_UNKNOWN
        reasons.extend([CLASS_UNKNOWN, "geometry_unknown_cells"])
        kinematics = {
            "status": "NOT_CHECKED",
            "reasons": ["geometry_not_clear"],
        }
    else:
        kinematics = check_connector_kinematics(scene, generated.primitives)
        if kinematics["status"] not in (
            "FORWARD_ONLY_VALID",
            "BIDIRECTIONAL_VALID",
        ):
            classification = CLASS_KINEMATICS
            reasons.append(CLASS_KINEMATICS)
            reasons.extend(kinematics["reasons"])
        else:
            connector = ConnectorCandidate(
                candidate_id=generated.candidate_id,
                family_id=generated.family_id,
                start_pose=generated.primitives[0].start,
                endpoint_id=generated.endpoint_id,
                target=generated.target,
                primitives=tuple(generated.primitives),
                parameters=dict(generated.parameters),
            )
            record = evaluator(scene, connector, endpoint)
            if not isinstance(record, Mapping) or "classification" not in record:
                raise ValueError(
                    "the injected evaluator must return a record with a "
                    "classification field"
                )
            evaluation = record
            classification = _map_evaluator_classification(
                str(record["classification"])
            )
            reasons.extend(str(item) for item in record.get("blocking_reasons", ()))

    deduped = tuple(dict.fromkeys(reasons))
    return TopologyCandidateResult(
        candidate_id=generated.candidate_id,
        topology=generated.topology,
        endpoint_id=generated.endpoint_id,
        family_id=generated.family_id,
        target=generated.target,
        primitives=tuple(generated.primitives),
        parameters=dict(generated.parameters),
        closure=closure,
        geometry=geometry,
        kinematics=kinematics,
        evaluation=evaluation,
        classification=classification,
        blocking_reasons=deduped,
        executable=classification == CLASS_FEASIBLE,
        path_length_m=generated.path_length_m,
    )


@dataclass(frozen=True)
class TopologyPlan:
    scene: ApproachScene
    config: TopologyConfig
    searched_endpoints: tuple[ApproachEndpoint, ...]
    candidates: tuple[TopologyCandidateResult, ...]
    failures: tuple[Mapping[str, Any], ...]
    topology_summaries: tuple[Mapping[str, Any], ...]
    classification_counts: Mapping[str, int]
    executable_candidate_ids: tuple[str, ...]
    ranked_executable: tuple[Mapping[str, Any], ...]
    best_executable_candidate_id: Optional[str]
    considered_candidate_count: int
    truncated: bool

    def to_metadata(self, include_primitives: bool = False) -> dict:
        return {
            "schema": SCHEMA,
            "scene": self.scene.to_metadata(),
            "config": self.config.to_metadata(),
            "searched_endpoint_ids": [
                item.endpoint_id for item in self.searched_endpoints
            ],
            "considered_candidate_count": self.considered_candidate_count,
            "candidate_count": len(self.candidates),
            "truncated": self.truncated,
            "classification_counts": dict(sorted(self.classification_counts.items())),
            "executable_candidate_ids": list(self.executable_candidate_ids),
            "best_executable_candidate_id": self.best_executable_candidate_id,
            "ranked_executable": [dict(item) for item in self.ranked_executable],
            "topology_summaries": [dict(item) for item in self.topology_summaries],
            "failures": [dict(item) for item in self.failures],
            "candidates": [
                item.to_metadata(include_primitives=include_primitives)
                for item in self.candidates
            ],
        }


def _lead_window(results: Sequence[TopologyCandidateResult]) -> tuple[list, Optional[bool]]:
    """Best geometry status per sweep lead angle, plus the empty-window flag."""

    by_angle: dict[float, dict] = {}
    for result in results:
        angle = result.parameters.get("lead_angle_deg")
        if angle is None:
            continue
        angle = round(float(angle), 6)
        entry = by_angle.setdefault(
            angle,
            {
                "lead_angle_deg": angle,
                "candidate_count": 0,
                "clear_candidate_count": 0,
                "best_geometry_status": GEOMETRY_CLEAR,
            },
        )
        entry["candidate_count"] += 1
        status = result.geometry["status"]
        if status == GEOMETRY_CLEAR:
            entry["clear_candidate_count"] += 1
        if _GEOMETRY_PRIORITY[status] > _GEOMETRY_PRIORITY[
            entry["best_geometry_status"]
        ]:
            entry["best_geometry_status"] = status
    window = [by_angle[angle] for angle in sorted(by_angle)]
    if not window:
        return window, None
    return window, all(
        entry["clear_candidate_count"] == 0 for entry in window
    )


def _topology_summary(
    topology: str,
    results: Sequence[TopologyCandidateResult],
    failures: Sequence[Mapping[str, Any]],
) -> dict:
    geometry_counts = Counter(result.geometry["status"] for result in results)
    classification_counts = Counter(result.classification for result in results)
    blocking_counts: Counter = Counter()
    for result in results:
        for reason in result.blocking_reasons:
            blocking_counts[reason] += 1
    summary = {
        "topology": topology,
        "candidate_count": len(results),
        "geometry_counts": dict(sorted(geometry_counts.items())),
        "classification_counts": dict(sorted(classification_counts.items())),
        "blocking_reason_counts": dict(sorted(blocking_counts.items())),
        "executable_candidate_ids": [
            result.candidate_id for result in results if result.executable
        ],
        "failure_count": len(failures),
        "failures": [dict(item) for item in failures],
    }
    if topology == TOPOLOGY_EASTWARD_SWEEP:
        window, empty = _lead_window(results)
        summary["lead_window"] = window
        summary["lead_window_empty"] = empty
    return summary


def _rank_executable(
    results: Sequence[TopologyCandidateResult],
) -> tuple[tuple[dict, ...], Optional[str]]:
    records = [
        dict(result.evaluation)
        for result in results
        if result.executable and result.evaluation is not None
    ]
    ranked = rank_feasible_candidates(records)
    return (
        tuple(ranked),
        (ranked[0]["candidate_id"] if ranked else None),
    )


def rank_executable_candidates(plan: TopologyPlan) -> tuple[list[dict], Optional[str]]:
    """Rank only executable candidates with the production ranking keys."""

    return [dict(item) for item in plan.ranked_executable], (
        plan.best_executable_candidate_id
    )


def _default_evaluator(
    config: TopologyConfig,
) -> Callable[[ApproachScene, ConnectorCandidate, ApproachEndpoint], dict]:
    search_config = SearchConfig(sample_step_m=config.sample_step_m)

    def evaluate(
        scene_: ApproachScene,
        candidate: ConnectorCandidate,
        endpoint: ApproachEndpoint,
    ) -> dict:
        return evaluate_connector(
            scene_,
            candidate,
            endpoint,
            search_config,
            store_poses=config.store_pose_checks,
        )

    return evaluate


def plan_connector_topology(
    scene: ApproachScene,
    *,
    config: Optional[TopologyConfig] = None,
    endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    evaluate: Optional[
        Callable[[ApproachScene, ConnectorCandidate, ApproachEndpoint], dict]
    ] = None,
) -> TopologyPlan:
    """Enumerate bounded connector topologies and evaluate them in stages.

    ``endpoints`` defaults to the derived alignment-acceptance endpoints
    selected by :func:`select_search_endpoints`. Every candidate is evaluated
    from scratch; no result is inherited from an analytic solver's own opinion
    of feasibility.
    """

    if scene.inputs is None:
        raise ValueError("topology planning requires the scene occupancy grid")
    config = config or TopologyConfig()
    if endpoints is None:
        derived = derive_approach_endpoints(scene)
        searched = select_search_endpoints(
            scene, derived, max_endpoints=config.max_endpoints
        )
    else:
        searched = tuple(endpoints)
        if not searched:
            raise ValueError("endpoints must not be empty")
        if len(searched) > config.max_endpoints:
            raise ValueError(
                f"at most {config.max_endpoints} endpoints may be searched"
            )
    evaluator = evaluate or _default_evaluator(config)

    failures: list[Mapping[str, Any]] = []
    considered = 0
    candidates: list[TopologyCandidateResult] = []
    truncated = False

    for endpoint in searched:
        if len(candidates) >= config.max_candidates:
            truncated = True
            break
        per_topology: list[list[_GeneratedCandidate]] = []
        for topology in config.topologies:
            if topology == TOPOLOGY_DIRECT_ANALYTIC:
                generated, generation_failures = _direct_candidates(
                    scene, endpoint
                )
                for key, count in generation_failures.items():
                    failures.append(
                        {
                            "topology": topology,
                            "endpoint_id": endpoint.endpoint_id,
                            "kind": "generation",
                            "reason": key,
                            "count": count,
                        }
                    )
            elif topology == TOPOLOGY_EASTWARD_SWEEP:
                generated, generation_failures = _sweep_candidates(
                    scene, endpoint, config
                )
                for key, count in generation_failures.items():
                    failures.append(
                        {
                            "topology": topology,
                            "endpoint_id": endpoint.endpoint_id,
                            "kind": "generation",
                            "reason": key,
                            "count": count,
                        }
                    )
            else:
                generated = []
                candidate, search_failure = _lattice_candidate(
                    scene, endpoint, config
                )
                if search_failure is not None:
                    failures.append(search_failure)
                if candidate is not None:
                    generated = [candidate]
            per_topology.append(
                sorted(generated, key=lambda item: item.candidate_id)
            )
        merged = _round_robin(per_topology)
        considered += len(merged)
        budget = min(
            config.max_candidates_per_endpoint,
            config.max_candidates - len(candidates),
        )
        if len(merged) > budget:
            truncated = True
        for generated in merged[:budget]:
            candidates.append(
                _evaluate_generated(
                    scene, generated, endpoint, config, evaluator
                )
            )

    candidates.sort(
        key=lambda item: (
            item.topology,
            item.endpoint_id,
            item.candidate_id,
        )
    )
    counts = Counter(item.classification for item in candidates)
    executable = tuple(
        item.candidate_id for item in candidates if item.executable
    )
    summaries = []
    for topology in config.topologies:
        topology_results = [
            item for item in candidates if item.topology == topology
        ]
        topology_failures = [
            item for item in failures if item["topology"] == topology
        ]
        summaries.append(
            _topology_summary(
                topology, topology_results, topology_failures
            )
        )

    ranked, best = _rank_executable(candidates)
    return TopologyPlan(
        scene=scene,
        config=config,
        searched_endpoints=searched,
        candidates=tuple(candidates),
        failures=tuple(failures),
        topology_summaries=tuple(summaries),
        classification_counts=dict(sorted(counts.items())),
        executable_candidate_ids=executable,
        ranked_executable=ranked,
        best_executable_candidate_id=best,
        considered_candidate_count=considered,
        truncated=truncated,
    )