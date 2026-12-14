"""Entry-feasibility-aware approach endpoint planning.

The historical CAP-10A-01 S4 (w7) failure was:

    entry route rejected: required_steer_exceeds_limit:56.908

The value is not an actuator steering-wheel angle. It is the geometric
front-wheel steering demand computed by
:func:`vln.carla.parking_geometry.turn_metrics` at the interior polyline vertex
where the straight connector from the alignment pose meets the first chord of
the validated 3.56 m parking arc:

* connector chord bearing ``-101.933 deg``;
* first arc chord bearing ``-91.250 deg``;
* 10.683 deg turn through a 1.955 m circumradius;
* ``atan(wheelbase 3.0 m / 1.955 m) = 56.908 deg`` against the 45 deg limit.

The same pose is only 0.118 m east of the staging line. Alignment declared
``ALREADY_ALIGNED`` (lateral 0.118 m <= 0.15 m, heading 0.911 deg <= 2 deg)
and therefore never moved, so Entry received a pose whose connector kink is
kinematically infeasible. S1/S3 had a larger heading error (3.45 deg), so
Alignment ran a closed-loop correction and converged to 0.004/0.012 m lateral;
Entry then passed.

This module answers one deterministic question *before* Entry is authorized:

    given an approach endpoint pose, will the existing Alignment skill hand a
    pose to Entry whose production Entry route passes its own geometric gate?

It reuses, without duplicating:

* :func:`vln.carla.entry_scene.build_bay03_entry_route` - the exact production
  Entry route and its :func:`vln.carla.entry_route.route_geometry_audit`;
* :func:`vln.parking.alignment.measure_alignment` - the alignment errors;
* :func:`vln.carla.alignment_route.plan_alignment_round` - the existing
  bounded Alignment phase planner;
* :class:`vln.parking.alignment.AlignmentTarget` - the measured staging
  region, bay polygon, footprint and tolerances.

Prediction model
----------------
If the endpoint is already inside the Alignment acceptance envelope, the
Alignment skill emits ``ALREADY_ALIGNED`` and does not move: the Entry start
pose is the measured endpoint itself. If a corrective ``REVERSE_ALIGN`` or
``FORWARD_TO_STAGING`` phase is selected, the closed-loop controller drives
toward the staging reference; the accepted S1/S3 runs ended 0.004/0.012 m from
the reference line. The predicted Entry start pose is therefore the staging
reference in that case. The open-loop plan end pose is deliberately not used:
it is an integration sample, not the measured behaviour. If Alignment refuses
every phase, the endpoint is not usable downstream.

Hard constraints are the existing Entry gate (steering, obstacle clearance,
corridor, terminal footprint and painted boundary) plus the Alignment region,
boundary/obstacle clearance and the existing 1.5 m approach area. Ranking only
orders candidates that already satisfy every hard constraint; it never trades
a hard constraint for a lower soft cost.

Geometry reference contract
---------------------------
``target.entry_xy`` is the Alignment/Entry reference. The 1.5 m terminal area
is measured against the *executor's* approach node, resolved from
``target.approach_node_id`` by
:func:`vln.carla.approach_reference.resolve_approach_terminal_reference`. The
two references are never substituted for one another: a missing, unknown or
conflicting node fails closed before any endpoint can be selected
(CAP-18.01C-02).

Hard constraints and evidence
-----------------------------
Each candidate is audited at two poses:

* the candidate pose itself - always a hard gate, so a selected endpoint stays
  Entry-feasible even if Alignment does not move;
* the pose Entry is predicted to start from after Alignment - also a hard gate.
  When Alignment is predicted to move, the predicted staging reference is used.

When Alignment is predicted not to move the two audits are the same. When it is
predicted to move, both must pass and the correction magnitude remains a soft
cost. ``endpoint_entry_*`` records the candidate-pose audit so the two verdicts
stay distinguishable.

A validation-only forced endpoint is never reported as feasible:
:func:`forced_approach_plan_metadata` keeps ``forced_infeasible`` explicit even
though the plan status stays ``selected`` so the controlled execution path can
consume it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Callable, Optional, Sequence

from vln.carla.alignment_route import AlignmentRouteStatus, plan_alignment_round
from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    ApproachTerminalError,
    plan_approach_terminal,
)
from vln.carla.approach_reference import (
    APPROACH_NODE_CONFLICT,
    APPROACH_NODE_ID_MISSING,
    ApproachReferenceError,
    ApproachTerminalReference,
    resolve_approach_terminal_reference,
)
from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE, cumulative_lengths
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentTarget,
    measure_alignment,
)
from vln.parking.entry import EntryBudget, EntryGeometryError, EntryTolerances

__all__ = [
    "APPROACH_AREA_RADIUS_M",
    "MAX_ALIGNMENT_ROUNDS",
    "SELECTION_POLICY",
    "AlignmentPrediction",
    "ApproachEndpoint",
    "ApproachReferenceError",
    "ApproachTerminalReference",
    "EndpointEvaluation",
    "ApproachEndpointPlan",
    "ApproachPlanStatus",
    "endpoint_from_pose",
    "generate_approach_endpoints",
    "generate_route_terminal_endpoints",
    "evaluate_approach_endpoint",
    "plan_approach_endpoint",
    "predict_alignment",
    "resolve_approach_terminal_reference",
    "forced_approach_plan_metadata",
]

#: Mirrors the existing approach goal's ``GoalSpec.distance_tolerance_m`` used
#: by ``carla_vln_navigate.py --target-approach-only`` (default 1.5 m).
APPROACH_AREA_RADIUS_M = 1.5

#: Mirrors ``carla_cap08c02_live_parking.py --max-rounds 4`` for Alignment.
MAX_ALIGNMENT_ROUNDS = 4

#: Lexicographic order for feasible candidates. No numeric weights are added.
SELECTION_POLICY = (
    "larger Entry steering margin (max_steer - required_steer)",
    "larger minimum Entry obstacle clearance",
    "smaller Alignment lateral+longitudinal correction",
    "smaller Alignment heading correction",
    "larger Entry terminal painted-boundary clearance",
    "shorter Entry route length",
    "smaller distance from the measured terminal area",
    "endpoint_id lexical order",
)


class ApproachPlanStatus:
    SELECTED = "selected"
    NO_FEASIBLE_ENDPOINT = "no_feasible_endpoint"

    ALL = frozenset({SELECTED, NO_FEASIBLE_ENDPOINT})


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or value.strip() == "":
        raise ValueError(f"{name} must be a non-blank str")
    return value


def _wrap_degrees(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class ApproachEndpoint:
    """One candidate pose where the Approach stage could stop."""

    endpoint_id: str
    x: float
    y: float
    yaw_rad: float
    standoff_m: float
    lateral_m: float
    source: str = "alignment_acceptance_envelope"
    #: Euclidean distance to the resolved terminal area centre. ``None`` only
    #: for endpoints built outside the production generator; the evaluator
    #: always re-measures against the resolved reference.
    approach_node_distance_m: Optional[float] = None

    def __post_init__(self) -> None:
        _nonblank(self.endpoint_id, "endpoint_id")
        _nonblank(self.source, "source")
        object.__setattr__(self, "x", _finite(self.x, "x"))
        object.__setattr__(self, "y", _finite(self.y, "y"))
        object.__setattr__(self, "yaw_rad", _finite(self.yaw_rad, "yaw_rad"))
        object.__setattr__(
            self, "standoff_m", _finite(self.standoff_m, "standoff_m")
        )
        object.__setattr__(
            self, "lateral_m", _finite(self.lateral_m, "lateral_m")
        )
        if self.standoff_m < 0.0:
            raise ValueError("standoff_m must be non-negative")
        if self.approach_node_distance_m is not None:
            distance = _finite(
                self.approach_node_distance_m, "approach_node_distance_m"
            )
            if distance < 0.0:
                raise ValueError(
                    "approach_node_distance_m must be non-negative"
                )
            object.__setattr__(self, "approach_node_distance_m", distance)

    def to_metadata(self) -> dict:
        return {
            "endpoint_id": self.endpoint_id,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "yaw_rad": round(self.yaw_rad, 6),
            "yaw_deg": round(_wrap_degrees(math.degrees(self.yaw_rad)), 4),
            "standoff_m": round(self.standoff_m, 4),
            "lateral_m": round(self.lateral_m, 4),
            "source": self.source,
            "approach_node_distance_m": (
                None
                if self.approach_node_distance_m is None
                else round(self.approach_node_distance_m, 4)
            ),
        }


@dataclass(frozen=True)
class EndpointEvaluation:
    """Hard-constraint verdict plus the evidence used to reach it."""

    endpoint: ApproachEndpoint
    ok: bool
    reasons: tuple[str, ...]
    alignment_status: str
    alignment_phase: Optional[str]
    alignment_prediction_source: str
    alignment_start: dict
    entry_start_pose: Optional[tuple[float, float, float]]
    entry_audit: Optional[dict]
    metrics: dict
    terminal_reference: Optional[ApproachTerminalReference] = None

    def __post_init__(self) -> None:
        if self.ok and self.reasons:
            raise ValueError("a feasible endpoint cannot carry rejection reasons")
        if not self.ok and not self.reasons:
            raise ValueError("an infeasible endpoint must carry reasons")

    def to_metadata(self) -> dict:
        return {
            "endpoint": self.endpoint.to_metadata(),
            "ok": self.ok,
            "reasons": list(self.reasons),
            "alignment": {
                "status": self.alignment_status,
                "phase": self.alignment_phase,
                "prediction_source": self.alignment_prediction_source,
                "start_measurement": dict(self.alignment_start),
            },
            "entry_start_pose": (
                None
                if self.entry_start_pose is None
                else {
                    "x": round(self.entry_start_pose[0], 4),
                    "y": round(self.entry_start_pose[1], 4),
                    "yaw_rad": round(self.entry_start_pose[2], 6),
                    "yaw_deg": round(
                        _wrap_degrees(math.degrees(self.entry_start_pose[2])), 4
                    ),
                }
            ),
            "entry_audit": self.entry_audit,
            "metrics": dict(self.metrics),
            "approach_reference": (
                None
                if self.terminal_reference is None
                else self.terminal_reference.to_metadata()
            ),
        }


@dataclass(frozen=True)
class ApproachEndpointPlan:
    """The bounded candidate set and the best hard-feasible endpoint."""

    status: str
    selected: Optional[EndpointEvaluation]
    evaluations: tuple[EndpointEvaluation, ...]
    reason: str
    selection_policy: tuple[str, ...] = SELECTION_POLICY
    terminal_reference: Optional[ApproachTerminalReference] = None

    def __post_init__(self) -> None:
        if self.status not in ApproachPlanStatus.ALL:
            raise ValueError(f"unknown approach plan status {self.status!r}")
        if (self.status == ApproachPlanStatus.SELECTED) != (
            self.selected is not None
        ):
            raise ValueError("only a selected plan carries a selected endpoint")
        if not self.evaluations and self.status == ApproachPlanStatus.SELECTED:
            raise ValueError("a selected plan must retain its evaluations")
        if self.selected is not None and not self.selected.ok:
            raise ValueError("the selected endpoint must be feasible")
        _nonblank(self.reason, "reason")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.approach_feasibility.v1",
            "status": self.status,
            "ok": self.status == ApproachPlanStatus.SELECTED,
            "forced": False,
            "validation_override": False,
            "reason": self.reason,
            "selected": None if self.selected is None else self.selected.to_metadata(),
            "selection_policy": list(self.selection_policy),
            "approach_reference": (
                None
                if self.terminal_reference is None
                else self.terminal_reference.to_metadata()
            ),
            "candidate_count": len(self.evaluations),
            "feasible_count": sum(1 for item in self.evaluations if item.ok),
            "evaluations": [item.to_metadata() for item in self.evaluations],
        }


def _entry_route_builder(target: AlignmentTarget):
    builder = ENTRY_ROUTE_BUILDERS.get((target.bay_id, target.slot_node_id))
    if builder is None:
        return None
    return builder


def _require_target(target: object) -> AlignmentTarget:
    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if _entry_route_builder(target) is None:
        raise ValueError(
            "entry feasibility is only defined for a target with a measured "
            "Entry route; got "
            f"{target.bay_id!r}/{target.slot_node_id!r}"
        )
    return target


def _validate_reference_for_target(
    target: AlignmentTarget, reference: ApproachTerminalReference
) -> ApproachTerminalReference:
    """Refuse a reference that belongs to another target."""

    node_id = getattr(target, "approach_node_id", None)
    if type(node_id) is not str or not node_id.strip():
        raise ApproachReferenceError(
            APPROACH_NODE_ID_MISSING,
            "target does not declare an approach_node_id",
        )
    if reference.approach_node_id != node_id:
        raise ApproachReferenceError(
            APPROACH_NODE_CONFLICT,
            f"approach reference node {reference.approach_node_id!r} does not "
            f"match target node {node_id!r}",
        )
    if reference.slot_node_id != target.slot_node_id:
        raise ApproachReferenceError(
            APPROACH_NODE_CONFLICT,
            f"approach reference slot {reference.slot_node_id!r} does not "
            f"match target slot {target.slot_node_id!r}",
        )
    if math.hypot(
        reference.entry_xy[0] - target.entry_xy[0],
        reference.entry_xy[1] - target.entry_xy[1],
    ) > 1e-6:
        raise ApproachReferenceError(
            APPROACH_NODE_CONFLICT,
            "approach reference entry_xy does not match the target",
        )
    if (
        reference.terminal_xy is not None
        and reference.terminal_xy != reference.approach_node_xy
    ):
        if not target.region_contains(*reference.terminal_xy):
            raise ApproachReferenceError(
                APPROACH_NODE_CONFLICT,
                "approach terminal point is outside the target's measured "
                "alignment region",
            )
        forward = (
            math.cos(target.reference_heading_rad),
            math.sin(target.reference_heading_rad),
        )
        before_entry_m = (
            (target.entry_xy[0] - reference.terminal_xy[0]) * forward[0]
            + (target.entry_xy[1] - reference.terminal_xy[1]) * forward[1]
        )
        if before_entry_m <= 0.0:
            raise ApproachReferenceError(
                APPROACH_NODE_CONFLICT,
                "approach terminal point is not before Entry along the "
                "measured approach heading",
            )
    return reference


def endpoint_from_pose(
    *,
    target: AlignmentTarget,
    x: float,
    y: float,
    yaw_rad: float,
    endpoint_id: str = "actual_approach_stop",
    source: str = "actual_approach_stop",
    terminal_reference: Optional[ApproachTerminalReference] = None,
) -> ApproachEndpoint:
    """Wrap a measured pose as an endpoint, deriving standoff/lateral."""

    target = _require_target(target)
    if terminal_reference is None:
        terminal_reference = resolve_approach_terminal_reference(target)
    terminal_reference = _validate_reference_for_target(
        target, terminal_reference
    )
    measurement = measure_alignment(
        target,
        x=_finite(x, "x"),
        y=_finite(y, "y"),
        yaw_rad=_finite(yaw_rad, "yaw_rad"),
        speed_mps=0.0,
        stopped=True,
    )
    return ApproachEndpoint(
        endpoint_id=endpoint_id,
        x=measurement.x,
        y=measurement.y,
        yaw_rad=measurement.yaw_rad,
        standoff_m=max(0.0, measurement.standoff_m),
        lateral_m=measurement.lateral_error_m,
        source=source,
        approach_node_distance_m=terminal_reference.distance_to(
            measurement.x, measurement.y
        ),
    )


def generate_approach_endpoints(
    target: AlignmentTarget,
    *,
    standoffs: Optional[Sequence[float]] = None,
    lateral_offsets: Optional[Sequence[float]] = None,
    terminal_reference: Optional[ApproachTerminalReference] = None,
) -> tuple[ApproachEndpoint, ...]:
    """Sample the existing Alignment acceptance envelope around the reference.

    The default grid is not tuned: its longitudinal extent is the declared
    ``AlignmentTolerances.longitudinal_m`` around the existing
    ``ALIGNMENT_STANDOFF_M`` and its lateral extent is the declared
    ``AlignmentTolerances.lateral_m``. Heading is the existing staging heading.

    The Alignment envelope is generated from its own entry reference. Every
    candidate also records its distance to the resolved Approach terminal node,
    so candidate generation and ranking share the executor's reference without
    changing the Alignment semantics.
    """

    target = _require_target(target)
    if terminal_reference is None:
        terminal_reference = resolve_approach_terminal_reference(target)
    terminal_reference = _validate_reference_for_target(
        target, terminal_reference
    )
    tolerance = target.tolerances
    if standoffs is None:
        standoffs = (
            target.standoff_m - tolerance.longitudinal_m,
            target.standoff_m,
            target.standoff_m + tolerance.longitudinal_m,
        )
    if lateral_offsets is None:
        lateral_offsets = (
            -tolerance.lateral_m,
            -0.5 * tolerance.lateral_m,
            0.0,
            0.5 * tolerance.lateral_m,
            tolerance.lateral_m,
        )
    checked_standoffs = sorted(
        {
            _finite(value, "standoff")
            for value in standoffs
        }
    )
    checked_laterals = sorted(
        {
            _finite(value, "lateral_offset")
            for value in lateral_offsets
        }
    )
    if not checked_standoffs or not checked_laterals:
        raise ValueError("standoffs and lateral_offsets must not be empty")
    if any(value <= 0.0 for value in checked_standoffs):
        raise ValueError("standoffs must be positive")

    forward = target.forward
    left = target.left
    entry_x, entry_y = target.entry_xy
    endpoints: list[ApproachEndpoint] = []
    for standoff in checked_standoffs:
        for lateral in checked_laterals:
            x = entry_x - forward[0] * standoff + left[0] * lateral
            y = entry_y - forward[1] * standoff + left[1] * lateral
            endpoints.append(
                ApproachEndpoint(
                    endpoint_id=f"staging_s{standoff:.3f}_l{lateral:+.3f}",
                    x=x,
                    y=y,
                    yaw_rad=target.reference_heading_rad,
                    standoff_m=standoff,
                    lateral_m=lateral,
                    approach_node_distance_m=terminal_reference.distance_to(
                        x, y
                    ),
                )
            )
    return tuple(endpoints)


#: Sampling step for the scene-derived terminal family. 0.05 m is well below
#: the 1.5 m approach area and the 0.10 m terminal position tolerance, so a
#: reachable pose cannot be skipped between samples.
ROUTE_TERMINAL_STEP_M = 0.05


def generate_route_terminal_endpoints(
    target: AlignmentTarget,
    route_points: Sequence[Sequence[float]],
    *,
    terminal_reference: ApproachTerminalReference,
    approach_area_radius_m: float = APPROACH_AREA_RADIUS_M,
    step_m: float = ROUTE_TERMINAL_STEP_M,
) -> tuple[ApproachEndpoint, ...]:
    """Sample Alignment-receivable stops along the measured approach route.

    This is the missing family for a target whose Alignment staging area is
    beside the aisle rather than on the last graph-node approach line. Every
    pose is derived from the target's own measured region and the real route
    tangent, so a different start or target changes the candidates instead of
    reusing a fixed terminal point. The unchanged Alignment and Entry gates
    still decide whether any sampled pose is usable.
    """

    target = _require_target(target)
    _validate_reference_for_target(target, terminal_reference)
    checked_step = _finite(step_m, "step_m")
    if checked_step <= 0.0:
        raise ValueError("step_m must be positive")
    radius = _finite(approach_area_radius_m, "approach_area_radius_m")
    if radius <= 0.0:
        raise ValueError("approach_area_radius_m must be positive")

    points = tuple(
        (_finite(point[0], "route.x"), _finite(point[1], "route.y"))
        for point in route_points
    )
    if len(points) < 2:
        raise ValueError("route_points must contain at least two points")
    cumulative = cumulative_lengths(points)
    total = cumulative[-1]
    if total <= 0.0:
        raise ValueError("route_points must have a positive length")

    def sample(s: float) -> tuple[float, float, float]:
        index = 1
        while index < len(points) - 1 and cumulative[index] < s:
            index += 1
        start_s = cumulative[index - 1]
        segment = cumulative[index] - start_s
        fraction = 0.0 if segment <= 0.0 else (s - start_s) / segment
        x = points[index - 1][0] + (points[index][0] - points[index - 1][0]) * fraction
        y = points[index - 1][1] + (points[index][1] - points[index - 1][1]) * fraction
        heading = math.atan2(
            points[index][1] - points[index - 1][1],
            points[index][0] - points[index - 1][0],
        )
        return x, y, heading

    endpoints: list[ApproachEndpoint] = []
    seen: set[tuple[float, float, float]] = set()
    sample_count = max(2, int(math.ceil(total / checked_step)) + 1)
    for index in range(sample_count):
        s = min(total, index * checked_step)
        x, y, heading = sample(s)
        if terminal_reference.distance_to(x, y) > radius + 1e-9:
            continue
        if not target.region_contains(x, y):
            continue
        measurement = measure_alignment(
            target,
            x=x,
            y=y,
            yaw_rad=heading,
            speed_mps=0.0,
            stopped=True,
        )
        if measurement.standoff_m < -1e-9:
            continue
        if measurement.reference_inside_bay:
            continue
        key = (round(x, 4), round(y, 4), round(heading, 6))
        if key in seen:
            continue
        seen.add(key)
        endpoints.append(
            ApproachEndpoint(
                endpoint_id=f"route_s{s:.3f}",
                x=x,
                y=y,
                yaw_rad=heading,
                standoff_m=max(0.0, float(measurement.standoff_m)),
                lateral_m=float(measurement.lateral_error_m),
                source="scene_approach_route_terminal",
                approach_node_distance_m=terminal_reference.distance_to(x, y),
            )
        )
    return tuple(endpoints)


def _measurement_metadata(measurement) -> dict:
    return {
        "x": round(measurement.x, 4),
        "y": round(measurement.y, 4),
        "yaw_rad": round(measurement.yaw_rad, 6),
        "yaw_deg": round(_wrap_degrees(math.degrees(measurement.yaw_rad)), 4),
        "lateral_error_m": round(measurement.lateral_error_m, 4),
        "heading_error_deg": round(measurement.heading_error_deg, 4),
        "longitudinal_error_m": round(measurement.longitudinal_error_m, 4),
        "standoff_m": round(measurement.standoff_m, 4),
        "boundary_clearance_m": measurement.boundary_clearance_m,
        "obstacle_clearance_m": measurement.obstacle_clearance_m,
        "reference_inside_bay": measurement.reference_inside_bay,
        "inside_allowed_region": measurement.inside_allowed_region,
    }


def _within_tolerances(target: AlignmentTarget, measurement) -> bool:
    tolerance = target.tolerances
    # Endpoints are generated exactly on the declared tolerance boundary, so a
    # strict comparison rejects a correct endpoint on a 1e-17 m rounding
    # difference. The epsilon removes that numerical artefact only; it is not
    # an extra allowance (it is twelve orders of magnitude below the tolerances).
    eps = 1e-9
    return (
        abs(measurement.lateral_error_m) <= tolerance.lateral_m + eps
        and abs(measurement.heading_error_deg) <= tolerance.heading_deg + eps
        and abs(measurement.longitudinal_error_m) <= tolerance.longitudinal_m + eps
    )


def _alignment_pose_reasons(
    target: AlignmentTarget,
    measurement,
    *,
    terminal_reference: ApproachTerminalReference,
    approach_area_radius_m: float,
    enforce_approach_area: bool = True,
) -> list[str]:
    tolerance = target.tolerances
    reasons: list[str] = []
    if not measurement.inside_allowed_region:
        reasons.append("alignment_pose_outside_region")
    if measurement.reference_inside_bay:
        reasons.append("alignment_pose_inside_bay")
    clearance = measurement.boundary_clearance_m
    if clearance is None or clearance < tolerance.boundary_clearance_m:
        reasons.append(f"alignment_boundary_clearance:{clearance}")
    if target.obstacle_points:
        obstacle = measurement.obstacle_clearance_m
        if obstacle is None or obstacle < tolerance.obstacle_clearance_m:
            reasons.append(f"alignment_obstacle_clearance:{obstacle}")
    # The terminal area belongs to the node the executor stops against, not to
    # the Alignment entry point. Conflating the two is the CAP-18.01C-01 defect.
    # A fixed-trajectory joint mode stops at the evaluated staging pose, not at
    # this node, so its scene layer explicitly disables only this check.
    if enforce_approach_area:
        distance = terminal_reference.distance_to(measurement.x, measurement.y)
        if distance > approach_area_radius_m + 1e-9:
            reasons.append(f"approach_area_distance:{round(distance, 4)}")
    # This is an Alignment-region constraint relative to the entry reference
    # and keeps its original meaning independent of the terminal node.
    if measurement.standoff_m < -1e-9:
        reasons.append("approach_endpoint_south_of_entry")
    return reasons


def _compact_audit(audit: dict) -> dict:
    turn = dict(audit.get("turn") or {})
    turn.pop("vertices", None)
    return {
        "ok": audit.get("ok"),
        "reasons": list(audit.get("reasons") or ()),
        "samples": audit.get("samples"),
        "route_length_m": audit.get("route_length_m"),
        "turn": turn,
        "min_obstacle_clearance_m": audit.get("min_obstacle_clearance_m"),
        "terminal_pose": audit.get("terminal_pose"),
        "terminal_footprint_inside_bay": audit.get("terminal_footprint_inside_bay"),
        "terminal_boundary_clearance_m": audit.get(
            "terminal_boundary_clearance_m"
        ),
        "corridor_violations": audit.get("corridor_violations"),
        "corridor_half_width_m": audit.get("corridor_half_width_m"),
        "obstacle_guard_m": audit.get("obstacle_guard_m"),
    }


def _entry_audit(
    *,
    target: AlignmentTarget,
    pose: tuple[float, float, float],
    task_id: str,
    reasons: Optional[list[str]] = None,
    reason_prefix: str = "entry",
) -> Optional[dict]:
    """Run the production Entry audit from ``pose``.

    Geometry failures are recorded in ``reasons`` when a list is supplied and
    the function returns ``None``. Callers decide whether a failed audit is a
    rejection (hard gate) or evidence only.
    """

    try:
        builder = _entry_route_builder(target)
        if builder is None:
            if reasons is not None:
                reasons.append(f"{reason_prefix}_route_builder_missing")
            return None
        _, audit = builder(
            task_id=task_id,
            actual_pose=pose,
            obstacle_points=target.obstacle_points,
            tolerances=EntryTolerances(),
            budget=EntryBudget(),
        )
    except EntryGeometryError as error:
        if reasons is not None:
            reasons.append(f"{reason_prefix}_route_geometry:{error}")
        return None
    except (TypeError, ValueError) as error:
        if reasons is not None:
            reasons.append(
                f"{reason_prefix}_route_invalid:"
                f"{type(error).__name__}:{error}"
            )
        return None
    return audit


@dataclass(frozen=True)
class AlignmentPrediction:
    """The Alignment-side hard gate for one approach endpoint.

    ``ok`` means the endpoint itself and the predicted post-Alignment Entry
    start pose satisfy every Alignment-region / boundary / obstacle / tolerance
    constraint. It makes no statement about the Entry route geometry, so the
    Entry maneuver search can be applied to ``predicted_pose`` independently.
    """

    ok: bool
    reasons: tuple[str, ...]
    status: str
    phase: Optional[str]
    prediction_source: str
    predicted_pose: tuple[float, float, float]
    measurement: Any
    predicted_measurement: Any

    def __post_init__(self) -> None:
        if self.ok and self.reasons:
            raise ValueError("a feasible Alignment prediction cannot carry reasons")
        if not self.ok and not self.reasons:
            raise ValueError("an infeasible Alignment prediction needs a reason")

    def to_metadata(self) -> dict:
        return {
            "ok": self.ok,
            "reasons": list(self.reasons),
            "status": self.status,
            "phase": self.phase,
            "prediction_source": self.prediction_source,
            "predicted_pose": {
                "x": round(self.predicted_pose[0], 4),
                "y": round(self.predicted_pose[1], 4),
                "yaw_rad": round(self.predicted_pose[2], 6),
                "yaw_deg": round(
                    _wrap_degrees(math.degrees(self.predicted_pose[2])), 4
                ),
            },
            "start_measurement": _measurement_metadata(self.measurement),
        }


def predict_alignment(
    endpoint: ApproachEndpoint,
    *,
    target: AlignmentTarget,
    max_alignment_rounds: int = MAX_ALIGNMENT_ROUNDS,
    approach_area_radius_m: float = APPROACH_AREA_RADIUS_M,
    terminal_reference: Optional[ApproachTerminalReference] = None,
    enforce_approach_area: bool = True,
) -> AlignmentPrediction:
    """Predict the post-Alignment Entry start pose and gate the Alignment side.

    This is the Alignment half of :func:`evaluate_approach_endpoint`, extracted
    unchanged so downstream stages (the Entry maneuver search) can start from
    the same predicted pose without re-implementing the prediction model.
    """

    if not isinstance(endpoint, ApproachEndpoint):
        raise TypeError("endpoint must be an ApproachEndpoint")
    target = _require_target(target)
    if terminal_reference is None:
        terminal_reference = resolve_approach_terminal_reference(target)
    terminal_reference = _validate_reference_for_target(
        target, terminal_reference
    )
    if type(enforce_approach_area) is not bool:
        raise ValueError("enforce_approach_area must be a bool")
    if type(max_alignment_rounds) is not int or max_alignment_rounds < 1:
        raise ValueError("max_alignment_rounds must be a positive int")
    radius = _finite(approach_area_radius_m, "approach_area_radius_m")
    if radius <= 0.0:
        raise ValueError("approach_area_radius_m must be positive")

    measurement = measure_alignment(
        target,
        x=endpoint.x,
        y=endpoint.y,
        yaw_rad=endpoint.yaw_rad,
        speed_mps=0.0,
        stopped=True,
    )
    reasons = _alignment_pose_reasons(
        target,
        measurement,
        terminal_reference=terminal_reference,
        approach_area_radius_m=radius,
        enforce_approach_area=enforce_approach_area,
    )

    alignment_status = "NOT_EVALUATED"
    alignment_phase: Optional[str] = None
    prediction_source = "actual_pose_no_alignment_motion"
    predicted_pose: tuple[float, float, float] = (
        endpoint.x,
        endpoint.y,
        endpoint.yaw_rad,
    )
    if not reasons:
        if _within_tolerances(target, measurement):
            alignment_status = "ALREADY_ALIGNED"
        else:
            plan = plan_alignment_round(
                target,
                measurement,
                budget=AlignmentBudget(max_rounds=max_alignment_rounds),
                round_index=1,
            )
            if plan.status == AlignmentRouteStatus.SELECTED:
                alignment_status = "CORRECTIVE_PHASE"
                alignment_phase = plan.plan.phase
                prediction_source = "closed_loop_staging_reference"
                predicted_pose = (
                    target.reference_xy[0],
                    target.reference_xy[1],
                    target.reference_heading_rad,
                )
            else:
                alignment_status = plan.status
                reasons.append(
                    f"alignment_refused:{plan.status}:{plan.reason}"
                )

    predicted_measurement = measure_alignment(
        target,
        x=predicted_pose[0],
        y=predicted_pose[1],
        yaw_rad=predicted_pose[2],
        speed_mps=0.0,
        stopped=True,
    )
    if not reasons:
        predicted_reasons = _alignment_pose_reasons(
            target,
            predicted_measurement,
            terminal_reference=terminal_reference,
            approach_area_radius_m=radius,
            enforce_approach_area=enforce_approach_area,
        )
        reasons.extend(
            f"predicted_{reason}" for reason in predicted_reasons
        )
        if not _within_tolerances(target, predicted_measurement):
            reasons.append("alignment_predicted_pose_outside_tolerance")

    unique = tuple(dict.fromkeys(reasons))
    return AlignmentPrediction(
        ok=not unique,
        reasons=unique,
        status=alignment_status,
        phase=alignment_phase,
        prediction_source=prediction_source,
        predicted_pose=predicted_pose,
        measurement=measurement,
        predicted_measurement=predicted_measurement,
    )


def evaluate_approach_endpoint(
    endpoint: ApproachEndpoint,
    *,
    target: AlignmentTarget,
    task_id: str,
    max_alignment_rounds: int = MAX_ALIGNMENT_ROUNDS,
    approach_area_radius_m: float = APPROACH_AREA_RADIUS_M,
    terminal_reference: Optional[ApproachTerminalReference] = None,
    enforce_approach_area: bool = True,
    route_points: Optional[Sequence[Sequence[float]]] = None,
    start_pose: Optional[Sequence[float]] = None,
    footprint: object = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    required_clearance_m: float = 0.2,
    acquisition_planner: Optional[Callable[[ApproachEndpoint], Any]] = None,
) -> EndpointEvaluation:
    """Evaluate one endpoint against Alignment and the production Entry route.

    When ``route_points`` is supplied, the unchanged production terminal
    planner also proves the endpoint is reachable from the measured route (and
    from ``start_pose`` when supplied). This is an additional hard gate: an
    endpoint that the executor cannot join is not selectable.

    ``acquisition_planner`` extends that gate to the *measured pose*.  When the
    short terminal connector refuses the start (off-route or heading-off), the
    planner may return a scene-derived multi-segment acquisition plan from the
    real ego pose to this endpoint (CAP-18.03-08-07).  The endpoint is selectable
    only when that plan is planning-feasible; its metadata is carried in
    ``metrics["acquisition"]`` so the driver can execute it before the Approach.
    """

    if not isinstance(endpoint, ApproachEndpoint):
        raise TypeError("endpoint must be an ApproachEndpoint")
    target = _require_target(target)
    if terminal_reference is None:
        terminal_reference = resolve_approach_terminal_reference(target)
    terminal_reference = _validate_reference_for_target(
        target, terminal_reference
    )
    _nonblank(task_id, "task_id")
    if type(max_alignment_rounds) is not int or max_alignment_rounds < 1:
        raise ValueError("max_alignment_rounds must be a positive int")

    prediction = predict_alignment(
        endpoint,
        target=target,
        max_alignment_rounds=max_alignment_rounds,
        approach_area_radius_m=approach_area_radius_m,
        terminal_reference=terminal_reference,
        enforce_approach_area=enforce_approach_area,
    )
    measurement = prediction.measurement
    predicted_measurement = prediction.predicted_measurement
    reasons = list(prediction.reasons)
    alignment_status = prediction.status
    alignment_phase = prediction.phase
    prediction_source = prediction.prediction_source
    predicted_pose = prediction.predicted_pose

    audit: Optional[dict] = None
    endpoint_audit: Optional[dict] = None
    if not reasons:
        audit = _entry_audit(
            target=target,
            pose=predicted_pose,
            task_id=task_id,
            reasons=reasons,
        )
        if audit is not None and not audit["ok"]:
            reasons.extend(f"entry:{reason}" for reason in audit["reasons"])
        if audit is not None:
            if alignment_status == "ALREADY_ALIGNED":
                endpoint_audit = audit
            else:
                # The endpoint pose itself is a hard gate; the predicted
                # post-Alignment audit above is an additional, not a
                # substitute, gate.
                endpoint_reasons: list[str] = []
                endpoint_audit = _entry_audit(
                    target=target,
                    pose=(endpoint.x, endpoint.y, endpoint.yaw_rad),
                    task_id=task_id,
                    reasons=endpoint_reasons,
                    reason_prefix="endpoint_entry",
                )
                if endpoint_audit is None:
                    reasons.extend(
                        endpoint_reasons or ["endpoint_entry_audit_unavailable"]
                    )
                elif not endpoint_audit["ok"]:
                    reasons.extend(
                        f"endpoint_entry:{reason}"
                        for reason in endpoint_audit["reasons"]
                    )

    endpoint_reachable = None
    reachability_detail = None
    acquisition_metadata = None
    if route_points is not None and not reasons:
        execution_target = ApproachExecutionTarget(
            endpoint_id=endpoint.endpoint_id,
            x=endpoint.x,
            y=endpoint.y,
            yaw_rad=endpoint.yaw_rad,
            source="vln.carla.approach_feasibility:reachability_audit",
            approach_node_id=terminal_reference.approach_node_id,
            approach_terminal_xy=terminal_reference.terminal_point,
        )
        try:
            terminal = plan_approach_terminal(
                route_points,
                approach_node_xy=terminal_reference.approach_node_xy,
                approach_node_id=terminal_reference.approach_node_id,
                target=execution_target,
                start_pose=start_pose,
                footprint=footprint,
                obstacle_points=obstacle_points,
                required_clearance_m=required_clearance_m,
                approach_area_radius_m=approach_area_radius_m,
            )
        except ApproachTerminalError as error:
            acquisition = None
            if acquisition_planner is not None:
                try:
                    acquisition = acquisition_planner(endpoint)
                except Exception:  # noqa: BLE001 - treated as no acquisition
                    acquisition = None
            if acquisition is not None and getattr(
                acquisition, "planning_feasible", False
            ):
                endpoint_reachable = True
                acquisition_metadata = acquisition.to_metadata()
                reachability_detail = {
                    "code": "MULTI_SEGMENT_ACQUISITION",
                    "terminal_connector_code": error.code,
                    "terminal_connector_reason": error.reason,
                    "acquisition_status": getattr(acquisition, "status", None),
                    "execution_ready": bool(
                        getattr(acquisition, "execution_ready", False)
                    ),
                }
            else:
                reasons.append(f"endpoint_unreachable:{error.code}")
                endpoint_reachable = False
                reachability_detail = {
                    "code": error.code,
                    "reason": error.reason,
                }
        else:
            endpoint_reachable = True
            reachability_detail = {
                "join_lateral_m": round(terminal.join_lateral_m, 4),
                "start_connector_used": terminal.start_connector_used,
                "terminal_route_points": len(terminal.route_points),
            }

    turn = (audit or {}).get("turn") or {}
    required_steer = turn.get("max_required_steer_deg")
    max_steer = turn.get("max_steer_deg")
    endpoint_turn = (endpoint_audit or {}).get("turn") or {}
    endpoint_required_steer = endpoint_turn.get("max_required_steer_deg")
    endpoint_max_steer = endpoint_turn.get("max_steer_deg")
    metrics = {
        "alignment_status": alignment_status,
        "alignment_phase": alignment_phase,
        "alignment_lateral_m": round(measurement.lateral_error_m, 4),
        "alignment_longitudinal_m": round(
            measurement.longitudinal_error_m, 4
        ),
        "alignment_heading_deg": round(measurement.heading_error_deg, 4),
        "alignment_correction_m": round(
            abs(measurement.lateral_error_m)
            + abs(measurement.longitudinal_error_m),
            4,
        ),
        "alignment_heading_correction_deg": round(
            abs(measurement.heading_error_deg), 4
        ),
        "approach_node_id": terminal_reference.approach_node_id,
        "approach_node_xy": [
            round(terminal_reference.approach_node_xy[0], 6),
            round(terminal_reference.approach_node_xy[1], 6),
        ],
        "approach_area_radius_m": round(
            float(approach_area_radius_m), 4
        ),
        "approach_area_enforced": bool(enforce_approach_area),
        "approach_terminal_xy": [
            round(terminal_reference.terminal_point[0], 6),
            round(terminal_reference.terminal_point[1], 6),
        ],
        "approach_terminal_source": terminal_reference.terminal_source,
        "approach_distance_m": round(
            terminal_reference.distance_to(endpoint.x, endpoint.y), 4
        ),
        "endpoint_reachable": endpoint_reachable,
        "endpoint_reachability": reachability_detail,
        "acquisition": acquisition_metadata,
        "entry_reference_distance_m": round(
            math.hypot(
                endpoint.x - target.entry_xy[0],
                endpoint.y - target.entry_xy[1],
            ),
            4,
        ),
        "entry_required_steer_deg": required_steer,
        "entry_steer_margin_deg": (
            None
            if required_steer is None or max_steer is None
            else round(float(max_steer) - float(required_steer), 3)
        ),
        "endpoint_entry_required_steer_deg": endpoint_required_steer,
        "endpoint_entry_steer_margin_deg": (
            None
            if endpoint_required_steer is None or endpoint_max_steer is None
            else round(
                float(endpoint_max_steer) - float(endpoint_required_steer), 3
            )
        ),
        "endpoint_entry_audit_ok": (
            None if endpoint_audit is None else bool(endpoint_audit.get("ok"))
        ),
        "endpoint_entry_audit": (
            None if endpoint_audit is None else _compact_audit(endpoint_audit)
        ),
        "entry_route_length_m": (audit or {}).get("route_length_m"),
        "entry_min_obstacle_clearance_m": (audit or {}).get(
            "min_obstacle_clearance_m"
        ),
        "entry_terminal_boundary_clearance_m": (audit or {}).get(
            "terminal_boundary_clearance_m"
        ),
        "entry_terminal_footprint_inside_bay": (audit or {}).get(
            "terminal_footprint_inside_bay"
        ),
        "entry_corridor_violations": (audit or {}).get("corridor_violations"),
        "wheelbase_m": WHEELBASE,
        "max_steer_deg": round(math.degrees(MAX_STEER_EFF), 3),
    }

    unique_reasons = tuple(dict.fromkeys(reasons))
    return EndpointEvaluation(
        endpoint=endpoint,
        ok=not unique_reasons,
        reasons=unique_reasons,
        alignment_status=alignment_status,
        alignment_phase=alignment_phase,
        alignment_prediction_source=prediction_source,
        alignment_start=_measurement_metadata(measurement),
        entry_start_pose=predicted_pose,
        entry_audit=None if audit is None else _compact_audit(audit),
        metrics=metrics,
        terminal_reference=terminal_reference,
    )


def _rank_key(evaluation: EndpointEvaluation) -> tuple:
    metrics = evaluation.metrics
    steer_margin = metrics.get("entry_steer_margin_deg")
    obstacle = metrics.get("entry_min_obstacle_clearance_m")
    boundary = metrics.get("entry_terminal_boundary_clearance_m")
    route_length = metrics.get("entry_route_length_m")
    correction = metrics.get("alignment_correction_m")
    heading_correction = metrics.get("alignment_heading_correction_deg")
    approach_distance = metrics.get("approach_distance_m")
    return (
        -math.inf if steer_margin is None else -float(steer_margin),
        math.inf if obstacle is None else -float(obstacle),
        math.inf if correction is None else float(correction),
        math.inf if heading_correction is None else float(heading_correction),
        -math.inf if boundary is None else -float(boundary),
        math.inf if route_length is None else float(route_length),
        math.inf if approach_distance is None else float(approach_distance),
        evaluation.endpoint.endpoint_id,
    )


def plan_approach_endpoint(
    *,
    task_id: str,
    target: AlignmentTarget,
    endpoints: Optional[Sequence[ApproachEndpoint]] = None,
    max_alignment_rounds: int = MAX_ALIGNMENT_ROUNDS,
    approach_area_radius_m: float = APPROACH_AREA_RADIUS_M,
    route_points: Optional[Sequence[Sequence[float]]] = None,
    start_pose: Optional[Sequence[float]] = None,
    footprint: object = None,
    obstacle_points: Sequence[Sequence[float]] = (),
    required_clearance_m: float = 0.2,
) -> ApproachEndpointPlan:
    """Generate, hard-filter and lexicographically rank Approach endpoints.

    When the measured approach route is supplied, every candidate must also be
    reachable by the unchanged production terminal planner. If the target's
    Alignment staging envelope has no reachable pose (bay-11: the envelope is
    beside the aisle while the graph node is the Entry arc exit), a second
    scene-derived family is sampled along the real route tangent inside the
    target's measured staging area. Safety gates are not relaxed or weighted;
    an unreachable family contributes no selectable endpoint.
    """

    target = _require_target(target)
    _nonblank(task_id, "task_id")
    try:
        terminal_reference = _validate_reference_for_target(
            target, resolve_approach_terminal_reference(target)
        )
    except ApproachReferenceError as error:
        # Fail closed before any candidate is produced. There is no fallback
        # to entry_xy and no endpoint can be reported as selectable.
        return ApproachEndpointPlan(
            status=ApproachPlanStatus.NO_FEASIBLE_ENDPOINT,
            selected=None,
            evaluations=(),
            reason=(
                "approach reference is not usable: "
                f"{error.code}: {error.reason}"
            ),
            terminal_reference=None,
        )
    if endpoints is None:
        candidates = generate_approach_endpoints(
            target, terminal_reference=terminal_reference
        )
    else:
        candidates = tuple(endpoints)
        if not candidates:
            raise ValueError("endpoints must not be empty")
        for candidate in candidates:
            if not isinstance(candidate, ApproachEndpoint):
                raise TypeError("every endpoint must be an ApproachEndpoint")

    def _evaluate_candidates(
        candidates: Sequence[ApproachEndpoint],
    ) -> tuple[EndpointEvaluation, ...]:
        return tuple(
            evaluate_approach_endpoint(
                candidate,
                target=target,
                task_id=task_id,
                max_alignment_rounds=max_alignment_rounds,
                approach_area_radius_m=approach_area_radius_m,
                terminal_reference=terminal_reference,
                route_points=route_points,
                start_pose=start_pose,
                footprint=footprint,
                obstacle_points=obstacle_points,
                required_clearance_m=required_clearance_m,
            )
            for candidate in candidates
        )

    evaluations = _evaluate_candidates(candidates)
    feasible = [item for item in evaluations if item.ok]
    if not feasible and route_points is not None:
        route_candidates = generate_route_terminal_endpoints(
            target,
            route_points,
            terminal_reference=terminal_reference,
            approach_area_radius_m=approach_area_radius_m,
        )
        if route_candidates:
            route_evaluations = _evaluate_candidates(route_candidates)
            evaluations = evaluations + route_evaluations
            feasible = [item for item in route_evaluations if item.ok]
    if not feasible:
        detail = "; ".join(
            f"{item.endpoint.endpoint_id}: {', '.join(item.reasons)}"
            for item in evaluations
        )
        return ApproachEndpointPlan(
            status=ApproachPlanStatus.NO_FEASIBLE_ENDPOINT,
            selected=None,
            evaluations=evaluations,
            reason=(
                f"no feasible approach endpoint among {len(evaluations)} "
                f"candidates around {terminal_reference.approach_node_id!r}: "
                f"{detail}"
            ),
            terminal_reference=terminal_reference,
        )

    selected = min(feasible, key=_rank_key)
    metrics = selected.metrics
    endpoint_steer = metrics.get("endpoint_entry_required_steer_deg")
    predicted_steer = metrics.get("entry_required_steer_deg")
    if endpoint_steer is not None and endpoint_steer != predicted_steer:
        steering_text = (
            f"endpoint Entry steering {endpoint_steer} deg, "
            f"after Alignment {predicted_steer} deg "
            f"(margin {metrics.get('entry_steer_margin_deg')} deg)"
        )
    else:
        steering_text = (
            f"Entry steering {predicted_steer} deg "
            f"(margin {metrics.get('entry_steer_margin_deg')} deg)"
        )
    reason = (
        f"selected {selected.endpoint.endpoint_id}: {steering_text}, "
        f"alignment {selected.alignment_status}, "
        f"entry route {metrics.get('entry_route_length_m')} m"
    )
    return ApproachEndpointPlan(
        status=ApproachPlanStatus.SELECTED,
        selected=selected,
        evaluations=evaluations,
        reason=reason,
        terminal_reference=terminal_reference,
    )


def forced_approach_plan_metadata(
    evaluation: EndpointEvaluation,
    *,
    reason: str = "validation-only forced approach endpoint",
) -> dict:
    """Plan metadata for a validation-only forced endpoint.

    The plan status stays ``selected`` because the controlled execution path
    consumes the endpoint, but ``ok``/``forced_infeasible`` keep the real Entry
    verdict. A forced endpoint must never be readable as a feasible plan.
    """

    if not isinstance(evaluation, EndpointEvaluation):
        raise TypeError("evaluation must be an EndpointEvaluation")
    _nonblank(reason, "reason")
    return {
        "schema": "vln.carla.approach_feasibility.v1",
        "status": ApproachPlanStatus.SELECTED,
        "ok": evaluation.ok,
        "forced": True,
        "forced_infeasible": not evaluation.ok,
        "validation_override": True,
        "reason": reason,
        "selected": evaluation.to_metadata(),
        "selection_policy": [],
        "approach_reference": (
            None
            if evaluation.terminal_reference is None
            else evaluation.terminal_reference.to_metadata()
        ),
        "candidate_count": 1,
        "feasible_count": 1 if evaluation.ok else 0,
        "evaluations": [evaluation.to_metadata()],
    }
