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
from typing import Optional, Sequence

from vln.carla.alignment_route import AlignmentRouteStatus, plan_alignment_round
from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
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
    "EndpointEvaluation",
    "ApproachEndpointPlan",
    "ApproachPlanStatus",
    "endpoint_from_pose",
    "generate_approach_endpoints",
    "evaluate_approach_endpoint",
    "plan_approach_endpoint",
    "predict_alignment",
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
    "smaller distance from the approach node",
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
        }


@dataclass(frozen=True)
class ApproachEndpointPlan:
    """The bounded candidate set and the best hard-feasible endpoint."""

    status: str
    selected: Optional[EndpointEvaluation]
    evaluations: tuple[EndpointEvaluation, ...]
    reason: str
    selection_policy: tuple[str, ...] = SELECTION_POLICY

    def __post_init__(self) -> None:
        if self.status not in ApproachPlanStatus.ALL:
            raise ValueError(f"unknown approach plan status {self.status!r}")
        if (self.status == ApproachPlanStatus.SELECTED) != (
            self.selected is not None
        ):
            raise ValueError("only a selected plan carries a selected endpoint")
        if not self.evaluations:
            raise ValueError("a plan must retain its candidate evaluations")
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


def endpoint_from_pose(
    *,
    target: AlignmentTarget,
    x: float,
    y: float,
    yaw_rad: float,
    endpoint_id: str = "actual_approach_stop",
    source: str = "actual_approach_stop",
) -> ApproachEndpoint:
    """Wrap a measured pose as an endpoint, deriving standoff/lateral."""

    target = _require_target(target)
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
    )


def generate_approach_endpoints(
    target: AlignmentTarget,
    *,
    standoffs: Optional[Sequence[float]] = None,
    lateral_offsets: Optional[Sequence[float]] = None,
) -> tuple[ApproachEndpoint, ...]:
    """Sample the existing Alignment acceptance envelope around the reference.

    The default grid is not tuned: its longitudinal extent is the declared
    ``AlignmentTolerances.longitudinal_m`` around the existing
    ``ALIGNMENT_STANDOFF_M`` and its lateral extent is the declared
    ``AlignmentTolerances.lateral_m``. Heading is the existing staging heading.
    """

    target = _require_target(target)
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
            endpoints.append(
                ApproachEndpoint(
                    endpoint_id=f"staging_s{standoff:.3f}_l{lateral:+.3f}",
                    x=entry_x - forward[0] * standoff + left[0] * lateral,
                    y=entry_y - forward[1] * standoff + left[1] * lateral,
                    yaw_rad=target.reference_heading_rad,
                    standoff_m=standoff,
                    lateral_m=lateral,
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
    target: AlignmentTarget, measurement, *, approach_area_radius_m: float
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
    distance = math.hypot(
        measurement.x - target.entry_xy[0],
        measurement.y - target.entry_xy[1],
    )
    if distance > approach_area_radius_m + 1e-9:
        reasons.append(f"approach_area_distance:{round(distance, 4)}")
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
) -> AlignmentPrediction:
    """Predict the post-Alignment Entry start pose and gate the Alignment side.

    This is the Alignment half of :func:`evaluate_approach_endpoint`, extracted
    unchanged so downstream stages (the Entry maneuver search) can start from
    the same predicted pose without re-implementing the prediction model.
    """

    if not isinstance(endpoint, ApproachEndpoint):
        raise TypeError("endpoint must be an ApproachEndpoint")
    target = _require_target(target)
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
        target, measurement, approach_area_radius_m=radius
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
            target, predicted_measurement, approach_area_radius_m=radius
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
) -> EndpointEvaluation:
    """Evaluate one endpoint against Alignment and the production Entry route."""

    if not isinstance(endpoint, ApproachEndpoint):
        raise TypeError("endpoint must be an ApproachEndpoint")
    target = _require_target(target)
    _nonblank(task_id, "task_id")
    if type(max_alignment_rounds) is not int or max_alignment_rounds < 1:
        raise ValueError("max_alignment_rounds must be a positive int")

    prediction = predict_alignment(
        endpoint,
        target=target,
        max_alignment_rounds=max_alignment_rounds,
        approach_area_radius_m=approach_area_radius_m,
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
        "approach_distance_m": round(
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
) -> ApproachEndpointPlan:
    """Generate, hard-filter and lexicographically rank Approach endpoints."""

    target = _require_target(target)
    _nonblank(task_id, "task_id")
    if endpoints is None:
        candidates = generate_approach_endpoints(target)
    else:
        candidates = tuple(endpoints)
        if not candidates:
            raise ValueError("endpoints must not be empty")
        for candidate in candidates:
            if not isinstance(candidate, ApproachEndpoint):
                raise TypeError("every endpoint must be an ApproachEndpoint")

    evaluations = tuple(
        evaluate_approach_endpoint(
            candidate,
            target=target,
            task_id=task_id,
            max_alignment_rounds=max_alignment_rounds,
            approach_area_radius_m=approach_area_radius_m,
        )
        for candidate in candidates
    )
    feasible = [item for item in evaluations if item.ok]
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
                f"candidates: {detail}"
            ),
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
        "candidate_count": 1,
        "feasible_count": 1 if evaluation.ok else 0,
        "evaluations": [evaluation.to_metadata()],
    }
