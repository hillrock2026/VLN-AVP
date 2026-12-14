"""Alignment reachability for one evaluated joint candidate.

The production Alignment stage corrects a bounded longitudinal/heading
residual inside the measured staging region. A connector can be geometrically
feasible and still leave the vehicle somewhere the Alignment phases cannot
correct (the AB-02-02-04 real run stopped 0.636 m / 19.365 deg from the joint
staging pose and the reverse phase left the measured region).

This module evaluates that reachability *before* execution:

* the staging pose itself must be within the Alignment tolerances;
* a terminal-arc connector is checked from the measured AB-02-02-04 stop
  residual (one measured sample, recorded with its source, applied only to the
  same terminal-arc family);
* a terminal-straight connector is checked from the production Approach
  terminal contract box (position 0.10 m, heading 1.5 deg), because the
  controller's terminal error on a straight lead-in is bounded by that gate.

No threshold is changed here: the Alignment tolerances, region, footprint and
planner are the existing production ones. A wider tracking margin is used only
to predict whether the *planned* phase would keep the real vehicle inside the
region.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from vln.carla.alignment_route import plan_alignment_round
from vln.parking.alignment import (
    AlignmentBudget,
    AlignmentTarget,
    measure_alignment,
)

__all__ = [
    "AlignmentReachability",
    "TerminalResidual",
    "alignment_region_margin_for_terminal",
    "evaluate_alignment_reachability",
    "terminal_kind_from_path",
    "terminal_residuals_for_connector",
]

#: The real AB-02-02-04 stop residual, measured from the evaluated
#: `staging_s1.220_l+0.150` pose. It is evidence for the same terminal-arc
#: (DUBINS_LSR) connector family; it is not a universal controller constant.
TERMINAL_ARC_RESIDUAL_SOURCE = (
    "docs/evidence/ab-02-02-04/full-joint-18/alignment/result.json"
    ":initial_measurement minus the candidate staging pose"
)
#: The measured plan-vs-actual lateral deviation of the AB-02-02-04 reverse
#: phase (plan end x=-5.062, actual x=-5.403). It is used only as a region
#: tracking margin when predicting whether a planned phase stays inside.
ARC_TRACKING_REGION_MARGIN_M = 0.35
#: A terminal-straight connector keeps the production Approach terminal
#: contract; the margin is that contract's position tolerance.
LINE_TRACKING_REGION_MARGIN_M = 0.10

#: Maximum tolerated lateral worsening of a candidate Alignment phase. The
#: measured reverse phase worsened lateral from -0.47 m to -0.61 m; the
#: production bay03 reverse phases worsen by at most a few centimetres.
MAX_LATERAL_WORSENING_M = 0.10

#: Production Approach terminal contract used for a straight lead-in. The
#: contract is a 0.10 m position gate (a disk, not a per-axis half box); the
#: real AB-02-02-05 stop measured from the evaluated `staging_s1.380` pose was
#: lateral +0.0771 m / longitudinal +0.0324 m / heading +1.3377 deg in the
#: candidate frame, i.e. inside this disk but outside a 0.05 m half box.
LINE_STOP_POSITION_TOLERANCE_M = 0.10
LINE_STOP_HEADING_TOLERANCE_DEG = 1.5


#: The terminal kinds that define an Alignment tracking margin. Anything else
#: (missing, NONE, unknown) has no production calibration and must be refused.
TERMINAL_KINDS = ("LINE", "ARC")


def alignment_region_margin_for_terminal(terminal_kind: str) -> float:
    """Return the production region margin for one terminal primitive.

    This is the single mapping shared by the offline candidate evaluation and
    the live Alignment planner. A missing or unknown kind raises instead of
    falling back to a smaller margin.
    """

    if not isinstance(terminal_kind, str) or not terminal_kind.strip():
        raise ValueError(
            "terminal kind is required: LINE or ARC defines the Alignment "
            "tracking margin"
        )
    kind = terminal_kind.strip().upper()
    if kind == "LINE":
        return LINE_TRACKING_REGION_MARGIN_M
    if kind == "ARC":
        return ARC_TRACKING_REGION_MARGIN_M
    raise ValueError(
        f"unknown terminal kind {terminal_kind!r}: no Alignment tracking "
        "margin is defined"
    )


@dataclass(frozen=True)
class TerminalResidual:
    """One measured terminal residual expressed in the staging frame."""

    lateral_m: float
    longitudinal_m: float
    heading_deg: float
    source: str

    def __post_init__(self) -> None:
        for name in ("lateral_m", "longitudinal_m", "heading_deg"):
            value = getattr(self, name)
            if type(value) is not int and type(value) is not float:
                raise ValueError(f"{name} must be a number")
            if not math.isfinite(float(value)):
                raise ValueError(f"{name} must be finite")
        if type(self.source) is not str or not self.source.strip():
            raise ValueError("source must be a non-blank str")

    def to_metadata(self) -> dict:
        return {
            "lateral_m": round(float(self.lateral_m), 6),
            "longitudinal_m": round(float(self.longitudinal_m), 6),
            "heading_deg": round(float(self.heading_deg), 6),
            "source": self.source,
        }


# The measured AB-02-02-04 staging pose errors minus the actual stop errors.
# Staging `staging_s1.220_l+0.150` errors: lateral +0.1500, longitudinal
# -0.0800, heading 0.0 deg. Actual stop errors (initial_measurement):
# lateral -0.4707, longitudinal +0.0615, heading +19.3646 deg.
TERMINAL_ARC_RESIDUAL = TerminalResidual(
    lateral_m=-0.6207,
    longitudinal_m=0.1415,
    heading_deg=19.3646,
    source=TERMINAL_ARC_RESIDUAL_SOURCE,
)

#: The real AB-02-02-05 straight-lead-in stop residual, measured in the
#: candidate staging frame. It is one real sample used for calibration and
#: coverage checking, not a universal controller constant.
LINE_OBSERVED_RESIDUAL = TerminalResidual(
    lateral_m=0.0771,
    longitudinal_m=0.0324,
    heading_deg=1.3377,
    source=(
        "docs/evidence/ab-02-02-05/full-joint-01/alignment/result.json"
        ":initial_measurement minus the evaluated staging pose"
    ),
)


def _staging_errors(target: AlignmentTarget, pose: Sequence[float]) -> dict:
    measurement = measure_alignment(
        target,
        x=float(pose[0]),
        y=float(pose[1]),
        yaw_rad=float(pose[2]),
        speed_mps=0.0,
        stopped=True,
    )
    return {
        "lateral_m": measurement.lateral_error_m,
        "longitudinal_m": measurement.longitudinal_error_m,
        "heading_deg": measurement.heading_error_deg,
    }


def _pose_from_errors(
    target: AlignmentTarget,
    lateral_m: float,
    longitudinal_m: float,
    heading_deg: float,
) -> tuple[float, float, float]:
    forward = target.forward
    left = target.left
    x = (
        target.reference_xy[0]
        + left[0] * lateral_m
        - forward[0] * longitudinal_m
    )
    y = (
        target.reference_xy[1]
        + left[1] * lateral_m
        - forward[1] * longitudinal_m
    )
    yaw = target.reference_heading_rad + math.radians(heading_deg)
    return (x, y, yaw)


def _within_tolerances(target: AlignmentTarget, measurement: Any) -> bool:
    tolerance = target.tolerances
    return (
        abs(measurement.lateral_error_m) <= tolerance.lateral_m + 1e-9
        and abs(measurement.longitudinal_error_m)
        <= tolerance.longitudinal_m + 1e-9
        and abs(measurement.heading_error_deg) <= tolerance.heading_deg + 1e-9
    )


@dataclass(frozen=True)
class AlignmentReachability:
    ok: bool
    staging_pose: tuple[float, float, float]
    terminal_kind: str
    region_margin_m: float
    tested: tuple[dict, ...] = ()
    reasons: tuple[str, ...] = ()
    calibration: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.ok and self.reasons:
            raise ValueError("a reachable alignment cannot carry reasons")
        if not self.ok and not self.reasons:
            raise ValueError("an unreachable alignment needs reasons")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.alignment_reachability.v1",
            "ok": self.ok,
            "staging_pose": {
                "x": round(self.staging_pose[0], 6),
                "y": round(self.staging_pose[1], 6),
                "yaw_rad": round(self.staging_pose[2], 9),
            },
            "terminal_kind": self.terminal_kind,
            "region_margin_m": round(float(self.region_margin_m), 6),
            "tested": [dict(item) for item in self.tested],
            "reasons": list(self.reasons),
            "calibration": dict(self.calibration),
        }


def terminal_residuals_for_connector(
    terminal_kind: str,
) -> tuple[tuple[TerminalResidual, ...], float, dict]:
    """Return the residual set and region margin for one terminal primitive."""

    kind = str(terminal_kind).upper()
    margin = alignment_region_margin_for_terminal(kind)
    if kind == "ARC":
        return (
            (TERMINAL_ARC_RESIDUAL,),
            margin,
            {
                "mode": "measured_terminal_arc",
                "note": (
                    "one real AB-02-02-04 stop sample for the same "
                    "terminal-arc connector family; not a universal constant"
                ),
            },
        )
    if kind == "LINE":
        residuals = tuple(
            TerminalResidual(
                lateral_m=lateral,
                longitudinal_m=longitudinal,
                heading_deg=heading,
                source=(
                    "production Approach terminal contract: "
                    f"position {LINE_STOP_POSITION_TOLERANCE_M} m, "
                    f"heading {LINE_STOP_HEADING_TOLERANCE_DEG} deg"
                ),
            )
            for lateral in (
                -LINE_STOP_POSITION_TOLERANCE_M,
                LINE_STOP_POSITION_TOLERANCE_M,
            )
            for longitudinal in (
                -LINE_STOP_POSITION_TOLERANCE_M,
                LINE_STOP_POSITION_TOLERANCE_M,
            )
            for heading in (
                -LINE_STOP_HEADING_TOLERANCE_DEG,
                LINE_STOP_HEADING_TOLERANCE_DEG,
            )
        )
        return (
            residuals,
            margin,
            {
                "mode": "straight_lead_in_contract_box",
                "lateral_m": LINE_STOP_POSITION_TOLERANCE_M,
                "longitudinal_m": LINE_STOP_POSITION_TOLERANCE_M,
                "heading_deg": LINE_STOP_HEADING_TOLERANCE_DEG,
                "observed_ab02_02_05": (
                    LINE_OBSERVED_RESIDUAL.to_metadata()
                ),
                "note": (
                    "the measured straight-lead-in stop is inside this "
                    "envelope; it is one real sample, not a universal "
                    "controller constant"
                ),
            },
        )
    raise ValueError(
        f"no Alignment residual contract for terminal kind {terminal_kind!r}"
    )


def evaluate_alignment_reachability(
    target: AlignmentTarget,
    staging_pose: Sequence[float],
    *,
    terminal_kind: str,
    max_rounds: int = 4,
) -> AlignmentReachability:
    """Evaluate whether the production Alignment can reach the staging pose.

    ``terminal_kind`` is required: the LINE/ARC contract and the region margin
    are both undefined for a missing or unknown terminal.
    """

    if not isinstance(target, AlignmentTarget):
        raise TypeError("target must be an AlignmentTarget")
    if len(staging_pose) != 3:
        raise ValueError("staging_pose must be (x, y, yaw_rad)")
    if type(max_rounds) is not int or max_rounds < 1:
        raise ValueError("max_rounds must be a positive int")
    staging_errors = _staging_errors(target, staging_pose)
    residuals, margin, calibration = terminal_residuals_for_connector(
        terminal_kind
    )
    tested: list[dict] = []
    reasons: list[str] = []
    for residual in residuals:
        lateral = staging_errors["lateral_m"] + residual.lateral_m
        longitudinal = (
            staging_errors["longitudinal_m"] + residual.longitudinal_m
        )
        heading = staging_errors["heading_deg"] + residual.heading_deg
        pose = _pose_from_errors(target, lateral, longitudinal, heading)
        measurement = measure_alignment(
            target,
            x=pose[0],
            y=pose[1],
            yaw_rad=pose[2],
            speed_mps=0.0,
            stopped=True,
        )
        record: dict[str, Any] = {
            "residual": residual.to_metadata(),
            "pose": {
                "x": round(pose[0], 6),
                "y": round(pose[1], 6),
                "yaw_rad": round(pose[2], 9),
            },
            "measurement": {
                "lateral_m": round(measurement.lateral_error_m, 6),
                "longitudinal_m": round(
                    measurement.longitudinal_error_m, 6
                ),
                "heading_deg": round(measurement.heading_error_deg, 6),
                "inside_allowed_region": measurement.inside_allowed_region,
            },
        }
        if not measurement.inside_allowed_region:
            record["status"] = "outside_region"
            reasons.append(
                "alignment_stop_outside_region:"
                f"lat={measurement.lateral_error_m:.3f},"
                f"lon={measurement.longitudinal_error_m:.3f}"
            )
            tested.append(record)
            continue
        budget = AlignmentBudget(max_rounds=max_rounds)
        predictions: list[dict] = []
        status = "unreachable"
        reason = "alignment_budget_exhausted_after_prediction"
        for round_index in range(1, max_rounds + 1):
            if _within_tolerances(target, measurement):
                status = (
                    "already_aligned" if round_index == 1 else "phase_reachable"
                )
                reason = ""
                break
            plan = plan_alignment_round(
                target,
                measurement,
                budget=budget,
                round_index=round_index,
                region_margin_m=margin,
                max_lateral_worsening_m=MAX_LATERAL_WORSENING_M,
            )
            prediction: dict[str, Any] = {
                "round": round_index,
                "plan_status": plan.status,
                "plan_reason": plan.reason,
                "plan_phase": None if plan.plan is None else plan.plan.phase,
            }
            predictions.append(prediction)
            if plan.status == "already_aligned":
                status = "already_aligned"
                reason = ""
                break
            if plan.status != "selected" or plan.plan is None:
                status = "unreachable"
                reason = (
                    f"alignment_phase_unreachable:{plan.status}:{plan.reason}"
                )
                break
            end = plan.plan.end_pose
            prediction["predicted_end"] = {
                "x": round(end[0], 6),
                "y": round(end[1], 6),
                "yaw_rad": round(end[2], 9),
            }
            prediction["planned_length_m"] = round(plan.plan.length_m, 6)
            budget = budget.record_round(plan.plan.length_m)
            measurement = measure_alignment(
                target,
                x=end[0],
                y=end[1],
                yaw_rad=end[2],
                speed_mps=0.0,
                stopped=True,
            )
            if not measurement.inside_allowed_region:
                status = "unreachable"
                reason = (
                    "alignment_predicted_outside_region:"
                    f"lat={measurement.lateral_error_m:.3f},"
                    f"lon={measurement.longitudinal_error_m:.3f}"
                )
                break
        record["predictions"] = predictions
        record["status"] = status
        if status == "unreachable":
            record["reason"] = reason
            reasons.append(reason)
        tested.append(record)
    return AlignmentReachability(
        ok=not reasons,
        staging_pose=(float(staging_pose[0]), float(staging_pose[1]), float(staging_pose[2])),
        terminal_kind=str(terminal_kind),
        region_margin_m=margin,
        tested=tuple(tested),
        reasons=tuple(dict.fromkeys(reasons)),
        calibration={
            **calibration,
            "max_lateral_worsening_m": MAX_LATERAL_WORSENING_M,
            "staging_errors": staging_errors,
        },
    )


#: A terminal is treated as a straight lead-in only when the evaluated
#: trajectory's last ``TERMINAL_STRAIGHT_WINDOW_M`` changes heading by at most
#: this much. The window is the production Approach terminal lead-in length.
TERMINAL_STRAIGHT_WINDOW_M = 1.5
TERMINAL_STRAIGHT_MAX_HEADING_DEG = 5.0


def terminal_kind_from_path(execution_poses: Sequence[Sequence[float]]) -> dict:
    """Classify the evaluated trajectory's terminal as LINE or ARC.

    The last primitive's kind alone is not enough: a 0.3 m final line after a
    tight arc is not a usable lead-in. The window is a real distance along the
    sampled trajectory and the heading change is measured on the same poses.
    """

    poses = [
        (float(pose[0]), float(pose[1]), float(pose[2]))
        for pose in execution_poses
        if isinstance(pose, (tuple, list)) and len(pose) >= 3
    ]
    if len(poses) < 2:
        return {
            "kind": "NONE",
            "window_m": TERMINAL_STRAIGHT_WINDOW_M,
            "heading_change_deg": None,
            "max_heading_deg": TERMINAL_STRAIGHT_MAX_HEADING_DEG,
            "window_pose_count": len(poses),
        }
    total = 0.0
    index = len(poses) - 1
    while index > 0 and total < TERMINAL_STRAIGHT_WINDOW_M:
        step = math.hypot(
            poses[index][0] - poses[index - 1][0],
            poses[index][1] - poses[index - 1][1],
        )
        total += step
        index -= 1
    start = poses[index]
    end = poses[-1]
    heading_change = abs(
        math.degrees(math.remainder(end[2] - start[2], 2.0 * math.pi))
    )
    kind = (
        "LINE"
        if heading_change <= TERMINAL_STRAIGHT_MAX_HEADING_DEG + 1e-9
        else "ARC"
    )
    return {
        "kind": kind,
        "window_m": round(total, 6),
        "heading_change_deg": round(heading_change, 6),
        "max_heading_deg": TERMINAL_STRAIGHT_MAX_HEADING_DEG,
        "window_pose_count": len(poses) - index,
    }
