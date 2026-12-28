"""Feasibility simulation for the bounded in-bay refinement path.

The planner uses the same validated terminal controller law as the Entry
terminal phases. It searches a bounded sequence of candidates: the original
reverse/forward pair first, then forward clearance-bias -> reverse -> forward
for increasing bias distances. Every simulated pose is checked with the rotated
footprint, the bay polygon, the measured obstacle points and, in recovery mode,
the real CARLA bounding-box model. A candidate is selected only when the whole
trajectory and the predicted final pose pass. If no candidate passes, the plan
is refused; the runner preserves the vehicle and reports the refusal.

Trajectory-level execution residual: once a candidate leaves the initial
clearance-bias escape and returns toward the slot (reverse align / forward
return), every simulated pose's real bounding-box clearance must also stay at
or above ``real_floor + boundary_policy.execution_residual_m``. The
``execution_residual_m`` evidence (CAP-07B-04 actual-vs-predicted lateral
residual) is the same term the final-pose margin target already uses; here it
protects the whole return trajectory, so a residual-scale tracking error
(AB-02-02-10-02 measured ~17 mm on the reverse arc) cannot carry the real
vehicle below the unchanged runtime guard. With ``execution_residual_m == 0``
the trajectory floor equals the existing hard floor and the behavior is
unchanged.

This is a pre-execution feasibility check, not a claim that the real controller
will follow the simulated path. The real run still checks every CARLA tick and
stops on the first safety violation.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, replace

from vln.carla.entry_terminal import (
    TerminalCorrectionConfig,
    TerminalPhase,
    TerminalPhasePlan,
    boundary_floor_guard,
    terminal_correction_config_for_bay,
    terminal_phase_command,
    terminal_reference_in_box,
)
from vln.carla.parking_geometry import (
    Footprint,
    footprint_clearance,
    footprint_polygon_clearance,
)
from vln.parking.refinement import (
    BoundaryMarginPolicy,
    CandidatePose,
    RefinementBudget,
    RefinementMeasurement,
    RefinementStability,
    RefinementTolerances,
    measure_refinement,
)

__all__ = [
    "RefinementPathPlan",
    "plan_refinement_path",
    "build_refinement_phase_plan",
    "build_clearance_bias_phase_plan",
    "refinement_phase_specs",
    "refinement_budget_for_plan",
    "measure_real_bbox_clearance",
    "STEP_S",
    "BIAS_SEARCH_STEP_M",
    "BIAS_PHASE_LABEL",
]


STEP_S = 0.05

#: Bounded search resolution for the forward clearance-bias distance. The
#: selected distance is whatever the per-candidate simulation accepts first;
#: this is a search grid, not a fixed bias value.
BIAS_SEARCH_STEP_M = 0.20
BIAS_PHASE_LABEL = "forward_clearance_bias"


@dataclass(frozen=True)
class RefinementPathPlan:
    ok: bool
    reasons: tuple[str, ...]
    target: CandidatePose
    phases: tuple[TerminalPhasePlan, ...]
    config: TerminalCorrectionConfig
    simulated_poses: tuple[tuple[float, float, float], ...]
    min_boundary_clearance_m: float | None
    min_obstacle_clearance_m: float | None
    final_pose: tuple[float, float, float]
    predicted_final: RefinementMeasurement | None
    plan_hash: str
    yaw_response_factor: float
    real_bbox_clearance_m: float | None = None
    predicted_real_bbox_clearance_m: float | None = None
    real_bbox_min_clearance_m: float | None = None
    trajectory_residual_floor_m: float | None = None
    min_margin_real_clearance_m: float | None = None
    boundary_margin_policy: dict | None = None
    recovery_mode: bool = False
    bias_distance_m: float | None = None
    phase_labels: tuple[str, ...] = ()
    candidates_evaluated: tuple[dict, ...] = ()
    predicted_travel_m: float | None = None
    predicted_sim_seconds: float | None = None

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.parking.refinement_path.v1",
            "ok": self.ok,
            "reasons": list(self.reasons),
            "target": self.target.to_metadata(),
            "phases": [phase.to_metadata() for phase in self.phases],
            "terminal_config": self.config.to_metadata(),
            "plan_hash": self.plan_hash,
            "yaw_response_factor": self.yaw_response_factor,
            "simulated_pose_count": len(self.simulated_poses),
            "simulated_poses": [
                [round(x, 4), round(y, 4), round(math.degrees(yaw), 4)]
                for x, y, yaw in self.simulated_poses
            ],
            "min_boundary_clearance_m": None
            if self.min_boundary_clearance_m is None
            else round(self.min_boundary_clearance_m, 4),
            "min_obstacle_clearance_m": None
            if self.min_obstacle_clearance_m is None
            else round(self.min_obstacle_clearance_m, 4),
            "real_bbox_clearance_m": self.real_bbox_clearance_m,
            "predicted_real_bbox_clearance_m": (
                self.predicted_real_bbox_clearance_m
            ),
            "real_bbox_min_clearance_m": self.real_bbox_min_clearance_m,
            "trajectory_residual_floor_m": self.trajectory_residual_floor_m,
            "min_margin_real_clearance_m": (
                None
                if self.min_margin_real_clearance_m is None
                else round(self.min_margin_real_clearance_m, 4)
            ),
            "boundary_margin_policy": self.boundary_margin_policy,
            "recovery_mode": self.recovery_mode,
            "bias_distance_m": self.bias_distance_m,
            "phase_labels": list(self.phase_labels),
            "candidates_evaluated": list(self.candidates_evaluated),
            "predicted_travel_m": self.predicted_travel_m,
            "predicted_sim_seconds": self.predicted_sim_seconds,
            "final_pose": {
                "x": round(self.final_pose[0], 4),
                "y": round(self.final_pose[1], 4),
                "yaw_deg": round(math.degrees(self.final_pose[2]), 4),
            },
            "predicted_final": (
                None
                if self.predicted_final is None
                else self.predicted_final.to_metadata()
            ),
        }


def _sha256(payload: object) -> str:
    return hashlib.sha256(
        json.dumps(
            payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")
        ).encode("utf-8")
    ).hexdigest()


def measure_real_bbox_clearance(
    *,
    x: float,
    y: float,
    yaw_rad: float,
    half_length: float,
    half_width: float,
    bbox_offset_x: float = 0.0,
    bbox_offset_y: float = 0.0,
    bay_polygon,
    frame: int = 0,
) -> dict:
    """Measure the real CARLA bounding-box clearance with no floor applied."""

    guard = boundary_floor_guard(
        floor_m=0.0,
        x=x,
        y=y,
        yaw_rad=yaw_rad,
        frame=frame,
        half_length=half_length,
        half_width=half_width,
        bbox_offset_x=bbox_offset_x,
        bbox_offset_y=bbox_offset_y,
        bay_polygon=bay_polygon,
    )
    metadata = guard.to_metadata()
    return {
        "schema": "vln.parking.real_bbox_clearance.v1",
        "clearance_m": metadata.get("clearance_m"),
        "footprint_inside_bay": metadata.get("footprint_inside_bay"),
        "footprint_corners": metadata.get("footprint_corners"),
        "triggered": metadata.get("triggered"),
        "reason": metadata.get("reason"),
        "half_length": float(half_length),
        "half_width": float(half_width),
        "bbox_offset_x": float(bbox_offset_x),
        "bbox_offset_y": float(bbox_offset_y),
        "frame": frame,
    }


def _config(
    tolerances: RefinementTolerances,
    bay_polygon,
    terminal_pose: tuple[float, float, float] | None = None,
) -> TerminalCorrectionConfig:
    return replace(
        terminal_correction_config_for_bay(bay_polygon, terminal_pose=terminal_pose),
        reverse_max_distance_m=tolerances.reverse_max_distance_m,
        reverse_speed_cap_mps=tolerances.reverse_speed_cap_mps,
        reverse_max_sim_seconds=tolerances.reverse_max_sim_seconds,
        reverse_stop_heading_deg=0.5,
        forward_max_distance_m=tolerances.forward_max_distance_m,
        forward_speed_cap_mps=tolerances.forward_speed_cap_mps,
        forward_max_sim_seconds=tolerances.forward_max_sim_seconds,
        forward_stop_heading_deg=1.0,
        forward_stop_distance_m=0.05,
        terminal_buffer_margin_m=1.0,
        obstacle_clearance_m=tolerances.target_obstacle_clearance_m,
    )


def _phase_plans(
    current: RefinementMeasurement,
    target: CandidatePose,
    tolerances: RefinementTolerances,
) -> tuple[TerminalPhasePlan, ...]:
    x, y, yaw = current.x, current.y, current.yaw_rad
    reverse = TerminalPhasePlan(
        phase=TerminalPhase.REVERSE_ALIGN,
        target_x=x - 0.6 * math.cos(yaw),
        target_y=y - 0.6 * math.sin(yaw),
        target_heading_rad=target.heading_rad,
        max_distance_m=tolerances.reverse_max_distance_m,
        speed_cap_mps=tolerances.reverse_speed_cap_mps,
        max_sim_seconds=tolerances.reverse_max_sim_seconds,
        reverse=True,
        start_pose=(x, y, yaw),
        points=(
            (x, y),
            (
                x - tolerances.reverse_max_distance_m * math.cos(yaw),
                y - tolerances.reverse_max_distance_m * math.sin(yaw),
            ),
        ),
    )
    forward_distance = max(
        math.hypot(target.x - x, target.y - y), 0.5
    )
    forward = TerminalPhasePlan(
        phase=TerminalPhase.FORWARD_RETURN,
        target_x=target.x,
        target_y=target.y,
        target_heading_rad=target.heading_rad,
        max_distance_m=tolerances.forward_max_distance_m,
        speed_cap_mps=tolerances.forward_speed_cap_mps,
        max_sim_seconds=tolerances.forward_max_sim_seconds,
        reverse=False,
        start_pose=(x, y, yaw),
        points=(
            (x, y),
            (
                x + forward_distance * math.cos(yaw),
                y + forward_distance * math.sin(yaw),
            ),
        ),
    )
    return (reverse, forward)


def _point_in_polygon(x: float, y: float, polygon) -> bool:
    inside = False
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        if (y0 > y) != (y1 > y):
            x_cross = x0 + (y - y0) * (x1 - x0) / (y1 - y0)
            if x < x_cross:
                inside = not inside
    return inside


def build_refinement_phase_plan(
    current: RefinementMeasurement,
    target: CandidatePose,
    phase: str,
    *,
    tolerances: RefinementTolerances | None = None,
) -> TerminalPhasePlan:
    """Build the concrete reverse or forward phase from the actual state."""

    if phase not in TerminalPhase.ALL:
        raise ValueError(f"unknown terminal phase {phase!r}")
    tolerances = tolerances or RefinementTolerances()
    x, y, yaw = current.x, current.y, current.yaw_rad
    if phase == TerminalPhase.REVERSE_ALIGN:
        return TerminalPhasePlan(
            phase=phase,
            target_x=x - 0.6 * math.cos(yaw),
            target_y=y - 0.6 * math.sin(yaw),
            target_heading_rad=target.heading_rad,
            max_distance_m=tolerances.reverse_max_distance_m,
            speed_cap_mps=tolerances.reverse_speed_cap_mps,
            max_sim_seconds=tolerances.reverse_max_sim_seconds,
            reverse=True,
            start_pose=(x, y, yaw),
            points=(
                (x, y),
                (
                    x - tolerances.reverse_max_distance_m * math.cos(yaw),
                    y - tolerances.reverse_max_distance_m * math.sin(yaw),
                ),
            ),
        )
    distance = max(math.hypot(target.x - x, target.y - y), 0.30)
    return TerminalPhasePlan(
        phase=phase,
        target_x=target.x,
        target_y=target.y,
        target_heading_rad=target.heading_rad,
        max_distance_m=tolerances.forward_max_distance_m,
        speed_cap_mps=tolerances.forward_speed_cap_mps,
        max_sim_seconds=tolerances.forward_max_sim_seconds,
        reverse=False,
        start_pose=(x, y, yaw),
        points=(
            (x, y),
            (x + distance * math.cos(yaw), y + distance * math.sin(yaw)),
        ),
    )


def build_clearance_bias_phase_plan(
    current: RefinementMeasurement,
    bias_distance_m: float,
    *,
    tolerances: RefinementTolerances | None = None,
) -> TerminalPhasePlan:
    """Build the forward clearance-bias phase from the actual state.

    The phase keeps the current heading and moves forward along it. That
    translates the body along the direction whose residual heading made the
    reverse rotation approach the near lateral boundary; it is not a fixed
    backward/forward shortcut. Every candidate distance is still simulated and
    checked before selection.
    """

    if not isinstance(current, RefinementMeasurement):
        raise TypeError("current must be a RefinementMeasurement")
    if not isinstance(bias_distance_m, (int, float)) or not math.isfinite(
        float(bias_distance_m)
    ):
        raise ValueError("bias_distance_m must be finite")
    bias = float(bias_distance_m)
    tolerances = tolerances or RefinementTolerances()
    if bias <= 0.0:
        raise ValueError("bias_distance_m must be positive")
    if bias > tolerances.forward_max_distance_m + 1e-9:
        raise ValueError("bias_distance_m exceeds the forward phase budget")
    x, y, yaw = current.x, current.y, current.yaw_rad
    target_x = x + bias * math.cos(yaw)
    target_y = y + bias * math.sin(yaw)
    return TerminalPhasePlan(
        phase=TerminalPhase.FORWARD_RETURN,
        target_x=target_x,
        target_y=target_y,
        target_heading_rad=yaw,
        max_distance_m=min(
            tolerances.forward_max_distance_m, bias + 0.10
        ),
        speed_cap_mps=tolerances.forward_speed_cap_mps,
        max_sim_seconds=tolerances.forward_max_sim_seconds,
        reverse=False,
        start_pose=(x, y, yaw),
        points=((x, y), (target_x, target_y)),
    )


def refinement_phase_specs(
    plan: RefinementPathPlan,
) -> tuple[tuple[str, float | None], ...]:
    """The execution sequence derived from the selected plan.

    A positive bias plan carries one extra forward clearance-bias phase. The
    executor rebuilds each phase from the real measurement, so these are the
    phase kinds and bias distance, not frozen geometry.
    """

    if not isinstance(plan, RefinementPathPlan):
        raise TypeError("plan must be a RefinementPathPlan")
    specs: list[tuple[str, float | None]] = []
    if plan.bias_distance_m is not None and plan.bias_distance_m > 0.0:
        specs.append((BIAS_PHASE_LABEL, float(plan.bias_distance_m)))
    specs.append(("reverse_align", None))
    specs.append(("forward_return", None))
    return tuple(specs)


def refinement_budget_for_plan(plan: RefinementPathPlan) -> RefinementBudget:
    """Derive the bounded execution budget from the selected plan.

    A clearance-bias plan can have three phases. The resource bound follows
    the planner's own simulated travel/time with a 10% margin; hard caps keep
    it bounded and never turn into an open-ended motion allowance.
    """

    if not isinstance(plan, RefinementPathPlan):
        raise TypeError("plan must be a RefinementPathPlan")
    if plan.bias_distance_m is None or plan.bias_distance_m <= 0.0:
        # Legacy two-phase plans keep their original resource bound.
        return RefinementBudget()
    predicted_travel = float(plan.predicted_travel_m or 0.0)
    predicted_sim = float(plan.predicted_sim_seconds or 0.0)
    return RefinementBudget(
        max_segments=max(2, min(3, len(plan.phases))),
        max_total_distance_m=max(4.0, min(6.0, predicted_travel * 1.10)),
        max_total_sim_seconds=max(
            60.0, min(120.0, predicted_sim * 1.10 + 10.0)
        ),
    )


def plan_refinement_path(
    current: RefinementMeasurement,
    target: CandidatePose,
    *,
    bay_polygon,
    bay_center: tuple[float, float],
    footprint: Footprint,
    obstacle_points,
    tolerances: RefinementTolerances | None = None,
    real_bbox: dict | None = None,
    boundary_policy: BoundaryMarginPolicy | None = None,
) -> RefinementPathPlan:
    """Search bounded refinement phase sequences and return the first feasible.

    Candidate 0.0 is the original reverse-then-forward behavior and is tried
    first. Positive candidates prepend a forward clearance-bias phase whose
    distance is searched on a fixed grid; the selected distance is whichever
    candidate passes every per-pose and final check first. A candidate that
    cannot keep the vehicle footprint inside the bay, above the clearance
    floor or free of obstacles is rejected, never repaired by relaxing a gate.
    """

    if not isinstance(current, RefinementMeasurement):
        raise TypeError("current must be a RefinementMeasurement")
    if not isinstance(target, CandidatePose):
        raise TypeError("target must be a CandidatePose")
    tolerances = tolerances or RefinementTolerances()
    if real_bbox is not None:
        if not isinstance(boundary_policy, BoundaryMarginPolicy):
            raise TypeError(
                "boundary_policy is required when real_bbox is provided"
            )
        if real_bbox.get("clearance_m") is None:
            raise ValueError("real_bbox clearance_m is required")
        for key in ("half_length", "half_width"):
            if real_bbox.get(key) is None:
                raise ValueError(f"real_bbox {key} is required")
        real_bbox_clearance = float(real_bbox["clearance_m"])
        real_floor = max(
            0.0,
            min(boundary_policy.minimum_clearance_m, real_bbox_clearance)
            - boundary_policy.measurement_resolution_m,
        )
        # Trajectory-level execution residual: the same evidence term the
        # final-pose margin target uses, applied to every simulated pose of
        # the phases that return toward the slot. It never lowers the hard
        # real floor above and is exactly the hard floor when the policy
        # residual is zero (legacy behavior).
        trajectory_residual_floor = real_floor + (
            boundary_policy.execution_residual_m
        )
    else:
        real_bbox_clearance = None
        real_floor = None
        trajectory_residual_floor = None
    config = _config(
        tolerances,
        bay_polygon,
        terminal_pose=(
            float(target.x),
            float(target.y),
            float(target.heading_rad),
        ),
    )
    # The current boundary clearance is the no-regression floor.
    boundary_floor = (
        current.boundary_clearance_m
        if current.boundary_clearance_m is not None
        else 0.05
    )

    def _evaluate_candidate(bias_distance_m: float) -> RefinementPathPlan:
        phases: list[TerminalPhasePlan] = []
        labels: list[str] = []
        if bias_distance_m > 0.0:
            phases.append(
                build_clearance_bias_phase_plan(
                    current, bias_distance_m, tolerances=tolerances
                )
            )
            labels.append(BIAS_PHASE_LABEL)
        reverse, forward = _phase_plans(current, target, tolerances)
        phases.extend((reverse, forward))
        labels.extend(("reverse_align", "forward_return"))

        x, y, yaw = current.x, current.y, current.yaw_rad
        speed = 0.0
        simulated: list[tuple[float, float, float]] = [(x, y, yaw)]
        min_boundary = current.boundary_clearance_m
        min_obstacle = current.obstacle_clearance_m
        min_real_boundary = real_bbox_clearance
        min_margin_real: float | None = None
        reasons: list[str] = []
        predicted_travel = 0.0
        predicted_sim = 0.0

        def _check_pose(
            px, py, pyaw, phase_label, residual_floor: float | None = None
        ) -> bool:
            nonlocal min_boundary, min_obstacle, min_real_boundary
            nonlocal min_margin_real
            if not terminal_reference_in_box(px, py, config):
                reasons.append(f"{phase_label}_reference_outside_terminal_box")
                return False
            corners = footprint.corners(px, py, pyaw)
            inside = all(
                _point_in_polygon(cx, cy, bay_polygon) for cx, cy in corners
            )
            if not inside:
                reasons.append(f"{phase_label}_footprint_outside_bay")
                return False
            boundary = footprint_polygon_clearance(
                px, py, pyaw, footprint, bay_polygon
            )["min_clearance_m"]
            if boundary is not None and (
                min_boundary is None or boundary < min_boundary
            ):
                min_boundary = boundary
            if boundary is None or boundary < max(boundary_floor, 0.05) - 1e-9:
                reasons.append(f"{phase_label}_boundary_clearance={boundary}")
                return False
            if obstacle_points:
                obstacle = footprint_clearance(
                    px, py, pyaw, footprint, obstacle_points
                )["min_clearance_m"]
                if obstacle is not None and (
                    min_obstacle is None or obstacle < min_obstacle
                ):
                    min_obstacle = obstacle
                if (
                    obstacle is not None
                    and obstacle < tolerances.target_obstacle_clearance_m
                ):
                    reasons.append(f"{phase_label}_obstacle_clearance={obstacle}")
                    return False
            if real_bbox is not None:
                real = measure_real_bbox_clearance(
                    x=px,
                    y=py,
                    yaw_rad=pyaw,
                    half_length=float(real_bbox["half_length"]),
                    half_width=float(real_bbox["half_width"]),
                    bbox_offset_x=float(real_bbox.get("bbox_offset_x") or 0.0),
                    bbox_offset_y=float(real_bbox.get("bbox_offset_y") or 0.0),
                    bay_polygon=bay_polygon,
                )
                measured = real.get("clearance_m")
                if measured is not None and (
                    min_real_boundary is None or measured < min_real_boundary
                ):
                    min_real_boundary = measured
                if real.get("footprint_inside_bay") is not True:
                    reasons.append(f"{phase_label}_real_footprint_outside_bay")
                    return False
                if measured is None or measured < real_floor - 1e-9:
                    reasons.append(
                        f"{phase_label}_real_boundary_clearance={measured}"
                    )
                    return False
                if residual_floor is not None:
                    if measured is not None and (
                        min_margin_real is None
                        or measured < min_margin_real
                    ):
                        min_margin_real = measured
                    if measured < residual_floor - 1e-9:
                        reasons.append(
                            f"{phase_label}_real_boundary_residual_floor"
                            f"={measured}"
                        )
                        return False
            return True

        for phase_index, phase_plan in enumerate(phases):
            speed = 0.0
            travelled = 0.0
            sim_time = 0.0
            max_steps = int(round(phase_plan.max_sim_seconds / STEP_S)) + 10
            phase_label = labels[phase_index]
            # The initial forward clearance-bias escape climbs out of the
            # sub-margin zone under the hard floor; every later phase that
            # returns toward the slot carries the full execution-residual
            # margin. A legacy 0.0 candidate has no escape, so its reverse
            # phase is guarded from its first pose.
            phase_residual_floor = (
                None
                if (
                    phase_index == 0
                    and bias_distance_m > 0.0
                )
                else trajectory_residual_floor
            )
            for _ in range(max_steps):
                command = terminal_phase_command(
                    phase_plan,
                    x=x,
                    y=y,
                    yaw_rad=yaw,
                    speed_mps=speed,
                    travelled_m=travelled,
                    sim_seconds=sim_time,
                    config=config,
                )
                if command.done:
                    break
                if command.command.throttle > 0.0:
                    speed = min(
                        phase_plan.speed_cap_mps, speed + 0.12 * STEP_S
                    )
                else:
                    speed = max(0.0, speed - 0.5 * STEP_S)
                if speed < 0.01:
                    speed = phase_plan.speed_cap_mps
                sign = -1.0 if phase_plan.reverse else 1.0
                yaw += (
                    tolerances.yaw_response_factor
                    * (math.tan(command.command.steer) / 3.0)
                    * sign
                    * speed
                    * STEP_S
                )
                x += math.cos(yaw) * sign * speed * STEP_S
                y += math.sin(yaw) * sign * speed * STEP_S
                travelled += speed * STEP_S
                sim_time += STEP_S
                predicted_travel += speed * STEP_S
                predicted_sim += STEP_S
                simulated.append((x, y, yaw))
                if not _check_pose(
                    x, y, yaw, phase_label, phase_residual_floor
                ):
                    break
            if reasons:
                break
            # brake between phases
            speed = 0.0

        final_pose = (x, y, yaw)
        predicted_real_clearance = None
        if real_bbox is not None:
            predicted_real_clearance = measure_real_bbox_clearance(
                x=x,
                y=y,
                yaw_rad=yaw,
                half_length=float(real_bbox["half_length"]),
                half_width=float(real_bbox["half_width"]),
                bbox_offset_x=float(real_bbox.get("bbox_offset_x") or 0.0),
                bbox_offset_y=float(real_bbox.get("bbox_offset_y") or 0.0),
                bay_polygon=bay_polygon,
            ).get("clearance_m")
        predicted = measure_refinement(
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=0.0,
            stopped=True,
            center=(float(bay_center[0]), float(bay_center[1])),
            bay_heading_rad=target.heading_rad,
            bay_polygon=bay_polygon,
            footprint=footprint,
            obstacle_points=obstacle_points,
            stability=RefinementStability(3, 0.0, 0.0, True),
            collision_count=0,
        )
        if not reasons:
            checks = [
                predicted.footprint_inside_bay,
                predicted.boundary_clearance_m is not None
                and predicted.boundary_clearance_m
                >= tolerances.target_boundary_clearance_m,
                abs(predicted.heading_error_deg) <= tolerances.target_heading_deg,
                predicted.distance_to_center_m <= tolerances.target_position_m,
                predicted.obstacle_clearance_m is None
                or predicted.obstacle_clearance_m
                >= tolerances.target_obstacle_clearance_m,
                real_bbox is None
                or (
                    predicted_real_clearance is not None
                    and predicted_real_clearance
                    >= boundary_policy.target_clearance_m
                ),
            ]
            if not all(checks):
                if not checks[0]:
                    reasons.append("predicted_final_footprint")
                if not checks[1]:
                    reasons.append("predicted_final_boundary")
                if not checks[2]:
                    reasons.append("predicted_final_heading")
                if not checks[3]:
                    reasons.append("predicted_final_position")
                if not checks[4]:
                    reasons.append("predicted_final_obstacle")
                if not checks[5]:
                    reasons.append("predicted_final_real_boundary")
        plan_hash = _sha256(
            {
                "current": [
                    round(current.x, 6),
                    round(current.y, 6),
                    round(current.yaw_rad, 9),
                ],
                "target": target.to_metadata(),
                "policy": {
                    "reverse_max_distance_m": tolerances.reverse_max_distance_m,
                    "reverse_speed_cap_mps": tolerances.reverse_speed_cap_mps,
                    "reverse_max_sim_seconds": tolerances.reverse_max_sim_seconds,
                    "forward_max_distance_m": tolerances.forward_max_distance_m,
                    "forward_speed_cap_mps": tolerances.forward_speed_cap_mps,
                    "forward_max_sim_seconds": tolerances.forward_max_sim_seconds,
                    "yaw_response_factor": tolerances.yaw_response_factor,
                    "bias_distance_m": bias_distance_m,
                    "phase_labels": list(labels),
                },
                "tolerances": tolerances.to_metadata(),
                **(
                    {}
                    if real_bbox is None
                    else {
                        "real_bbox": {
                            "clearance_m": round(real_bbox_clearance, 6),
                            "half_length": float(real_bbox["half_length"]),
                            "half_width": float(real_bbox["half_width"]),
                            "bbox_offset_x": float(
                                real_bbox.get("bbox_offset_x") or 0.0
                            ),
                            "bbox_offset_y": float(
                                real_bbox.get("bbox_offset_y") or 0.0
                            ),
                        },
                        "boundary_policy": boundary_policy.to_metadata(),
                    }
                ),
            }
        )
        return RefinementPathPlan(
            ok=not reasons,
            reasons=tuple(dict.fromkeys(reason for reason in reasons if reason)),
            target=target,
            phases=tuple(phases),
            config=config,
            simulated_poses=tuple(simulated),
            min_boundary_clearance_m=min_boundary,
            min_obstacle_clearance_m=min_obstacle,
            final_pose=final_pose,
            predicted_final=predicted,
            real_bbox_clearance_m=real_bbox_clearance,
            predicted_real_bbox_clearance_m=predicted_real_clearance,
            real_bbox_min_clearance_m=min_real_boundary,
            trajectory_residual_floor_m=trajectory_residual_floor,
            min_margin_real_clearance_m=min_margin_real,
            boundary_margin_policy=(
                None if boundary_policy is None else boundary_policy.to_metadata()
            ),
            recovery_mode=real_bbox is not None,
            bias_distance_m=None
            if bias_distance_m <= 0.0
            else float(bias_distance_m),
            phase_labels=tuple(labels),
            candidates_evaluated=(),
            predicted_travel_m=round(predicted_travel, 4),
            predicted_sim_seconds=round(predicted_sim, 4),
            plan_hash=plan_hash,
            yaw_response_factor=tolerances.yaw_response_factor,
        )

    bias_candidates = [0.0]
    value = BIAS_SEARCH_STEP_M
    while value <= tolerances.forward_max_distance_m + 1e-9:
        bias_candidates.append(round(value, 6))
        value += BIAS_SEARCH_STEP_M
    evaluations: list[RefinementPathPlan] = []
    selected: RefinementPathPlan | None = None
    for bias_distance_m in bias_candidates:
        evaluation = _evaluate_candidate(bias_distance_m)
        evaluations.append(evaluation)
        if evaluation.ok:
            selected = evaluation
            break

    records = tuple(
        {
            "bias_distance_m": 0.0
            if evaluation.bias_distance_m is None
            else evaluation.bias_distance_m,
            "ok": evaluation.ok,
            "reasons": list(evaluation.reasons)[:6],
            "min_boundary_clearance_m": evaluation.min_boundary_clearance_m,
            "min_real_boundary_clearance_m": evaluation.real_bbox_min_clearance_m,
            "trajectory_residual_floor_m": (
                evaluation.trajectory_residual_floor_m
            ),
            "min_margin_real_clearance_m": (
                None
                if evaluation.min_margin_real_clearance_m is None
                else round(evaluation.min_margin_real_clearance_m, 4)
            ),
            "predicted_final": (
                None
                if evaluation.predicted_final is None
                else {
                    "heading_error_deg": evaluation.predicted_final.heading_error_deg,
                    "distance_to_center_m": evaluation.predicted_final.distance_to_center_m,
                    "boundary_clearance_m": evaluation.predicted_final.boundary_clearance_m,
                    "real_clearance_m": evaluation.predicted_real_bbox_clearance_m,
                }
            ),
        }
        for evaluation in evaluations
    )
    if selected is not None:
        return replace(selected, candidates_evaluated=records)

    diagnostic = min(
        evaluations,
        key=lambda evaluation: (
            len(evaluation.reasons),
            -(evaluation.min_boundary_clearance_m or -1.0),
            -(evaluation.real_bbox_min_clearance_m or -1.0),
        ),
    )
    prefixed = tuple(
        f"bias_{0.0 if evaluation.bias_distance_m is None else evaluation.bias_distance_m:.2f}:"
        + reason
        for evaluation in evaluations
        for reason in evaluation.reasons[:2]
    )
    return replace(
        diagnostic,
        ok=False,
        reasons=("no_feasible_refinement_candidate",) + prefixed,
        candidates_evaluated=records,
    )
