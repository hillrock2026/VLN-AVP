"""Bounded low-speed path following for one reposition phase.

The reposition executor reuses the *existing* production Pure Pursuit law
(:func:`vln.carla.route_control.pure_pursuit_command`). This module only adds
the two things that law does not know about:

* the vehicle may be driving a phase **in reverse**, so the controller sees the
  motion-space yaw (``yaw + pi``); the geometry is followed in motion space and
  the same normalized steering is applied in reverse gear (run-08 measured
  this sign: the inverse flip drove the center away from the planned arc);
* the speed/throttle envelope is the already-validated Alignment envelope
  (0.12 m/s forward, 0.15 m/s reverse, the production reverse throttle).

No new steering law, gain, speed limit or threshold is introduced here.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from vln.carla.alignment_control import (
    ALIGNMENT_FORWARD_SPEED_CAP_MPS,
    ALIGNMENT_FORWARD_THROTTLE,
    ALIGNMENT_HEADING_GAIN,
    ALIGNMENT_REVERSE_SPEED_CAP_MPS,
    ALIGNMENT_REVERSE_THROTTLE,
    ALIGNMENT_SPEED_BRAKE,
    ALIGNMENT_STEER_CLAMP,
)
from vln.carla.reposition_maneuvers import DIRECTION_FORWARD, DIRECTION_REVERSE
from vln.carla.route_control import (
    ControlCommand,
    PurePursuitInfo,
    pure_pursuit_command,
    wrap_angle,
)

__all__ = [
    "REPOSITION_FORWARD_SPEED_CAP_MPS",
    "REPOSITION_REVERSE_SPEED_CAP_MPS",
    "TERMINAL_HEADING_SERVO_M",
    "RepositionCommand",
    "reposition_phase_command",
]

REPOSITION_FORWARD_SPEED_CAP_MPS = ALIGNMENT_FORWARD_SPEED_CAP_MPS
REPOSITION_REVERSE_SPEED_CAP_MPS = ALIGNMENT_REVERSE_SPEED_CAP_MPS

#: Length of the terminal heading-servo window on the final forward phase.
#: Pure Pursuit aims at a point, so once its lookahead clamps to the phase
#: end the steering command decays even while the planned arc still has
#: curvature; run-23 measured 4.87 deg of heading residual and 0.35 m of
#: lateral shortfall from exactly this. The last 0.75 m is therefore driven
#: with the validated Alignment forward heading law. It is bounded so the
#: position tracking of the phase is still pure pursuit for most of its run.
TERMINAL_HEADING_SERVO_M = 0.75


@dataclass(frozen=True)
class RepositionCommand:
    steer: float
    throttle: float
    brake: float
    reverse: bool
    done: bool
    done_reason: str | None
    speed_cap_mps: float
    station_m: float
    distance_to_phase_end_m: float
    info: PurePursuitInfo

    def to_metadata(self) -> dict:
        return {
            "steer": round(self.steer, 5),
            "throttle": round(self.throttle, 4),
            "brake": round(self.brake, 4),
            "reverse": self.reverse,
            "done": self.done,
            "done_reason": self.done_reason,
            "speed_cap_mps": round(self.speed_cap_mps, 4),
            "station_m": round(self.station_m, 4),
            "distance_to_phase_end_m": round(self.distance_to_phase_end_m, 4),
            "lookahead_m": round(self.info.lookahead_m, 4),
            "alpha_deg": round(self.info.alpha_deg, 4),
            "v_target": round(self.info.v_target, 4),
        }


def _is_straight_path(points, *, tolerance_m: float = 0.02) -> bool:
    if len(points) < 2:
        return False
    ax, ay = float(points[0][0]), float(points[0][1])
    bx, by = float(points[-1][0]), float(points[-1][1])
    length = math.hypot(bx - ax, by - ay)
    if length <= 1e-6:
        return False
    ux, uy = (bx - ax) / length, (by - ay) / length
    for point in points[1:-1]:
        dx = float(point[0]) - ax
        dy = float(point[1]) - ay
        lateral = abs(-dx * uy + dy * ux)
        if lateral > tolerance_m:
            return False
    return True


def reposition_phase_command(
    *,
    direction: str,
    x: float,
    y: float,
    yaw_rad: float,
    speed_mps: float,
    points,
    cumulative,
    s: float,
    phase_length_m: float,
    stop_tolerance_m: float = 0.05,
    terminal_heading_rad: float | None = None,
    terminal_heading_distance_m: float = 0.0,
) -> RepositionCommand:
    """Next control command for one already-authorized reposition phase.

    ``terminal_heading_rad`` / ``terminal_heading_distance_m`` activate the
    validated Alignment heading law on the last ``terminal_heading_distance_m``
    metres of a forward phase (or on a forward straight). Pure Pursuit cannot
    control the heading at a phase end: its aimpoint clamps to the endpoint,
    the command decays, and a short arc finishes un-rotated. The terminal law
    is the same ``steer = gain * heading_error`` used by the production
    Alignment stage; it changes neither gain, speed cap nor clamp.
    """

    if direction not in (DIRECTION_FORWARD, DIRECTION_REVERSE):
        raise ValueError(f"unknown direction {direction!r}")
    for name, value in (
        ("x", x),
        ("y", y),
        ("yaw_rad", yaw_rad),
        ("speed_mps", speed_mps),
        ("s", s),
        ("phase_length_m", phase_length_m),
        ("stop_tolerance_m", stop_tolerance_m),
        ("terminal_heading_distance_m", terminal_heading_distance_m),
    ):
        if type(value) not in (int, float) or not math.isfinite(float(value)):
            raise ValueError(f"{name} must be a finite number")
    if terminal_heading_rad is not None and (
        type(terminal_heading_rad) not in (int, float)
        or not math.isfinite(float(terminal_heading_rad))
    ):
        raise ValueError("terminal_heading_rad must be a finite number or None")
    if speed_mps < 0.0 or s < 0.0 or phase_length_m <= 0.0:
        raise ValueError("speed/station must be non-negative and length positive")
    if terminal_heading_distance_m < 0.0:
        raise ValueError("terminal_heading_distance_m must be non-negative")

    reverse = direction == DIRECTION_REVERSE
    motion_yaw = wrap_angle(yaw_rad + math.pi) if reverse else float(yaw_rad)
    remaining = max(0.0, float(phase_length_m) - float(s))
    if remaining <= stop_tolerance_m:
        return RepositionCommand(
            steer=0.0,
            throttle=0.0,
            brake=1.0,
            reverse=reverse,
            done=True,
            done_reason="phase_endpoint",
            speed_cap_mps=(
                REPOSITION_REVERSE_SPEED_CAP_MPS
                if reverse
                else REPOSITION_FORWARD_SPEED_CAP_MPS
            ),
            station_m=float(s),
            distance_to_phase_end_m=remaining,
            info=PurePursuitInfo(
                lookahead_m=0.0,
                target_x=float(x),
                target_y=float(y),
                alpha_deg=0.0,
                steer=0.0,
                v_target=0.0,
            ),
        )

    speed_cap = (
        REPOSITION_REVERSE_SPEED_CAP_MPS
        if reverse
        else REPOSITION_FORWARD_SPEED_CAP_MPS
    )

    def _heading_law_command(target_yaw: float) -> RepositionCommand:
        heading_error = wrap_angle(target_yaw - float(yaw_rad))
        gain = -ALIGNMENT_HEADING_GAIN if reverse else ALIGNMENT_HEADING_GAIN
        steer = max(
            -ALIGNMENT_STEER_CLAMP,
            min(ALIGNMENT_STEER_CLAMP, gain * heading_error),
        )
        if reverse:
            if speed_mps < speed_cap:
                throttle, brake = ALIGNMENT_REVERSE_THROTTLE, 0.0
            else:
                throttle, brake = 0.0, ALIGNMENT_SPEED_BRAKE
        else:
            if speed_mps < speed_cap:
                throttle, brake = ALIGNMENT_FORWARD_THROTTLE, 0.0
            else:
                throttle, brake = 0.0, ALIGNMENT_SPEED_BRAKE
        return RepositionCommand(
            steer=steer,
            throttle=throttle,
            brake=brake,
            reverse=reverse,
            done=False,
            done_reason=None,
            speed_cap_mps=speed_cap,
            station_m=float(s),
            distance_to_phase_end_m=remaining,
            info=PurePursuitInfo(
                lookahead_m=0.0,
                target_x=float(points[-1][0]),
                target_y=float(points[-1][1]),
                alpha_deg=math.degrees(heading_error),
                steer=steer,
                v_target=speed_cap,
            ),
        )

    straight = _is_straight_path(points)
    if reverse and straight:
        # A reverse straight is validated by the production Alignment reverse
        # law: drive the measured heading to the path heading instead of
        # chasing a lookahead point (which changes yaw in the wrong direction
        # and leaves a large heading residual at the staging pose).
        ax, ay = float(points[0][0]), float(points[0][1])
        bx, by = float(points[-1][0]), float(points[-1][1])
        target_yaw = wrap_angle(math.atan2(by - ay, bx - ax) + math.pi)
        if terminal_heading_rad is not None:
            # terminal_heading_rad is already a vehicle heading (the staging
            # yaw), while the tangent above is in motion space. Adding pi here
            # compared a motion-space yaw with the measured vehicle yaw and
            # commanded full lock on a straight reverse phase (run-02).
            target_yaw = wrap_angle(float(terminal_heading_rad))
        return _heading_law_command(target_yaw)

    if (
        not reverse
        and terminal_heading_rad is not None
        and terminal_heading_distance_m > 0.0
        and remaining <= terminal_heading_distance_m + 1e-9
    ):
        return _heading_law_command(float(terminal_heading_rad))

    command, info = pure_pursuit_command(
        x=float(x),
        y=float(y),
        yaw_rad=motion_yaw,
        speed_mps=float(speed_mps),
        points=points,
        cumulative=cumulative,
        s=float(s),
        distance_to_goal_m=remaining,
        speed_cap_mps=speed_cap,
        goal_slowdown_distance_m=1.0,
        goal_speed_mps=speed_cap,
        # Reposition phases are 1.3 m long; the production 3-5.5 m lookahead
        # would aim past the phase end and under-steer the measured arc.
        lookahead_base=0.80,
        lookahead_gain=0.0,
        lookahead_min=0.80,
        lookahead_max=1.20,
    )
    steer = float(command.steer)
    # CARLA's normalized steering response for a reverse gear is the same
    # motion-space sign as the forward law in this scene: run-08 showed that
    # flipping it drove the center west while the planned reverse arc went
    # east. The virtual yaw already encodes the gear; no extra sign flip.
    throttle = float(command.throttle)
    brake = float(command.brake)
    if reverse:
        # The charger does not engage reverse from a standstill at the low
        # forward throttle; use the validated Alignment reverse values.
        if speed_mps < speed_cap:
            throttle, brake = ALIGNMENT_REVERSE_THROTTLE, 0.0
        else:
            throttle, brake = 0.0, ALIGNMENT_SPEED_BRAKE
    else:
        if speed_mps >= speed_cap:
            throttle, brake = 0.0, ALIGNMENT_SPEED_BRAKE
        else:
            throttle = max(throttle, ALIGNMENT_FORWARD_THROTTLE)
    return RepositionCommand(
        steer=steer,
        throttle=throttle,
        brake=brake,
        reverse=reverse,
        done=False,
        done_reason=None,
        speed_cap_mps=speed_cap,
        station_m=float(s),
        distance_to_phase_end_m=remaining,
        info=info,
    )