"""CAP-SIM-LOOP-11-WP1: bounded real reverse-calibration execution helpers.

This module owns the smallest execution layer needed to collect real Reverse
command-feedback telemetry through the existing ``simulation.motion``
authorization boundary (single-use permit, session and context revision).  It
does not import ``carla``: the live script passes the CARLA module, world and
ego in, so the logic is testable with fakes.

Safety invariants:

* every motion runs inside one already-authorized permit context; this module
  never creates a session, permit, HMAC token or Kernel request;
* command magnitudes come only from the validated
  :class:`~vln.carla.reverse_calibration_protocol.ReverseProtocolStep`;
* the vehicle is kept inside the pre-declared reverse speed cap, distance and
  time limits and is brake-confirmed stopped after every motion;
* raw telemetry for every tick is preserved; the evidence window is a
  pre-declared kinematic steady-state window (settling ticks are labelled as
  transient, never silently discarded from the raw record);
* extraction, analysis and qualification reuse the unchanged R2 modules.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla import steering_telemetry
from vln.carla.operator_abort import read_operator_abort
from vln.carla.reposition_maneuvers import DIRECTION_REVERSE
from vln.carla.reverse_calibration import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE as EVIDENCE_DIRECTION_REVERSE,
    DIRECTION_UNKNOWN as EVIDENCE_DIRECTION_UNKNOWN,
    PAIRING_COMPLETE,
    VALIDITY_VALID,
    ReverseCalibrationConfig,
    reverse_evidence_from_transactions,
)
from vln.carla.reverse_calibration_protocol import (
    ReverseProtocolStep,
    check_vehicle_stopped,
    evaluate_reverse_calibration_runtime_guard,
)
from vln.carla.reverse_qualification import (
    ReverseQualificationPolicy,
    evaluate_reverse_qualification,
)
from vln.carla.reverse_response_analysis import analyze_reverse_evidence
from vln.runtime_mode import RunMode

__all__ = [
    "REVERSE_CALIBRATION_EXECUTION_SCHEMA",
    "REVERSE_CALIBRATION_RECORD_TRANSACTION_SCHEMA",
    "REVERSE_CALIBRATION_ANALYSIS_SCHEMA",
    "ReverseCalibrationExecutionConfig",
    "reverse_drive_command",
    "stop_control_command",
    "make_vehicle_control",
    "read_live_state",
    "build_record_transaction",
    "tick_reverse_metrics",
    "tick_in_measurement_window",
    "analyze_static_test_area",
    "execute_reverse_calibration_motion",
    "build_motion_ledger",
    "analyze_reverse_calibration_transactions",
]

REVERSE_CALIBRATION_EXECUTION_SCHEMA = "vln.carla.reverse_calibration.execution.v1"
REVERSE_CALIBRATION_RECORD_TRANSACTION_SCHEMA = (
    "vln.carla.reverse_calibration.record_transaction.v1"
)
REVERSE_CALIBRATION_ANALYSIS_SCHEMA = (
    "vln.carla.reverse_calibration.real_analysis.v1"
)

SIMULATION_AUTHORIZATION_PATH = "simulation_development_explicit_motion_boundary"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _text(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and value.strip() else None


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _wrap_deg(value: float) -> float:
    return (float(value) + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class ReverseCalibrationExecutionConfig:
    """Execution recipe (not R2 qualification thresholds).

    The low-speed law is tuned to the measured ``vehicle.dodge.charger``
    reverse response (0.45 throttle is required for reverse breakaway and
    adds ~0.04 m/s per 0.05 s tick once moving; 0.25 brake removes ~0.086
    m/s): a launch pulse followed by throttle/brake pulses around 0.12-0.14
    m/s keeps the vehicle below the unchanged 0.15 m/s cap while producing a
    signed longitudinal displacement above the curvature-evidence threshold,
    including the ~29 deg slip angle measured at 0.9 steering.
    """

    target_speed_mps: float = 0.12
    max_speed_mps: float = 0.15
    launch_below_speed_mps: float = 0.085
    launch_throttle: float = 0.45
    accelerate_below_speed_mps: float = 0.115
    accelerate_throttle: float = 0.32
    cruise_below_speed_mps: float = 0.130
    cruise_throttle: float = 0.24
    trim_below_speed_mps: float = 0.136
    trim_throttle: float = 0.14
    brake_above_speed_mps: float = 0.140
    brake_command: float = 0.05
    hard_brake_above_speed_mps: float = 0.140
    hard_brake_command: float = 0.20
    stop_speed_tolerance_mps: float = 0.02
    stop_settle_speed_tolerance_mps: float = 0.0002
    stop_confirmation_ticks: int = 2
    max_stop_ticks: int = 60
    dt_s: float = 0.05
    max_feedback_gap_s: float = 0.25
    distance_stop_margin_m: float = 0.02
    min_evidence_speed_mps: float = 0.08
    min_evidence_displacement_m: float = 0.0052
    min_evidence_longitudinal_mps: float = 0.06
    min_ledger_motion_m: float = 0.03

    def __post_init__(self) -> None:
        for name in (
            "target_speed_mps",
            "max_speed_mps",
            "launch_below_speed_mps",
            "launch_throttle",
            "accelerate_below_speed_mps",
            "accelerate_throttle",
            "cruise_below_speed_mps",
            "cruise_throttle",
            "trim_below_speed_mps",
            "trim_throttle",
            "brake_above_speed_mps",
            "brake_command",
            "hard_brake_above_speed_mps",
            "hard_brake_command",
            "stop_speed_tolerance_mps",
            "stop_settle_speed_tolerance_mps",
            "dt_s",
            "max_feedback_gap_s",
            "distance_stop_margin_m",
            "min_evidence_speed_mps",
            "min_evidence_displacement_m",
            "min_evidence_longitudinal_mps",
            "min_ledger_motion_m",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"{name} must be a finite number")
            if not math.isfinite(float(value)) or float(value) < 0.0:
                raise ValueError(f"{name} must be a non-negative finite number")
        if self.target_speed_mps > self.max_speed_mps + 1e-9:
            raise ValueError("target_speed_mps must not exceed max_speed_mps")
        if self.max_speed_mps > 0.15 + 1e-9:
            raise ValueError("max_speed_mps must not exceed the protocol 0.15 cap")
        if not (
            self.launch_below_speed_mps
            <= self.accelerate_below_speed_mps
            <= self.cruise_below_speed_mps
            <= self.trim_below_speed_mps
            <= self.brake_above_speed_mps
            <= self.hard_brake_above_speed_mps
            <= self.max_speed_mps + 1e-9
        ):
            raise ValueError("speed thresholds must be ordered up to max_speed_mps")
        if not (0.0 < self.dt_s <= 0.1):
            raise ValueError("dt_s must be in (0, 0.1]")
        for name in ("stop_confirmation_ticks", "max_stop_ticks"):
            value = getattr(self, name)
            if type(value) is not int or value < 1:
                raise ValueError(f"{name} must be an int >= 1")

    def to_metadata(self) -> dict:
        return {
            "target_speed_mps": self.target_speed_mps,
            "max_speed_mps": self.max_speed_mps,
            "launch_below_speed_mps": self.launch_below_speed_mps,
            "launch_throttle": self.launch_throttle,
            "accelerate_below_speed_mps": self.accelerate_below_speed_mps,
            "accelerate_throttle": self.accelerate_throttle,
            "cruise_below_speed_mps": self.cruise_below_speed_mps,
            "cruise_throttle": self.cruise_throttle,
            "trim_below_speed_mps": self.trim_below_speed_mps,
            "trim_throttle": self.trim_throttle,
            "brake_above_speed_mps": self.brake_above_speed_mps,
            "brake_command": self.brake_command,
            "hard_brake_above_speed_mps": self.hard_brake_above_speed_mps,
            "hard_brake_command": self.hard_brake_command,
            "stop_speed_tolerance_mps": self.stop_speed_tolerance_mps,
            "stop_settle_speed_tolerance_mps": self.stop_settle_speed_tolerance_mps,
            "stop_confirmation_ticks": self.stop_confirmation_ticks,
            "max_stop_ticks": self.max_stop_ticks,
            "dt_s": self.dt_s,
            "max_feedback_gap_s": self.max_feedback_gap_s,
            "distance_stop_margin_m": self.distance_stop_margin_m,
            "min_evidence_speed_mps": self.min_evidence_speed_mps,
            "min_evidence_displacement_m": self.min_evidence_displacement_m,
            "min_evidence_longitudinal_mps": self.min_evidence_longitudinal_mps,
            "min_ledger_motion_m": self.min_ledger_motion_m,
        }


# ---------------------------------------------------------------------------
# Bounded commands and live state reads
# ---------------------------------------------------------------------------


def reverse_drive_command(
    speed_mps: Any,
    steering_command: Any,
    config: Optional[ReverseCalibrationExecutionConfig] = None,
) -> dict:
    """Return one bounded reverse command (same control law family as production)."""

    cfg = config or ReverseCalibrationExecutionConfig()
    speed = _finite(speed_mps)
    steer = _finite(steering_command)
    if speed is None or speed < 0.0:
        raise ValueError("speed_mps must be a finite non-negative number")
    if steer is None:
        raise ValueError("steering_command must be a finite number")
    if speed < cfg.launch_below_speed_mps:
        throttle, brake = cfg.launch_throttle, 0.0
    elif speed < cfg.accelerate_below_speed_mps:
        throttle, brake = cfg.accelerate_throttle, 0.0
    elif speed < cfg.cruise_below_speed_mps:
        throttle, brake = cfg.cruise_throttle, 0.0
    elif speed < cfg.trim_below_speed_mps:
        throttle, brake = cfg.trim_throttle, 0.0
    elif speed >= cfg.hard_brake_above_speed_mps:
        throttle, brake = 0.0, cfg.hard_brake_command
    elif speed >= cfg.brake_above_speed_mps:
        throttle, brake = 0.0, cfg.brake_command
    else:
        throttle, brake = 0.0, cfg.brake_command
    return {
        "steer": float(steer),
        "throttle": float(throttle),
        "brake": float(brake),
        "reverse": True,
        "hand_brake": False,
        "manual_gear_shift": False,
        "gear": -1,
    }


def stop_control_command() -> dict:
    return {
        "steer": 0.0,
        "throttle": 0.0,
        "brake": 1.0,
        "reverse": False,
        "hand_brake": False,
        "manual_gear_shift": False,
        "gear": 0,
    }


def make_vehicle_control(carla_module: Any, command: Mapping[str, Any]) -> Any:
    control = carla_module.VehicleControl()
    control.throttle = float(command["throttle"])
    control.steer = float(command["steer"])
    control.brake = float(command["brake"])
    control.reverse = bool(command["reverse"])
    control.hand_brake = bool(command.get("hand_brake", False))
    control.manual_gear_shift = bool(command.get("manual_gear_shift", False))
    return control


def read_live_state(world: Any, ego: Any) -> dict:
    """Read one pre/post-tick vehicle state directly from live CARLA objects."""

    snapshot = world.get_snapshot()
    transform = ego.get_transform()
    velocity = ego.get_velocity()
    frame = getattr(snapshot, "frame", None)
    timestamp = getattr(snapshot, "timestamp", None)
    sim_time = getattr(timestamp, "elapsed_seconds", None)
    if sim_time is None:
        sim_time = getattr(snapshot, "elapsed_seconds", None)
    values = {
        "frame": frame,
        "sim_time": sim_time,
        "x": getattr(getattr(transform, "location", None), "x", None),
        "y": getattr(getattr(transform, "location", None), "y", None),
        "z": getattr(getattr(transform, "location", None), "z", None),
        "yaw_deg": getattr(getattr(transform, "rotation", None), "yaw", None),
        "pitch": getattr(getattr(transform, "rotation", None), "pitch", None),
        "roll": getattr(getattr(transform, "rotation", None), "roll", None),
        "vx": getattr(velocity, "x", None),
        "vy": getattr(velocity, "y", None),
        "vz": getattr(velocity, "z", None),
    }
    for name in ("x", "y", "yaw_deg"):
        if _finite(values[name]) is None:
            raise RuntimeError(f"live vehicle state {name} is missing or invalid")
    if _finite(values["sim_time"]) is None:
        raise RuntimeError("live simulation time is missing or invalid")
    if isinstance(frame, bool) or not isinstance(frame, int):
        try:
            frame = int(frame)
        except (TypeError, ValueError):
            raise RuntimeError("live snapshot frame is missing or invalid") from None
    vx = _finite(values["vx"]) or 0.0
    vy = _finite(values["vy"]) or 0.0
    vz = _finite(values["vz"]) or 0.0
    return {
        "frame": int(frame),
        "sim_time": float(values["sim_time"]),
        "x": float(values["x"]),
        "y": float(values["y"]),
        "z": float(values["z"]) if _finite(values["z"]) is not None else 0.0,
        "yaw_deg": float(values["yaw_deg"]),
        "pitch": float(values["pitch"]) if _finite(values["pitch"]) is not None else 0.0,
        "roll": float(values["roll"]) if _finite(values["roll"]) is not None else 0.0,
        "speed": float(math.hypot(vx, vy)),
        "velocity": {"x": float(vx), "y": float(vy), "z": float(vz)},
    }


def build_record_transaction(
    *,
    run_id: str,
    calibration_id: str,
    session_id: str,
    request_id: str,
    intent_id: str,
    maneuver_id: str,
    step_id: str,
    actor_id: Optional[int],
    vehicle_type_id: Optional[str],
) -> dict:
    """Provenance block attached to every reverse calibration command record."""

    return {
        "schema": REVERSE_CALIBRATION_RECORD_TRANSACTION_SCHEMA,
        "run_id": run_id,
        "calibration_id": calibration_id,
        "session_id": session_id,
        "request_id": request_id,
        "intent_id": intent_id,
        "maneuver_id": maneuver_id,
        "step_id": step_id,
        "vehicle_actor_id": actor_id,
        "vehicle_type_id": vehicle_type_id,
        "direction": DIRECTION_REVERSE,
        "runtime_mode": RunMode.SIMULATION_DEVELOPMENT,
        "evidence_scope": RunMode.SIMULATION_DEVELOPMENT,
        "simulation_development": True,
        "production_evidence_allowed": False,
        "authorization_path": SIMULATION_AUTHORIZATION_PATH,
        "stage": "reverse_calibration",
        "source": "cap_sim_loop_11_wp1_reverse_calibration",
    }


def tick_reverse_metrics(
    pre_state: Mapping[str, Any],
    response_state: Mapping[str, Any],
) -> dict:
    """Measured kinematics for one tick (no defaults for missing fields)."""

    pre_x = _finite(pre_state.get("x"))
    pre_y = _finite(pre_state.get("y"))
    pre_yaw = _finite(pre_state.get("yaw_deg"))
    pre_speed = _finite(pre_state.get("speed"))
    transform = (
        response_state.get("transform")
        if isinstance(response_state, Mapping)
        else None
    )
    transform = transform if isinstance(transform, Mapping) else {}
    post_x = _finite(transform.get("x_m"))
    post_y = _finite(transform.get("y_m"))
    post_yaw = _finite(transform.get("yaw_deg"))
    velocity = (
        response_state.get("velocity_world_mps")
        if isinstance(response_state, Mapping)
        else None
    )
    velocity = velocity if isinstance(velocity, Mapping) else {}
    vx = _finite(velocity.get("x"))
    vy = _finite(velocity.get("y"))
    payload: dict[str, Any] = {
        "available": False,
        "displacement_m": None,
        "signed_longitudinal_m": None,
        "delta_yaw_deg": None,
        "pre_speed_mps": pre_speed,
        "post_speed_mps": None,
        "longitudinal_velocity_mps": None,
        "reasons": [],
    }
    reasons = payload["reasons"]
    if any(
        value is None
        for value in (pre_x, pre_y, pre_yaw, post_x, post_y, post_yaw, vx, vy)
    ):
        reasons.append("pose_or_velocity_missing")
        return payload
    dx = float(post_x) - float(pre_x)
    dy = float(post_y) - float(pre_y)
    delta_yaw = _wrap_deg(float(post_yaw) - float(pre_yaw))
    mid_yaw = math.radians(float(pre_yaw) + 0.5 * delta_yaw)
    heading_x = math.cos(mid_yaw)
    heading_y = math.sin(mid_yaw)
    speed_post = math.hypot(vx, vy)
    payload.update(
        {
            "available": True,
            "displacement_m": math.hypot(dx, dy),
            "signed_longitudinal_m": dx * heading_x + dy * heading_y,
            "delta_yaw_deg": delta_yaw,
            "post_speed_mps": speed_post,
            "longitudinal_velocity_mps": vx * heading_x + vy * heading_y,
        }
    )
    return payload


def tick_in_measurement_window(
    metrics: Mapping[str, Any],
    config: Optional[ReverseCalibrationExecutionConfig] = None,
) -> bool:
    """Pre-declared steady reverse window; settling ticks stay raw-only."""

    cfg = config or ReverseCalibrationExecutionConfig()
    if not isinstance(metrics, Mapping) or metrics.get("available") is not True:
        return False
    displacement = _finite(metrics.get("displacement_m"))
    signed = _finite(metrics.get("signed_longitudinal_m"))
    post_speed = _finite(metrics.get("post_speed_mps"))
    longitudinal = _finite(metrics.get("longitudinal_velocity_mps"))
    if any(
        value is None
        for value in (displacement, signed, post_speed, longitudinal)
    ):
        return False
    return (
        displacement >= cfg.min_evidence_displacement_m
        and signed <= -cfg.min_evidence_displacement_m
        and post_speed >= cfg.min_evidence_speed_mps
        and longitudinal <= -cfg.min_evidence_longitudinal_mps
    )


def _polygon_distance(
    first: Sequence[Sequence[float]], second: Sequence[Sequence[float]]
) -> Optional[float]:
    from vln.carla.parking_geometry import (
        point_in_polygon,
        segment_to_segment_distance,
    )

    if len(first) < 3 or len(second) < 3:
        return None
    if any(point_in_polygon(x, y, second) for x, y in first):
        return 0.0
    if any(point_in_polygon(x, y, first) for x, y in second):
        return 0.0
    best = float("inf")
    for index in range(len(first)):
        a = first[index]
        b = first[(index + 1) % len(first)]
        for other in range(len(second)):
            c = second[other]
            d = second[(other + 1) % len(second)]
            distance = segment_to_segment_distance(
                a[0], a[1], b[0], b[1], c[0], c[1], d[0], d[1]
            )
            if distance < best:
                best = distance
    return None if math.isinf(best) else best


def _obstacle_polygon(item: Any) -> Optional[tuple[tuple[float, float], ...]]:
    footprint = getattr(item, "ground_footprint", None)
    if isinstance(footprint, (list, tuple)) and len(footprint) >= 3:
        return tuple((float(p[0]), float(p[1])) for p in footprint)
    box = getattr(item, "world_box", None)
    if box is None:
        return None
    x0, x1 = box.x_span
    y0, y1 = box.y_span
    if x1 - x0 <= 1e-9 or y1 - y0 <= 1e-9:
        return None
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def _point_in_any_floor(
    x: float,
    y: float,
    floor_boxes: Sequence[tuple[tuple[tuple[float, float], ...], float]],
) -> bool:
    from vln.carla.parking_geometry import point_in_polygon

    for polygon, _floor in floor_boxes:
        if point_in_polygon(x, y, polygon):
            return True
    return False


def analyze_static_test_area(
    snapshot: Any,
    *,
    spawn_x_m: float,
    spawn_y_m: float,
    spawn_z_m: float,
    spawn_yaw_deg: float,
    total_distance_m: float,
    half_length_m: float = 2.503,
    half_width_m: float = 0.94,
    lateral_margin_m: float = 0.30,
    front_margin_m: float = 0.30,
    reverse_stop_margin_m: float = 0.05,
    required_clearance_m: float = 0.30,
    scan_radius_m: float = 8.0,
    observed_at_utc: Optional[str] = None,
) -> dict:
    """Static-geometry test-area check from a read-only scene snapshot."""

    static_items = list(getattr(snapshot, "static_obstacles", ()) or ())
    raw_dynamic = list(getattr(snapshot, "dynamic_obstacles", ()) or ())
    # CARLA always exposes its internal spectator camera as an actor with an
    # invalid bounding box; it is not a scene obstacle.  Every other dynamic
    # actor (vehicle/pedestrian/UNKNOWN) still fails the area check closed.
    spectator_items = [
        item
        for item in raw_dynamic
        if str(getattr(item, "type_id", "") or "").strip().lower()
        == "spectator"
    ]
    dynamic_items = [
        item
        for item in raw_dynamic
        if not (
            str(getattr(item, "type_id", "") or "").strip().lower()
            == "spectator"
        )
    ]
    from vln.carla.parking_geometry import point_in_polygon

    obstacles: list[dict] = []
    thin_boxes: list[tuple[tuple[tuple[float, float], ...], float]] = []
    floor_boxes: list[tuple[tuple[tuple[float, float], ...], float]] = []
    floor_candidates: list[float] = []
    geom_items: list[dict] = []
    for item in static_items:
        box = getattr(item, "world_box", None)
        if box is None or getattr(box, "non_volumetric", False):
            continue
        polygon = _obstacle_polygon(item)
        if polygon is None:
            continue
        z0, z1 = box.z_span
        thickness = z1 - z0
        record = {
            "object_id": str(getattr(item, "object_id", "")),
            "name": str(getattr(item, "name", ""))[:80],
            "polygon": polygon,
            "z_span": (z0, z1),
            "thickness": thickness,
        }
        geom_items.append(record)
        if thickness <= 0.20 and z1 <= spawn_z_m - 0.10:
            thin_boxes.append((polygon, z1))
            if point_in_polygon(float(spawn_x_m), float(spawn_y_m), polygon):
                floor_candidates.append(z1)
    floor_z = max(floor_candidates) if floor_candidates else None
    if floor_z is not None:
        floor_boxes = [
            (polygon, z1)
            for polygon, z1 in thin_boxes
            if abs(z1 - floor_z) <= 0.25
        ]

    yaw = math.radians(float(spawn_yaw_deg))
    fx, fy = math.cos(yaw), math.sin(yaw)
    rx, ry = -fy, fx
    back_reach = float(half_length_m) + float(total_distance_m) + float(reverse_stop_margin_m)
    front_reach = float(half_length_m) + float(front_margin_m)
    lateral = float(half_width_m) + float(lateral_margin_m)
    local_corners = (
        (-back_reach, -lateral),
        (front_reach, -lateral),
        (front_reach, lateral),
        (-back_reach, lateral),
    )
    hull = tuple(
        (
            float(spawn_x_m) + lx * fx + ly * rx,
            float(spawn_y_m) + lx * fy + ly * ry,
        )
        for lx, ly in local_corners
    )

    nearest: list[dict] = []
    min_clearance: Optional[float] = None
    if floor_z is not None:
        for record in geom_items:
            z0, z1 = record["z_span"]
            if z1 - z0 <= 0.20:
                continue
            if z1 < floor_z + 0.12 or z0 > floor_z + 1.65:
                continue
            distance = _polygon_distance(hull, record["polygon"])
            if distance is None:
                continue
            if min_clearance is None or distance < min_clearance:
                min_clearance = distance
            if distance < scan_radius_m:
                nearest.append(
                    {
                        "distance_m": round(distance, 6),
                        "object_id": record["object_id"],
                        "name": record["name"],
                        "z_span_m": [round(z0, 6), round(z1, 6)],
                    }
                )
    nearest.sort(key=lambda row: row["distance_m"])
    # Conservative free extent: nearest body-band obstacle distance, capped at
    # the declared scan radius; floor/ceiling planes are not obstacles.
    if min_clearance is None:
        verified_extent = float(scan_radius_m)
        extent_source = (
            "no body-band obstacle within scan radius; extent capped at "
            "scan_radius_m"
        )
    else:
        verified_extent = float(min_clearance)
        extent_source = "nearest body-band static obstacle distance from swept hull"

    floor_samples = 0
    floor_hits = 0
    if floor_z is not None:
        steps_x = max(1, int(math.ceil((front_reach - (-back_reach)) / 0.25)))
        steps_y = max(1, int(math.ceil((2.0 * lateral) / 0.25)))
        for i in range(steps_x + 1):
            lx = -back_reach + (front_reach + back_reach) * i / steps_x
            for j in range(steps_y + 1):
                ly = -lateral + 2.0 * lateral * j / steps_y
                px = float(spawn_x_m) + lx * fx + ly * rx
                py = float(spawn_y_m) + lx * fy + ly * ry
                floor_samples += 1
                if _point_in_any_floor(px, py, floor_boxes):
                    floor_hits += 1
    floor_coverage = (
        floor_hits / floor_samples if floor_samples else 0.0
    )
    floor_supported = bool(
        floor_z is not None and floor_samples > 0 and floor_coverage >= 1.0
    )
    dynamic_clear = len(dynamic_items) == 0
    obstacle_clear = bool(
        min_clearance is not None and min_clearance >= required_clearance_m
    ) or (min_clearance is None and verified_extent >= required_clearance_m)
    boundary_clear = bool(floor_supported and dynamic_clear)
    swept_area_clear = bool(
        floor_supported
        and dynamic_clear
        and obstacle_clear
        and verified_extent >= float(total_distance_m)
    )
    return {
        "schema": REVERSE_CALIBRATION_EXECUTION_SCHEMA + ".test_area",
        "checked": True,
        "swept_area_clear": swept_area_clear,
        "boundary_clear": boundary_clear,
        "obstacle_clear": obstacle_clear,
        "dynamic_clear": dynamic_clear,
        "source": (
            "live CARLA static environment geometry (scene snapshot "
            "world.get_environment_objects) conservative swept-hull distance"
        ),
        "observed_at_utc": observed_at_utc or _utc_now(),
        "verified_extent_m": round(verified_extent, 6),
        "verified_extent_source": extent_source,
        "min_body_band_clearance_m": (
            None if min_clearance is None else round(min_clearance, 6)
        ),
        "required_clearance_m": round(float(required_clearance_m), 6),
        "floor_z_m": None if floor_z is None else round(floor_z, 6),
        "floor_supported": floor_supported,
        "floor_coverage": round(floor_coverage, 6),
        "floor_samples": floor_samples,
        "floor_hits": floor_hits,
        "dynamic_obstacle_count": len(dynamic_items),
        "excluded_spectator_actor_count": len(spectator_items),
        "excluded_spectator_actors": [
            {
                "identity_key": getattr(item, "identity_key", None),
                "type_id": getattr(item, "type_id", None),
                "role_name": getattr(item, "role_name", None),
            }
            for item in spectator_items
        ],
        "swept_hull_xy_m": [
            [round(px, 6), round(py, 6)] for px, py in hull
        ],
        "nearest_obstacles": nearest[:10],
        "scan_radius_m": round(float(scan_radius_m), 6),
        "static_obstacle_count_considered": len(geom_items),
        "note": (
            "test area clears only the conservative swept hull for the "
            "declared protocol; it is not an occupancy/global clearance claim"
        ),
    }


# ---------------------------------------------------------------------------
# One bounded motion execution
# ---------------------------------------------------------------------------


def _primary_guard_reason(guard: Mapping[str, Any], default: str) -> str:
    reasons = [str(item) for item in (guard.get("reasons") or ())]
    for reason in reasons:
        if not reason.startswith("operator_abort_channel"):
            return reason
    return default


def _brake_to_stop(
    *,
    world: Any,
    ego: Any,
    carla_module: Any,
    config: ReverseCalibrationExecutionConfig,
) -> dict:
    command = stop_control_command()
    control = make_vehicle_control(carla_module, command)
    consecutive = 0
    stop_ticks = []
    stopped = False
    last_state = None
    error = None
    try:
        for tick in range(config.max_stop_ticks):
            ego.apply_control(control)
            world.tick()
            state = read_live_state(world, ego)
            last_state = state
            stop_ticks.append(
                {
                    "tick": tick,
                    "frame": state["frame"],
                    "sim_time": state["sim_time"],
                    "x": state["x"],
                    "y": state["y"],
                    "speed": state["speed"],
                }
            )
            check = check_vehicle_stopped(
                {**state, "observed": True},
                speed_tolerance_mps=config.stop_settle_speed_tolerance_mps,
            )
            if check["confirmed"]:
                consecutive += 1
            else:
                consecutive = 0
            if consecutive >= config.stop_confirmation_ticks:
                stopped = True
                break
    except Exception as exc:  # noqa: BLE001 - recorded, never masks motion state
        error = f"{type(exc).__name__}: {exc}"
    return {
        "stopped": stopped,
        "ticks": stop_ticks,
        "final_state": last_state,
        "error": error,
    }


def execute_reverse_calibration_motion(
    *,
    permit: Any,
    world: Any,
    ego: Any,
    carla_module: Any,
    step: ReverseProtocolStep,
    step_index: int,
    run_id: str,
    session_id: str,
    calibration_id_prefix: str,
    operator_channel: Any,
    collision_events: Sequence[Mapping[str, Any]],
    collision_baseline_count: int,
    config: Optional[ReverseCalibrationExecutionConfig] = None,
    now_utc: Optional[Callable[[], str]] = None,
) -> dict:
    """Execute one bounded reverse motion and return raw paired telemetry."""

    cfg = config or ReverseCalibrationExecutionConfig()
    clock = now_utc or _utc_now
    context = permit.context if isinstance(getattr(permit, "context", None), Mapping) else {}
    maneuver_id = _text(context.get("maneuver_id"))
    request_id = _text(getattr(permit, "request_id", None))
    intent_id = _text(getattr(permit, "intent_id", None))
    session = _text(getattr(permit, "session_id", None)) or session_id
    actor_id = getattr(ego, "id", None)
    actor_id = actor_id if isinstance(actor_id, int) and not isinstance(actor_id, bool) else None
    type_id = getattr(ego, "type_id", None)
    type_id = type_id if isinstance(type_id, str) and type_id.strip() else None

    def _failure(reason: str, error: Optional[str] = None, state: Any = None) -> dict:
        base = state if isinstance(state, Mapping) else {
            "x": 0.0, "y": 0.0, "speed": 0.0
        }
        return {
            "status": "failed",
            "stop_reason": reason,
            "error": error,
            "pre_state": {"x": base.get("x", 0.0), "y": base.get("y", 0.0), "speed": base.get("speed", 0.0)},
            "post_state": {"x": base.get("x", 0.0), "y": base.get("y", 0.0), "speed": base.get("speed", 0.0)},
            "stopped": False,
            "moved_m": 0.0,
            "travelled_m": 0.0,
            "records": [],
            "raw_ticks": [],
            "raw_tick_count": 0,
            "measurement_window": {},
            "guard_events": [],
            "maneuver_id": maneuver_id,
            "step_id": step.step_id,
            "simulation_development": True,
            "production_evidence_allowed": False,
        }

    if not (maneuver_id and request_id and intent_id):
        return _failure("permit_identity_missing")

    error: Optional[str] = None
    records: list[dict] = []
    raw_ticks: list[dict] = []
    guard_events: list[dict] = []
    stop_reason = "step_complete"
    safety_stop = False
    status = "completed"
    pre_start: Optional[dict] = None
    last_post: Optional[dict] = None

    try:
        pre_start = read_live_state(world, ego)
        stopped_check = check_vehicle_stopped(
            {**pre_start, "observed": True},
            speed_tolerance_mps=cfg.stop_speed_tolerance_mps,
        )
        if not stopped_check["confirmed"]:
            return _failure(
                "initial_vehicle_not_stopped",
                error=", ".join(stopped_check["reasons"]),
                state=pre_start,
            )
        started_sim = float(pre_start["sim_time"])
        prev_xy = (float(pre_start["x"]), float(pre_start["y"]))
        distance = 0.0
        max_ticks = max(
            1, int(math.ceil(step.max_sim_seconds / cfg.dt_s)) + 10
        )
        last_gap = cfg.dt_s
        for tick_index in range(max_ticks):
            tick_pre = read_live_state(world, ego)
            elapsed = float(tick_pre["sim_time"]) - started_sim
            if distance >= step.max_distance_m - cfg.distance_stop_margin_m:
                stop_reason = "distance_limit"
                break
            if elapsed >= step.max_sim_seconds:
                stop_reason = "time_limit"
                break
            collision_now = len(collision_events) > collision_baseline_count
            pre_guard = evaluate_reverse_calibration_runtime_guard(
                operator_channel=operator_channel,
                elapsed_s=elapsed,
                max_sim_seconds=step.max_sim_seconds,
                distance_travelled_m=distance,
                max_distance_m=step.max_distance_m,
                speed_mps=tick_pre["speed"],
                max_speed_mps=cfg.max_speed_mps,
                feedback_gap_s=last_gap,
                max_feedback_gap_s=cfg.max_feedback_gap_s,
                collision=collision_now,
                feedback_lost=False,
            )
            if not pre_guard["continue_allowed"]:
                pre_guard["phase"] = "pre_tick"
                guard_events.append(pre_guard)
                stop_reason = _primary_guard_reason(pre_guard, "guard_stop")
                safety_stop = True
                break
            command = reverse_drive_command(
                tick_pre["speed"], step.steering_command, cfg
            )
            control = make_vehicle_control(carla_module, command)
            submitted_ns = time.monotonic_ns()
            ego.apply_control(control)
            world.tick()
            calibration_id = (
                f"{calibration_id_prefix}:{step.step_id}:f{tick_pre['frame']}"
            )
            transaction = build_record_transaction(
                run_id=run_id,
                calibration_id=calibration_id,
                session_id=session,
                request_id=request_id,
                intent_id=intent_id,
                maneuver_id=maneuver_id,
                step_id=step.step_id,
                actor_id=actor_id,
                vehicle_type_id=type_id,
            )
            record: dict = {
                "record_kind": "command_step",
                "step_index": step_index,
                "tick_index": tick_index,
            }
            steering_telemetry.attach_production_step(
                record,
                carla_module=carla_module,
                world=world,
                ego=ego,
                pre_state=tick_pre,
                command=command,
                transaction=transaction,
                stage="reverse_calibration",
                command_submission_monotonic_ns=submitted_ns,
                captured_utc=clock(),
            )
            response = record.get("response_state")
            response = response if isinstance(response, Mapping) else {}
            metrics = tick_reverse_metrics(tick_pre, response)
            readback = record.get("control_state_readback")
            readback_reverse_confirmed = bool(
                isinstance(readback, Mapping)
                and readback.get("reverse") is True
            )
            in_window = bool(
                tick_in_measurement_window(metrics, cfg)
                and readback_reverse_confirmed
            )
            record["maneuver_id"] = maneuver_id
            record["step_id"] = step.step_id
            record["calibration_id"] = calibration_id
            record["evidence_window"] = {
                "included": in_window,
                "metrics": dict(metrics),
                "readback_reverse_confirmed": readback_reverse_confirmed,
            }
            post = read_live_state(world, ego)
            last_post = post
            step_disp = math.hypot(
                float(post["x"]) - prev_xy[0],
                float(post["y"]) - prev_xy[1],
            )
            distance += step_disp
            prev_xy = (float(post["x"]), float(post["y"]))
            raw_ticks.append(record)
            if in_window:
                records.append(record)
            direction_conflict = bool(
                metrics.get("available") is True
                and (_finite(metrics.get("signed_longitudinal_m")) or 0.0)
                > 0.002
                and (_finite(metrics.get("longitudinal_velocity_mps")) or 0.0)
                > 0.03
            )
            if direction_conflict:
                guard_events.append(
                    {
                        "schema": "vln.carla.reverse_calibration.runtime_guard.v1",
                        "decision": "STOP",
                        "continue_allowed": False,
                        "safe_stop_required": True,
                        "reasons": ["reverse_direction_conflict"],
                        "phase": "post_tick",
                        "metrics": dict(metrics),
                        "motion_executed": False,
                    }
                )
                stop_reason = "reverse_direction_conflict"
                safety_stop = True
                break
            health = steering_telemetry.evaluate_step_telemetry_health(
                record, experiment_required=False
            )
            feedback_lost = (
                response.get("status") != steering_telemetry.STATUS_COMPLETE
                or not health.healthy
            )
            gap = max(0.0, float(post["sim_time"]) - float(tick_pre["sim_time"]))
            last_gap = gap
            post_guard = evaluate_reverse_calibration_runtime_guard(
                operator_channel=operator_channel,
                elapsed_s=float(post["sim_time"]) - started_sim,
                max_sim_seconds=step.max_sim_seconds,
                distance_travelled_m=distance,
                max_distance_m=step.max_distance_m,
                speed_mps=post["speed"],
                max_speed_mps=cfg.max_speed_mps,
                feedback_gap_s=gap,
                max_feedback_gap_s=cfg.max_feedback_gap_s,
                collision=len(collision_events) > collision_baseline_count,
                feedback_lost=feedback_lost,
            )
            if not post_guard["continue_allowed"]:
                post_guard["phase"] = "post_tick"
                guard_events.append(post_guard)
                reasons = [str(item) for item in (post_guard.get("reasons") or ())]
                blocking = [
                    reason
                    for reason in reasons
                    if reason not in ("distance_limit_exceeded", "timeout")
                ]
                if blocking:
                    stop_reason = blocking[0]
                    safety_stop = True
                elif "distance_limit_exceeded" in reasons:
                    stop_reason = "distance_limit"
                else:
                    stop_reason = "time_limit"
                break
            if distance >= step.max_distance_m - cfg.distance_stop_margin_m:
                stop_reason = "distance_limit"
                break
            if float(post["sim_time"]) - started_sim >= step.max_sim_seconds:
                stop_reason = "time_limit"
                break
    except Exception as exc:  # noqa: BLE001 - always brake and record the cause
        error = f"{type(exc).__name__}: {exc}"
        stop_reason = "controller_exception"
        safety_stop = True

    stop_result = _brake_to_stop(
        world=world,
        ego=ego,
        carla_module=carla_module,
        config=cfg,
    )
    stop_state = stop_result.get("final_state")
    if not isinstance(stop_state, Mapping):
        stop_state = last_post or pre_start or {"x": 0.0, "y": 0.0, "speed": 0.0}
    stopped_confirmed = bool(stop_result.get("stopped"))
    if not stopped_confirmed:
        status = "failed"
        if not stop_reason or stop_reason == "step_complete":
            stop_reason = "stop_confirmation_missing"
    elif error is not None or safety_stop:
        status = "stopped"
    else:
        status = "completed"
    if pre_start is None:
        pre_start = stop_state
    stop_path = 0.0
    anchor = last_post if isinstance(last_post, Mapping) else pre_start
    for tick in stop_result.get("ticks") or ():
        if isinstance(tick, Mapping) and isinstance(anchor, Mapping):
            stop_path += math.hypot(
                float(tick.get("x", 0.0)) - float(anchor.get("x", 0.0)),
                float(tick.get("y", 0.0)) - float(anchor.get("y", 0.0)),
            )
            anchor = tick
    try:
        path_length = float(distance) + stop_path
    except (NameError, UnboundLocalError):
        path_length = stop_path
    moved_from_start = math.hypot(
        float(stop_state["x"]) - float(pre_start["x"]),
        float(stop_state["y"]) - float(pre_start["y"]),
    )
    total_moved = max(
        moved_from_start,
        math.hypot(
            float((last_post or stop_state)["x"]) - float(pre_start["x"]),
            float((last_post or stop_state)["y"]) - float(pre_start["y"]),
        ),
    )
    return {
        "schema": REVERSE_CALIBRATION_EXECUTION_SCHEMA,
        "status": status,
        "stop_reason": stop_reason,
        "error": {"type": "ReverseCalibrationExecutionError", "message": error}
        if error is not None
        else None,
        "safety_stop": bool(safety_stop),
        "pre_state": {
            "x": float(pre_start["x"]),
            "y": float(pre_start["y"]),
            "speed": float(pre_start["speed"]),
        },
        "post_state": {
            "x": float(stop_state["x"]),
            "y": float(stop_state["y"]),
            "speed": float(stop_state["speed"]),
        },
        "stopped": stopped_confirmed,
        "moved_m": total_moved,
        "travelled_m": total_moved,
        "path_length_m": path_length,
        "records": records,
        "raw_ticks": raw_ticks,
        "raw_tick_count": len(raw_ticks),
        "measurement_window": {
            "included_ticks": len(records),
            "transient_ticks": len(raw_ticks) - len(records),
            "inclusion_rule": (
                "measured steady reverse window: displacement and reverse "
                "longitudinal >= min_evidence_displacement_m, post speed >= "
                "min_evidence_speed_mps, longitudinal velocity <= "
                "-min_evidence_longitudinal_mps; settling ticks remain in "
                "raw_ticks only"
            ),
            "config": cfg.to_metadata(),
        },
        "guard_events": guard_events,
        "stop_verification": {
            "confirmed": stopped_confirmed,
            "ticks": len(stop_result.get("ticks") or ()),
            "protocol_speed_tolerance_mps": cfg.stop_speed_tolerance_mps,
            "speed_tolerance_mps": cfg.stop_settle_speed_tolerance_mps,
            "stop_ticks": stop_result.get("ticks") or [],
            "error": stop_result.get("error"),
        },
        "operator_abort": read_operator_abort(operator_channel),
        "collision_events_delta": len(collision_events) - collision_baseline_count,
        "maneuver_id": maneuver_id,
        "step_id": step.step_id,
        "calibration_id_prefix": calibration_id_prefix,
        "simulation_development": True,
        "production_evidence_allowed": False,
    }


# ---------------------------------------------------------------------------
# Motion ledger and R2 analysis wiring
# ---------------------------------------------------------------------------


def _record_signed_longitudinal(record: Mapping[str, Any]) -> Optional[float]:
    context = record.get("command_context")
    response = record.get("response_state")
    if not isinstance(context, Mapping) or not isinstance(response, Mapping):
        return None
    pre_x = _finite(context.get("pre_x_m"))
    pre_y = _finite(context.get("pre_y_m"))
    pre_yaw = _finite(context.get("pre_yaw_deg"))
    transform = response.get("transform")
    if not isinstance(transform, Mapping):
        return None
    post_x = _finite(transform.get("x_m"))
    post_y = _finite(transform.get("y_m"))
    post_yaw = _finite(transform.get("yaw_deg"))
    if any(
        value is None
        for value in (pre_x, pre_y, pre_yaw, post_x, post_y, post_yaw)
    ):
        return None
    delta_yaw = _wrap_deg(float(post_yaw) - float(pre_yaw))
    mid_yaw = math.radians(float(pre_yaw) + 0.5 * delta_yaw)
    dx = float(post_x) - float(pre_x)
    dy = float(post_y) - float(pre_y)
    return dx * math.cos(mid_yaw) + dy * math.sin(mid_yaw)


def _meta(sample: Any) -> Optional[dict]:
    if isinstance(sample, Mapping):
        return dict(sample)
    to_metadata = getattr(sample, "to_metadata", None)
    if callable(to_metadata):
        result = to_metadata()
        return dict(result) if isinstance(result, Mapping) else None
    return None


def build_motion_ledger(
    transactions: Sequence[Mapping[str, Any]],
    samples: Sequence[Any],
    *,
    config: Optional[ReverseCalibrationExecutionConfig] = None,
) -> dict:
    """Verify independent sampling against real execution transactions."""

    cfg = config or ReverseCalibrationExecutionConfig()
    sample_metas = [meta for meta in (_meta(sample) for sample in samples) if meta]
    samples_by_maneuver: dict[str, list[dict]] = {}
    for meta in sample_metas:
        maneuver_id = _text(meta.get("maneuver_id")) or _text(
            (meta.get("evidence_provenance") or {}).get("maneuver_id")
        )
        if maneuver_id is not None:
            samples_by_maneuver.setdefault(maneuver_id, []).append(meta)

    rows: list[dict] = []
    seen_requests: set[str] = set()
    seen_maneuvers: set[str] = set()
    for transaction in transactions:
        if not isinstance(transaction, Mapping):
            continue
        vehicle = transaction.get("vehicle")
        vehicle = vehicle if isinstance(vehicle, Mapping) else {}
        records = [
            item
            for item in (vehicle.get("records") or ())
            if isinstance(item, Mapping)
        ]
        maneuver_id = _text(transaction.get("maneuver_id")) or _text(
            vehicle.get("maneuver_id")
        )
        if maneuver_id is None:
            for record in records:
                tx_block = record.get("transaction")
                if isinstance(tx_block, Mapping):
                    maneuver_id = _text(tx_block.get("maneuver_id"))
                    if maneuver_id is not None:
                        break
        request_id = _text(transaction.get("request_id"))
        intent_id = _text(transaction.get("intent_id"))
        session_id = _text(transaction.get("session_id"))
        pre_state = vehicle.get("pre_state")
        post_state = vehicle.get("post_state")
        pre_state = pre_state if isinstance(pre_state, Mapping) else {}
        post_state = post_state if isinstance(post_state, Mapping) else {}
        moved = _finite(vehicle.get("moved_m"))
        if moved is None:
            pre_x = _finite(pre_state.get("x"))
            pre_y = _finite(pre_state.get("y"))
            post_x = _finite(post_state.get("x"))
            post_y = _finite(post_state.get("y"))
            if None not in (pre_x, pre_y, post_x, post_y):
                moved = math.hypot(post_x - pre_x, post_y - pre_y)
        signed_values = [
            value
            for value in (_record_signed_longitudinal(item) for item in records)
            if value is not None
        ]
        signed_sum = sum(signed_values) if signed_values else None
        sample_group = samples_by_maneuver.get(maneuver_id or "", [])
        valid_samples = [
            item for item in sample_group if item.get("sample_validity") == VALIDITY_VALID
        ]
        invalid_samples = [
            item
            for item in sample_group
            if item.get("sample_validity") not in (VALIDITY_VALID, None)
        ]
        directions = {item.get("direction") for item in sample_group}
        all_reverse = bool(sample_group) and directions == {
            EVIDENCE_DIRECTION_REVERSE
        }
        duplicate_request = request_id is not None and request_id in seen_requests
        duplicate_maneuver = maneuver_id is not None and maneuver_id in seen_maneuvers
        if request_id is not None:
            seen_requests.add(request_id)
        if maneuver_id is not None:
            seen_maneuvers.add(maneuver_id)
        lifecycle_ok = bool(
            request_id
            and intent_id
            and session_id
            and maneuver_id
            and transaction.get("status") == "completed"
            and transaction.get("handler_started") is True
            and transaction.get("handler_finished") is True
            and transaction.get("handler_error") is None
            and transaction.get("stopped") is not False
            and vehicle.get("stopped") is True
            and transaction.get("authorization_path") == SIMULATION_AUTHORIZATION_PATH
            and transaction.get("runtime_mode") == RunMode.SIMULATION_DEVELOPMENT
            and transaction.get("simulation_development") is True
            and transaction.get("production_evidence_allowed") is False
        )
        actual_motion_ok = bool(
            moved is not None
            and moved > cfg.min_ledger_motion_m
            and len(valid_samples) > 0
            and not invalid_samples
            and all_reverse
            and signed_sum is not None
            and signed_sum <= -cfg.min_ledger_motion_m
        )
        sample_identities = {
            (
                (item.get("evidence_provenance") or {}).get("session_id"),
                (item.get("evidence_provenance") or {}).get("request_id"),
                item.get("maneuver_id"),
                (item.get("evidence_provenance") or {}).get(
                    "maneuver_id_synthesized"
                ),
            )
            for item in valid_samples
        }
        identity_consistent = bool(
            valid_samples
            and all(
                (
                    session_id is None or key[0] is None or key[0] == session_id
                )
                and (request_id is None or key[1] is None or key[1] == request_id)
                and key[2] == maneuver_id
                and key[3] is False
                for key in sample_identities
            )
        )
        verified = bool(
            lifecycle_ok
            and actual_motion_ok
            and identity_consistent
            and not duplicate_request
            and not duplicate_maneuver
        )
        rows.append(
            {
                "maneuver_id": maneuver_id,
                "request_id": request_id,
                "intent_id": intent_id,
                "session_id": session_id,
                "status": transaction.get("status"),
                "authorization_path": transaction.get("authorization_path"),
                "handler_finished": transaction.get("handler_finished"),
                "stopped": vehicle.get("stopped"),
                "stop_reason": vehicle.get("stop_reason"),
                "moved_m": moved,
                "record_count": len(records),
                "record_signed_longitudinal_sum_m": signed_sum,
                "valid_sample_count": len(valid_samples),
                "invalid_or_insufficient_sample_count": len(invalid_samples),
                "directions": sorted(str(item) for item in directions if item),
                "lifecycle_verified": lifecycle_ok,
                "actual_motion_verified": actual_motion_ok,
                "identity_consistent": identity_consistent,
                "duplicate_request_id": duplicate_request,
                "duplicate_maneuver_id": duplicate_maneuver,
                "verified_independent_motion": verified,
            }
        )
    verified_ids = {
        row["maneuver_id"]
        for row in rows
        if row["verified_independent_motion"] and row["maneuver_id"]
    }
    sample_maneuver_ids = {
        meta.get("maneuver_id")
        for meta in sample_metas
        if meta.get("maneuver_id_synthesized") is False
        and meta.get("maneuver_id") is not None
    }
    missing = sorted(sample_maneuver_ids - verified_ids)
    return {
        "schema": REVERSE_CALIBRATION_EXECUTION_SCHEMA + ".motion_ledger",
        "rows": rows,
        "transaction_count": len(rows),
        "verified_independent_motions": len(verified_ids),
        "verified_maneuver_ids": sorted(verified_ids),
        "verified_sample_maneuver_ids": sorted(sample_maneuver_ids),
        "unverified_sample_maneuver_ids": missing,
        "ledger_supports_all_verified_samples": not missing
        and bool(sample_maneuver_ids),
        "identity_uniqueness_alone_used": False,
        "physical_independence_basis": (
            "distinct real execution transactions with measured movement, "
            "stop confirmation and valid reverse telemetry"
        ),
        "min_ledger_motion_m": cfg.min_ledger_motion_m,
    }


def analyze_reverse_calibration_transactions(
    transactions: Sequence[Mapping[str, Any]],
    *,
    simulation_run_id: str,
    now_utc: datetime,
    config: Optional[ReverseCalibrationConfig] = None,
    policy: Optional[ReverseQualificationPolicy] = None,
    execution_config: Optional[ReverseCalibrationExecutionConfig] = None,
) -> dict:
    """Run the unchanged R2 extraction, analysis and qualification on real data."""

    samples, audit = reverse_evidence_from_transactions(
        transactions,
        config=config or ReverseCalibrationConfig(),
        now_utc=now_utc,
        simulation_run_id=simulation_run_id,
    )
    analysis = analyze_reverse_evidence(samples)
    qualification = evaluate_reverse_qualification(
        samples,
        policy=policy or ReverseQualificationPolicy(),
        now_utc=now_utc,
    )
    ledger = build_motion_ledger(
        transactions,
        samples,
        config=execution_config or ReverseCalibrationExecutionConfig(),
    )
    return {
        "schema": REVERSE_CALIBRATION_ANALYSIS_SCHEMA,
        "simulation_run_id": simulation_run_id,
        "evaluated_at_utc": now_utc.isoformat(),
        "samples": [sample.to_metadata() for sample in samples],
        "extraction_audit": audit,
        "analysis": analysis,
        "qualification": qualification.to_metadata(),
        "motion_ledger": ledger,
    }
