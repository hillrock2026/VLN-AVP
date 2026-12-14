"""Per-tick steering-response telemetry for the production Entry/Alignment loops.

The production CARLA handlers drive one ``apply_control``/``tick`` step per
record. Their legacy record mixed two moments: ``route_s``/``cross_track_m``
were measured *before* the command, while ``x``/``y``/``yaw_deg``/``speed``
were read *after* the tick. That makes a command/response pairing impossible to
recover from the record alone.

This module adds an explicit telemetry envelope without changing the control
path:

* ``command_context``: the pre-tick state the command was computed from;
* ``command_interval``: the exact CARLA frames the command was submitted for;
* ``response_state``: one ``WorldSnapshot`` after the tick, with the ego
  ``ActorSnapshot`` transform/velocity/angular-velocity/acceleration taken from
  that same frame;
* ``control_state_readback``: ``Vehicle.get_control()`` read after the tick and
  before the next ``apply_control`` -- a control-state readback, not a measured
  physical steering angle;
* ``wheel_steer_raw``: raw ``get_wheel_steer_angle`` probes. Their unit and
  physical meaning are UNKNOWN until a dynamic experiment verifies them.

Nothing here imports ``carla``. The caller passes the module and the live
objects in, so every function is also testable with fakes. Every capture is
guarded: a failure records UNKNOWN/None and an error string but never raises
into the control loop, so a telemetry fault cannot change a command, a safety
gate or a Kernel authorization.

Deliberate non-claims:

* ``command_interval`` is the tick the command was submitted to, not a
  measured actuator-latency window;
* ``control_state_readback`` is CARLA's last submitted control, not the wheel
  angle;
* ``wheel_steer_raw`` values carry ``evidence_level=UNKNOWN``; the CARLA 0.10
  binding aliases ``FL_Wheel`` to ``Front_Wheel`` (int 0) and ``FR_Wheel`` to
  ``Back_Wheel`` (int 1), so a read requested by name is not proof of the
  physical wheel.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Mapping, Optional

__all__ = [
    "SCHEMA_VERSION",
    "EVIDENCE_CONFIGURATION_ONLY",
    "EVIDENCE_CONTROL_READBACK",
    "EVIDENCE_UNKNOWN",
    "STATUS_COMPLETE",
    "STATUS_PARTIAL",
    "STATUS_UNAVAILABLE",
    "ANGULAR_VELOCITY_RAW_UNIT",
    "ANGULAR_VELOCITY_RAD_S_UNIT",
    "LEGACY_ANGULAR_VELOCITY_UNIT",
    "EXPECTED_FRAME_STEP",
    "HEALTHY",
    "HEALTH_UNKNOWN",
    "HEALTH_INVALID",
    "HEALTH_FRAME_GAP",
    "HEALTH_FRAME_NON_MONOTONIC",
    "HEALTH_FRAME_MISSING",
    "HEALTH_SIM_TIME_INVALID",
    "HEALTH_RESPONSE_MISSING",
    "HEALTH_ASSOCIATION_INVALID",
    "TELEMETRY_HEALTH_CONTRACT",
    "TelemetryHealth",
    "RECORD_TIMING_CONTRACT",
    "PRODUCTION_TRANSACTION_SCHEMA",
    "attach_production_step",
    "build_command_context",
    "build_command_interval",
    "build_production_pre_state",
    "build_step_telemetry",
    "build_transaction_provenance",
    "capture_response_state",
    "capture_vehicle_configuration",
    "evaluate_step_telemetry_health",
    "record_configuration",
    "read_control_state",
    "read_wheel_steer_raw",
    "resolve_angular_velocity_rad_s",
    "safe_step_telemetry",
]

SCHEMA_VERSION = "vln.carla.steering_telemetry.v1"

EVIDENCE_CONFIGURATION_ONLY = "CONFIGURATION_ONLY"
EVIDENCE_CONTROL_READBACK = "CONTROL_STATE_READBACK"
EVIDENCE_UNKNOWN = "UNKNOWN"

STATUS_COMPLETE = "COMPLETE"
STATUS_PARTIAL = "PARTIAL"
STATUS_UNAVAILABLE = "UNAVAILABLE"

#: CARLA 0.10 ``ActorSnapshot.get_angular_velocity()`` is backed by
#: ``GetPhysicsAngularVelocityInDegrees()``; the raw values are deg/s.
ANGULAR_VELOCITY_RAW_UNIT = (
    "deg/s (raw CARLA GetPhysicsAngularVelocityInDegrees, no conversion)"
)
ANGULAR_VELOCITY_RAD_S_UNIT = (
    "rad/s (derived from angular_velocity_world_deg_s * pi/180)"
)
#: Historical records labelled the raw deg/s vector as rad/s. This marker is
#: the only accepted evidence that the stored vector must be converted.
LEGACY_ANGULAR_VELOCITY_UNIT = "rad/s (raw CARLA, no conversion)"

#: The production loops issue exactly one ``apply_control``/``tick`` per
#: record, so a healthy response frame advances by exactly this many frames.
EXPECTED_FRAME_STEP = 1

HEALTHY = "HEALTHY"
HEALTH_UNKNOWN = "UNKNOWN"
HEALTH_INVALID = "INVALID"
HEALTH_FRAME_GAP = "FRAME_GAP"
HEALTH_FRAME_NON_MONOTONIC = "FRAME_NON_MONOTONIC"
HEALTH_FRAME_MISSING = "FRAME_MISSING"
HEALTH_SIM_TIME_INVALID = "SIM_TIME_INVALID"
HEALTH_RESPONSE_MISSING = "RESPONSE_MISSING"
HEALTH_ASSOCIATION_INVALID = "ASSOCIATION_INVALID"

#: Explicit required/optional field contract for the experiment fail-closed
#: guard. ``UNKNOWN`` never passes. Missing optional fields are not failures.
TELEMETRY_HEALTH_CONTRACT = {
    "schema_version": "vln.carla.steering_telemetry.health.v1",
    "required_response_state": [
        "status == COMPLETE",
        "frame (integer)",
        "sim_time_s (finite)",
        "transform.x_m / y_m / z_m / yaw_deg (finite)",
        "velocity_world_mps.x / y / z (finite)",
    ],
    "required_command_context": [
        "pre_frame (integer)",
        "pre_sim_time_s (finite)",
        "pre_x_m / pre_y_m / pre_yaw_deg / pre_speed_mps (finite)",
    ],
    "required_command_interval": [
        "interval_start_frame == command_context.pre_frame",
        "interval_end_frame == response_state.frame",
        "interval_sim_seconds finite and > 0",
        "interval_sim_seconds == response sim_time - command-context sim_time",
    ],
    "required_when_experiment": [
        "experiment.experiment_id",
        "experiment.request_id",
        "experiment.session_id",
        "experiment.schedule_digest",
        "experiment.vehicle_configuration_hash",
        "experiment.step_id",
        "experiment.step_index",
        "experiment.tag_status == COMPLETE",
        "command.experiment_step_id == experiment.step_id",
        "command.steer_source == experiment_schedule",
    ],
    "optional_fields": [
        "response_state.acceleration_world_mps2",
        "response_state.angular_velocity_world_deg_s",
        "response_state.angular_velocity_world_rad_s",
        "response_state.transform.pitch_deg / roll_deg",
        "control_state_readback (no independent frame is provided)",
        "wheel_steer_raw (unit stays UNKNOWN)",
        "command_context.route_s_m / cross_track_m / extra",
    ],
    "frame_step": EXPECTED_FRAME_STEP,
    "notes": [
        "UNKNOWN/PARTIAL responses never pass; HEALTHY is never a default.",
        "control_state_readback is CARLA's submitted control, not a physical "
        "wheel angle, and carries no independent frame.",
        "Raw angular velocity is deg/s; rad/s is a separately labelled "
        "derived value.",
    ],
}

#: Which legacy record fields belong to which moment. Copied once per
#: transaction so a reader does not need the handler source to pair fields.
RECORD_TIMING_CONTRACT = {
    "post_tick_legacy_fields": ["t", "x", "y", "yaw_deg", "speed"],
    "pre_tick_legacy_fields": [
        "route_s",
        "cross_track_m",
        "distance_to_slot_m",
        "boundary_clearance_m",
        "obstacle_clearance_m",
        "footprint_inside_bay",
        "corridor_ok",
        "safety_min_hit_m",
    ],
    "legacy_post_tick_source": "independent RPC reads right after the tick",
    "legacy_pre_tick_source": "independent RPC reads used as controller inputs",
    "legacy_speed_definition": "horizontal_xy_mps",
    "note": (
        "Legacy x/y/yaw_deg/speed are post-tick RPC reads; snapshot-anchored "
        "values for the same tick are in response_state. Legacy route_s and "
        "cross_track_m are pre-tick controller inputs, duplicated with explicit "
        "pre_* names in command_context."
    ),
}

_DERIVED_ANALYSIS_BASE = {
    "pairing_convention": (
        "For record k, the command was computed from command_context[k] and "
        "applied to the tick command_interval[k]; the response is "
        "response_state[k]. delta_yaw = wrap(response_state[k].yaw - "
        "command_context[k].pre_yaw). Do NOT pair command[k] with the yaw "
        "change from record k to record k+1."
    ),
    "speed_definition_for_low_speed_filter": (
        "command_context.pre_speed_mps (horizontal_xy_mps)"
    ),
    "low_speed_filter_mps": None,
    "low_speed_filter_status": "not_selected_in_recorder",
    "yaw_wrap": "wrap yaw difference to [-180, 180) degrees",
    "delta_eff_formula": (
        "delta_eff = wrap_rad(post_yaw_rad - pre_yaw_rad); "
        "ratio = abs(delta_eff) / (MAX_STEER_EFF * abs(steer_command))"
    ),
    "quantile_method": None,
    "quantile_method_status": "not_applied_in_recorder",
}


# ---------------------------------------------------------------------------
# Small guarded readers
# ---------------------------------------------------------------------------


def _finite(value: Any) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _finite_int(value: Any) -> Optional[int]:
    number = _finite(value)
    if number is None or not number.is_integer():
        return None
    return int(number)


def _bool(value: Any) -> Optional[bool]:
    return value if isinstance(value, bool) else None


def _actor_id(value: Any) -> Optional[int]:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value if value >= 0 else None
    return _finite_int(value)


def _deg_to_rad_vector(vector: Any) -> Optional[dict]:
    if not isinstance(vector, Mapping):
        return None
    converted = {}
    for key in ("x", "y", "z"):
        value = _finite(vector.get(key))
        converted[key] = None if value is None else _round(math.radians(value))
    if all(value is None for value in converted.values()):
        return None
    return converted


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(value, digits)


def _vector_payload(vector: Any) -> Optional[dict]:
    if vector is None:
        return None
    x = _finite(getattr(vector, "x", None))
    y = _finite(getattr(vector, "y", None))
    z = _finite(getattr(vector, "z", None))
    if x is None and y is None and z is None:
        return None
    return {"x": x, "y": y, "z": z}


def _transform_payload(transform: Any) -> Optional[dict]:
    if transform is None:
        return None
    location = getattr(transform, "location", None)
    rotation = getattr(transform, "rotation", None)
    if location is None and rotation is None:
        return None
    return {
        "x_m": _finite(getattr(location, "x", None)),
        "y_m": _finite(getattr(location, "y", None)),
        "z_m": _finite(getattr(location, "z", None)),
        "yaw_deg": _finite(getattr(rotation, "yaw", None)),
        "pitch_deg": _finite(getattr(rotation, "pitch", None)),
        "roll_deg": _finite(getattr(rotation, "roll", None)),
    }


def _safe_call(target: Any, method: str) -> tuple[Any, Optional[str]]:
    getter = getattr(target, method, None)
    if not callable(getter):
        return None, f"{method}_unavailable"
    try:
        return getter(), None
    except Exception as error:  # telemetry must never fail the run
        return None, f"{method}: {type(error).__name__}: {error}"


def _speed_payload(velocity: Optional[dict]) -> tuple[Optional[float], Optional[float]]:
    if velocity is None:
        return None, None
    x, y, z = velocity.get("x"), velocity.get("y"), velocity.get("z")
    horizontal = None
    if x is not None and y is not None:
        horizontal = _round(math.hypot(x, y))
    speed_3d = None
    if x is not None and y is not None and z is not None:
        speed_3d = _round(math.sqrt(x * x + y * y + z * z))
    return speed_3d, horizontal


# ---------------------------------------------------------------------------
# Snapshot-anchored response state
# ---------------------------------------------------------------------------


def capture_response_state(world: Any, ego: Any) -> dict:
    """Read one post-tick ``WorldSnapshot`` and the ego ``ActorSnapshot``.

    All vehicle state comes from the same snapshot frame. Any missing piece is
    reported as ``None`` with an entry in ``errors``; nothing is inferred from
    a second RPC read.
    """

    payload: dict = {
        "status": STATUS_UNAVAILABLE,
        "source": "WorldSnapshot.find(ego.id)",
        "frame": None,
        "sim_time_s": None,
        "sim_time_definition": "CARLA snapshot timestamp.elapsed_seconds",
        "ego_actor_id": None,
        "ego_actor_id_status": "MISSING",
        "ego_actor_id_source": (
            "ego.id (live CARLA actor id; not a blueprint/type id)"
        ),
        "transform": None,
        "velocity_world_mps": None,
        "speed_3d_mps": None,
        "speed_horizontal_mps": None,
        "angular_velocity_world_deg_s": None,
        "angular_velocity_unit": ANGULAR_VELOCITY_RAW_UNIT,
        "angular_velocity_world_rad_s": None,
        "angular_velocity_rad_s_unit": ANGULAR_VELOCITY_RAD_S_UNIT,
        "angular_velocity_rad_s_source": (
            "derived: angular_velocity_world_deg_s * pi / 180"
        ),
        "acceleration_world_mps2": None,
        "errors": [],
    }
    errors: list[str] = payload["errors"]

    try:
        snapshot = world.get_snapshot() if world is not None else None
    except Exception as error:
        errors.append(f"get_snapshot: {type(error).__name__}: {error}")
        return payload
    if snapshot is None:
        errors.append("world_snapshot_unavailable")
        return payload

    payload["frame"] = _finite_int(getattr(snapshot, "frame", None))
    if payload["frame"] is None:
        errors.append("snapshot_frame_unavailable")

    timestamp = getattr(snapshot, "timestamp", None)
    sim_time = _finite(getattr(timestamp, "elapsed_seconds", None))
    if sim_time is None:
        sim_time = _finite(getattr(snapshot, "elapsed_seconds", None))
    payload["sim_time_s"] = _round(sim_time)
    if sim_time is None:
        errors.append("snapshot_elapsed_seconds_unavailable")

    ego_id = getattr(ego, "id", None)
    payload["ego_actor_id"] = _actor_id(ego_id)
    payload["ego_actor_id_status"] = (
        "AVAILABLE" if payload["ego_actor_id"] is not None else "MISSING"
    )
    if ego_id is None:
        errors.append("ego_id_unavailable")
        payload["status"] = STATUS_PARTIAL
        return payload

    finder = getattr(snapshot, "find", None)
    if not callable(finder):
        errors.append("snapshot_find_unavailable")
        payload["status"] = STATUS_PARTIAL
        return payload
    try:
        actor = finder(ego_id)
    except Exception as error:
        errors.append(f"snapshot.find: {type(error).__name__}: {error}")
        payload["status"] = STATUS_PARTIAL
        return payload
    if actor is None:
        errors.append("actor_not_present_in_snapshot")
        payload["status"] = STATUS_PARTIAL
        return payload

    transform, transform_error = _safe_call(actor, "get_transform")
    velocity, velocity_error = _safe_call(actor, "get_velocity")
    angular, angular_error = _safe_call(actor, "get_angular_velocity")
    acceleration, acceleration_error = _safe_call(actor, "get_acceleration")
    for name, error in (
        ("transform", transform_error),
        ("velocity", velocity_error),
        ("angular_velocity", angular_error),
        ("acceleration", acceleration_error),
    ):
        if error is not None:
            errors.append(error)

    payload["transform"] = _transform_payload(transform)
    payload["velocity_world_mps"] = _vector_payload(velocity)
    payload["angular_velocity_world_deg_s"] = _vector_payload(angular)
    payload["angular_velocity_world_rad_s"] = _deg_to_rad_vector(
        payload["angular_velocity_world_deg_s"]
    )
    payload["acceleration_world_mps2"] = _vector_payload(acceleration)
    speed_3d, speed_horizontal = _speed_payload(payload["velocity_world_mps"])
    payload["speed_3d_mps"] = speed_3d
    payload["speed_horizontal_mps"] = speed_horizontal

    if payload["transform"] is None and payload["velocity_world_mps"] is None:
        payload["status"] = STATUS_UNAVAILABLE
    elif (
        payload["frame"] is not None
        and payload["sim_time_s"] is not None
        and payload["transform"] is not None
        and payload["velocity_world_mps"] is not None
        and not errors
    ):
        payload["status"] = STATUS_COMPLETE
    else:
        payload["status"] = STATUS_PARTIAL
    return payload


def resolve_angular_velocity_rad_s(response_state: Any) -> dict:
    """Return an explicitly sourced rad/s angular velocity, or UNKNOWN.

    New records store the raw CARLA deg/s vector in
    ``angular_velocity_world_deg_s`` and a separately labelled derived rad/s
    vector. Legacy records stored the raw deg/s vector under
    ``angular_velocity_world_rad_s`` with ``LEGACY_ANGULAR_VELOCITY_UNIT``.
    The legacy value is never treated as rad/s; it is converted and labelled.
    Any other unit combination stays UNKNOWN rather than guessing.
    """

    payload = {
        "status": STATUS_UNAVAILABLE,
        "unit": "rad/s",
        "source": None,
        "legacy_interpretation": False,
        "value": None,
    }
    if not isinstance(response_state, Mapping):
        payload["error"] = "response_state_missing_or_not_mapping"
        return payload

    raw_deg = response_state.get("angular_velocity_world_deg_s")
    derived_rad = response_state.get("angular_velocity_world_rad_s")
    unit = response_state.get("angular_velocity_unit")

    if isinstance(raw_deg, Mapping):
        converted = _deg_to_rad_vector(raw_deg)
        if converted is not None and all(
            value is not None for value in converted.values()
        ):
            payload.update(
                {
                    "status": "OK",
                    "source": "angular_velocity_world_deg_s * pi/180",
                    "value": converted,
                }
            )
            return payload
        payload["error"] = "raw_deg_s_vector_invalid"
        return payload

    if isinstance(derived_rad, Mapping):
        if unit == LEGACY_ANGULAR_VELOCITY_UNIT:
            # The legacy label is known to be wrong: the stored vector is the
            # raw deg/s value. Convert explicitly instead of trusting it.
            converted = _deg_to_rad_vector(derived_rad)
            if converted is not None and all(
                value is not None for value in converted.values()
            ):
                payload.update(
                    {
                        "status": "OK",
                        "source": (
                            "legacy angular_velocity_world_rad_s was raw deg/s "
                            "(mislabeled); converted by pi/180"
                        ),
                        "legacy_interpretation": True,
                        "value": converted,
                    }
                )
                return payload
            payload["error"] = "legacy_rad_s_field_vector_invalid"
            return payload
        if unit == ANGULAR_VELOCITY_RAD_S_UNIT:
            values = {
                key: _finite(derived_rad.get(key)) for key in ("x", "y", "z")
            }
            if not all(value is not None for value in values.values()):
                payload["error"] = "derived_rad_s_vector_invalid"
                return payload
            payload.update(
                {
                    "status": "OK",
                    "source": "angular_velocity_world_rad_s (derived at capture)",
                    "value": values,
                }
            )
            return payload
        payload["error"] = "angular_velocity_unit_unknown"
        return payload

    payload["error"] = "angular_velocity_missing"
    return payload


def build_command_context(
    pre_state: Mapping[str, Any],
    *,
    route_s: Optional[float] = None,
    cross_track_m: Optional[float] = None,
    extra: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Describe the pre-tick state the command was computed from.

    ``pre_state`` is the existing handler ``_state`` dict, whose ``speed`` is
    the horizontal XY speed. That definition is stated explicitly here instead
    of being silently mixed with the snapshot's 3D speed.
    """

    payload = {
        "source": "pre_tick_state_reads",
        "pre_frame": _finite_int(pre_state.get("frame")),
        "pre_sim_time_s": _round(_finite(pre_state.get("sim_time"))),
        "pre_x_m": _finite(pre_state.get("x")),
        "pre_y_m": _finite(pre_state.get("y")),
        "pre_z_m": _finite(pre_state.get("z")),
        "pre_yaw_deg": _finite(pre_state.get("yaw_deg")),
        "pre_pitch_deg": _finite(pre_state.get("pitch")),
        "pre_roll_deg": _finite(pre_state.get("roll")),
        "pre_speed_mps": _finite(pre_state.get("speed")),
        "pre_speed_definition": "horizontal_xy_mps",
        "route_s_m": _finite(route_s),
        "cross_track_m": _finite(cross_track_m),
    }
    if extra:
        payload["extra"] = dict(extra)
    return payload


def build_command_interval(
    pre_state: Mapping[str, Any],
    response_state: Mapping[str, Any],
    *,
    command_submission_monotonic_ns: Optional[int] = None,
) -> dict:
    """Describe the tick the command was submitted to, end frame included."""

    start_frame = _finite_int(pre_state.get("frame"))
    end_frame = _finite_int(response_state.get("frame"))
    start_sim = _finite(pre_state.get("sim_time"))
    end_sim = _finite(response_state.get("sim_time_s"))
    interval_seconds = None
    if start_sim is not None and end_sim is not None:
        interval_seconds = _round(end_sim - start_sim)
    return {
        "interval_start_frame": start_frame,
        "interval_start_sim_time_s": _round(start_sim),
        "interval_end_frame": end_frame,
        "interval_end_sim_time_s": _round(end_sim),
        "interval_sim_seconds": interval_seconds,
        "interval_end_source": "response_state.frame (single post-tick snapshot)",
        "command_submitted_before_tick": True,
        "command_submission_monotonic_ns": (
            command_submission_monotonic_ns
            if isinstance(command_submission_monotonic_ns, int)
            else None
        ),
        "pairing_semantics": (
            "The command was computed from the interval start state and applied "
            "to the tick that advanced the world to the interval end frame. "
            "This is the submission interval, not a measured actuator latency."
        ),
    }


# ---------------------------------------------------------------------------
# Control readback
# ---------------------------------------------------------------------------


def read_control_state(ego: Any) -> dict:
    """Read ``Vehicle.get_control()`` after the tick.

    This is the control request CARLA reports back. It is not a physical
    steering angle and cannot prove the actuator reached the requested angle.
    """

    payload: dict = {
        "evidence_level": EVIDENCE_CONTROL_READBACK,
        "source": "Vehicle.get_control() after tick, before next apply_control()",
        "available": False,
        "frame": None,
        "frame_status": "NOT_PROVIDED",
        "frame_source": (
            "Vehicle.get_control() returns a VehicleControl value only; it has "
            "no independent frame identifier"
        ),
        "steer": None,
        "throttle": None,
        "brake": None,
        "reverse": None,
        "hand_brake": None,
        "manual_gear_shift": None,
        "gear": None,
        "steer_unit": "normalized CARLA VehicleControl.steer",
        "throttle_unit": "normalized CARLA VehicleControl.throttle",
        "brake_unit": "normalized CARLA VehicleControl.brake",
        "error": None,
        "note": (
            "CARLA readback of the submitted control request; not the physical "
            "front-wheel angle."
        ),
    }
    getter = getattr(ego, "get_control", None)
    if not callable(getter):
        payload["error"] = "get_control_unavailable"
        return payload
    try:
        control = getter()
    except Exception as error:
        payload["error"] = f"get_control: {type(error).__name__}: {error}"
        return payload
    if control is None:
        payload["error"] = "get_control_returned_none"
        return payload

    steer = _finite(getattr(control, "steer", None))
    throttle = _finite(getattr(control, "throttle", None))
    brake = _finite(getattr(control, "brake", None))
    payload.update(
        {
            "steer": _round(steer),
            "throttle": _round(throttle),
            "brake": _round(brake),
            "reverse": _bool(getattr(control, "reverse", None)),
            "hand_brake": _bool(getattr(control, "hand_brake", None)),
            "manual_gear_shift": _bool(getattr(control, "manual_gear_shift", None)),
            "gear": _finite_int(getattr(control, "gear", None)),
        }
    )
    payload["available"] = any(
        value is not None for value in (steer, throttle, brake)
    )
    if not payload["available"]:
        payload["error"] = "get_control_missing_steer_throttle_brake"
    return payload


# ---------------------------------------------------------------------------
# Raw wheel-angle probes
# ---------------------------------------------------------------------------

_WHEEL_PROBES = ("FL_Wheel", "FR_Wheel")


def _enum_int(locations: Any, name: str) -> Optional[int]:
    member = getattr(locations, name, None)
    if member is None:
        return None
    try:
        return int(member)
    except (TypeError, ValueError):
        return None


def _enum_name_by_value(locations: Any, value: Optional[int]) -> Optional[str]:
    if value is None:
        return None
    mapping = getattr(locations, "values", None)
    if not isinstance(mapping, Mapping):
        return None
    member = mapping.get(value)
    return getattr(member, "name", None) if member is not None else None


def read_wheel_steer_raw(ego: Any, carla_module: Any = None) -> dict:
    """Probe ``get_wheel_steer_angle`` without claiming a physical wheel angle.

    The raw float is stored unmodified. ``unit`` and ``evidence_level`` stay
    UNKNOWN. The probe records the integer enum value actually passed and the
    enum name that value resolves to, because the CARLA 0.10 Python binding
    aliases ``FL_Wheel`` to ``Front_Wheel`` (0) and ``FR_Wheel`` to
    ``Back_Wheel`` (1).
    """

    payload: dict = {
        "evidence_level": EVIDENCE_UNKNOWN,
        "unit": "UNKNOWN",
        "position_binding_verified": False,
        "probes": [],
        "enum_ints": {name: None for name in _WHEEL_PROBES},
        "int_collisions": {},
        "note": (
            "Raw get_wheel_steer_angle return values. Unit, sign convention and "
            "physical wheel assignment are unverified in this task."
        ),
    }
    locations = getattr(carla_module, "VehicleWheelLocation", None)
    if locations is None:
        payload["error"] = "VehicleWheelLocation_unavailable"
        return payload

    getter = getattr(ego, "get_wheel_steer_angle", None)
    for name in _WHEEL_PROBES:
        value = _enum_int(locations, name)
        payload["enum_ints"][name] = value
    for reference in ("Front_Wheel", "Back_Wheel"):
        reference_int = _enum_int(locations, reference)
        for name in _WHEEL_PROBES:
            if (
                payload["enum_ints"][name] is not None
                and reference_int is not None
                and payload["enum_ints"][name] == reference_int
            ):
                payload["int_collisions"].setdefault(name, []).append(reference)

    for name in _WHEEL_PROBES:
        member = getattr(locations, name, None)
        requested_int = payload["enum_ints"][name]
        probe: dict = {
            "requested_name": name,
            "requested_int": requested_int,
            "enum_name_by_value": _enum_name_by_value(locations, requested_int),
            "value": None,
            "status": STATUS_UNAVAILABLE,
            "error": None,
        }
        if member is None:
            probe["error"] = "wheel_location_enum_member_unavailable"
        elif not callable(getter):
            probe["error"] = "get_wheel_steer_angle_unavailable"
        else:
            try:
                raw = getter(member)
            except Exception as error:
                probe["error"] = (
                    f"get_wheel_steer_angle: {type(error).__name__}: {error}"
                )
            else:
                value = _finite(raw)
                if value is None:
                    probe["error"] = "non_finite_wheel_steer_angle"
                else:
                    probe["value"] = value
                    probe["status"] = "READ"
        payload["probes"].append(probe)

    return payload


# ---------------------------------------------------------------------------
# Per-step envelope
# ---------------------------------------------------------------------------


def _unavailable_step_telemetry(error: str) -> dict:
    return {
        "record_kind": "command_step",
        "telemetry_schema_version": SCHEMA_VERSION,
        "command_context": None,
        "command_interval": None,
        "response_state": {
            "status": STATUS_UNAVAILABLE,
            "frame": None,
            "sim_time_s": None,
            "ego_actor_id": None,
            "ego_actor_id_status": "MISSING",
            "transform": None,
            "velocity_world_mps": None,
            "angular_velocity_world_deg_s": None,
            "angular_velocity_unit": ANGULAR_VELOCITY_RAW_UNIT,
            "angular_velocity_world_rad_s": None,
            "angular_velocity_rad_s_unit": ANGULAR_VELOCITY_RAD_S_UNIT,
            "errors": [error],
        },
        "control_state_readback": {
            "evidence_level": EVIDENCE_CONTROL_READBACK,
            "available": False,
            "frame": None,
            "frame_status": "NOT_PROVIDED",
            "frame_source": (
                "Vehicle.get_control() returns a VehicleControl value only; it "
                "has no independent frame identifier"
            ),
            "error": error,
        },
        "wheel_steer_raw": {
            "evidence_level": EVIDENCE_UNKNOWN,
            "unit": "UNKNOWN",
            "probes": [],
            "error": error,
        },
    }


def _build_association(
    *,
    ego: Any,
    response: Mapping[str, Any],
    interval: Mapping[str, Any],
    experiment: Optional[Mapping[str, Any]],
    association_context: Optional[Mapping[str, Any]],
) -> dict:
    context_revision = None
    context_revision_source = "unavailable_to_driver_loop"
    if isinstance(association_context, Mapping):
        raw = association_context.get("context_revision")
        if isinstance(raw, int) and not isinstance(raw, bool) and raw >= 0:
            context_revision = raw
            context_revision_source = (
                "driver trusted context: expected context revision of the "
                "authorizing request"
            )

    tags = experiment if isinstance(experiment, Mapping) else {}
    type_id = getattr(ego, "type_id", None)
    actor_id = response.get("ego_actor_id")
    return {
        "experiment_id": tags.get("experiment_id"),
        "schedule_digest": tags.get("schedule_digest"),
        "request_id": tags.get("request_id"),
        "step_id": tags.get("step_id"),
        "step_index": tags.get("step_index"),
        "session_id": tags.get("session_id"),
        "intent_id": tags.get("intent_id"),
        "binding_digest": tags.get("binding_digest"),
        "vehicle_configuration_hash": tags.get("vehicle_configuration_hash"),
        "context_revision": context_revision,
        "context_revision_source": context_revision_source,
        "command_submission_monotonic_ns": interval.get(
            "command_submission_monotonic_ns"
        ),
        "frame_start": interval.get("interval_start_frame"),
        "frame_end": response.get("frame"),
        "sim_time_start": interval.get("interval_start_sim_time_s"),
        "sim_time_end": interval.get("interval_end_sim_time_s"),
        "vehicle_actor_id": actor_id,
        "vehicle_actor_id_status": (
            "AVAILABLE" if actor_id is not None else "MISSING"
        ),
        "vehicle_actor_id_source": response.get("ego_actor_id_source"),
        "vehicle_type_id": type_id if isinstance(type_id, str) else None,
        "vehicle_type_id_source": (
            "ego.type_id (blueprint/type id; never used as an actor id)"
        ),
        "vehicle_blueprint_id": type_id if isinstance(type_id, str) else None,
        "vehicle_blueprint_id_source": (
            "ego.type_id (blueprint id; separate from vehicle_actor_id)"
        ),
        "association_contract": {
            "direct_observation": [
                "response_state.frame",
                "response_state.sim_time_s",
                "response_state.ego_actor_id",
                "response_state.transform",
                "response_state.velocity_world_mps",
                "command_context.pre_frame / pre_sim_time_s",
            ],
            "derived": [
                "command_interval.interval_* (from command_context + response)",
                "frame_start / frame_end / sim_time_start / sim_time_end",
            ],
            "transaction_context": [
                "experiment_id",
                "schedule_digest",
                "request_id",
                "step_id / step_index",
                "session_id",
                "intent_id",
                "binding_digest",
                "vehicle_configuration_hash",
            ],
            "not_independently_verifiable": [
                "control_state_readback has no independent frame",
            ],
            "control_state_readback_frame": (
                "NOT_PROVIDED: Vehicle.get_control() returns a VehicleControl "
                "value; it has no independent frame identifier"
            ),
        },
    }


def build_step_telemetry(
    *,
    carla_module: Any,
    world: Any,
    ego: Any,
    pre_state: Mapping[str, Any],
    route_s: Optional[float] = None,
    cross_track_m: Optional[float] = None,
    extra_context: Optional[Mapping[str, Any]] = None,
    command_submission_monotonic_ns: Optional[int] = None,
    experiment: Optional[Mapping[str, Any]] = None,
    association_context: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Build the telemetry envelope for one command/tick record.

    This function is intentionally total: any internal failure is converted to
    an UNKNOWN envelope and the control loop continues unchanged.

    ``experiment`` is optional and additive. When present it is copied into the
    record as an ``experiment`` block so the analyzer can group by
    ``experiment_id`` / ``step_id``. When absent the record is byte-compatible
    with the A-02 format (the key is omitted entirely). An ``association``
    block is added only for experiment records; it records the actor id from
    the live ego, the transaction tags, and explicit source/verification notes.
    """

    try:
        response = capture_response_state(world, ego)
        context = build_command_context(
            pre_state,
            route_s=route_s,
            cross_track_m=cross_track_m,
            extra=extra_context,
        )
        interval = build_command_interval(
            pre_state,
            response,
            command_submission_monotonic_ns=command_submission_monotonic_ns,
        )
        readback = read_control_state(ego)
        wheels = read_wheel_steer_raw(ego, carla_module)
        payload = {
            "record_kind": "command_step",
            "telemetry_schema_version": SCHEMA_VERSION,
            "command_context": context,
            "command_interval": interval,
            "response_state": response,
            "control_state_readback": readback,
            "wheel_steer_raw": wheels,
        }
        if experiment is not None:
            payload["experiment"] = dict(experiment)
            payload["association"] = _build_association(
                ego=ego,
                response=response,
                interval=interval,
                experiment=experiment,
                association_context=association_context,
            )
        return payload
    except Exception as error:  # pragma: no cover - defensive
        return _unavailable_step_telemetry(
            f"telemetry_build_exception: {type(error).__name__}: {error}"
        )


def safe_step_telemetry(**kwargs: Any) -> dict:
    """Call :func:`build_step_telemetry` without ever raising.

    The production loops use this wrapper so a future telemetry defect cannot
    turn into a controller exception, a changed command or a skipped safety
    gate. This wrapper is *not* a health check: the experiment guard evaluates
    the returned payload separately before the next schedule command.
    """

    try:
        return build_step_telemetry(**kwargs)
    except Exception as error:  # pragma: no cover - defensive
        return _unavailable_step_telemetry(
            f"telemetry_wrapper_exception: {type(error).__name__}: {error}"
        )


# ---------------------------------------------------------------------------
# Standard production integration
# ---------------------------------------------------------------------------

PRODUCTION_TRANSACTION_SCHEMA = "vln.carla.production_transaction.v1"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _text(value: Any) -> Optional[str]:
    return value if isinstance(value, str) and value.strip() else None


def build_production_pre_state(state: Mapping[str, Any]) -> dict:
    """Map the production handler state onto the recorder pre-state contract.

    The production loops read ``_state_metadata``: ``snapshot_frame`` and
    ``sim_timestamp`` identify the pre-tick snapshot, ``yaw`` is the pre-tick
    heading and ``speed`` is the horizontal XY speed. This function only
    renames fields; it never reads CARLA and never substitutes a default for a
    missing value.
    """

    if not isinstance(state, Mapping):
        return {}
    frame = state.get("snapshot_frame")
    if frame is None:
        frame = state.get("frame")
    sim_time = state.get("sim_timestamp")
    if sim_time is None:
        sim_time = state.get("sim_time")
    if sim_time is None:
        sim_time = state.get("t")
    yaw = state.get("yaw_deg")
    if yaw is None:
        yaw = state.get("yaw")
    return {
        "frame": frame,
        "sim_time": sim_time,
        "x": state.get("x"),
        "y": state.get("y"),
        "z": state.get("z"),
        "yaw_deg": yaw,
        "pitch": state.get("pitch"),
        "roll": state.get("roll"),
        "speed": state.get("speed"),
    }


def build_transaction_provenance(
    *,
    request_id: Any = None,
    intent_id: Any = None,
    session_id: Any = None,
    context_revision: Any = None,
    capability_id: Any = "parking.move",
    stage: Any = None,
    round_index: Any = None,
    direction: Any = None,
    run_id: Any = None,
    vehicle_actor_id: Any = None,
    vehicle_type_id: Any = None,
    source: Any = None,
) -> dict:
    """Describe the normal production transaction that produced a record.

    This is production provenance only. It carries no experiment signer or
    scheduling tag, and nothing here is required for Kernel authorization; the
    values are copied from the already-issued ``ExecutionPermit``.
    """

    revision = (
        context_revision
        if isinstance(context_revision, int)
        and not isinstance(context_revision, bool)
        and context_revision >= 0
        else None
    )
    round_value = (
        round_index
        if isinstance(round_index, int) and not isinstance(round_index, bool)
        else None
    )
    return {
        "schema": PRODUCTION_TRANSACTION_SCHEMA,
        "request_id": _text(request_id),
        "intent_id": _text(intent_id),
        "session_id": _text(session_id),
        "context_revision": revision,
        "capability_id": _text(capability_id),
        "stage": _text(stage),
        "round_index": round_value,
        "direction": _text(direction),
        "run_id": _text(run_id),
        "vehicle_actor_id": _actor_id(vehicle_actor_id),
        "vehicle_type_id": _text(vehicle_type_id),
        "source": _text(source),
        "authorization_path": "agent_kernel_permit",
    }


def _command_field(command: Any, name: str) -> Any:
    if isinstance(command, Mapping):
        return command.get(name)
    return getattr(command, name, None)


def _normalise_command(command: Any) -> dict:
    """Copy the submitted production command into the analyzer contract."""

    steer = _finite(_command_field(command, "steer"))
    throttle = _finite(_command_field(command, "throttle"))
    brake = _finite(_command_field(command, "brake"))
    return {
        "steer": _round(steer),
        "throttle": _round(throttle),
        "brake": _round(brake),
        "reverse": _bool(_command_field(command, "reverse")),
        "hand_brake": _bool(_command_field(command, "hand_brake")),
        "manual_gear_shift": _bool(_command_field(command, "manual_gear_shift")),
        "gear": _finite_int(_command_field(command, "gear")),
        "steer_unit": "normalized CARLA VehicleControl.steer",
        "steer_source": "production_controller",
    }


def attach_production_step(
    record: dict,
    *,
    carla_module: Any,
    world: Any,
    ego: Any,
    pre_state: Mapping[str, Any],
    command: Any,
    transaction: Optional[Mapping[str, Any]] = None,
    stage: Optional[str] = None,
    route_s: Optional[float] = None,
    cross_track_m: Optional[float] = None,
    extra_context: Optional[Mapping[str, Any]] = None,
    command_submission_monotonic_ns: Optional[int] = None,
    captured_utc: Optional[str] = None,
) -> dict:
    """Add the paired telemetry envelope to one production control record.

    The command must already have been submitted and the world already ticked;
    the response state is read from the resulting snapshot. The function never
    raises into the control loop: a failed capture becomes an UNKNOWN envelope
    and the record is still returned unchanged apart from the added keys.
    """

    if not isinstance(record, dict):
        raise TypeError("record must be a dict")
    envelope = safe_step_telemetry(
        carla_module=carla_module,
        world=world,
        ego=ego,
        pre_state=build_production_pre_state(pre_state),
        route_s=route_s,
        cross_track_m=cross_track_m,
        extra_context=extra_context,
        command_submission_monotonic_ns=command_submission_monotonic_ns,
    )
    envelope["command"] = _normalise_command(command)

    provenance = dict(transaction) if isinstance(transaction, Mapping) else {}
    if stage is not None:
        provenance["stage"] = stage
    provenance.setdefault("source", "live CARLA command/tick recorder")
    response = envelope.get("response_state")
    response = response if isinstance(response, Mapping) else {}
    if provenance.get("vehicle_actor_id") is None:
        provenance["vehicle_actor_id"] = response.get("ego_actor_id")
    if provenance.get("vehicle_type_id") is None:
        type_id = getattr(ego, "type_id", None)
        provenance["vehicle_type_id"] = (
            type_id if isinstance(type_id, str) else None
        )
    provenance["captured_utc"] = (
        captured_utc
        if isinstance(captured_utc, str) and captured_utc.strip()
        else _utc_now()
    )
    provenance["capture_source"] = (
        "vln.carla.steering_telemetry.attach_production_step"
    )
    envelope["transaction"] = provenance
    envelope["telemetry_health"] = evaluate_step_telemetry_health(
        envelope, experiment_required=False
    ).to_metadata()
    record.update(envelope)
    return record


# ---------------------------------------------------------------------------
# Experiment fail-closed health contract
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class TelemetryHealth:
    """The verdict for one experiment command step.

    ``healthy`` is true only when every required field is present, valid and
    associable. Unknown or malformed input is never HEALTHY.
    """

    healthy: bool
    status: str
    reasons: tuple[str, ...]
    frame: Optional[int]
    sim_time_s: Optional[float]
    checks: Mapping[str, Any]

    def to_metadata(self) -> dict:
        return {
            "healthy": self.healthy,
            "status": self.status,
            "reasons": list(self.reasons),
            "frame": self.frame,
            "sim_time_s": self.sim_time_s,
            "checks": dict(self.checks),
            "contract": dict(TELEMETRY_HEALTH_CONTRACT),
        }


_HEALTH_PRIORITY = (
    HEALTH_RESPONSE_MISSING,
    HEALTH_UNKNOWN,
    HEALTH_FRAME_MISSING,
    HEALTH_FRAME_NON_MONOTONIC,
    HEALTH_FRAME_GAP,
    HEALTH_SIM_TIME_INVALID,
    HEALTH_ASSOCIATION_INVALID,
    HEALTH_INVALID,
)


def _vector_is_finite(value: Any) -> bool:
    if not isinstance(value, Mapping):
        return False
    return all(_finite(value.get(key)) is not None for key in ("x", "y", "z"))


def _pose_is_valid(value: Any) -> bool:
    if not isinstance(value, Mapping):
        return False
    return all(
        _finite(value.get(key)) is not None
        for key in ("x_m", "y_m", "z_m", "yaw_deg")
    )


def evaluate_step_telemetry_health(
    record: Any,
    *,
    experiment_required: bool,
    previous_frame: Optional[int] = None,
    previous_sim_time_s: Optional[float] = None,
    expected_experiment_id: Optional[str] = None,
    expected_request_id: Optional[str] = None,
    expected_session_id: Optional[str] = None,
    expected_vehicle_configuration_hash: Optional[str] = None,
    expected_step_id: Optional[str] = None,
    expected_frame_step: int = EXPECTED_FRAME_STEP,
) -> TelemetryHealth:
    """Fail-closed health check for one experiment command record.

    This is a pure function and never raises: malformed input returns an
    UNKNOWN verdict. The production Entry/Alignment experiment loops call it
    after the post-tick telemetry is built and before the next schedule
    command is allowed to execute.
    """

    try:
        return _evaluate_step_telemetry_health(
            record,
            experiment_required=experiment_required,
            previous_frame=previous_frame,
            previous_sim_time_s=previous_sim_time_s,
            expected_experiment_id=expected_experiment_id,
            expected_request_id=expected_request_id,
            expected_session_id=expected_session_id,
            expected_vehicle_configuration_hash=(
                expected_vehicle_configuration_hash
            ),
            expected_step_id=expected_step_id,
            expected_frame_step=expected_frame_step,
        )
    except Exception as error:  # pragma: no cover - defensive
        return TelemetryHealth(
            healthy=False,
            status=HEALTH_UNKNOWN,
            reasons=(
                f"health_evaluation_exception: {type(error).__name__}: {error}",
            ),
            frame=None,
            sim_time_s=None,
            checks={},
        )


def _evaluate_step_telemetry_health(
    record: Any,
    *,
    experiment_required: bool,
    previous_frame: Optional[int],
    previous_sim_time_s: Optional[float],
    expected_experiment_id: Optional[str],
    expected_request_id: Optional[str],
    expected_session_id: Optional[str],
    expected_vehicle_configuration_hash: Optional[str],
    expected_step_id: Optional[str],
    expected_frame_step: int,
) -> TelemetryHealth:
    reasons: list[str] = []
    candidates: list[str] = []

    def mark(candidate: str, reason: str) -> None:
        if reason not in reasons:
            reasons.append(reason)
        candidates.append(candidate)

    checks: dict[str, Any] = {
        "response_present": False,
        "response_status_complete": False,
        "frame_present": False,
        "frame_step_ok": False,
        "sim_time_present": False,
        "sim_time_monotonic": False,
        "pose_valid": False,
        "velocity_valid": False,
        "command_context_valid": False,
        "command_interval_valid": False,
        "association_valid": None,
    }

    if not isinstance(record, Mapping):
        mark(HEALTH_UNKNOWN, "record_missing_or_not_mapping")
        return TelemetryHealth(
            healthy=False,
            status=_final_health_status(candidates),
            reasons=tuple(reasons),
            frame=None,
            sim_time_s=None,
            checks=checks,
        )

    response = record.get("response_state")
    if not isinstance(response, Mapping):
        mark(HEALTH_RESPONSE_MISSING, "response_state_missing")
        return TelemetryHealth(
            healthy=False,
            status=_final_health_status(candidates),
            reasons=tuple(reasons),
            frame=None,
            sim_time_s=None,
            checks=checks,
        )
    checks["response_present"] = True

    status_value = response.get("status")
    if status_value == STATUS_UNAVAILABLE:
        mark(HEALTH_UNKNOWN, "telemetry_status_unavailable")
    elif status_value in (None, "UNKNOWN"):
        mark(HEALTH_UNKNOWN, "telemetry_status_unknown")
    elif status_value != STATUS_COMPLETE:
        mark(HEALTH_INVALID, f"telemetry_status_{str(status_value).lower()}")
    else:
        checks["response_status_complete"] = True

    frame = _finite_int(response.get("frame"))
    if frame is None:
        mark(HEALTH_FRAME_MISSING, "response_frame_missing")
    else:
        checks["frame_present"] = True

    sim_time = _finite(response.get("sim_time_s"))
    if sim_time is None:
        mark(HEALTH_SIM_TIME_INVALID, "sim_time_missing_or_non_finite")
    else:
        checks["sim_time_present"] = True

    checks["pose_valid"] = _pose_is_valid(response.get("transform"))
    if not checks["pose_valid"]:
        mark(HEALTH_INVALID, "ego_transform_missing_or_invalid")

    checks["velocity_valid"] = _vector_is_finite(
        response.get("velocity_world_mps")
    )
    if not checks["velocity_valid"]:
        mark(HEALTH_INVALID, "ego_velocity_missing_or_invalid")

    context = record.get("command_context")
    pre_frame = None
    pre_sim_time = None
    if isinstance(context, Mapping):
        pre_frame = _finite_int(context.get("pre_frame"))
        pre_sim_time = _finite(context.get("pre_sim_time_s"))
        checks["command_context_valid"] = (
            pre_frame is not None
            and pre_sim_time is not None
            and _finite(context.get("pre_x_m")) is not None
            and _finite(context.get("pre_y_m")) is not None
            and _finite(context.get("pre_yaw_deg")) is not None
            and _finite(context.get("pre_speed_mps")) is not None
        )
    if not checks["command_context_valid"]:
        mark(HEALTH_INVALID, "command_context_missing_or_invalid")

    interval = record.get("command_interval")
    interval_ok = False
    if isinstance(interval, Mapping):
        start_frame = _finite_int(interval.get("interval_start_frame"))
        end_frame = _finite_int(interval.get("interval_end_frame"))
        interval_sim = _finite(interval.get("interval_sim_seconds"))
        interval_ok = (
            start_frame is not None
            and end_frame is not None
            and interval_sim is not None
            and interval_sim > 0.0
        )
        if interval_ok and frame is not None and end_frame != frame:
            mark(HEALTH_ASSOCIATION_INVALID, "interval_end_frame_mismatch")
            interval_ok = False
        if interval_ok and pre_frame is not None and start_frame != pre_frame:
            mark(HEALTH_ASSOCIATION_INVALID, "interval_start_frame_mismatch")
            interval_ok = False
        if (
            interval_ok
            and pre_sim_time is not None
            and sim_time is not None
            and not math.isclose(
                interval_sim, sim_time - pre_sim_time, abs_tol=1e-6
            )
        ):
            mark(HEALTH_ASSOCIATION_INVALID, "interval_sim_seconds_mismatch")
            interval_ok = False
    if not interval_ok and not any(
        reason in reasons
        for reason in (
            "interval_end_frame_mismatch",
            "interval_start_frame_mismatch",
            "interval_sim_seconds_mismatch",
        )
    ):
        mark(HEALTH_INVALID, "command_interval_missing_or_invalid")
    checks["command_interval_valid"] = interval_ok

    frame_step_ok = frame is not None
    if pre_frame is not None and frame is not None:
        if frame <= pre_frame:
            mark(HEALTH_FRAME_NON_MONOTONIC, "response_frame_not_after_context")
            frame_step_ok = False
        elif frame - pre_frame != expected_frame_step:
            mark(HEALTH_FRAME_GAP, "response_frame_gap_from_context")
            frame_step_ok = False

    prior_frame = None
    prior_sim_time = None
    if previous_frame is not None:
        prior_frame = _finite_int(previous_frame)
        if prior_frame is None:
            mark(HEALTH_INVALID, "previous_frame_invalid")
            frame_step_ok = False
    if previous_sim_time_s is not None:
        prior_sim_time = _finite(previous_sim_time_s)
        if prior_sim_time is None:
            mark(HEALTH_INVALID, "previous_sim_time_invalid")

    if prior_frame is not None and frame is not None:
        if frame <= prior_frame:
            mark(HEALTH_FRAME_NON_MONOTONIC, "response_frame_not_increasing")
            frame_step_ok = False
        elif frame - prior_frame != expected_frame_step:
            mark(HEALTH_FRAME_GAP, "response_frame_gap_from_previous")
            frame_step_ok = False
    checks["frame_step_ok"] = frame_step_ok

    sim_time_ok = sim_time is not None
    if pre_sim_time is not None and sim_time is not None:
        if not sim_time > pre_sim_time:
            mark(HEALTH_SIM_TIME_INVALID, "sim_time_not_after_context")
            sim_time_ok = False
    if prior_sim_time is not None and sim_time is not None:
        if not sim_time > prior_sim_time:
            mark(HEALTH_SIM_TIME_INVALID, "sim_time_not_increasing")
            sim_time_ok = False
    checks["sim_time_monotonic"] = sim_time_ok

    association_ok: Optional[bool] = None
    if experiment_required:
        association_ok = True
        experiment = record.get("experiment")
        if not isinstance(experiment, Mapping):
            mark(HEALTH_ASSOCIATION_INVALID, "experiment_tags_missing")
            association_ok = False
        else:
            if experiment.get("tag_status") != "COMPLETE":
                mark(
                    HEALTH_ASSOCIATION_INVALID,
                    "experiment_tag_status_not_complete",
                )
                association_ok = False
            required = {
                "experiment_id": expected_experiment_id,
                "request_id": expected_request_id,
                "session_id": expected_session_id,
                "schedule_digest": None,
                "vehicle_configuration_hash": (
                    expected_vehicle_configuration_hash
                ),
                "step_id": expected_step_id,
            }
            for key, expected in required.items():
                value = experiment.get(key)
                if not isinstance(value, str) or not value.strip():
                    mark(
                        HEALTH_ASSOCIATION_INVALID,
                        f"experiment_{key}_missing",
                    )
                    association_ok = False
                elif expected is not None and value != expected:
                    mark(
                        HEALTH_ASSOCIATION_INVALID,
                        f"experiment_{key}_mismatch",
                    )
                    association_ok = False
            step_index = experiment.get("step_index")
            if not (
                isinstance(step_index, int)
                and not isinstance(step_index, bool)
                and step_index >= 0
            ):
                mark(
                    HEALTH_ASSOCIATION_INVALID,
                    "experiment_step_index_missing",
                )
                association_ok = False
            command = record.get("command")
            command_step_id = (
                command.get("experiment_step_id")
                if isinstance(command, Mapping)
                else None
            )
            if not isinstance(command_step_id, str) or not command_step_id.strip():
                mark(
                    HEALTH_ASSOCIATION_INVALID,
                    "command_experiment_step_id_missing",
                )
                association_ok = False
            elif (
                expected_step_id is not None
                and command_step_id != expected_step_id
            ):
                mark(
                    HEALTH_ASSOCIATION_INVALID,
                    "command_experiment_step_id_mismatch",
                )
                association_ok = False
            if (
                not isinstance(command, Mapping)
                or command.get("steer_source") != "experiment_schedule"
            ):
                mark(
                    HEALTH_ASSOCIATION_INVALID,
                    "command_steer_source_not_experiment_schedule",
                )
                association_ok = False
    checks["association_valid"] = association_ok

    final_status = _final_health_status(candidates)
    return TelemetryHealth(
        healthy=final_status == HEALTHY,
        status=final_status,
        reasons=tuple(reasons),
        frame=frame,
        sim_time_s=sim_time,
        checks=checks,
    )


def _final_health_status(candidates: list[str]) -> str:
    for candidate in _HEALTH_PRIORITY:
        if candidate in candidates:
            return candidate
    return HEALTHY


# ---------------------------------------------------------------------------
# One-per-execution vehicle/controller configuration
# ---------------------------------------------------------------------------


def _safe_mapping(value: Any) -> Optional[dict]:
    if not isinstance(value, Mapping):
        return None
    try:
        return {str(key): item for key, item in value.items()}
    except Exception:
        return None


def _wheels_payload(physics: Any) -> Optional[list]:
    wheels = getattr(physics, "wheels", None)
    if wheels is None:
        return None
    payload = []
    try:
        iterator = list(wheels)
    except Exception:
        return None
    for index, wheel in enumerate(iterator):
        payload.append(
            {
                "index": index,
                "wheel_index_raw": _finite_int(getattr(wheel, "wheel_index", None)),
                "max_steer_angle_deg": _finite(
                    getattr(wheel, "max_steer_angle", None)
                ),
                "max_steer_angle_unit": "deg (CARLA WheelPhysicsControl)",
                "affected_by_steering": _bool(
                    getattr(wheel, "affected_by_steering", None)
                ),
                "affected_by_brake": _bool(
                    getattr(wheel, "affected_by_brake", None)
                ),
                "affected_by_engine": _bool(
                    getattr(wheel, "affected_by_engine", None)
                ),
                "axle_type_raw": _finite_int(getattr(wheel, "axle_type", None)),
                "wheel_radius_raw": _finite(getattr(wheel, "wheel_radius", None)),
                "wheel_radius_unit": "UNKNOWN",
                "wheel_width_raw": _finite(getattr(wheel, "wheel_width", None)),
                "wheel_width_unit": "UNKNOWN",
                "cornering_stiffness_raw": _finite(
                    getattr(wheel, "cornering_stiffness", None)
                ),
            }
        )
    return payload


def _steering_curve_payload(physics: Any) -> Optional[list]:
    curve = getattr(physics, "steering_curve", None)
    if curve is None:
        return None
    try:
        points = list(curve)
    except Exception:
        return None
    payload = []
    for point in points:
        x = _finite(getattr(point, "x", None))
        y = _finite(getattr(point, "y", None))
        if x is None and y is None:
            continue
        payload.append({"x": x, "y": y, "unit": "UNKNOWN"})
    return payload


def _configuration_hash(configuration: Mapping[str, Any]) -> str:
    encoded = json.dumps(
        configuration,
        sort_keys=True,
        separators=(",", ":"),
        ensure_ascii=False,
        default=str,
    )
    return hashlib.sha256(encoded.encode("utf-8")).hexdigest()


def capture_vehicle_configuration(
    *,
    session: Any,
    ego: Any,
    carla_module: Any = None,
    fixed_dt: Optional[float] = None,
    controller_parameters: Optional[Mapping[str, Any]] = None,
    run_id: Optional[str] = None,
    experiment: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Capture steering-relevant vehicle configuration once per execution.

    This section is ``CONFIGURATION_ONLY``: it is not runtime steering-response
    evidence. Unreadable fields stay ``None`` and are listed in
    ``missing_fields``; no default is substituted for a failed read.
    """

    missing: list[str] = []
    configuration: dict = {}

    type_id = getattr(ego, "type_id", None)
    configuration["vehicle_type_id"] = type_id if isinstance(type_id, str) else None
    if configuration["vehicle_type_id"] is None:
        missing.append("vehicle_type_id")

    attributes = _safe_mapping(getattr(ego, "attributes", None))
    configuration["blueprint_attributes"] = attributes
    if attributes is None:
        missing.append("blueprint_attributes")

    physics_getter = getattr(ego, "get_physics_control", None)
    physics = None
    if callable(physics_getter):
        try:
            physics = physics_getter()
        except Exception as error:
            missing.append(
                f"physics_control ({type(error).__name__}: {error})"
            )
    else:
        missing.append("physics_control")
    if physics is not None:
        wheels = _wheels_payload(physics)
        configuration["physics_control"] = {
            "wheels": wheels,
            "steering_curve": _steering_curve_payload(physics),
            "use_sweep_wheel_collision": _bool(
                getattr(physics, "use_sweep_wheel_collision", None)
            ),
            "mass_raw": _finite(getattr(physics, "mass", None)),
            "mass_unit": "UNKNOWN",
            "drag_coefficient_raw": _finite(
                getattr(physics, "drag_coefficient", None)
            ),
            "drag_coefficient_unit": "UNKNOWN",
        }
        if wheels is None:
            missing.append("physics_control.wheels")
        if configuration["physics_control"]["steering_curve"] is None:
            missing.append("physics_control.steering_curve")

    world = getattr(session, "world", None)
    map_name = None
    if world is not None:
        get_map = getattr(world, "get_map", None)
        if callable(get_map):
            try:
                map_name = getattr(get_map(), "name", None)
            except Exception as error:
                missing.append(f"map_name ({type(error).__name__}: {error})")
    configuration["map_name"] = map_name if isinstance(map_name, str) else None
    if configuration["map_name"] is None and not any(
        item.startswith("map_name") for item in missing
    ):
        missing.append("map_name")

    world_settings = None
    if world is not None:
        get_settings = getattr(world, "get_settings", None)
        if callable(get_settings):
            try:
                settings = get_settings()
            except Exception as error:
                missing.append(
                    f"world_settings ({type(error).__name__}: {error})"
                )
            else:
                world_settings = {
                    "synchronous_mode": _bool(
                        getattr(settings, "synchronous_mode", None)
                    ),
                    "no_rendering_mode": _bool(
                        getattr(settings, "no_rendering_mode", None)
                    ),
                    "fixed_delta_seconds_s": _finite(
                        getattr(settings, "fixed_delta_seconds", None)
                    ),
                    "substepping": _bool(getattr(settings, "substepping", None)),
                    "max_substeps": _finite_int(
                        getattr(settings, "max_substeps", None)
                    ),
                }
    configuration["world_settings"] = world_settings
    if world_settings is None:
        missing.append("world_settings")

    configuration["recorder_configured_fixed_dt_s"] = _finite(fixed_dt)

    carla_version = None
    version_source = None
    if carla_module is not None:
        candidate = getattr(carla_module, "__version__", None)
        if isinstance(candidate, str) and candidate.strip():
            carla_version = candidate.strip()
            version_source = "carla.__version__"
        else:
            filename = getattr(carla_module, "__file__", None)
            if isinstance(filename, str):
                carla_version = filename.rsplit("/", 1)[-1]
                version_source = "carla.__file__ basename (version string unavailable)"
    configuration["carla_version"] = carla_version
    configuration["carla_version_source"] = version_source
    if carla_version is None:
        missing.append("carla_version")

    configuration["controller_parameters"] = (
        dict(controller_parameters) if controller_parameters else None
    )
    if not controller_parameters:
        missing.append("controller_parameters")

    payload = {
        "schema_version": SCHEMA_VERSION,
        "evidence_level": EVIDENCE_CONFIGURATION_ONLY,
        "run_id": run_id if isinstance(run_id, str) and run_id else None,
        "configuration": configuration,
        "configuration_hash": _configuration_hash(configuration),
        "missing_fields": missing,
        "record_timing_contract": dict(RECORD_TIMING_CONTRACT),
        "derived_analysis_contract": {
            **_DERIVED_ANALYSIS_BASE,
            "run_id": run_id if isinstance(run_id, str) and run_id else None,
        },
    }
    actor_id = _actor_id(getattr(ego, "id", None))
    payload["vehicle_actor_id"] = actor_id
    payload["vehicle_actor_id_status"] = (
        "AVAILABLE" if actor_id is not None else "MISSING"
    )
    payload["vehicle_actor_id_source"] = (
        "ego.id (live CARLA actor id; not part of the configuration hash)"
    )
    payload["vehicle_blueprint_id"] = (
        type_id if isinstance(type_id, str) else None
    )
    payload["vehicle_blueprint_id_source"] = (
        "ego.type_id (blueprint/type id; never used as an actor id)"
    )
    if experiment is not None:
        payload["experiment"] = dict(experiment)
    return payload


def record_configuration(
    result: Any,
    *,
    session: Any,
    ego: Any,
    carla_module: Any = None,
    fixed_dt: Optional[float] = None,
    controller_parameters: Optional[Mapping[str, Any]] = None,
    run_id: Optional[str] = None,
    experiment: Optional[Mapping[str, Any]] = None,
) -> Any:
    """Attach the one-per-execution configuration to a handler result.

    The result mapping is returned unchanged apart from the added
    ``steering_telemetry`` key. The Kernel bridge only forwards a fixed
    whitelist to the Host, so this key stays in the transaction evidence and
    never expands the host response.
    """

    if not isinstance(result, dict):
        return result
    try:
        result["steering_telemetry"] = capture_vehicle_configuration(
            session=session,
            ego=ego,
            carla_module=carla_module,
            fixed_dt=fixed_dt,
            controller_parameters=controller_parameters,
            run_id=run_id,
            experiment=experiment,
        )
    except Exception as error:  # pragma: no cover - defensive
        result["steering_telemetry"] = {
            "schema_version": SCHEMA_VERSION,
            "evidence_level": EVIDENCE_CONFIGURATION_ONLY,
            "configuration": None,
            "configuration_hash": None,
            "missing_fields": ["configuration_capture_failed"],
            "error": f"{type(error).__name__}: {error}",
        }
        if experiment is not None:
            result["steering_telemetry"]["experiment"] = dict(experiment)
    return result
