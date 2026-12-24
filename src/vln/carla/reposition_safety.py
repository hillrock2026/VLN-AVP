"""CAP-18.03-08-31: per-tick dynamic safety observation for Restaging.

The Restaging executor historically ran one live ``safety_check`` preflight at
plan start and then relied on the collision sensor, route deviation, static
obstacle points and bay polygon checks during execution.  Those checks cannot
see a dynamic or unmodelled obstacle before contact.

This module adds a real, per-tick observation check that is called from inside
the already-authorized Kernel handler (``_drive_reposition_phase``).  It does
not authorize motion, talk to the Kernel or touch the vehicle control path.
It only observes the live CARLA world through ``session.ray_hit`` /
``session.floor_at`` and returns a fail-closed verdict:

``CLEAR``
    Every expected probe completed with a valid, fresh observation and no
    obstacle/floor constraint was violated.
``BLOCKED``
    A valid observation found an obstacle inside the existing stop envelope
    or inside the required footprint/swept-footprint clearance, or a ground
    probe failed.
``UNKNOWN``
    The pose/command/footprint could not be validated, an expected probe was
    missing/stale, or the observation coverage was incomplete.
``ERROR``
    A raycast/ground probe raised, timed out, returned malformed data, or the
    session lacks the required live observation API.

Only ``CLEAR`` may allow the next control command.  Every other status is
fail-closed and the caller must stop without applying the command.

Distance semantics (kept aligned with the production ``nav01b.safety_check``):

* ``stop_distance_m`` is the existing stop threshold (``1.0`` from
  ``PARKING_STOP_DISTANCE_M``).  The leading reference point is the vehicle
  centre advanced by ``half_length + front_margin`` along the actual travel
  direction (forward or reverse).  A hit whose distance from that point is
  ``< stop_distance_m`` while lying inside the leading corridor is BLOCKED.
* ``obstacle_clearance_m`` is the existing ``0.20 m`` preview obstacle
  clearance.  Every observed hit point must stay at least this far outside
  the current and predicted swept footprint; a point inside the footprint or
  closer than this threshold is BLOCKED.
* Ground probes reuse the existing floor rule (``None`` hole or floor
  ``> max_ground_z`` is BLOCKED).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.route_control import (
    MAX_GROUND_Z,
    MAX_STEER_EFF,
    WHEELBASE,
    wrap_angle,
)

__all__ = [
    "DEFAULT_CORRIDOR_LATERAL_FRACTIONS",
    "DEFAULT_EGO_HULL_MARGIN_M",
    "DEFAULT_FLOOR_PROBE_DEPTH_M",
    "DEFAULT_GROUND_OFFSETS_M",
    "DEFAULT_MAX_OBSERVATION_AGE_S",
    "DEFAULT_ORIGIN_OFFSET_M",
    "DEFAULT_PROBE_DISTANCE_M",
    "DEFAULT_PROBE_TIMEOUT_S",
    "DEFAULT_RADIAL_DIRECTION_COUNT",
    "DEFAULT_RAY_HEIGHTS_M",
    "DEFAULT_STOPPING_DECEL_MPS2",
    "DEFAULT_STOPPING_MARGIN_M",
    "DEFAULT_STOPPING_REACTION_TIME_S",
    "DEFAULT_SWEEP_STEP_M",
    "DEFAULT_UNLABELED_HEIGHT_SPREAD_TOL_M",
    "DEFAULT_UNLABELED_MIN_FRESH_PROBES",
    "DEFAULT_UNLABELED_PROBE_XY_TOL_M",
    "DEFAULT_UNLABELED_REFERENCE_TOL_M",
    "DynamicSafetyResult",
    "EgoCollisionEnvelope",
    "GROUND_EVIDENCE_GROUND",
    "GROUND_EVIDENCE_LEGACY",
    "GROUND_EVIDENCE_NO_HIT",
    "GROUND_EVIDENCE_STRUCTURE",
    "GROUND_EVIDENCE_UNLABELED",
    "GROUND_EVIDENCE_UNKNOWN",
    "GroundObservation",
    "GroundSpec",
    "RayObservation",
    "SAFETY_BLOCKED",
    "SAFETY_CLEAR",
    "SAFETY_ERROR",
    "SAFETY_UNKNOWN",
    "SafetyProbePlan",
    "BeamSpec",
    "build_safety_probe_plan",
    "check_reposition_dynamic_safety",
    "classify_ground_label",
    "evaluate_dynamic_safety",
    "normalize_ground_label",
    "parse_ego_collision_envelope",
    "stopping_extension_for_speed",
]

SAFETY_CLEAR = "CLEAR"
SAFETY_BLOCKED = "BLOCKED"
SAFETY_UNKNOWN = "UNKNOWN"
SAFETY_ERROR = "ERROR"

#: Existing fleet stop threshold; also declared in carla_vln_navigate.
DEFAULT_PROBE_DISTANCE_M = 7.0
DEFAULT_ORIGIN_OFFSET_M = 0.02
#: CAP-37 observed a PhysX hit at the ray origin 1.39 cm outside the live
#: visual-mesh bounding box (bbox extent.y=0.9405 vs hit local y=0.9544).
#: The collision envelope used only for ray-origin placement therefore treats
#: the live actor bounding box as a lower bound and pads it conservatively.
#: This is not a clearance threshold: the 0.20 m obstacle clearance and all
#: BLOCKED/UNKNOWN/ERROR rules are unchanged.
DEFAULT_EGO_HULL_MARGIN_M = 0.03
DEFAULT_REGION_CLEARANCE_M = 0.20
#: Relative to the live ego transform z; covers low, body and above-roof bands.
DEFAULT_RAY_HEIGHTS_M = (0.35, 0.80, 1.25)
#: 16 radial directions = 22.5 degree resolution around the whole footprint.
DEFAULT_RADIAL_DIRECTION_COUNT = 16
#: 9 parallel rays across the full vehicle width in the travel direction:
#: fractions of half_width -> -0.94, -0.705, -0.47, -0.235, 0,
#: +0.235, +0.47, +0.705, +0.94 m (0.235 m spacing).
DEFAULT_CORRIDOR_LATERAL_FRACTIONS = (
    -1.0,
    -0.75,
    -0.5,
    -0.25,
    0.0,
    0.25,
    0.5,
    0.75,
    1.0,
)
#: Ground probes beyond the leading edge (+front margin).
DEFAULT_GROUND_OFFSETS_M = (0.5, 1.5, 2.5)
DEFAULT_SWEEP_STEP_M = 0.25
DEFAULT_MAX_OBSERVATION_AGE_S = 1.5
DEFAULT_PROBE_TIMEOUT_S = 1.0
RAY_HIT_CONSISTENCY_TOL_M = 0.05
#: Matches the existing live ``Session.floor_at`` vertical cast depth.
DEFAULT_FLOOR_PROBE_DEPTH_M = 2.2
#: Kinematic stopping extension beyond the planned action distance.  The same
#: conservative 1.0 m/s^2 deceleration, 0.05 s reaction/update step and 0.04 m
#: margin as the terminal approach stopping-distance law.  At the 0.12 m/s
#: calibration speed this is ~0.053 m, consistent with the existing
#: ``CALIBRATION_STOP_EXTENSION_M = 0.05`` corridor.
DEFAULT_STOPPING_DECEL_MPS2 = 1.0
DEFAULT_STOPPING_REACTION_TIME_S = 0.05
DEFAULT_STOPPING_MARGIN_M = 0.04
GROUND_EVIDENCE_GROUND = "GROUND_CONFIRMED"
GROUND_EVIDENCE_STRUCTURE = "NON_GROUND_STRUCTURE"
GROUND_EVIDENCE_UNLABELED = "UNLABELED"
GROUND_EVIDENCE_UNKNOWN = "UNKNOWN_LABEL"
GROUND_EVIDENCE_LEGACY = "LEGACY_FLOOR_Z_ONLY"
GROUND_EVIDENCE_NO_HIT = "NO_HIT"
#: CARLA ``CityObjectLabel`` names that represent a walkable/drivable ground
#: surface.  Any other recognised label is a non-ground object; an unknown or
#: missing label is never promoted to ground.
GROUND_LABEL_NAMES = frozenset(
    {"ground", "roads", "sidewalks", "terrain", "roadlines"}
)
#: ``CityObjectLabel.NONE`` / id 0 is "no semantic label", not a confirmed
#: object.  It is kept as a separate UNLABELED evidence class and may only be
#: used for floor-height decisions after same-tick local geometric
#: corroboration against the vehicle's current support plane.
UNLABELED_LABEL_NAMES = frozenset({"none"})
NON_GROUND_LABEL_NAMES = frozenset(
    {
        "any",
        "sky",
        "water",
        "bridge",
        "buildings",
        "walls",
        "fences",
        "poles",
        "trafficlight",
        "trafficsigns",
        "vegetation",
        "pedestrians",
        "rider",
        "car",
        "truck",
        "bus",
        "train",
        "motorcycle",
        "bicycle",
        "static",
        "dynamic",
        "other",
        "railtrack",
        "guardrail",
    }
)
# Scoped initial tolerances for UNLABELED geometric corroboration, validated
# against the RUN-03 real CARLA staging observation (pose.z=5.7908,
# probe plane z=5.8012, deviation 0.0104 m, probe dispersion 0.0000 m).
# They are configurable per check/evaluator call and are NOT a universal
# constant for other maps or vehicle mounts: a new scene must re-validate the
# support-plane association before relying on these values.
DEFAULT_UNLABELED_REFERENCE_TOL_M = 0.02
DEFAULT_UNLABELED_HEIGHT_SPREAD_TOL_M = 0.02
DEFAULT_UNLABELED_PROBE_XY_TOL_M = 0.05
DEFAULT_UNLABELED_MIN_FRESH_PROBES = 2
_LABEL_ID_TO_NAME = {
    0: "none",
    1: "roads",
    2: "sidewalks",
    3: "buildings",
    4: "walls",
    5: "fences",
    6: "poles",
    7: "trafficlight",
    8: "trafficsigns",
    9: "vegetation",
    10: "terrain",
    11: "sky",
    12: "pedestrians",
    13: "rider",
    14: "car",
    15: "truck",
    16: "bus",
    17: "train",
    18: "motorcycle",
    19: "bicycle",
    20: "static",
    21: "dynamic",
    22: "other",
    23: "water",
    24: "roadlines",
    25: "ground",
    26: "bridge",
    27: "railtrack",
    28: "guardrail",
    255: "any",
}
_EPS = 1e-9


def stopping_extension_for_speed(
    speed_mps: float,
    *,
    decel_mps2: float = DEFAULT_STOPPING_DECEL_MPS2,
    reaction_time_s: float = DEFAULT_STOPPING_REACTION_TIME_S,
    margin_m: float = DEFAULT_STOPPING_MARGIN_M,
) -> float:
    """Kinematic stopping extension from the current ego speed."""

    speed = _finite(speed_mps, "speed_mps")
    decel = _finite(decel_mps2, "decel_mps2")
    reaction = _finite(reaction_time_s, "reaction_time_s")
    margin = _finite(margin_m, "margin_m")
    if speed < 0.0:
        raise ValueError("speed_mps must be non-negative")
    if decel <= 0.0:
        raise ValueError("decel_mps2 must be positive")
    if reaction < 0.0 or margin < 0.0:
        raise ValueError("reaction_time_s and margin_m must be non-negative")
    return speed * speed / (2.0 * decel) + speed * reaction + margin


def normalize_ground_label(
    label: Any,
) -> tuple[Optional[str], Optional[int]]:
    """Return ``(normalized_name, carla_label_id)`` from a CARLA label value."""

    if label is None or isinstance(label, bool):
        return None, None
    label_id: Optional[int] = None
    name: Optional[str] = None
    raw_value = getattr(label, "value", None)
    if isinstance(raw_value, int) and not isinstance(raw_value, bool):
        label_id = int(raw_value)
    try:
        if isinstance(label, int) and not isinstance(label, bool):
            label_id = int(label)
        else:
            label_id_candidate = int(label)
            if 0 <= label_id_candidate <= 255:
                label_id = label_id_candidate
    except (TypeError, ValueError, OverflowError):
        label_id = label_id
    if isinstance(label, str):
        text = label.strip()
    else:
        enum_name = getattr(label, "name", None)
        text = str(enum_name if enum_name is not None else label).strip()
    if text:
        name = text.split(".")[-1].strip().lower()
        if name.isdigit():
            numeric = int(name)
            name = _LABEL_ID_TO_NAME.get(numeric)
            if label_id is None:
                label_id = numeric
    if name is None and label_id is not None:
        name = _LABEL_ID_TO_NAME.get(label_id)
    if name is None:
        return None, label_id
    if label_id is None:
        for candidate_id, candidate_name in _LABEL_ID_TO_NAME.items():
            if candidate_name == name:
                label_id = candidate_id
                break
    return name, label_id


def classify_ground_label(label: Any) -> tuple[str, bool, Optional[str], Optional[int]]:
    """Classify a vertical ground-probe hit label.

    Returns ``(ground_evidence_status, hit_is_ground, label_name, label_id)``.
    Only labels in :data:`GROUND_LABEL_NAMES` are accepted as ground.  A
    recognised non-ground object is ``NON_GROUND_STRUCTURE``; CARLA
    ``CityObjectLabel.NONE`` (id 0) is the separate ``UNLABELED`` evidence
    class and is not ground by itself; a missing or unrecognised label is
    ``UNKNOWN_LABEL``.  All non-ground classes stay fail-closed in the
    evaluator.
    """

    name, label_id = normalize_ground_label(label)
    if name is None:
        return GROUND_EVIDENCE_UNKNOWN, False, None, label_id
    if name in GROUND_LABEL_NAMES:
        return GROUND_EVIDENCE_GROUND, True, name, label_id
    if name in UNLABELED_LABEL_NAMES:
        return GROUND_EVIDENCE_UNLABELED, False, name, label_id
    if name in NON_GROUND_LABEL_NAMES:
        return GROUND_EVIDENCE_STRUCTURE, False, name, label_id
    return GROUND_EVIDENCE_UNKNOWN, False, name, label_id


def _finite_number(value: Any) -> bool:
    return type(value) in (int, float) and math.isfinite(float(value))


def _finite(value: Any, name: str) -> float:
    if not _finite_number(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


@dataclass(frozen=True)
class SafetyPose:
    x: float
    y: float
    z: float
    yaw_rad: float
    speed_mps: float

    def to_metadata(self) -> dict:
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "z": round(self.z, 4),
            "yaw_deg": round(math.degrees(self.yaw_rad), 4),
            "yaw_rad": round(self.yaw_rad, 9),
            "speed_mps": round(self.speed_mps, 4),
        }


@dataclass(frozen=True)
class BeamSpec:
    ray_id: str
    kind: str
    origin: tuple[float, float, float]
    end: tuple[float, float, float]
    direction_deg: float
    height_m: float
    origin_offset_m: float

    def to_metadata(self) -> dict:
        return {
            "ray_id": self.ray_id,
            "kind": self.kind,
            "origin": [round(v, 4) for v in self.origin],
            "end": [round(v, 4) for v in self.end],
            "direction_deg": round(self.direction_deg, 3),
            "height_m": round(self.height_m, 3),
            "origin_offset_m": round(self.origin_offset_m, 3),
        }


@dataclass(frozen=True)
class GroundSpec:
    probe_id: str
    x: float
    y: float
    predicted_distance_m: Optional[float] = None
    predicted_yaw_rad: Optional[float] = None
    probe_offset_m: Optional[float] = None

    def to_metadata(self) -> dict:
        return {
            "probe_id": self.probe_id,
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "predicted_distance_m": (
                None
                if self.predicted_distance_m is None
                else round(self.predicted_distance_m, 4)
            ),
            "predicted_yaw_deg": (
                None
                if self.predicted_yaw_rad is None
                else round(math.degrees(self.predicted_yaw_rad), 4)
            ),
            "probe_offset_m": (
                None
                if self.probe_offset_m is None
                else round(self.probe_offset_m, 4)
            ),
        }


@dataclass(frozen=True)
class SafetyProbePlan:
    pose: SafetyPose
    footprint_half_length_m: float
    footprint_half_width_m: float
    front_margin_m: float
    command_steer: float
    command_reverse: bool
    travel_direction: tuple[float, float]
    motion_heading_rad: float
    sweep_poses: tuple[tuple[float, float, float], ...]
    beams: tuple[BeamSpec, ...]
    grounds: tuple[GroundSpec, ...]
    probe_distance_m: float
    origin_offset_m: float
    sweep_horizon_m: float
    heights_m: tuple[float, ...]
    radial_directions_deg: tuple[float, ...]
    corridor_lateral_offsets_m: tuple[float, ...]
    ground_offsets_m: tuple[float, ...]
    phase_index: Optional[int] = None
    direction: Optional[str] = None
    origin_envelope_xy_m: Optional[tuple[float, float, float, float]] = None
    ego_hull_margin_m: Optional[float] = None
    action_distance_m: Optional[float] = None
    stopping_extension_m: Optional[float] = None
    action_reachable_distance_m: Optional[float] = None
    ground_probe_mode: str = "route_preview"

    @property
    def expected_ray_ids(self) -> tuple[str, ...]:
        return tuple(beam.ray_id for beam in self.beams)

    @property
    def expected_ground_ids(self) -> tuple[str, ...]:
        return tuple(ground.probe_id for ground in self.grounds)


@dataclass(frozen=True)
class RayObservation:
    ray_id: str
    status: str = "OK"
    hit: Optional[tuple[float, float, float]] = None
    captured_monotonic_s: Optional[float] = None
    error: Optional[str] = None

    def to_metadata(self) -> dict:
        payload = {
            "ray_id": self.ray_id,
            "status": self.status,
            "hit": None
            if self.hit is None
            else [round(float(v), 4) for v in self.hit],
            "captured_monotonic_s": (
                None
                if self.captured_monotonic_s is None
                else round(float(self.captured_monotonic_s), 6)
            ),
            "error": self.error,
        }
        return payload


@dataclass(frozen=True)
class GroundObservation:
    probe_id: str
    status: str = "OK"
    floor_z: Optional[float] = None
    captured_monotonic_s: Optional[float] = None
    error: Optional[str] = None
    hit: Optional[tuple[float, float, float]] = None
    hit_z: Optional[float] = None
    hit_label: Optional[str] = None
    hit_label_id: Optional[int] = None
    hit_actor_id: Optional[int] = None
    hit_actor_type: Optional[str] = None
    hit_normal: Optional[tuple[float, float, float]] = None
    hit_is_ground: Optional[bool] = None
    ground_evidence_status: Optional[str] = None
    ray_origin: Optional[tuple[float, float, float]] = None
    ray_endpoint: Optional[tuple[float, float, float]] = None
    captured_utc: Optional[str] = None

    def to_metadata(self) -> dict:
        return {
            "probe_id": self.probe_id,
            "status": self.status,
            "floor_z": None if self.floor_z is None else round(float(self.floor_z), 4),
            "captured_monotonic_s": (
                None
                if self.captured_monotonic_s is None
                else round(float(self.captured_monotonic_s), 6)
            ),
            "capture_timestamp_utc": self.captured_utc,
            "error": self.error,
            "hit_position": (
                None
                if self.hit is None
                else [round(float(v), 4) for v in self.hit]
            ),
            "hit_z": (
                None if self.hit_z is None else round(float(self.hit_z), 4)
            ),
            "hit_label": self.hit_label,
            "hit_label_id": self.hit_label_id,
            "hit_actor_id": self.hit_actor_id,
            "hit_actor_type": self.hit_actor_type,
            "hit_normal": (
                None
                if self.hit_normal is None
                else [round(float(v), 4) for v in self.hit_normal]
            ),
            "hit_is_ground": self.hit_is_ground,
            "ground_evidence_status": self.ground_evidence_status,
            "ray_origin": (
                None
                if self.ray_origin is None
                else [round(float(v), 4) for v in self.ray_origin]
            ),
            "ray_endpoint": (
                None
                if self.ray_endpoint is None
                else [round(float(v), 4) for v in self.ray_endpoint]
            ),
        }


@dataclass(frozen=True)
class DynamicSafetyResult:
    status: str
    reason_code: str
    reasons: tuple[str, ...]
    metadata: Mapping[str, Any]

    @property
    def ok(self) -> bool:
        return self.status == SAFETY_CLEAR

    def to_metadata(self) -> dict:
        return {
            "status": self.status,
            "reason_code": self.reason_code,
            "reasons": list(self.reasons),
            **dict(self.metadata),
        }


def _parse_state(state: Any) -> SafetyPose:
    if not isinstance(state, Mapping):
        raise ValueError("current_state_missing")
    x = _finite(state.get("x"), "x")
    y = _finite(state.get("y"), "y")
    z = _finite(state.get("z"), "z")
    yaw = _finite(state.get("yaw_rad"), "yaw_rad")
    speed = _finite(state.get("speed"), "speed")
    if speed < 0.0:
        raise ValueError("speed_mps_negative")
    return SafetyPose(x=x, y=y, z=z, yaw_rad=yaw, speed_mps=speed)


def _parse_footprint(footprint: Any) -> tuple[float, float, float]:
    half_length = _finite(
        getattr(footprint, "half_length", None), "footprint.half_length"
    )
    half_width = _finite(
        getattr(footprint, "half_width", None), "footprint.half_width"
    )
    front_margin = _finite(
        getattr(footprint, "front_margin", None), "footprint.front_margin"
    )
    if half_length <= 0.0 or half_width <= 0.0 or front_margin < 0.0:
        raise ValueError("footprint_invalid")
    return half_length, half_width, front_margin


def _parse_command(command: Any) -> tuple[float, bool]:
    steer = _finite(getattr(command, "steer", None), "command.steer")
    reverse = getattr(command, "reverse", None)
    if type(reverse) is not bool:
        raise ValueError("command.reverse_invalid")
    return steer, reverse


def _read_xyz(value: Any, name: str) -> tuple[float, float, float]:
    if value is None:
        raise ValueError(f"{name}_missing")
    if isinstance(value, Mapping):
        components = (value.get("x"), value.get("y"), value.get("z"))
    else:
        components = (
            getattr(value, "x", None),
            getattr(value, "y", None),
            getattr(value, "z", None),
        )
    return tuple(
        _finite(component, f"{name}.{axis}")
        for axis, component in zip(("x", "y", "z"), components)
    )


def _read_pyr(value: Any, name: str) -> tuple[float, float, float]:
    if value is None:
        raise ValueError(f"{name}_missing")
    if isinstance(value, Mapping):
        components = (
            value.get("pitch"),
            value.get("yaw"),
            value.get("roll"),
        )
    else:
        components = (
            getattr(value, "pitch", None),
            getattr(value, "yaw", None),
            getattr(value, "roll", None),
        )
    return tuple(
        _finite(component, f"{name}.{axis}")
        for axis, component in zip(("pitch", "yaw", "roll"), components)
    )


@dataclass(frozen=True)
class EgoCollisionEnvelope:
    """Conservative actor-local XY envelope used ONLY for probe origins."""

    bbox_location_m: tuple[float, float, float]
    bbox_rotation_deg: tuple[float, float, float]
    bbox_half_extent_m: tuple[float, float, float]
    hull_margin_m: float
    local_x_min_m: float
    local_x_max_m: float
    local_y_min_m: float
    local_y_max_m: float

    def to_metadata(self) -> dict:
        return {
            "bbox_location_m": [round(v, 6) for v in self.bbox_location_m],
            "bbox_rotation_deg": [
                round(v, 6) for v in self.bbox_rotation_deg
            ],
            "bbox_half_extent_m": [
                round(v, 6) for v in self.bbox_half_extent_m
            ],
            "hull_margin_m": round(self.hull_margin_m, 6),
            "local_xy_bounds_m": [
                round(self.local_x_min_m, 6),
                round(self.local_x_max_m, 6),
                round(self.local_y_min_m, 6),
                round(self.local_y_max_m, 6),
            ],
        }


def parse_ego_collision_envelope(
    raw: Any,
    *,
    hull_margin_m: float = DEFAULT_EGO_HULL_MARGIN_M,
) -> EgoCollisionEnvelope:
    """Validate live ego bounding-box geometry and build the origin envelope."""

    margin = _finite(hull_margin_m, "ego_hull_margin_m")
    if margin < 0.0:
        raise ValueError("ego_hull_margin_m must be non-negative")
    if raw is None:
        raise ValueError("ego_geometry_unavailable")
    if isinstance(raw, Mapping):
        location_value = raw.get("location")
        rotation_value = raw.get(
            "rotation_deg", raw.get("rotation")
        )
        extent_value = raw.get("extent")
    else:
        location_value = getattr(raw, "location", None)
        rotation_value = getattr(raw, "rotation", None)
        extent_value = getattr(raw, "extent", None)
    location = _read_xyz(location_value, "ego_geometry.location")
    rotation = _read_pyr(rotation_value, "ego_geometry.rotation")
    extent = _read_xyz(extent_value, "ego_geometry.extent")
    if any(value <= 0.0 for value in extent):
        raise ValueError("ego_geometry.extent must be positive")
    padded = tuple(value + margin for value in extent)

    # Exact axis-aligned extents of the rotated box projected onto actor XY:
    # corners are symmetric, so |R| @ extent gives the half-widths.
    yaw, pitch, roll = (
        math.radians(rotation[1]),
        math.radians(rotation[0]),
        math.radians(rotation[2]),
    )
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    matrix = (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )
    half_x = sum(abs(matrix[0][j]) * padded[j] for j in range(3))
    half_y = sum(abs(matrix[1][j]) * padded[j] for j in range(3))
    if not (math.isfinite(half_x) and math.isfinite(half_y)):
        raise ValueError("ego_geometry_envelope_nonfinite")
    x_min = location[0] - half_x
    x_max = location[0] + half_x
    y_min = location[1] - half_y
    y_max = location[1] + half_y
    if not (x_min < 0.0 < x_max and y_min < 0.0 < y_max):
        raise ValueError("ego_envelope_does_not_contain_actor_origin")
    return EgoCollisionEnvelope(
        bbox_location_m=location,
        bbox_rotation_deg=rotation,
        bbox_half_extent_m=extent,
        hull_margin_m=margin,
        local_x_min_m=x_min,
        local_x_max_m=x_max,
        local_y_min_m=y_min,
        local_y_max_m=y_max,
    )


def _envelope_exit_distance(
    envelope: EgoCollisionEnvelope,
    local_dir_x: float,
    local_dir_y: float,
) -> float:
    eps = 1e-12
    candidates: list[float] = []
    if local_dir_x > eps:
        candidates.append(envelope.local_x_max_m / local_dir_x)
    elif local_dir_x < -eps:
        candidates.append(envelope.local_x_min_m / local_dir_x)
    if local_dir_y > eps:
        candidates.append(envelope.local_y_max_m / local_dir_y)
    elif local_dir_y < -eps:
        candidates.append(envelope.local_y_min_m / local_dir_y)
    if not candidates:
        raise ValueError("ego_envelope_ray_direction_invalid")
    distance = min(candidates)
    if not math.isfinite(distance) or distance <= 0.0:
        raise ValueError("ego_envelope_ray_exit_nonpositive")
    return distance


def _arc_pose(
    pose: SafetyPose,
    *,
    travel_direction: tuple[float, float],
    kappa: float,
    distance_m: float,
) -> tuple[float, float, float]:
    """Integrate the constant-curvature preview from the current pose."""

    if abs(kappa) <= 1e-9:
        x = pose.x + travel_direction[0] * distance_m
        y = pose.y + travel_direction[1] * distance_m
        return x, y, pose.yaw_rad
    motion_heading = math.atan2(travel_direction[1], travel_direction[0])
    phi = motion_heading + kappa * distance_m
    x = pose.x + (math.sin(phi) - math.sin(motion_heading)) / kappa
    y = pose.y - (math.cos(phi) - math.cos(motion_heading)) / kappa
    yaw = wrap_angle(pose.yaw_rad + kappa * distance_m)
    return x, y, yaw


def build_safety_probe_plan(
    *,
    pose: SafetyPose,
    footprint: Any,
    command_steer: float,
    command_reverse: bool,
    stop_distance_m: float,
    probe_distance_m: float = DEFAULT_PROBE_DISTANCE_M,
    ray_heights_m: Sequence[float] = DEFAULT_RAY_HEIGHTS_M,
    radial_direction_count: int = DEFAULT_RADIAL_DIRECTION_COUNT,
    corridor_lateral_fractions: Sequence[float] = DEFAULT_CORRIDOR_LATERAL_FRACTIONS,
    ground_offsets_m: Sequence[float] = DEFAULT_GROUND_OFFSETS_M,
    origin_offset_m: float = DEFAULT_ORIGIN_OFFSET_M,
    sweep_step_m: float = DEFAULT_SWEEP_STEP_M,
    phase_index: Optional[int] = None,
    direction: Optional[str] = None,
    ego_geometry: Any = None,
    ego_hull_margin_m: float = DEFAULT_EGO_HULL_MARGIN_M,
    action_distance_m: Optional[float] = None,
    stopping_extension_m: Optional[float] = None,
) -> SafetyProbePlan:
    """Build the deterministic per-tick footprint/radial/corridor probe plan.

    When ``ego_geometry`` is supplied (the live CARLA actor bounding box), ray
    origins are placed outside the padded collision envelope derived from that
    real geometry.  The footprint used for the 0.20 m clearance decision is
    unchanged.

    When ``action_distance_m`` is supplied (the actual planned travel distance
    of the current action, e.g. the remaining distance of an authorized
    calibration step), ground probes are predicted only over the reachable
    horizon ``action_distance_m + stopping_extension_m`` along the real steered
    motion.  ``stopping_extension_m`` defaults to the kinematic stopping
    extension from the current ego speed.  Without ``action_distance_m`` the
    historical route-level preview is preserved unchanged.
    """

    if type(command_reverse) is not bool:
        raise ValueError("command.reverse_invalid")
    steer = _finite(command_steer, "command_steer")
    stop_distance = _finite(stop_distance_m, "stop_distance_m")
    if stop_distance <= 0.0:
        raise ValueError("stop_distance_m must be positive")
    probe_distance = _finite(probe_distance_m, "probe_distance_m")
    if probe_distance <= 0.0:
        raise ValueError("probe_distance_m must be positive")
    origin_offset = _finite(origin_offset_m, "origin_offset_m")
    if origin_offset < 0.0:
        raise ValueError("origin_offset_m must be non-negative")
    sweep_step = _finite(sweep_step_m, "sweep_step_m")
    if sweep_step <= 0.0:
        raise ValueError("sweep_step_m must be positive")
    half_length, half_width, front_margin = _parse_footprint(footprint)
    heights = tuple(
        _finite(value, "ray_height") for value in ray_heights_m
    )
    if not heights or any(value < 0.0 for value in heights):
        raise ValueError("ray_heights_m must be non-empty non-negative numbers")
    if type(radial_direction_count) is not int or radial_direction_count < 4:
        raise ValueError("radial_direction_count must be an int >= 4")
    fractions = tuple(
        _finite(value, "corridor_lateral_fraction")
        for value in corridor_lateral_fractions
    )
    if not fractions or any(abs(value) > 1.0 + 1e-9 for value in fractions):
        raise ValueError("corridor fractions must be within [-1, 1]")
    offsets = tuple(
        _finite(value, "ground_offset") for value in ground_offsets_m
    )
    if not offsets or any(value <= 0.0 for value in offsets):
        raise ValueError("ground_offsets_m must be positive")
    action_distance: Optional[float] = None
    if action_distance_m is not None:
        action_distance = _finite(action_distance_m, "action_distance_m")
        if action_distance < 0.0:
            raise ValueError("action_distance_m must be non-negative")
    stopping_extension: Optional[float] = None
    if stopping_extension_m is not None:
        if action_distance is None:
            raise ValueError("stopping_extension_m requires action_distance_m")
        stopping_extension = _finite(
            stopping_extension_m, "stopping_extension_m"
        )
        if stopping_extension < 0.0:
            raise ValueError("stopping_extension_m must be non-negative")
    elif action_distance is not None:
        stopping_extension = stopping_extension_for_speed(pose.speed_mps)
    action_reachable: Optional[float] = None
    ground_probe_mode = "route_preview"
    if action_distance is not None:
        assert stopping_extension is not None
        action_reachable = action_distance + stopping_extension
        if action_reachable <= 0.0:
            raise ValueError("action_reachable_distance_nonpositive")
        ground_probe_mode = "action_reachable"

    sign = -1.0 if command_reverse else 1.0
    forward = (math.cos(pose.yaw_rad), math.sin(pose.yaw_rad))
    travel = (sign * forward[0], sign * forward[1])
    left = (-forward[1], forward[0])
    motion_heading = math.atan2(travel[1], travel[0])
    envelope = (
        None
        if ego_geometry is None
        else parse_ego_collision_envelope(
            ego_geometry, hull_margin_m=ego_hull_margin_m
        )
    )

    # Current authorized steering command -> short kinematic sweep preview.
    wheel_angle = max(-MAX_STEER_EFF, min(MAX_STEER_EFF, steer * MAX_STEER_EFF))
    kappa = sign * math.tan(wheel_angle) / WHEELBASE
    sweep_poses: list[tuple[float, float, float]] = []
    steps = max(1, int(math.ceil(stop_distance / sweep_step)))
    for index in range(steps + 1):
        distance = min(stop_distance, index * sweep_step) if index < steps else stop_distance
        x, y, yaw = _arc_pose(
            pose,
            travel_direction=travel,
            kappa=kappa,
            distance_m=distance,
        )
        sweep_poses.append((x, y, yaw))

    def _boundary_distance(direction_x: float, direction_y: float) -> float:
        local_x = direction_x * math.cos(pose.yaw_rad) + direction_y * math.sin(pose.yaw_rad)
        local_y = -direction_x * math.sin(pose.yaw_rad) + direction_y * math.cos(pose.yaw_rad)
        candidates = []
        if abs(local_x) > 1e-12:
            candidates.append(half_length / abs(local_x))
        if abs(local_y) > 1e-12:
            candidates.append(half_width / abs(local_y))
        if not candidates:
            return 0.0
        return min(candidates)

    beams: list[BeamSpec] = []
    directions_deg: list[float] = []
    for index in range(radial_direction_count):
        angle = 2.0 * math.pi * index / float(radial_direction_count)
        dx, dy = math.cos(angle), math.sin(angle)
        if envelope is not None:
            ldx = dx * math.cos(pose.yaw_rad) + dy * math.sin(pose.yaw_rad)
            ldy = -dx * math.sin(pose.yaw_rad) + dy * math.cos(pose.yaw_rad)
            boundary = _envelope_exit_distance(envelope, ldx, ldy)
        else:
            boundary = _boundary_distance(dx, dy)
        sx = pose.x + dx * (boundary + origin_offset)
        sy = pose.y + dy * (boundary + origin_offset)
        ex = sx + dx * probe_distance
        ey = sy + dy * probe_distance
        directions_deg.append(math.degrees(angle))
        for height_index, height in enumerate(heights):
            beams.append(
                BeamSpec(
                    ray_id=f"radial_{index:02d}_h{height_index}",
                    kind="radial",
                    origin=(sx, sy, pose.z + height),
                    end=(ex, ey, pose.z + height),
                    direction_deg=math.degrees(angle),
                    height_m=height,
                    origin_offset_m=origin_offset,
                )
            )

    # Full vehicle width corridor in the actual travel direction (forward or
    # reverse leading edge), exact motion direction even when yaw is off-grid.
    if envelope is not None:
        lead_extent = (
            envelope.local_x_max_m if sign > 0.0 else -envelope.local_x_min_m
        )
    else:
        lead_extent = half_length
    edge_center_x = pose.x + travel[0] * lead_extent
    edge_center_y = pose.y + travel[1] * lead_extent
    lateral_offsets_m: list[float] = []
    for lateral_index, fraction in enumerate(fractions):
        lateral_m = fraction * half_width
        lateral_offsets_m.append(lateral_m)
        ox = edge_center_x + left[0] * lateral_m + travel[0] * origin_offset
        oy = edge_center_y + left[1] * lateral_m + travel[1] * origin_offset
        ex = ox + travel[0] * probe_distance
        ey = oy + travel[1] * probe_distance
        for height_index, height in enumerate(heights):
            beams.append(
                BeamSpec(
                    ray_id=f"corridor_{lateral_index:02d}_h{height_index}",
                    kind="corridor",
                    origin=(ox, oy, pose.z + height),
                    end=(ex, ey, pose.z + height),
                    direction_deg=math.degrees(motion_heading),
                    height_m=height,
                    origin_offset_m=origin_offset,
                )
            )

    grounds: list[GroundSpec] = []
    if action_reachable is None:
        for index, offset in enumerate(offsets):
            distance = half_length + front_margin + offset
            gx, gy, gyaw = _arc_pose(
                pose,
                travel_direction=travel,
                kappa=kappa,
                distance_m=distance,
            )
            grounds.append(
                GroundSpec(
                    probe_id=f"ground_{index:02d}",
                    x=gx,
                    y=gy,
                    predicted_distance_m=distance,
                    predicted_yaw_rad=gyaw,
                    probe_offset_m=offset,
                )
            )
    else:
        # Scale the lookahead offsets into the actually reachable motion
        # horizon.  Curvature is integrated only over the real motion offset,
        # never over the vehicle's body length or the full route preview.
        max_offset = max(offsets)
        scale = min(1.0, action_reachable / max_offset)
        leading_extent = half_length + front_margin
        for index, offset in enumerate(offsets):
            effective_offset = offset * scale
            px, py, pyaw = _arc_pose(
                pose,
                travel_direction=travel,
                kappa=kappa,
                distance_m=effective_offset,
            )
            heading_after = motion_heading + kappa * effective_offset
            gx = px + math.cos(heading_after) * leading_extent
            gy = py + math.sin(heading_after) * leading_extent
            grounds.append(
                GroundSpec(
                    probe_id=f"ground_{index:02d}",
                    x=gx,
                    y=gy,
                    predicted_distance_m=leading_extent + effective_offset,
                    predicted_yaw_rad=pyaw,
                    probe_offset_m=effective_offset,
                )
            )

    return SafetyProbePlan(
        pose=pose,
        footprint_half_length_m=half_length,
        footprint_half_width_m=half_width,
        front_margin_m=front_margin,
        command_steer=steer,
        command_reverse=command_reverse,
        travel_direction=travel,
        motion_heading_rad=motion_heading,
        sweep_poses=tuple(sweep_poses),
        beams=tuple(beams),
        grounds=tuple(grounds),
        probe_distance_m=probe_distance,
        origin_offset_m=origin_offset,
        sweep_horizon_m=stop_distance,
        heights_m=heights,
        radial_directions_deg=tuple(directions_deg),
        corridor_lateral_offsets_m=tuple(lateral_offsets_m),
        ground_offsets_m=offsets,
        phase_index=phase_index,
        direction=direction,
        origin_envelope_xy_m=(
            None
            if envelope is None
            else (
                envelope.local_x_min_m,
                envelope.local_x_max_m,
                envelope.local_y_min_m,
                envelope.local_y_max_m,
            )
        ),
        ego_hull_margin_m=(
            None if envelope is None else envelope.hull_margin_m
        ),
        action_distance_m=action_distance,
        stopping_extension_m=stopping_extension,
        action_reachable_distance_m=action_reachable,
        ground_probe_mode=ground_probe_mode,
    )


def _point_segment_distance_3d(
    px: float,
    py: float,
    pz: float,
    start: Sequence[float],
    end: Sequence[float],
) -> float:
    ax, ay, az = float(start[0]), float(start[1]), float(start[2])
    bx, by, bz = float(end[0]), float(end[1]), float(end[2])
    dx, dy, dz = bx - ax, by - ay, bz - az
    length_sq = dx * dx + dy * dy + dz * dz
    if length_sq <= 1e-18:
        return math.sqrt((px - ax) ** 2 + (py - ay) ** 2 + (pz - az) ** 2)
    t = ((px - ax) * dx + (py - ay) * dy + (pz - az) * dz) / length_sq
    t = max(0.0, min(1.0, t))
    cx, cy, cz = ax + dx * t, ay + dy * t, az + dz * t
    return math.sqrt((px - cx) ** 2 + (py - cy) ** 2 + (pz - cz) ** 2)


def _point_footprint_clearance(
    px: float,
    py: float,
    pose_x: float,
    pose_y: float,
    pose_yaw: float,
    half_length: float,
    half_width: float,
) -> tuple[float, bool]:
    dx = px - pose_x
    dy = py - pose_y
    c = math.cos(pose_yaw)
    s = math.sin(pose_yaw)
    local_x = dx * c + dy * s
    local_y = -dx * s + dy * c
    qx = max(abs(local_x) - half_length, 0.0)
    qy = max(abs(local_y) - half_width, 0.0)
    inside = qx <= 0.0 and qy <= 0.0
    return (0.0 if inside else math.hypot(qx, qy)), inside


def _result(
    status: str,
    reason_code: str,
    reasons: Sequence[str],
    metadata: Mapping[str, Any],
) -> DynamicSafetyResult:
    return DynamicSafetyResult(
        status=status,
        reason_code=reason_code,
        reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
        metadata=dict(metadata),
    )


def _corroborate_unlabeled_grounds(
    plan: SafetyProbePlan,
    entries: Sequence[Mapping[str, Any]],
    *,
    reference_tolerance_m: float,
    height_spread_tolerance_m: float,
    probe_xy_tolerance_m: float,
    min_fresh_probes: int,
) -> dict:
    """Corroborate same-tick UNLABELED vertical probe hits as a local plane.

    ``CityObjectLabel.NONE`` is not a confirmed object and is not ground by
    itself.  It may participate in the existing floor-height rule only when
    the same-tick fresh probe set forms a locally consistent plane associated
    with the vehicle's current support reference (``plan.pose.z``):

    * at least ``min_fresh_probes`` fresh labelled-NONE hits exist;
    * their hit heights have a small spread (planar/ramp-edge check);
    * every hit lies near the current vehicle support reference height;
    * every hit matches its predicted probe XY (vertical-ray association).

    Any failure keeps the evidence UNLABELED/uncorroborated and fail-closed.
    """

    ground_specs = {ground.probe_id: ground for ground in plan.grounds}
    reference_z = float(plan.pose.z)
    reasons: list[str] = []
    probe_details: dict[str, dict] = {}
    heights: list[float] = []
    deviations: list[float] = []
    xy_errors: list[float] = []
    valid_probe_count = 0
    for entry in entries:
        probe_id = str(entry.get("probe_id"))
        observation = entry.get("observation")
        hit = getattr(observation, "hit", None) if observation is not None else None
        hit_z_raw = (
            getattr(observation, "hit_z", None)
            if observation is not None
            else None
        )
        probe_reasons: list[str] = []
        hit_x = hit_y = hit_z = None
        if (
            isinstance(hit, (tuple, list))
            and len(hit) == 3
            and all(_finite_number(value) for value in hit)
        ):
            hit_x = float(hit[0])
            hit_y = float(hit[1])
            hit_z = float(hit[2])
        if hit_z is None and _finite_number(hit_z_raw):
            hit_z = float(hit_z_raw)
        if hit_x is None or hit_y is None or hit_z is None:
            probe_reasons.append("unlabeled_hit_invalid")
        spec = ground_specs.get(probe_id)
        xy_error: Optional[float] = None
        if spec is None:
            probe_reasons.append("unlabeled_ground_spec_missing")
        elif hit_x is not None and hit_y is not None:
            xy_error = math.hypot(hit_x - spec.x, hit_y - spec.y)
        deviation: Optional[float] = None
        if hit_z is not None:
            deviation = abs(hit_z - reference_z)
        if (
            deviation is not None
            and deviation > reference_tolerance_m + _EPS
        ):
            probe_reasons.append("unlabeled_support_reference_mismatch")
        if xy_error is not None and xy_error > probe_xy_tolerance_m + _EPS:
            probe_reasons.append("unlabeled_probe_xy_association_failed")
        if probe_reasons:
            reasons.extend(probe_reasons)
        else:
            valid_probe_count += 1
        if hit_z is not None:
            heights.append(float(hit_z))
        if deviation is not None:
            deviations.append(float(deviation))
        if xy_error is not None:
            xy_errors.append(float(xy_error))
        probe_details[probe_id] = {
            "hit_z": None if hit_z is None else round(hit_z, 4),
            "reference_deviation_m": (
                None if deviation is None else round(deviation, 6)
            ),
            "probe_xy_error_m": (
                None if xy_error is None else round(xy_error, 6)
            ),
            "corroborated": False,
            "reasons": list(probe_reasons),
        }

    fresh_probe_count = len(entries)
    if fresh_probe_count < min_fresh_probes:
        reasons.append("unlabeled_fresh_probe_count_insufficient")
    spread = (max(heights) - min(heights)) if heights else None
    if spread is not None and spread > height_spread_tolerance_m + _EPS:
        reasons.append("unlabeled_height_dispersion_exceeded")
    dedup_reasons = list(dict.fromkeys(reasons))
    corroborated = bool(
        fresh_probe_count >= min_fresh_probes
        and valid_probe_count == fresh_probe_count
        and not dedup_reasons
    )
    for detail in probe_details.values():
        own = list(detail["reasons"])
        if not corroborated and not own:
            own = list(dedup_reasons) or ["unlabeled_geometry_not_corroborated"]
        detail["corroborated"] = bool(corroborated and not detail["reasons"])
        if own:
            detail["reasons"] = list(dict.fromkeys(own))
    if not entries:
        status = "NOT_APPLICABLE"
        corroborated_out: Optional[bool] = None
    else:
        status = "CORROBORATED" if corroborated else "NOT_CORROBORATED"
        corroborated_out = corroborated
    return {
        "status": status,
        "corroborated": corroborated_out,
        "reasons": dedup_reasons,
        "reference": {
            "source": "vehicle_current_pose_z",
            "pose_z": round(reference_z, 6),
        },
        "fresh_probe_count": fresh_probe_count,
        "valid_probe_count": valid_probe_count,
        "plane_z_mean": (
            round(sum(heights) / len(heights), 4) if heights else None
        ),
        "plane_z_min": round(min(heights), 4) if heights else None,
        "plane_z_max": round(max(heights), 4) if heights else None,
        "height_spread_m": None if spread is None else round(spread, 6),
        "max_reference_deviation_m": (
            round(max(deviations), 6) if deviations else None
        ),
        "max_probe_xy_error_m": round(max(xy_errors), 6) if xy_errors else None,
        "tolerances": {
            "reference_tolerance_m": round(reference_tolerance_m, 6),
            "height_spread_tolerance_m": round(height_spread_tolerance_m, 6),
            "probe_xy_tolerance_m": round(probe_xy_tolerance_m, 6),
            "min_fresh_probes": int(min_fresh_probes),
        },
        "probes": probe_details,
    }


def _plan_metadata(plan: SafetyProbePlan) -> dict:
    return {
        "phase_index": plan.phase_index,
        "direction": plan.direction,
        "pose": plan.pose.to_metadata(),
        "footprint": {
            "half_length_m": round(plan.footprint_half_length_m, 4),
            "half_width_m": round(plan.footprint_half_width_m, 4),
            "front_margin_m": round(plan.front_margin_m, 4),
        },
        "command": {
            "steer": round(plan.command_steer, 5),
            "reverse": plan.command_reverse,
        },
        "travel_direction": [round(v, 6) for v in plan.travel_direction],
        "motion_heading_deg": round(math.degrees(plan.motion_heading_rad), 4),
        "sweep_poses": [
            [
                round(x, 4),
                round(y, 4),
                round(math.degrees(yaw), 4),
            ]
            for x, y, yaw in plan.sweep_poses
        ],
        "probe_distance_m": round(plan.probe_distance_m, 4),
        "origin_offset_m": round(plan.origin_offset_m, 4),
        "sweep_horizon_m": round(plan.sweep_horizon_m, 4),
        "ray_heights_m": [round(v, 4) for v in plan.heights_m],
        "radial_directions_deg": [
            round(v, 3) for v in plan.radial_directions_deg
        ],
        "corridor_lateral_offsets_m": [
            round(v, 4) for v in plan.corridor_lateral_offsets_m
        ],
        "ground_offsets_m": [round(v, 4) for v in plan.ground_offsets_m],
        "ground_probe_mode": plan.ground_probe_mode,
        "action_distance_m": (
            None
            if plan.action_distance_m is None
            else round(plan.action_distance_m, 4)
        ),
        "stopping_extension_m": (
            None
            if plan.stopping_extension_m is None
            else round(plan.stopping_extension_m, 4)
        ),
        "action_reachable_distance_m": (
            None
            if plan.action_reachable_distance_m is None
            else round(plan.action_reachable_distance_m, 4)
        ),
        "effective_ground_offsets_m": [
            round(ground.probe_offset_m, 4)
            for ground in plan.grounds
            if ground.probe_offset_m is not None
        ],
        "future_route_preview_diagnostic": {
            "evaluated": plan.ground_probe_mode == "route_preview",
            "nominal_ground_offsets_m": [
                round(value, 4) for value in plan.ground_offsets_m
            ],
            "nominal_predicted_distances_m": [
                round(
                    plan.footprint_half_length_m
                    + plan.front_margin_m
                    + value,
                    4,
                )
                for value in plan.ground_offsets_m
            ],
            "note": (
                "Route-level preview geometry is diagnostic only when "
                "action_distance_m is supplied; unreachable far probes are "
                "not used as current-action danger and are re-evaluated as "
                "the reachable horizon advances."
            ),
        },
        "expected_ray_count": len(plan.beams),
        "expected_ground_count": len(plan.grounds),
        "total_observation_count": len(plan.beams) + len(plan.grounds),
        "expected_probe_rpc_calls": len(plan.beams) + len(plan.grounds),
        "origin_envelope_source": (
            "live_ego_bounding_box"
            if plan.origin_envelope_xy_m is not None
            else "static_footprint"
        ),
        "origin_envelope_local_xy_m": (
            None
            if plan.origin_envelope_xy_m is None
            else [round(v, 6) for v in plan.origin_envelope_xy_m]
        ),
        "ego_hull_margin_m": plan.ego_hull_margin_m,
    }


def evaluate_dynamic_safety(
    plan: SafetyProbePlan,
    *,
    ray_observations: Sequence[RayObservation],
    ground_observations: Sequence[GroundObservation],
    now_monotonic_s: float,
    max_observation_age_s: float,
    stop_distance_m: float,
    obstacle_clearance_m: float,
    max_ground_z: float = MAX_GROUND_Z,
    observation_started_monotonic_s: Optional[float] = None,
    floor_probe_z: Optional[float] = None,
    floor_probe_depth_m: float = DEFAULT_FLOOR_PROBE_DEPTH_M,
    unlabeled_reference_tolerance_m: float = DEFAULT_UNLABELED_REFERENCE_TOL_M,
    unlabeled_height_spread_tolerance_m: float = DEFAULT_UNLABELED_HEIGHT_SPREAD_TOL_M,
    unlabeled_probe_xy_tolerance_m: float = DEFAULT_UNLABELED_PROBE_XY_TOL_M,
    unlabeled_min_fresh_probes: int = DEFAULT_UNLABELED_MIN_FRESH_PROBES,
) -> DynamicSafetyResult:
    """Evaluate complete live observations against the fail-closed rules."""

    now = _finite(now_monotonic_s, "now_monotonic_s")
    max_age = _finite(max_observation_age_s, "max_observation_age_s")
    if max_age < 0.0:
        raise ValueError("max_observation_age_s must be non-negative")
    stop_distance = _finite(stop_distance_m, "stop_distance_m")
    if stop_distance <= 0.0:
        raise ValueError("stop_distance_m must be positive")
    clearance_limit = _finite(obstacle_clearance_m, "obstacle_clearance_m")
    if clearance_limit < 0.0:
        raise ValueError("obstacle_clearance_m must be non-negative")
    max_ground = _finite(max_ground_z, "max_ground_z")
    probe_depth = _finite(floor_probe_depth_m, "floor_probe_depth_m")
    if probe_depth <= 0.0:
        raise ValueError("floor_probe_depth_m must be positive")
    unlabeled_reference_tol = _finite(
        unlabeled_reference_tolerance_m, "unlabeled_reference_tolerance_m"
    )
    if unlabeled_reference_tol < 0.0:
        raise ValueError(
            "unlabeled_reference_tolerance_m must be non-negative"
        )
    unlabeled_spread_tol = _finite(
        unlabeled_height_spread_tolerance_m,
        "unlabeled_height_spread_tolerance_m",
    )
    if unlabeled_spread_tol < 0.0:
        raise ValueError(
            "unlabeled_height_spread_tolerance_m must be non-negative"
        )
    unlabeled_xy_tol = _finite(
        unlabeled_probe_xy_tolerance_m, "unlabeled_probe_xy_tolerance_m"
    )
    if unlabeled_xy_tol < 0.0:
        raise ValueError("unlabeled_probe_xy_tolerance_m must be non-negative")
    if (
        type(unlabeled_min_fresh_probes) is not int
        or unlabeled_min_fresh_probes < 1
    ):
        raise ValueError("unlabeled_min_fresh_probes must be an int >= 1")
    probe_z = (
        None if floor_probe_z is None else _finite(floor_probe_z, "floor_probe_z")
    )
    started = (
        None
        if observation_started_monotonic_s is None
        else _finite(observation_started_monotonic_s, "observation_started_monotonic_s")
    )

    errors: list[dict] = []
    unknowns: list[dict] = []
    violations: list[dict] = []

    expected_rays = plan.expected_ray_ids
    expected_set = set(expected_rays)
    beam_by_id = {beam.ray_id: beam for beam in plan.beams}
    ray_by_id: dict[str, RayObservation] = {}
    for observation in ray_observations:
        if not isinstance(observation, RayObservation):
            errors.append({"code": "invalid_observation_object"})
            continue
        if observation.ray_id not in expected_set:
            continue
        if observation.ray_id in ray_by_id:
            errors.append(
                {"code": "duplicate_ray_observation", "ray_id": observation.ray_id}
            )
            continue
        ray_by_id[observation.ray_id] = observation

    completed_rays = 0
    valid_hits: list[dict] = []
    stale_count = 0
    for ray_id in expected_rays:
        observation = ray_by_id.get(ray_id)
        if observation is None:
            unknowns.append({"code": "observation_missing", "ray_id": ray_id})
            continue
        if observation.status != "OK":
            errors.append(
                {
                    "code": "raycast_error",
                    "ray_id": ray_id,
                    "error": observation.error or observation.status,
                }
            )
            continue
        captured = observation.captured_monotonic_s
        if not _finite_number(captured):
            errors.append(
                {
                    "code": "observation_timestamp_invalid",
                    "ray_id": ray_id,
                }
            )
            continue
        captured_f = float(captured)
        age = now - captured_f
        if captured_f > now + 1e-6:
            unknowns.append(
                {
                    "code": "observation_from_future",
                    "ray_id": ray_id,
                    "age_s": round(age, 6),
                }
            )
            continue
        if started is not None and captured_f < started - 1e-6:
            unknowns.append(
                {
                    "code": "observation_before_probe",
                    "ray_id": ray_id,
                    "captured_monotonic_s": round(captured_f, 6),
                }
            )
            continue
        if age > max_age + 1e-9:
            stale_count += 1
            unknowns.append(
                {
                    "code": "observation_stale",
                    "ray_id": ray_id,
                    "age_s": round(age, 6),
                    "max_observation_age_s": round(max_age, 6),
                }
            )
            continue
        hit = observation.hit
        if hit is None:
            completed_rays += 1
            continue
        if (
            not isinstance(hit, (tuple, list))
            or len(hit) != 3
            or not all(_finite_number(value) for value in hit)
        ):
            errors.append(
                {
                    "code": "ray_invalid_hit",
                    "ray_id": ray_id,
                    "hit": repr(hit),
                }
            )
            continue
        hit_tuple = (float(hit[0]), float(hit[1]), float(hit[2]))
        beam = beam_by_id[ray_id]
        off_ray = _point_segment_distance_3d(
            hit_tuple[0],
            hit_tuple[1],
            hit_tuple[2],
            beam.origin,
            beam.end,
        )
        if off_ray > RAY_HIT_CONSISTENCY_TOL_M:
            errors.append(
                {
                    "code": "ray_hit_off_beam",
                    "ray_id": ray_id,
                    "hit": [round(v, 4) for v in hit_tuple],
                    "distance_to_ray_segment_m": round(off_ray, 4),
                }
            )
            continue
        valid_hits.append({"ray_id": ray_id, "hit": hit_tuple})
        completed_rays += 1

    expected_grounds = plan.expected_ground_ids
    expected_ground_set = set(expected_grounds)
    ground_by_id: dict[str, GroundObservation] = {}
    for observation in ground_observations:
        if not isinstance(observation, GroundObservation):
            errors.append({"code": "invalid_ground_observation_object"})
            continue
        if observation.probe_id not in expected_ground_set:
            continue
        if observation.probe_id in ground_by_id:
            errors.append(
                {
                    "code": "duplicate_ground_observation",
                    "probe_id": observation.probe_id,
                }
            )
            continue
        ground_by_id[observation.probe_id] = observation

    def _fresh_ground_observation(observation: Any) -> bool:
        if not isinstance(observation, GroundObservation):
            return False
        if observation.status != "OK":
            return False
        captured = observation.captured_monotonic_s
        if not _finite_number(captured):
            return False
        captured_f = float(captured)
        if captured_f > now + 1e-6:
            return False
        if started is not None and captured_f < started - 1e-6:
            return False
        return not (now - captured_f > max_age + 1e-9)

    unlabeled_entries: list[dict] = []
    for probe_id in expected_grounds:
        observation = ground_by_id.get(probe_id)
        if not isinstance(observation, GroundObservation):
            continue
        if not _fresh_ground_observation(observation):
            continue
        evidence_status = observation.ground_evidence_status
        if evidence_status is None:
            evidence_status = GROUND_EVIDENCE_LEGACY
        if evidence_status != GROUND_EVIDENCE_UNLABELED:
            continue
        unlabeled_entries.append(
            {"probe_id": probe_id, "observation": observation}
        )
    corroboration = _corroborate_unlabeled_grounds(
        plan,
        unlabeled_entries,
        reference_tolerance_m=unlabeled_reference_tol,
        height_spread_tolerance_m=unlabeled_spread_tol,
        probe_xy_tolerance_m=unlabeled_xy_tol,
        min_fresh_probes=unlabeled_min_fresh_probes,
    )

    completed_grounds = 0
    ground_values: list[dict] = []
    for probe_id in expected_grounds:
        observation = ground_by_id.get(probe_id)
        if observation is None:
            unknowns.append({"code": "ground_observation_missing", "probe_id": probe_id})
            continue
        if observation.status != "OK":
            errors.append(
                {
                    "code": "ground_probe_error",
                    "probe_id": probe_id,
                    "error": observation.error or observation.status,
                }
            )
            continue
        captured = observation.captured_monotonic_s
        if not _finite_number(captured):
            errors.append(
                {
                    "code": "observation_timestamp_invalid",
                    "probe_id": probe_id,
                }
            )
            continue
        captured_f = float(captured)
        age = now - captured_f
        if captured_f > now + 1e-6:
            unknowns.append(
                {
                    "code": "observation_from_future",
                    "probe_id": probe_id,
                    "age_s": round(age, 6),
                }
            )
            continue
        if started is not None and captured_f < started - 1e-6:
            unknowns.append(
                {
                    "code": "observation_before_probe",
                    "probe_id": probe_id,
                    "captured_monotonic_s": round(captured_f, 6),
                }
            )
            continue
        if age > max_age + 1e-9:
            stale_count += 1
            unknowns.append(
                {
                    "code": "observation_stale",
                    "probe_id": probe_id,
                    "age_s": round(age, 6),
                    "max_observation_age_s": round(max_age, 6),
                }
            )
            continue
        floor_z = observation.floor_z
        evidence_status = observation.ground_evidence_status
        if evidence_status is None:
            evidence_status = GROUND_EVIDENCE_LEGACY
        if evidence_status in (
            GROUND_EVIDENCE_STRUCTURE,
            GROUND_EVIDENCE_UNKNOWN,
            GROUND_EVIDENCE_NO_HIT,
        ):
            if evidence_status == GROUND_EVIDENCE_NO_HIT:
                violations.append(
                    {
                        "code": "ground_missing",
                        "probe_id": probe_id,
                        "reason": "vertical floor ray returned no hit",
                        "ground_evidence_status": evidence_status,
                    }
                )
                ground_values.append(
                    {
                        "probe_id": probe_id,
                        "floor_z": None,
                        "hit_z": (
                            None
                            if observation.hit_z is None
                            else round(float(observation.hit_z), 4)
                        ),
                        "ground_evidence_status": evidence_status,
                        "hit_is_ground": False,
                    }
                )
                completed_grounds += 1
                continue
            # A non-ground structure or an unknown label must never be read
            # as a floor height.  Keep the decision fail-closed as UNKNOWN.
            code = (
                "ground_hit_non_ground_structure"
                if evidence_status == GROUND_EVIDENCE_STRUCTURE
                else "ground_evidence_unknown"
            )
            unknowns.append(
                {
                    "code": code,
                    "probe_id": probe_id,
                    "hit_z": (
                        None
                        if observation.hit_z is None
                        else round(float(observation.hit_z), 4)
                    ),
                    "hit_label": observation.hit_label,
                    "ground_evidence_status": evidence_status,
                    "note": (
                        "vertical ground probe hit is not confirmed ground; "
                        "top height is not interpreted as floor height"
                    ),
                }
            )
            ground_values.append(
                {
                    "probe_id": probe_id,
                    "floor_z": None,
                    "hit_z": (
                        None
                        if observation.hit_z is None
                        else round(float(observation.hit_z), 4)
                    ),
                    "hit_label": observation.hit_label,
                    "ground_evidence_status": evidence_status,
                    "hit_is_ground": False,
                }
            )
            completed_grounds += 1
            continue
        if evidence_status == GROUND_EVIDENCE_UNLABELED:
            probe_corr = (
                corroboration.get("probes", {}).get(probe_id) or {}
            )
            hit_z = observation.hit_z
            if hit_z is None and observation.hit is not None:
                hit_candidate = _optional_xyz(
                    observation.hit, "ground.hit"
                )
                hit_z = None if hit_candidate is None else hit_candidate[2]
            hit_z_valid = _finite_number(hit_z)
            if (
                corroboration.get("corroborated") is True
                and probe_corr.get("corroborated") is True
                and hit_z_valid
            ):
                floor_f = float(hit_z)
                if floor_f > max_ground + 1e-9:
                    violations.append(
                        {
                            "code": "ground_too_high",
                            "probe_id": probe_id,
                            "floor_z": round(floor_f, 4),
                            "max_ground_z": round(max_ground, 4),
                            "ground_evidence_status": evidence_status,
                            "geometry_corroborated": True,
                        }
                    )
                ground_values.append(
                    {
                        "probe_id": probe_id,
                        "floor_z": round(floor_f, 4),
                        "hit_z": round(floor_f, 4),
                        "hit_label": observation.hit_label,
                        "ground_evidence_status": evidence_status,
                        "hit_is_ground": False,
                        "geometry_corroborated": True,
                    }
                )
            else:
                corr_reasons = list(corroboration.get("reasons") or ())
                corr_reasons.extend(probe_corr.get("reasons") or ())
                corr_reasons = list(
                    dict.fromkeys(str(item) for item in corr_reasons)
                )
                unknowns.append(
                    {
                        "code": "ground_unlabeled_not_corroborated",
                        "probe_id": probe_id,
                        "hit_z": (
                            round(float(hit_z), 4) if hit_z_valid else None
                        ),
                        "hit_label": observation.hit_label,
                        "ground_evidence_status": evidence_status,
                        "geometry_corroborated": False,
                        "corroboration_reasons": corr_reasons,
                        "note": (
                            "unlabeled vertical probe requires same-tick local "
                            "geometry corroboration; top height is not "
                            "interpreted as floor height"
                        ),
                    }
                )
                ground_values.append(
                    {
                        "probe_id": probe_id,
                        "floor_z": None,
                        "hit_z": (
                            round(float(hit_z), 4) if hit_z_valid else None
                        ),
                        "hit_label": observation.hit_label,
                        "ground_evidence_status": evidence_status,
                        "hit_is_ground": False,
                        "geometry_corroborated": False,
                    }
                )
            completed_grounds += 1
            continue
        if evidence_status not in (
            GROUND_EVIDENCE_GROUND,
            GROUND_EVIDENCE_LEGACY,
        ):
            unknowns.append(
                {
                    "code": "ground_evidence_status_unknown",
                    "probe_id": probe_id,
                    "ground_evidence_status": evidence_status,
                }
            )
            ground_values.append(
                {
                    "probe_id": probe_id,
                    "floor_z": None,
                    "ground_evidence_status": evidence_status,
                    "hit_is_ground": observation.hit_is_ground,
                }
            )
            completed_grounds += 1
            continue
        if floor_z is not None:
            if not _finite_number(floor_z):
                errors.append(
                    {
                        "code": "ground_probe_invalid_value",
                        "probe_id": probe_id,
                        "floor_z": repr(floor_z),
                    }
                )
                continue
            floor_f = float(floor_z)
            if floor_f > max_ground + 1e-9:
                violations.append(
                    {
                        "code": "ground_too_high",
                        "probe_id": probe_id,
                        "floor_z": round(floor_f, 4),
                        "max_ground_z": round(max_ground, 4),
                        "ground_evidence_status": evidence_status,
                    }
                )
            ground_values.append(
                {
                    "probe_id": probe_id,
                    "floor_z": round(floor_f, 4),
                    "ground_evidence_status": evidence_status,
                    "hit_is_ground": observation.hit_is_ground,
                }
            )
            completed_grounds += 1
            continue
        violations.append(
            {
                "code": "ground_missing",
                "probe_id": probe_id,
                "reason": "vertical floor ray returned no hit",
                "ground_evidence_status": evidence_status,
            }
        )
        ground_values.append(
            {
                "probe_id": probe_id,
                "floor_z": None,
                "ground_evidence_status": evidence_status,
            }
        )
        completed_grounds += 1

    if not expected_rays or not expected_grounds:
        unknowns.append({"code": "probe_plan_empty"})

    # Geometry checks against the actual observed hits and the current +
    # predicted swept footprint.
    half_length = plan.footprint_half_length_m
    half_width = plan.footprint_half_width_m
    front_margin = plan.front_margin_m
    travel_x, travel_y = plan.travel_direction
    left_x, left_y = (-travel_y, travel_x)
    lead_x = plan.pose.x + travel_x * (half_length + front_margin)
    lead_y = plan.pose.y + travel_y * (half_length + front_margin)
    corridor_lateral_limit = half_width + clearance_limit
    min_hit_m: Optional[float] = None
    min_clearance_m: Optional[float] = None
    hit_metadata: list[dict] = []
    for item in valid_hits:
        ray_id = item["ray_id"]
        hx, hy, hz = item["hit"]
        dx = hx - plan.pose.x
        dy = hy - plan.pose.y
        longitudinal = dx * travel_x + dy * travel_y
        lateral = abs(dx * left_x + dy * left_y)
        lead_distance = math.hypot(hx - lead_x, hy - lead_y)
        in_corridor = (
            longitudinal >= 0.0
            and lateral <= corridor_lateral_limit + 1e-9
        )
        if in_corridor:
            if min_hit_m is None or lead_distance < min_hit_m:
                min_hit_m = lead_distance
            if lead_distance < stop_distance:
                violations.append(
                    {
                        "code": "stop_distance_violation",
                        "ray_id": ray_id,
                        "hit": [round(hx, 4), round(hy, 4), round(hz, 4)],
                        "distance_from_leading_reference_m": round(lead_distance, 4),
                        "stop_distance_m": round(stop_distance, 4),
                    }
                )
        best_clearance = None
        best_pose = None
        inside_any = False
        for sx, sy, syaw in plan.sweep_poses:
            clearance, inside = _point_footprint_clearance(
                hx, hy, sx, sy, syaw, half_length, half_width
            )
            if best_clearance is None or clearance < best_clearance:
                best_clearance = clearance
                best_pose = (sx, sy, syaw)
                inside_any = inside
        if best_clearance is not None:
            if min_clearance_m is None or best_clearance < min_clearance_m:
                min_clearance_m = best_clearance
            if best_clearance < clearance_limit - _EPS:
                violations.append(
                    {
                        "code": "swept_footprint_clearance_violation",
                        "ray_id": ray_id,
                        "hit": [round(hx, 4), round(hy, 4), round(hz, 4)],
                        "clearance_m": round(best_clearance, 4),
                        "required_clearance_m": round(clearance_limit, 4),
                        "inside_footprint": bool(inside_any),
                        "sweep_pose": [
                            round(best_pose[0], 4),
                            round(best_pose[1], 4),
                            round(math.degrees(best_pose[2]), 4),
                        ],
                    }
                )
        hit_metadata.append(
            {
                "ray_id": ray_id,
                "hit": [round(hx, 4), round(hy, 4), round(hz, 4)],
                "in_leading_corridor": bool(in_corridor),
                "distance_from_leading_reference_m": round(lead_distance, 4),
                "min_swept_footprint_clearance_m": (
                    None if best_clearance is None else round(best_clearance, 4)
                ),
                "inside_swept_footprint": bool(inside_any),
            }
        )

    if errors:
        status = SAFETY_ERROR
        primary = errors[0]["code"]
        reasons = [
            f"{item.get('code')}:{item.get('ray_id') or item.get('probe_id') or ''}"
            for item in errors
        ] + [f"{item.get('code')}" for item in unknowns] + [
            f"{item.get('code')}" for item in violations
        ]
    elif unknowns:
        status = SAFETY_UNKNOWN
        primary = unknowns[0]["code"]
        reasons = [f"{item.get('code')}" for item in unknowns] + [
            f"{item.get('code')}" for item in violations
        ]
    elif violations:
        status = SAFETY_BLOCKED
        primary = violations[0]["code"]
        reasons = [
            f"{item.get('code')}:{item.get('ray_id') or item.get('probe_id') or ''}"
            for item in violations
        ]
    else:
        status = SAFETY_CLEAR
        primary = "clear"
        reasons = []

    ground_probe_diagnostics: list[dict] = []
    for ground in plan.grounds:
        observation = ground_by_id.get(ground.probe_id)
        probe_corroboration = corroboration.get("probes", {}).get(
            ground.probe_id
        )
        observation_evidence_status = (
            None
            if observation is None
            else (
                observation.ground_evidence_status
                or GROUND_EVIDENCE_LEGACY
            )
        )
        is_corroborated_unlabeled = bool(
            observation_evidence_status == GROUND_EVIDENCE_UNLABELED
            and isinstance(probe_corroboration, Mapping)
            and probe_corroboration.get("corroborated") is True
        )
        ray_origin = None if observation is None else observation.ray_origin
        ray_endpoint = None if observation is None else observation.ray_endpoint
        if ray_origin is None and probe_z is not None:
            ray_origin = (ground.x, ground.y, probe_z)
        if ray_endpoint is None and probe_z is not None:
            ray_endpoint = (ground.x, ground.y, probe_z - probe_depth)
        diagnostic = {
            "probe_id": ground.probe_id,
            "ray_origin": (
                None
                if ray_origin is None
                else [round(float(v), 4) for v in ray_origin]
            ),
            "ray_endpoint": (
                None
                if ray_endpoint is None
                else [round(float(v), 4) for v in ray_endpoint]
            ),
            "hit_position": (
                None
                if observation is None or observation.hit is None
                else [round(float(v), 4) for v in observation.hit]
            ),
            "hit_actor_id": (
                None if observation is None else observation.hit_actor_id
            ),
            "hit_actor_type": (
                None if observation is None else observation.hit_actor_type
            ),
            "hit_normal": (
                None
                if observation is None or observation.hit_normal is None
                else [round(float(v), 4) for v in observation.hit_normal]
            ),
            "hit_z": (
                None
                if observation is None
                else (
                    observation.hit_z
                    if observation.hit_z is not None
                    else observation.floor_z
                )
            ),
            "capture_timestamp": (
                None
                if observation is None
                else observation.captured_monotonic_s
            ),
            "capture_timestamp_utc": (
                None if observation is None else observation.captured_utc
            ),
            "vehicle_pose": plan.pose.to_metadata(),
            "predicted_pose": {
                "x": round(ground.x, 4),
                "y": round(ground.y, 4),
                "yaw_deg": (
                    None
                    if ground.predicted_yaw_rad is None
                    else round(math.degrees(ground.predicted_yaw_rad), 4)
                ),
            },
            "predicted_distance": (
                None
                if ground.predicted_distance_m is None
                else round(float(ground.predicted_distance_m), 4)
            ),
            "action_distance": (
                None
                if plan.action_distance_m is None
                else round(float(plan.action_distance_m), 4)
            ),
            "action_reachable_distance": (
                None
                if plan.action_reachable_distance_m is None
                else round(float(plan.action_reachable_distance_m), 4)
            ),
            "probe_reachable": (
                None
                if (
                    plan.action_reachable_distance_m is None
                    or ground.probe_offset_m is None
                )
                else bool(
                    float(ground.probe_offset_m)
                    <= float(plan.action_reachable_distance_m) + _EPS
                )
            ),
            "stopping_extension": (
                None
                if plan.stopping_extension_m is None
                else round(float(plan.stopping_extension_m), 4)
            ),
            "hit_is_ground": (
                None if observation is None else observation.hit_is_ground
            ),
            "ground_evidence_status": (
                None
                if observation is None
                else (
                    observation.ground_evidence_status
                    or GROUND_EVIDENCE_LEGACY
                )
            ),
            "ground_evidence_corroborated": (
                None
                if observation_evidence_status != GROUND_EVIDENCE_UNLABELED
                else bool(
                    isinstance(probe_corroboration, Mapping)
                    and probe_corroboration.get("corroborated") is True
                )
            ),
            "geometry_corroboration": (
                None
                if observation_evidence_status != GROUND_EVIDENCE_UNLABELED
                else probe_corroboration
            ),
            "hit_label": (
                None if observation is None else observation.hit_label
            ),
            "floor_z": (
                None
                if observation is None
                else (
                    observation.hit_z
                    if is_corroborated_unlabeled
                    else observation.floor_z
                )
            ),
            "probe_status": (
                None if observation is None else observation.status
            ),
            "probe_error": (
                None if observation is None else observation.error
            ),
        }
        ground_probe_diagnostics.append(diagnostic)

    metadata = {
        **_plan_metadata(plan),
        "stop_distance_m": round(stop_distance, 4),
        "obstacle_clearance_m": round(clearance_limit, 4),
        "max_ground_z": round(max_ground, 4),
        "max_observation_age_s": round(max_age, 4),
        "completed_ray_count": completed_rays,
        "missing_ray_count": sum(
            1 for item in unknowns if item.get("code") == "observation_missing"
        ),
        "failed_ray_count": sum(
            1 for item in errors if item.get("code") == "raycast_error"
        ),
        "stale_observation_count": stale_count,
        "completed_ground_count": completed_grounds,
        "valid_hit_count": len(valid_hits),
        "min_hit_m": None if min_hit_m is None else round(min_hit_m, 4),
        "min_footprint_clearance_m": (
            None if min_clearance_m is None else round(min_clearance_m, 4)
        ),
        "hits": hit_metadata,
        "ground_probes": ground_values,
        "ground_probe_diagnostics": ground_probe_diagnostics,
        "ground_geometry_corroboration": corroboration,
        "errors": errors,
        "unknowns": unknowns,
        "violations": violations,
        "coverage": {
            "radial_direction_count": len(plan.radial_directions_deg),
            "radial_angular_resolution_deg": (
                None
                if not plan.radial_directions_deg
                else round(360.0 / len(plan.radial_directions_deg), 3)
            ),
            "ray_heights_m": [round(v, 4) for v in plan.heights_m],
            "corridor_ray_count": sum(
                1 for beam in plan.beams if beam.kind == "corridor"
            ),
            "radial_ray_count": sum(
                1 for beam in plan.beams if beam.kind == "radial"
            ),
            "ground_probe_count": len(plan.grounds),
            "probe_distance_m": round(plan.probe_distance_m, 4),
            "protected_sweep_horizon_m": round(plan.sweep_horizon_m, 4),
            "uncovered_regions_note": (
                "Finite ray sampling. Obstacles fully inside the current "
                "footprint are detected by the collision sensor, not by "
                "outward rays. Gaps between radial beams and outside the "
                "probe distance/heights are not certified; every tick "
                "re-observes the protected envelope."
            ),
        },
        "evaluated_monotonic_s": round(now, 6),
        "observation_started_monotonic_s": (
            None if started is None else round(started, 6)
        ),
        "floor_probe_z": None if probe_z is None else round(probe_z, 4),
        "floor_probe_depth_m": round(probe_depth, 4),
    }
    return _result(status, primary, reasons, metadata)


def _location(carla_module: Any, x: float, y: float, z: float) -> Any:
    location_type = getattr(carla_module, "Location", None)
    if location_type is None:
        raise RuntimeError("carla_module.Location unavailable")
    return location_type(x, y, z)


def _optional_xyz(value: Any, name: str) -> Optional[tuple[float, float, float]]:
    if value is None:
        return None
    if isinstance(value, Mapping):
        components = (value.get("x"), value.get("y"), value.get("z"))
    elif isinstance(value, (list, tuple)):
        if len(value) != 3:
            raise ValueError(f"{name} must have 3 components")
        components = tuple(value)
    else:
        components = (
            getattr(value, "x", None),
            getattr(value, "y", None),
            getattr(value, "z", None),
        )
    return tuple(
        _finite(component, f"{name}.{axis}")
        for axis, component in zip(("x", "y", "z"), components)
    )


def _parse_ground_hit_payload(raw: Any) -> Optional[dict]:
    if raw is None:
        return None
    if isinstance(raw, Mapping):
        location = raw.get("hit_position")
        if location is None:
            location = raw.get("location")
        if location is None:
            location = raw.get("hit")
        if location is None:
            raise ValueError("ground_hit_location_missing")
        label = raw.get("label_name")
        if label is None:
            label = raw.get("hit_label")
        if label is None:
            label = raw.get("label")
        label_id = raw.get("label_id", raw.get("hit_label_id"))
        normal = raw.get("hit_normal", raw.get("normal"))
        actor_id = raw.get("hit_actor_id", raw.get("actor_id"))
        actor_type = raw.get("hit_actor_type", raw.get("actor_type"))
    else:
        location = getattr(raw, "location", None)
        if location is None:
            location = raw
        label = getattr(raw, "label", None)
        if label is None:
            label = getattr(raw, "label_name", None)
        label_id = getattr(raw, "label_id", None)
        normal = getattr(raw, "normal", None)
        actor_id = getattr(raw, "actor_id", None)
        actor_type = getattr(raw, "actor_type", None)
    hit = _optional_xyz(location, "ground.hit")
    if hit is None:
        raise ValueError("ground_hit_location_missing")
    hit_normal = _optional_xyz(normal, "ground.hit_normal")
    if label_id is None and label is not None:
        _name, inferred_id = normalize_ground_label(label)
        label_id = inferred_id
    elif label_id is not None:
        try:
            label_id = int(label_id)
        except (TypeError, ValueError):
            label_id = None
    if actor_id is not None:
        try:
            actor_id = int(actor_id)
        except (TypeError, ValueError):
            actor_id = None
    if label is None:
        normalized_name = None
    else:
        normalized_name, _normalized_id = normalize_ground_label(label)
    evidence_status, hit_is_ground, label_name, label_id = (
        classify_ground_label(label)
    )
    if label_name is None and normalized_name is not None:
        label_name = normalized_name
    return {
        "hit": hit,
        "label": label,
        "label_name": label_name,
        "label_id": label_id,
        "actor_id": actor_id,
        "actor_type": (
            str(actor_type) if actor_type is not None else label_name
        ),
        "normal": hit_normal,
        "evidence_status": evidence_status,
        "hit_is_ground": hit_is_ground,
    }


def check_reposition_dynamic_safety(
    *,
    session: Any,
    target: Any,
    phase: Any,
    current_state: Any,
    command: Any,
    carla_module: Any,
    stop_distance_m: float,
    obstacle_clearance_m: float,
    floor_probe_z: float,
    max_ground_z: float = MAX_GROUND_Z,
    probe_distance_m: float = DEFAULT_PROBE_DISTANCE_M,
    ray_heights_m: Sequence[float] = DEFAULT_RAY_HEIGHTS_M,
    radial_direction_count: int = DEFAULT_RADIAL_DIRECTION_COUNT,
    corridor_lateral_fractions: Sequence[float] = DEFAULT_CORRIDOR_LATERAL_FRACTIONS,
    ground_offsets_m: Sequence[float] = DEFAULT_GROUND_OFFSETS_M,
    origin_offset_m: float = DEFAULT_ORIGIN_OFFSET_M,
    sweep_step_m: float = DEFAULT_SWEEP_STEP_M,
    max_observation_age_s: float = DEFAULT_MAX_OBSERVATION_AGE_S,
    probe_timeout_s: float = DEFAULT_PROBE_TIMEOUT_S,
    monotonic_clock: Callable[[], float] = time.monotonic,
    ego_geometry: Any = None,
    ego_hull_margin_m: float = DEFAULT_EGO_HULL_MARGIN_M,
    action_distance_m: Optional[float] = None,
    stopping_extension_m: Optional[float] = None,
    floor_probe_depth_m: float = DEFAULT_FLOOR_PROBE_DEPTH_M,
    unlabeled_reference_tolerance_m: float = DEFAULT_UNLABELED_REFERENCE_TOL_M,
    unlabeled_height_spread_tolerance_m: float = DEFAULT_UNLABELED_HEIGHT_SPREAD_TOL_M,
    unlabeled_probe_xy_tolerance_m: float = DEFAULT_UNLABELED_PROBE_XY_TOL_M,
    unlabeled_min_fresh_probes: int = DEFAULT_UNLABELED_MIN_FRESH_PROBES,
) -> DynamicSafetyResult:
    """Collect live per-tick observations and return a fail-closed verdict."""

    if not callable(monotonic_clock):
        raise TypeError("monotonic_clock must be callable")
    try:
        timeout = _finite(probe_timeout_s, "probe_timeout_s")
        if timeout <= 0.0:
            raise ValueError("probe_timeout_s must be positive")
        if _finite(
            unlabeled_reference_tolerance_m, "unlabeled_reference_tolerance_m"
        ) < 0.0:
            raise ValueError(
                "unlabeled_reference_tolerance_m must be non-negative"
            )
        if _finite(
            unlabeled_height_spread_tolerance_m,
            "unlabeled_height_spread_tolerance_m",
        ) < 0.0:
            raise ValueError(
                "unlabeled_height_spread_tolerance_m must be non-negative"
            )
        if _finite(
            unlabeled_probe_xy_tolerance_m, "unlabeled_probe_xy_tolerance_m"
        ) < 0.0:
            raise ValueError(
                "unlabeled_probe_xy_tolerance_m must be non-negative"
            )
        if (
            type(unlabeled_min_fresh_probes) is not int
            or unlabeled_min_fresh_probes < 1
        ):
            raise ValueError("unlabeled_min_fresh_probes must be an int >= 1")
        if ego_geometry is None:
            raise ValueError("ego_geometry_unavailable")
        pose = _parse_state(current_state)
        footprint = getattr(target, "footprint", None)
        _parse_footprint(footprint)
        command_steer, command_reverse = _parse_command(command)
        phase_index = getattr(phase, "phase_index", None)
        direction = getattr(phase, "direction", None)
        plan = build_safety_probe_plan(
            pose=pose,
            footprint=footprint,
            command_steer=command_steer,
            command_reverse=command_reverse,
            stop_distance_m=stop_distance_m,
            probe_distance_m=probe_distance_m,
            ray_heights_m=ray_heights_m,
            radial_direction_count=radial_direction_count,
            corridor_lateral_fractions=corridor_lateral_fractions,
            ground_offsets_m=ground_offsets_m,
            origin_offset_m=origin_offset_m,
            sweep_step_m=sweep_step_m,
            phase_index=phase_index,
            direction=direction,
            ego_geometry=ego_geometry,
            ego_hull_margin_m=ego_hull_margin_m,
            action_distance_m=action_distance_m,
            stopping_extension_m=stopping_extension_m,
        )
    except Exception as error:  # noqa: BLE001 - invalid input fails closed
        return _result(
            SAFETY_UNKNOWN,
            "invalid_safety_inputs",
            [f"invalid_safety_inputs:{type(error).__name__}:{error}"],
            {
                "phase_index": getattr(phase, "phase_index", None),
                "direction": getattr(phase, "direction", None),
                "current_state": dict(current_state)
                if isinstance(current_state, Mapping)
                else None,
                "note": "no ray probes executed; fail-closed before command",
            },
        )

    ray_hit = getattr(session, "ray_hit", None)
    if not callable(ray_hit):
        return _result(
            SAFETY_ERROR,
            "raycast_api_unavailable",
            ["raycast_api_unavailable"],
            {
                **_plan_metadata(plan),
                "note": "session.ray_hit is not callable; no observation possible",
            },
        )
    floor_at = getattr(session, "floor_at", None)
    floor_hit = getattr(session, "floor_hit", None)
    if not callable(floor_at) and not callable(floor_hit):
        return _result(
            SAFETY_ERROR,
            "ground_probe_api_unavailable",
            ["ground_probe_api_unavailable"],
            {
                **_plan_metadata(plan),
                "note": "session.floor_at/floor_hit is not callable; no observation possible",
            },
        )
    if getattr(carla_module, "Location", None) is None:
        return _result(
            SAFETY_ERROR,
            "location_api_unavailable",
            ["location_api_unavailable"],
            {
                **_plan_metadata(plan),
                "note": "carla.Location unavailable; cannot cast rays",
            },
        )

    started_monotonic = float(monotonic_clock())
    deadline = started_monotonic + float(probe_timeout_s)
    probe_rpc_calls = 0
    ray_observations: list[RayObservation] = []
    timed_out = False
    for beam in plan.beams:
        if timed_out or float(monotonic_clock()) > deadline:
            timed_out = True
            ray_observations.append(
                RayObservation(
                    ray_id=beam.ray_id,
                    status="ERROR",
                    captured_monotonic_s=float(monotonic_clock()),
                    error="probe_timeout",
                )
            )
            continue
        try:
            start = _location(carla_module, *beam.origin)
            end = _location(carla_module, *beam.end)
            call_started = float(monotonic_clock())
            probe_rpc_calls += 1
            hit = ray_hit(start, end)
            captured = float(monotonic_clock())
        except Exception as error:  # noqa: BLE001 - raycast error fail-closed
            ray_observations.append(
                RayObservation(
                    ray_id=beam.ray_id,
                    status="ERROR",
                    captured_monotonic_s=float(monotonic_clock()),
                    error=f"{type(error).__name__}:{error}",
                )
            )
            continue
        if captured - call_started > timeout or captured > deadline:
            timed_out = True
            ray_observations.append(
                RayObservation(
                    ray_id=beam.ray_id,
                    status="ERROR",
                    captured_monotonic_s=captured,
                    error="probe_timeout",
                )
            )
            continue
        if hit is None:
            ray_observations.append(
                RayObservation(
                    ray_id=beam.ray_id,
                    status="OK",
                    hit=None,
                    captured_monotonic_s=captured,
                )
            )
            continue
        location = getattr(hit, "location", None)
        if location is None:
            location = hit
        try:
            hx = _finite(getattr(location, "x", None), "hit.x")
            hy = _finite(getattr(location, "y", None), "hit.y")
            hz = _finite(getattr(location, "z", None), "hit.z")
        except ValueError as error:
            ray_observations.append(
                RayObservation(
                    ray_id=beam.ray_id,
                    status="ERROR",
                    captured_monotonic_s=captured,
                    error=f"invalid_hit:{error}",
                )
            )
            continue
        ray_observations.append(
            RayObservation(
                ray_id=beam.ray_id,
                status="OK",
                hit=(hx, hy, hz),
                captured_monotonic_s=captured,
            )
        )

    ground_observations: list[GroundObservation] = []
    probe_depth = _finite(floor_probe_depth_m, "floor_probe_depth_m")
    if probe_depth <= 0.0:
        return _result(
            SAFETY_ERROR,
            "invalid_safety_inputs",
            ["invalid_safety_inputs:floor_probe_depth_m"],
            {
                **_plan_metadata(plan),
                "note": "floor_probe_depth_m must be positive",
            },
        )
    for ground in plan.grounds:
        ray_origin = (float(ground.x), float(ground.y), float(floor_probe_z))
        ray_endpoint = (
            float(ground.x),
            float(ground.y),
            float(floor_probe_z) - float(probe_depth),
        )
        if timed_out or float(monotonic_clock()) > deadline:
            timed_out = True
            ground_observations.append(
                GroundObservation(
                    probe_id=ground.probe_id,
                    status="ERROR",
                    captured_monotonic_s=float(monotonic_clock()),
                    error="probe_timeout",
                    ray_origin=ray_origin,
                    ray_endpoint=ray_endpoint,
                )
            )
            continue
        try:
            call_started = float(monotonic_clock())
            probe_rpc_calls += 1
            if callable(floor_hit):
                raw_hit = floor_hit(
                    ground.x, ground.y, z=float(floor_probe_z)
                )
                captured = float(monotonic_clock())
                captured_utc = datetime.now(timezone.utc).isoformat()
                parsed_hit = _parse_ground_hit_payload(raw_hit)
            else:
                value = floor_at(ground.x, ground.y, z=float(floor_probe_z))
                captured = float(monotonic_clock())
                captured_utc = datetime.now(timezone.utc).isoformat()
                parsed_hit = None
        except Exception as error:  # noqa: BLE001 - ground probe error fail-closed
            ground_observations.append(
                GroundObservation(
                    probe_id=ground.probe_id,
                    status="ERROR",
                    captured_monotonic_s=float(monotonic_clock()),
                    error=f"{type(error).__name__}:{error}",
                    ray_origin=ray_origin,
                    ray_endpoint=ray_endpoint,
                )
            )
            continue
        if captured - call_started > timeout or captured > deadline:
            timed_out = True
            ground_observations.append(
                GroundObservation(
                    probe_id=ground.probe_id,
                    status="ERROR",
                    captured_monotonic_s=captured,
                    error="probe_timeout",
                    ray_origin=ray_origin,
                    ray_endpoint=ray_endpoint,
                )
            )
            continue
        if callable(floor_hit):
            if parsed_hit is None:
                ground_observations.append(
                    GroundObservation(
                        probe_id=ground.probe_id,
                        status="OK",
                        floor_z=None,
                        hit=None,
                        hit_z=None,
                        hit_is_ground=False,
                        ground_evidence_status=GROUND_EVIDENCE_NO_HIT,
                        captured_monotonic_s=captured,
                        captured_utc=captured_utc,
                        ray_origin=ray_origin,
                        ray_endpoint=ray_endpoint,
                    )
                )
                continue
            hit_tuple = parsed_hit["hit"]
            evidence_status = parsed_hit["evidence_status"]
            ground_observations.append(
                GroundObservation(
                    probe_id=ground.probe_id,
                    status="OK",
                    floor_z=(
                        float(hit_tuple[2])
                        if evidence_status == GROUND_EVIDENCE_GROUND
                        else None
                    ),
                    captured_monotonic_s=captured,
                    captured_utc=captured_utc,
                    hit=hit_tuple,
                    hit_z=float(hit_tuple[2]),
                    hit_label=parsed_hit["label_name"],
                    hit_label_id=parsed_hit["label_id"],
                    hit_actor_id=parsed_hit["actor_id"],
                    hit_actor_type=parsed_hit["actor_type"],
                    hit_normal=parsed_hit["normal"],
                    hit_is_ground=parsed_hit["hit_is_ground"],
                    ground_evidence_status=evidence_status,
                    ray_origin=ray_origin,
                    ray_endpoint=ray_endpoint,
                )
            )
            continue
        if value is None:
            ground_observations.append(
                GroundObservation(
                    probe_id=ground.probe_id,
                    status="OK",
                    floor_z=None,
                    hit=None,
                    hit_z=None,
                    hit_is_ground=None,
                    ground_evidence_status=GROUND_EVIDENCE_NO_HIT,
                    captured_monotonic_s=captured,
                    captured_utc=captured_utc,
                    ray_origin=ray_origin,
                    ray_endpoint=ray_endpoint,
                )
            )
            continue
        if not _finite_number(value):
            ground_observations.append(
                GroundObservation(
                    probe_id=ground.probe_id,
                    status="ERROR",
                    captured_monotonic_s=captured,
                    error=f"invalid_floor_value:{value!r}",
                    ray_origin=ray_origin,
                    ray_endpoint=ray_endpoint,
                )
            )
            continue
        floor_value = float(value)
        ground_observations.append(
            GroundObservation(
                probe_id=ground.probe_id,
                status="OK",
                floor_z=floor_value,
                captured_monotonic_s=captured,
                captured_utc=captured_utc,
                hit=(float(ground.x), float(ground.y), floor_value),
                hit_z=floor_value,
                hit_is_ground=None,
                ground_evidence_status=GROUND_EVIDENCE_LEGACY,
                ray_origin=ray_origin,
                ray_endpoint=ray_endpoint,
            )
        )

    finished = float(monotonic_clock())
    if finished > deadline:
        timed_out = True
    try:
        result = evaluate_dynamic_safety(
            plan,
            ray_observations=ray_observations,
            ground_observations=ground_observations,
            now_monotonic_s=finished,
            max_observation_age_s=float(max_observation_age_s),
            stop_distance_m=float(stop_distance_m),
            obstacle_clearance_m=float(obstacle_clearance_m),
            max_ground_z=float(max_ground_z),
            observation_started_monotonic_s=started_monotonic,
            floor_probe_z=float(floor_probe_z),
            floor_probe_depth_m=float(floor_probe_depth_m),
            unlabeled_reference_tolerance_m=float(
                unlabeled_reference_tolerance_m
            ),
            unlabeled_height_spread_tolerance_m=float(
                unlabeled_height_spread_tolerance_m
            ),
            unlabeled_probe_xy_tolerance_m=float(
                unlabeled_probe_xy_tolerance_m
            ),
            unlabeled_min_fresh_probes=int(unlabeled_min_fresh_probes),
        )
    except Exception as error:  # noqa: BLE001 - evaluator error fail-closed
        return _result(
            SAFETY_ERROR,
            "safety_evaluator_error",
            [f"safety_evaluator_error:{type(error).__name__}:{error}"],
            {
                **_plan_metadata(plan),
                "ray_observations": [
                    item.to_metadata() for item in ray_observations
                ],
                "ground_observations": [
                    item.to_metadata() for item in ground_observations
                ],
            },
        )
    metadata = dict(result.metadata)
    metadata["probe_timeout_s"] = round(float(probe_timeout_s), 4)
    metadata["probe_deadline_monotonic_s"] = round(deadline, 6)
    metadata["timed_out"] = bool(timed_out)
    metadata["probe_rpc_calls"] = int(probe_rpc_calls)
    metadata["observation_completed_monotonic_s"] = round(finished, 6)
    metadata["ray_observations"] = [
        item.to_metadata() for item in ray_observations
    ]
    metadata["ground_observations"] = [
        item.to_metadata() for item in ground_observations
    ]
    if timed_out and result.status != SAFETY_ERROR:
        return _result(
            SAFETY_ERROR,
            "raycast_error",
            ["probe_timeout", *result.reasons],
            metadata,
        )
    return _result(result.status, result.reason_code, result.reasons, metadata)
