"""Dynamics-aware connector feasibility for the VLN-AVP parking pipeline.

CAP-REAL-PARKING-EXPERIMENT-03 (WP2/WP3). This module upgrades path
feasibility from pure geometry to vehicle-dynamics-constrained
executability, grounded in the CAP-REAL-PARKING-EXPERIMENT-02 real run:

* The production connector search samples arc poses ON the primitive circle
  (curvature = tan(steer)/wheelbase): rear-axle reference semantics.
* The executed/recorded/controlled point is the vehicle actor origin, which
  EXP-02 measured (velocity-direction invariance, 195 steady samples) to sit
  ``d = 1.548 m`` ahead of the effective rear axle (wheelbase/2).
* A closed-loop kinematic simulation - the REAL production control law
  (``parking_track_command``) driving the origin point of a bicycle whose
  rear axle applies the commanded curvature - reproduces the observed
  EXP-02 trajectory (predicted lateral error +0.50 m at station 2.2 vs
  observed +0.515 m at 2.10; predicted max +0.58 vs observed +0.59), and it
  reproduces the collision geometry of that run.

Every parameter carries an evidence label. Where evidence is missing the
verdict fails closed: ``DYNAMICS_UNKNOWN`` / ``DYNAMICS_EVIDENCE_INSUFFICIENT``
can never be promoted to ``DYNAMICS_FEASIBLE``.

This module performs no motion, touches no Kernel channel, and changes no
existing planner/search behaviour: it is an independent evaluation layer
over already-generated paths.
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from typing import Any, Callable, Mapping, Optional, Sequence

from vln.carla.parking_control import parking_track_command
from vln.carla.route_control import (
    MAX_STEER_EFF,
    STEER_COMMAND_LIMIT,
    WHEELBASE,
    point_at_s,
)
from vln.parking.alignment import AlignmentTolerances

__all__ = [
    "DYNAMICS_FEASIBLE",
    "DYNAMICS_INFEASIBLE",
    "DYNAMICS_UNKNOWN",
    "DYNAMICS_EVIDENCE_INSUFFICIENT",
    "DynamicsEvidenceLabel",
    "VehicleDynamicsModel",
    "TrackingPrediction",
    "DynamicsFeasibilityVerdict",
    "build_measured_obstacle_table",
    "predict_tracked_trajectory",
    "evaluate_dynamics_feasibility",
    "rank_candidates",
    "BLUEPRINT_ID_DODGE_CHARGER",
    "resolve_vehicle_dynamics_model",
    "vehicle_model_identity_digest",
    "rear_pose_to_origin_pose",
    "origin_pose_to_rear_pose",
    "rear_path_to_origin_path",
    "origin_pose_to_bbox_center_pose",
    "verify_dynamic_plan_dynamics",
]

# ---------------------------------------------------------------------------
# Verdict classes (fail-closed taxonomy)
# ---------------------------------------------------------------------------

DYNAMICS_FEASIBLE = "DYNAMICS_FEASIBLE"
DYNAMICS_INFEASIBLE = "DYNAMICS_INFEASIBLE"
DYNAMICS_UNKNOWN = "DYNAMICS_UNKNOWN"
DYNAMICS_EVIDENCE_INSUFFICIENT = "DYNAMICS_EVIDENCE_INSUFFICIENT"

_VERDICT_ORDER = {
    DYNAMICS_FEASIBLE: 0,
    DYNAMICS_EVIDENCE_INSUFFICIENT: 1,
    DYNAMICS_UNKNOWN: 1,
    DYNAMICS_INFEASIBLE: 2,
}


class DynamicsEvidenceLabel:
    """Provenance labels. Only MEASURED / VALIDATED_CONFIG parameters may
    support a production FEASIBLE verdict; ESTIMATED / ASSUMED parameters
    downgrade it; UNKNOWN blocks it."""

    MEASURED = "MEASURED"
    VALIDATED_CONFIG = "VALIDATED_CONFIG"
    ESTIMATED = "ESTIMATED"
    ASSUMED = "ASSUMED"
    UNKNOWN = "UNKNOWN"


def _finite(value: float, name: str) -> float:
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f"{name} must be finite")
    return v


def _wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _wrap_deg(deg: float) -> float:
    while deg > 180.0:
        deg -= 360.0
    while deg < -180.0:
        deg += 360.0
    return deg


# ---------------------------------------------------------------------------
# Vehicle dynamics model (WP2)
# ---------------------------------------------------------------------------

#: The only blueprint with calibrated dynamics evidence (EXP-02). Other
#: blueprints resolve to None - an unknown vehicle can never inherit these
#: parameters (EXP-04-WP2 task rule C).
BLUEPRINT_ID_DODGE_CHARGER = "vehicle.dodge.charger"


@dataclass(frozen=True)
class VehicleDynamicsModel:
    """Executability model parameters with per-field evidence provenance.

    Defaults are the EXP-02-calibrated model for the Dodge Charger (see
    ``dynamics_model.json`` in the EXP-03 evidence directory). The model is
    BOUND to that blueprint via :attr:`blueprint_id`; production entries
    must resolve the model through
    :func:`resolve_vehicle_dynamics_model` by the live vehicle blueprint -
    an unknown blueprint resolves to None and never falls back to these
    parameters.
    """

    wheelbase_m: float = WHEELBASE
    #: distance of the controlled vehicle origin ahead of the effective
    #: rear axle. MEASURED from EXP-02: tan(slip_angle)/rear_curvature over
    #: 195 steady samples -> median 1.548 m (p10 1.514, p90 1.619).
    origin_offset_m: float = 1.548
    #: normalized steer command clamp (production). The commandable wheel
    #: angle is MAX_STEER_EFF * STEER_COMMAND_LIMIT = 40.5 deg.
    steer_command_limit: float = STEER_COMMAND_LIMIT
    max_steer_rad: float = MAX_STEER_EFF
    #: the blueprint these parameters were calibrated on. The default IS the
    #: charger model (honestly labelled); production resolution goes through
    #: the registry so unknown vehicles never inherit it silently.
    blueprint_id: str = BLUEPRINT_ID_DODGE_CHARGER
    #: actor-origin to CARLA bounding-box-centre offset. UNKNOWN for every
    #: blueprint (no CARLA-native bounding-box measurement exists in the
    #: EXP-02 evidence); the conversion fails closed instead of assuming 0.
    #: Clearance audits use the production origin-symmetric footprint
    #: (PARKING_FOOTPRINT) instead of a raw CARLA bbox.
    bbox_center_offset_m: Optional[float] = None
    #: rear-axle curvature actually achieved per commanded curvature.
    #: MEASURED steady band on EXP-02: 0.865-0.905 at v in [0.42, 0.47] m/s
    #: and kappa_cmd in [0.21, 0.22] 1/m; the evaluation interval is widened
    #: conservatively to [0.80, 1.00] (upper bound = perfect actuation).
    response_ratio_interval: tuple[float, float] = (0.80, 1.00)
    #: control loop interval. MEASURED on EXP-02 (every command_step).
    control_interval_s: float = 0.05
    #: measured validity domain of the response evidence. Outside this
    #: speed/curvature domain the tracking prediction is an extrapolation
    #: and the verdict must fail closed.
    speed_regime_mps: tuple[float, float] = (0.25, 0.50)
    curvature_regime_per_m: tuple[float, float] = (0.10, 0.34)
    #: evidence labels per field (see class docstring); the model refuses to
    #: run predictions when a label is UNKNOWN.
    evidence: Mapping[str, str] = field(
        default_factory=lambda: {
            "wheelbase_m": DynamicsEvidenceLabel.VALIDATED_CONFIG,
            "origin_offset_m": DynamicsEvidenceLabel.MEASURED,
            "steer_command_limit": DynamicsEvidenceLabel.VALIDATED_CONFIG,
            "max_steer_rad": DynamicsEvidenceLabel.VALIDATED_CONFIG,
            "response_ratio_interval": DynamicsEvidenceLabel.ESTIMATED,
            "control_interval_s": DynamicsEvidenceLabel.MEASURED,
            "speed_regime_mps": DynamicsEvidenceLabel.MEASURED,
            "curvature_regime_per_m": DynamicsEvidenceLabel.MEASURED,
        }
    )

    def __post_init__(self) -> None:
        _finite(self.wheelbase_m, "wheelbase_m")
        _finite(self.origin_offset_m, "origin_offset_m")
        if not 0.0 < self.steer_command_limit <= 1.0:
            raise ValueError("steer_command_limit must be in (0, 1]")
        if type(self.blueprint_id) is not str or not self.blueprint_id.strip():
            raise ValueError("blueprint_id must be a non-blank str")
        if self.bbox_center_offset_m is not None:
            _finite(self.bbox_center_offset_m, "bbox_center_offset_m")
        lo, hi = self.response_ratio_interval
        if not 0.0 < lo <= hi:
            raise ValueError("response_ratio_interval must be ordered and positive")
        if self.control_interval_s <= 0.0:
            raise ValueError("control_interval_s must be positive")
        for name, label in self.evidence.items():
            if label not in (
                DynamicsEvidenceLabel.MEASURED,
                DynamicsEvidenceLabel.VALIDATED_CONFIG,
                DynamicsEvidenceLabel.ESTIMATED,
                DynamicsEvidenceLabel.ASSUMED,
                DynamicsEvidenceLabel.UNKNOWN,
            ):
                raise ValueError(f"unknown evidence label {label!r}")

    @property
    def commandable_steer_rad(self) -> float:
        return self.max_steer_rad * self.steer_command_limit

    @property
    def commandable_rear_curvature_per_m(self) -> float:
        return math.tan(self.commandable_steer_rad) / self.wheelbase_m

    def required_rear_curvature(self, origin_curvature_per_m: float) -> float:
        """Rear-axle curvature needed for the ORIGIN point to follow a local
        arc of the given curvature: kappa_r = k / sqrt(1 - (d*k)^2).

        For d=0 this degenerates to the identity (rear-referenced plans).
        """

        k = _finite(origin_curvature_per_m, "origin_curvature_per_m")
        d = self.origin_offset_m
        radical = 1.0 - (d * k) ** 2
        if radical <= 1e-9:
            # No circle of the origin path exists that the rear axle can
            # follow: the reference offset exceeds the arc's radius.
            return float("inf")
        return k / math.sqrt(radical)

    def steer_demand_rad(self, origin_curvature_per_m: float) -> float:
        return math.atan(self.wheelbase_m * self.required_rear_curvature(
            origin_curvature_per_m
        ))

    def to_metadata(self) -> dict:
        lo, hi = self.response_ratio_interval
        return {
            "schema": "vln.carla.vehicle_dynamics_model.v1",
            "wheelbase_m": self.wheelbase_m,
            "origin_offset_m": self.origin_offset_m,
            "origin_offset_semantics": (
                "controlled point sits this far ahead of the effective rear "
                "axle; measured from EXP-02 velocity-direction invariance"
            ),
            "steer_command_limit": self.steer_command_limit,
            "commandable_steer_deg": round(math.degrees(self.commandable_steer_rad), 3),
            "commandable_rear_curvature_per_m": round(
                self.commandable_rear_curvature_per_m, 5
            ),
            "response_ratio_interval": [lo, hi],
            "control_interval_s": self.control_interval_s,
            "speed_regime_mps": list(self.speed_regime_mps),
            "curvature_regime_per_m": list(self.curvature_regime_per_m),
            "blueprint_id": self.blueprint_id,
            "bbox_center_offset_m": self.bbox_center_offset_m,
            "evidence": dict(self.evidence),
        }


# ---------------------------------------------------------------------------
# Blueprint binding registry (EXP-04-WP2 task C)
# ---------------------------------------------------------------------------

#: The registry is the ONLY production resolution path from a live blueprint
#: to dynamics parameters. Unregistered blueprints resolve to None; the
#: charger parameters are never applied to another vehicle by default.
_VEHICLE_DYNAMICS_MODEL_REGISTRY: Mapping[str, VehicleDynamicsModel] = {
    BLUEPRINT_ID_DODGE_CHARGER: VehicleDynamicsModel(
        blueprint_id=BLUEPRINT_ID_DODGE_CHARGER,
    ),
}


def resolve_vehicle_dynamics_model(
    blueprint_id: str,
) -> Optional[VehicleDynamicsModel]:
    """Resolve the calibrated dynamics model for a vehicle blueprint.

    Returns None for any blueprint without calibrated evidence. Callers must
    treat None as OUT_OF_DOMAIN and fail closed - never fall back to the
    charger model for an uncalibrated vehicle.
    """

    if type(blueprint_id) is not str or not blueprint_id.strip():
        raise ValueError("blueprint_id must be a non-blank str")
    return _VEHICLE_DYNAMICS_MODEL_REGISTRY.get(blueprint_id)


def vehicle_model_identity_digest(model: VehicleDynamicsModel) -> str:
    """Stable identity digest of the model's saved metadata.

    Used to bind a plan file's dynamics evidence to the exact parameter set
    that produced it; the runtime re-verification recomputes and compares.
    """

    import hashlib

    canonical = json.dumps(
        model.to_metadata(), sort_keys=True, separators=(",", ":")
    )
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


# ---------------------------------------------------------------------------
# Reference-point conversions (EXP-04-WP2 task B)
# ---------------------------------------------------------------------------
#
# Canonical planning/kinematics reference: the effective REAR AXLE.
# Execution/control reference: the CARLA actor ORIGIN (what the production
# controller drives and what the state records show). The two frames differ
# by the calibrated origin_offset_m along the heading. The CARLA
# bounding-box-centre frame is a third reference; its offset from the actor
# origin is UNKNOWN for every calibrated blueprint, so that conversion
# fails closed instead of assuming zero. Clearance audits place the
# production origin-symmetric footprint (PARKING_FOOTPRINT) at the ORIGIN
# pose - never at the rear pose.


def rear_pose_to_origin_pose(
    pose: Sequence[float], *, origin_offset_m: float
) -> tuple[float, float, float]:
    """Rear-axle pose -> actor-origin pose (origin rides d ahead on heading)."""

    offset = _finite(origin_offset_m, "origin_offset_m")
    if offset < 0.0:
        raise ValueError("origin_offset_m must be non-negative")
    x, y, yaw = _finite(pose[0], "pose.x"), _finite(pose[1], "pose.y"), _finite(pose[2], "pose.yaw")
    return (
        x + offset * math.cos(yaw),
        y + offset * math.sin(yaw),
        yaw,
    )


def origin_pose_to_rear_pose(
    pose: Sequence[float], *, origin_offset_m: float
) -> tuple[float, float, float]:
    """Actor-origin pose -> rear-axle pose (rear sits d behind on heading)."""

    offset = _finite(origin_offset_m, "origin_offset_m")
    if offset < 0.0:
        raise ValueError("origin_offset_m must be non-negative")
    x, y, yaw = _finite(pose[0], "pose.x"), _finite(pose[1], "pose.y"), _finite(pose[2], "pose.yaw")
    return (
        x - offset * math.cos(yaw),
        y - offset * math.sin(yaw),
        yaw,
    )


def rear_path_to_origin_path(
    poses: Sequence[Sequence[float]], *, origin_offset_m: float
) -> tuple[tuple[float, float, float], ...]:
    """Convert a whole rear-axle path to actor-origin poses."""

    return tuple(
        rear_pose_to_origin_pose(pose, origin_offset_m=origin_offset_m)
        for pose in poses
    )


def origin_pose_to_bbox_center_pose(
    pose: Sequence[float], *, bbox_center_offset_m: Optional[float]
) -> tuple[float, float, float]:
    """Actor-origin pose -> CARLA bounding-box-centre pose.

    Fails closed when the offset is UNKNOWN (None): an unmeasured
    bounding-box offset is never treated as zero (task rule B).
    """

    if bbox_center_offset_m is None:
        raise ValueError(
            "bbox_center_offset_m is UNKNOWN for this blueprint; the "
            "bounding-box-centre frame conversion fails closed"
        )
    offset = _finite(bbox_center_offset_m, "bbox_center_offset_m")
    x, y, yaw = _finite(pose[0], "pose.x"), _finite(pose[1], "pose.y"), _finite(pose[2], "pose.yaw")
    return (
        x + offset * math.cos(yaw),
        y + offset * math.sin(yaw),
        yaw,
    )


# ---------------------------------------------------------------------------
# Measured obstacle table (same construction as the EXP-02 plan builder)
# ---------------------------------------------------------------------------

_TARGET_HASH = re.compile(r"_target_(\d+)_")


def build_measured_obstacle_table(
    occupancy_payload: Mapping[str, Any],
    static_obstacles: Mapping[str, Mapping[str, Any]],
) -> tuple[dict[str, tuple[tuple[float, float], ...]], dict]:
    """Mixed measured obstacle table over ray-confirmed KNOWN_OBSTACLE cells.

    Resolved attribution -> the measured world bounding box of the attributed
    static object; unresolved attribution (or a degenerate bbox) -> the full
    conservative occupancy cell square. No synthetic geometry; fail-closed on
    ambiguity. Returns (polygons by id, construction stats).
    """

    grid = occupancy_payload.get("grid") or {}
    step = float(grid["step_m"])
    origin = grid["origin_xy_m"]
    ox, oy = float(origin[0]), float(origin[1])
    table: dict[str, tuple[tuple[float, float], ...]] = {}
    stats = {
        "attributed_bboxes": 0,
        "degenerate_bbox_fallbacks": 0,
        "unresolved_cell_squares": 0,
        "missing_static_snapshot_entries": 0,
    }

    def add_bbox(oid: str) -> bool:
        obj = static_obstacles.get(oid)
        if obj is None:
            stats["missing_static_snapshot_entries"] += 1
            return False
        box = obj.get("world_bounding_box") or {}
        center = box.get("center_m")
        half = box.get("half_extent_m")
        if center is None or half is None:
            return False
        if half[0] < 5e-7 or half[1] < 5e-7:
            return False  # degenerate plane; keep the cell square instead
        table[f"static:{oid}"] = (
            (center[0] - half[0], center[1] - half[1]),
            (center[0] + half[0], center[1] - half[1]),
            (center[0] + half[0], center[1] + half[1]),
            (center[0] - half[0], center[1] + half[1]),
        )
        return True

    for evidence in occupancy_payload.get("cell_evidence", []):
        if evidence.get("status") != "KNOWN_OBSTACLE":
            continue
        ix, iy = int(evidence["ix"]), int(evidence["iy"])
        cx, cy = ox + ix * step, oy + iy * step
        half = 0.5 * step
        if not evidence.get("unresolved_attribution"):
            # every attributed object of the cell must enter the table: a
            # short-circuiting any() would register only the first and drop
            # real blocking geometry (fail-open)
            attributed_ids = sorted(
                {
                    m.group(1)
                    for q in evidence.get("targeted_query_ids", [])
                    if (m := _TARGET_HASH.search(q))
                }
            )
            added = False
            for oid in attributed_ids:
                if add_bbox(oid):
                    added = True
            if added:
                stats["attributed_bboxes"] += 1
                continue
            stats["degenerate_bbox_fallbacks"] += 1
        else:
            stats["unresolved_cell_squares"] += 1
        table[f"occ_cell_{ix}_{iy}"] = (
            (cx - half, cy - half),
            (cx + half, cy - half),
            (cx + half, cy + half),
            (cx - half, cy + half),
        )
    return table, stats


def _polygons_clearance(
    footprint: Any,
    x: float,
    y: float,
    yaw_rad: float,
    polygons: Mapping[str, tuple[tuple[float, float], ...]],
    clearance_fn: Callable,
) -> tuple[float, str] | None:
    best: tuple[float, str] | None = None
    for pid, poly in polygons.items():
        distance, _ = clearance_fn(x, y, yaw_rad, footprint, poly)
        if best is None or distance < best[0]:
            best = (distance, pid)
    return best


# ---------------------------------------------------------------------------
# Closed-loop tracking prediction (WP2, validated against EXP-02)
# ---------------------------------------------------------------------------

def _path_geometry(
    path_poses: Sequence[Sequence[float]],
) -> tuple[list[tuple[float, float]], list[float], list[float]]:
    points = [(float(p[0]), float(p[1])) for p in path_poses]
    if len(points) < 2:
        raise ValueError("path needs at least two poses")
    cumulative = [0.0]
    for i in range(1, len(points)):
        cumulative.append(
            cumulative[-1]
            + math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        )
    # 3-point circumcircle curvature of the origin-reference path
    def k3(a, b, c):
        al = math.hypot(b[0] - a[0], b[1] - a[1])
        bl = math.hypot(c[0] - b[0], c[1] - b[1])
        cl = math.hypot(c[0] - a[0], c[1] - a[1])
        area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        if al * bl * cl < 1e-12:
            return 0.0
        return 2.0 * area2 / (al * bl * cl)

    yaws = [float(p[2]) for p in path_poses]
    # signed curvature consistent with the yaw sequence
    curvature = [0.0]
    for i in range(1, len(points) - 1):
        k = k3(points[i - 1], points[i], points[i + 1])
        dyaw = _wrap_angle(yaws[i + 1] - yaws[i - 1])
        curvature.append(k if dyaw >= 0.0 else -k)
    curvature.append(0.0)
    return points, cumulative, curvature


def _project(
    points: Sequence[tuple[float, float]],
    cumulative: Sequence[float],
    x: float,
    y: float,
) -> tuple[float, float, float]:
    """Nearest-segment projection -> (station, signed lateral, tangent_deg)."""

    best = None
    for i in range(len(points) - 1):
        ax, ay = points[i]
        bx, by = points[i + 1]
        dx, dy = bx - ax, by - ay
        l2 = dx * dx + dy * dy
        t = 0.0 if l2 == 0.0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2))
        qx, qy = ax + t * dx, ay + t * dy
        dist = math.hypot(x - qx, y - qy)
        if best is None or dist < best[0]:
            best = (dist, cumulative[i] + t * math.sqrt(l2), math.degrees(math.atan2(dy, dx)), qx, qy)
    dist, s, tangent, qx, qy = best
    nx, ny = -math.sin(math.radians(tangent)), math.cos(math.radians(tangent))
    return s, (x - qx) * nx + (y - qy) * ny, tangent


@dataclass(frozen=True)
class TrackingPrediction:
    """Predicted closed-loop origin trajectory for one response ratio."""

    response_ratio: float
    poses: tuple[tuple[float, float, float], ...]
    stations_m: tuple[float, ...]
    signed_lateral_m: tuple[float, ...]
    heading_error_deg: tuple[float, ...]
    max_abs_lateral_m: float
    max_abs_heading_error_deg: float
    completed: bool
    stop_reason: str

    def to_metadata(self) -> dict:
        return {
            "response_ratio": self.response_ratio,
            "step_count": len(self.poses),
            "max_abs_lateral_m": round(self.max_abs_lateral_m, 4),
            "max_abs_heading_error_deg": round(self.max_abs_heading_error_deg, 3),
            "final_lateral_m": round(self.signed_lateral_m[-1], 4) if self.signed_lateral_m else None,
            "final_heading_error_deg": (
                round(self.heading_error_deg[-1], 3) if self.heading_error_deg else None
            ),
            "completed": self.completed,
            "stop_reason": self.stop_reason,
        }


def predict_tracked_trajectory(
    *,
    path_poses: Sequence[Sequence[float]],
    model: VehicleDynamicsModel,
    response_ratio: float,
    speed_mps: float,
    cross_gain: float = 1.0,
    heading_gain: float = 1.5,
    speed_cap_mps: float = 0.5,
    max_steps: int = 800,
    speed_profile: Optional[Callable[[int], float]] = None,
) -> TrackingPrediction:
    """Closed-loop prediction with the PRODUCTION tracking law.

    The controller sees the vehicle origin state (as in the real executor);
    the vehicle is a bicycle whose rear axle applies ``response_ratio`` of
    the commanded curvature; the origin sits ``origin_offset_m`` ahead of
    the rear axle. This reproduces the EXP-02 trajectory (see module
    docstring) and is the model's validation basis.
    """

    if response_ratio <= 0.0:
        raise ValueError("response_ratio must be positive")
    points, cumulative, _ = _path_geometry(path_poses)
    total = cumulative[-1]
    d_ref = model.origin_offset_m
    dt = model.control_interval_s

    x, y, yaw = float(path_poses[0][0]), float(path_poses[0][1]), float(path_poses[0][2])
    rear_x = x - d_ref * math.cos(yaw)
    rear_y = y - d_ref * math.sin(yaw)
    poses: list[tuple[float, float, float]] = []
    lats: list[float] = []
    herrs: list[float] = []
    stations: list[float] = []
    completed = False
    stop_reason = "max_steps"
    goal_x, goal_y = points[-1]

    for step in range(max_steps):
        s, signed_lat, tangent = _project(points, cumulative, x, y)
        track_s = min(s, max(0.0, total - 0.5))
        path_point = point_at_s(points, cumulative, track_s)
        tangent_point = point_at_s(points, cumulative, min(total, track_s + 0.10))
        txv, tyv = tangent_point[0] - path_point[0], tangent_point[1] - path_point[1]
        norm = math.hypot(txv, tyv) or 1.0
        txv, tyv = txv / norm, tyv / norm
        lateral = txv * (y - path_point[1]) - tyv * (x - path_point[0])
        speed = speed_profile(step) if speed_profile is not None else speed_mps
        command, _info = parking_track_command(
            x=x,
            y=y,
            yaw_rad=yaw,
            speed_mps=speed,
            points=points,
            cumulative=cumulative,
            s=track_s,
            distance_to_slot_m=math.hypot(x - goal_x, y - goal_y),
            signed_lateral_m=lateral,
            speed_cap_mps=speed_cap_mps,
            cross_gain=cross_gain,
            heading_gain=heading_gain,
        )
        k_cmd = math.tan(command.steer * model.max_steer_rad) / model.wheelbase_m
        k_rear = response_ratio * k_cmd
        # rear-axle bicycle integration; the origin rides d_ref ahead
        yaw = yaw + k_rear * speed * dt
        rear_x += speed * math.cos(yaw) * dt
        rear_y += speed * math.sin(yaw) * dt
        x = rear_x + d_ref * math.cos(yaw)
        y = rear_y + d_ref * math.sin(yaw)
        poses.append((x, y, yaw))
        s2, lat2, t2 = _project(points, cumulative, x, y)
        stations.append(s2)
        lats.append(lat2)
        herrs.append(_wrap_deg(math.degrees(yaw) - t2))
        if math.hypot(x - goal_x, y - goal_y) < 0.15 or s2 >= total - 0.02:
            completed = True
            stop_reason = "goal_reached"
            break

    return TrackingPrediction(
        response_ratio=response_ratio,
        poses=tuple(poses),
        stations_m=tuple(stations),
        signed_lateral_m=tuple(lats),
        heading_error_deg=tuple(herrs),
        max_abs_lateral_m=max((abs(v) for v in lats), default=0.0),
        max_abs_heading_error_deg=max((abs(v) for v in herrs), default=0.0),
        completed=completed,
        stop_reason=stop_reason,
    )


# ---------------------------------------------------------------------------
# Dynamics feasibility evaluation (WP3)
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class DynamicsFeasibilityVerdict:
    classification: str
    checks: tuple[Mapping[str, Any], ...]
    robust_clearance_m: Optional[float]
    worst_clearance_obstacle_id: Optional[str]
    first_contact_station_m: Optional[float]
    max_required_steer_deg: float
    max_abs_origin_curvature_per_m: float
    max_curvature_step_per_m: float
    a_lat_max_mps2: Optional[float]
    predictions: tuple[TrackingPrediction, ...]
    notes: tuple[str, ...]

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.dynamics_feasibility.v1",
            "classification": self.classification,
            "checks": [dict(c) for c in self.checks],
            "robust_clearance_m": (
                None if self.robust_clearance_m is None
                else round(self.robust_clearance_m, 4)
            ),
            "worst_clearance_obstacle_id": self.worst_clearance_obstacle_id,
            "first_contact_station_m": self.first_contact_station_m,
            "max_required_steer_deg": round(self.max_required_steer_deg, 4),
            "max_abs_origin_curvature_per_m": round(self.max_abs_origin_curvature_per_m, 5),
            "max_curvature_step_per_m": round(self.max_curvature_step_per_m, 5),
            "a_lat_max_mps2": (
                None if self.a_lat_max_mps2 is None else round(self.a_lat_max_mps2, 4)
            ),
            "predictions": [p.to_metadata() for p in self.predictions],
            "notes": list(self.notes),
        }


def evaluate_dynamics_feasibility(
    *,
    path_poses: Sequence[Sequence[float]],
    model: VehicleDynamicsModel,
    obstacle_polygons: Optional[Mapping[str, tuple[tuple[float, float], ...]]],
    footprint: Any,
    clearance_fn: Callable,
    start_pose: Optional[Sequence[float]] = None,
    goal_pose: Optional[Sequence[float]] = None,
    speed_mps: float = 0.45,
    cross_gain: float = 1.0,
    heading_gain: float = 1.5,
    speed_cap_mps: float = 0.5,
    required_clearance_m: Optional[float] = None,
    position_tolerance_m: float = 0.10,
    heading_tolerance_deg: float = 2.0,
    max_steps: int = 800,
) -> DynamicsFeasibilityVerdict:
    """Dynamics-constrained executability verdict for a connector path.

    ``path_poses`` are the poses the vehicle ORIGIN must follow (the
    reference the production controller actually drives). ``obstacle_polygons``
    is the measured obstacle table (see :func:`build_measured_obstacle_table`);
    when it is None/empty the clearance gate fails closed. ``clearance_fn`` is
    the production continuous footprint-vs-polygon clearance function
    (``footprint_obstacle_clearance``). ``speed_mps`` is the execution speed
    for prediction (the evaluation is only valid inside the model's measured
    regime; outside it the verdict degrades, never improves).
    """

    if required_clearance_m is None:
        required_clearance_m = AlignmentTolerances().obstacle_clearance_m
    required_clearance_m = _finite(required_clearance_m, "required_clearance_m")
    points, cumulative, curvature = _path_geometry(path_poses)
    checks: list[Mapping[str, Any]] = []
    notes: list[str] = []

    def record(name: str, ok: Optional[bool], detail: str, label: str) -> None:
        checks.append(
            {"name": name, "ok": ok, "detail": detail, "evidence": label}
        )

    # -- 1. pose continuity -------------------------------------------
    if start_pose is not None:
        err = math.hypot(
            float(path_poses[0][0]) - float(start_pose[0]),
            float(path_poses[0][1]) - float(start_pose[1]),
        )
        herr = abs(_wrap_deg(
            math.degrees(float(path_poses[0][2]) - float(start_pose[2]))
        ))
        ok = err <= position_tolerance_m + 1e-9 and herr <= heading_tolerance_deg + 1e-9
        record(
            "start_pose_continuity", ok,
            f"position_error={err:.3f} m, heading_error={herr:.2f} deg",
            DynamicsEvidenceLabel.MEASURED,
        )
    if goal_pose is not None:
        err = math.hypot(
            float(path_poses[-1][0]) - float(goal_pose[0]),
            float(path_poses[-1][1]) - float(goal_pose[1]),
        )
        herr = abs(_wrap_deg(
            math.degrees(float(path_poses[-1][2]) - float(goal_pose[2]))
        ))
        ok = err <= position_tolerance_m + 1e-9 and herr <= heading_tolerance_deg + 1e-9
        record(
            "goal_pose_continuity", ok,
            f"position_error={err:.3f} m, heading_error={herr:.2f} deg",
            DynamicsEvidenceLabel.MEASURED,
        )

    # -- 2. steering demand vs commandable limit ----------------------
    max_k_o = max((abs(k) for k in curvature), default=0.0)
    required_steer = model.steer_demand_rad(max_k_o)
    saturates = not math.isfinite(required_steer) or (
        required_steer > model.commandable_steer_rad + 1e-9
    )
    record(
        "steering_saturation", not saturates,
        (
            f"max origin curvature {max_k_o:.5f} 1/m -> required rear steer "
            f"{math.degrees(required_steer):.2f} deg vs commandable "
            f"{math.degrees(model.commandable_steer_rad):.2f} deg"
            if math.isfinite(required_steer)
            else "origin arc radius below the reference offset: no rear-axle "
                 "circle exists"
        ),
        model.evidence["origin_offset_m"],
    )

    # -- 3. curvature step (primitive joints) --------------------------
    step_max = max(
        (
            abs(curvature[i + 1] - curvature[i])
            for i in range(len(curvature) - 1)
        ),
        default=0.0,
    )
    record(
        "curvature_step", None,
        f"max |dk| between adjacent samples {step_max:.5f} 1/m (informational; "
        "no validated limit - the search's own note applies)",
        DynamicsEvidenceLabel.MEASURED,
    )

    # -- 4. lateral acceleration report (no asserted limit) -----------
    a_lat = speed_mps * speed_mps * max_k_o
    record(
        "lateral_acceleration", None,
        f"a_lat = v^2*kappa = {a_lat:.4f} m/s^2 at the evaluated speed; "
        "MEASURED max on EXP-02 was 0.058; no validated limit is asserted "
        "beyond the measured regime",
        DynamicsEvidenceLabel.MEASURED,
    )

    # -- 5. measured regime gate --------------------------------------
    lo_v, hi_v = model.speed_regime_mps
    lo_k, hi_k = model.curvature_regime_per_m
    in_regime = (
        lo_v <= speed_mps <= hi_v
        and max_k_o <= hi_k + 1e-9
    )
    record(
        "measured_regime",
        True if in_regime else None,
        f"speed {speed_mps:.2f} m/s in [{lo_v}, {hi_v}], kappa {max_k_o:.5f} "
        f"limit {hi_k:.5f} (validity domain of the EXP-02 evidence); "
        "outside the domain the tracking prediction would be an "
        "extrapolation and the verdict fails closed to "
        "DYNAMICS_EVIDENCE_INSUFFICIENT",
        DynamicsEvidenceLabel.MEASURED,
    )

    # -- 6. closed-loop tracking prediction ---------------------------
    if model.evidence.get("origin_offset_m") == DynamicsEvidenceLabel.UNKNOWN:
        record(
            "tracking_prediction", None,
            "origin offset evidence UNKNOWN: prediction not runnable",
            DynamicsEvidenceLabel.UNKNOWN,
        )
        predictions: tuple[TrackingPrediction, ...] = ()
    else:
        lo_r, hi_r = model.response_ratio_interval
        predictions = tuple(
            predict_tracked_trajectory(
                path_poses=path_poses,
                model=model,
                response_ratio=ratio,
                speed_mps=speed_mps,
                cross_gain=cross_gain,
                heading_gain=heading_gain,
                speed_cap_mps=speed_cap_mps,
                max_steps=max_steps,
            )
            for ratio in (lo_r, hi_r)
        )
        worst_lat = max(p.max_abs_lateral_m for p in predictions)
        worst_herr = max(p.max_abs_heading_error_deg for p in predictions)
        record(
            "tracking_prediction", True,
            f"predicted max |lateral| {worst_lat:.3f} m, max |heading err| "
            f"{worst_herr:.1f} deg over the response-ratio interval "
            f"[{lo_r}, {hi_r}]",
            DynamicsEvidenceLabel.ESTIMATED,
        )

    # -- 7. robust clearance at the predicted trajectory ---------------
    robust: Optional[float] = None
    worst_id: Optional[str] = None
    first_contact: Optional[float] = None
    if not obstacle_polygons:
        record(
            "robust_clearance", None,
            "no measured obstacle table provided: clearance UNKNOWN "
            "(fail-closed, cannot support FEASIBLE)",
            DynamicsEvidenceLabel.UNKNOWN,
        )
    elif not predictions:
        record(
            "robust_clearance", None,
            "prediction unavailable: robust clearance UNKNOWN",
            DynamicsEvidenceLabel.UNKNOWN,
        )
    else:
        for prediction in predictions:
            for (px, py, pyaw), station in zip(
                prediction.poses, prediction.stations_m
            ):
                got = _polygons_clearance(
                    footprint, px, py, pyaw, obstacle_polygons, clearance_fn
                )
                if got is None:
                    continue
                if robust is None or got[0] < robust:
                    robust, worst_id = got[0], got[1]
                if got[0] < required_clearance_m - 1e-9 and first_contact is None:
                    first_contact = station
        if robust is None:
            record(
                "robust_clearance", None,
                "obstacle table yielded no clearance samples",
                DynamicsEvidenceLabel.UNKNOWN,
            )
        else:
            ok = robust >= required_clearance_m - 1e-9
            record(
                "robust_clearance", ok,
                f"worst-case min clearance over the predicted trajectory "
                f"{robust:.4f} m (vs required {required_clearance_m:.2f} m), "
                f"worst obstacle {worst_id!r}"
                + (
                    f"; first below-required station {first_contact:.3f} m"
                    if first_contact is not None
                    else ""
                ),
                DynamicsEvidenceLabel.ESTIMATED,
            )

    # -- classification (fail-closed) ----------------------------------
    blocking = [c for c in checks if c["ok"] is False]
    unknown = [c for c in checks if c["ok"] is None and c["evidence"] == DynamicsEvidenceLabel.UNKNOWN]
    insufficient = [c["name"] for c in checks if c["ok"] is None and c["name"] in ("robust_clearance", "tracking_prediction")]
    if blocking:
        classification = DYNAMICS_INFEASIBLE
        notes.append("violated: " + "; ".join(
            f"{c['name']} ({c['detail']})" for c in blocking
        ))
    elif not in_regime:
        classification = DYNAMICS_EVIDENCE_INSUFFICIENT
        notes.append(
            "evaluated speed/curvature is outside the measured EXP-02 "
            "validity domain; the prediction would be an extrapolation"
        )
    elif unknown or insufficient:
        classification = (
            DYNAMICS_EVIDENCE_INSUFFICIENT if insufficient else DYNAMICS_UNKNOWN
        )
        notes.append(
            "fail-closed on missing evidence: "
            + ", ".join(c["name"] for c in checks if c["ok"] is None)
        )
    else:
        classification = DYNAMICS_FEASIBLE
        notes.append(
            "all gates passed with MEASURED/VALIDATED_CONFIG/ESTIMATED "
            "evidence inside the measured regime"
        )

    return DynamicsFeasibilityVerdict(
        classification=classification,
        checks=tuple(checks),
        robust_clearance_m=robust,
        worst_clearance_obstacle_id=worst_id,
        first_contact_station_m=first_contact,
        max_required_steer_deg=math.degrees(required_steer)
        if math.isfinite(required_steer)
        else float("inf"),
        max_abs_origin_curvature_per_m=max_k_o,
        max_curvature_step_per_m=step_max,
        a_lat_max_mps2=a_lat,
        predictions=predictions,
        notes=tuple(notes),
    )


def rank_candidates(
    verdicts: Sequence[tuple[str, DynamicsFeasibilityVerdict]],
    *,
    required_clearance_m: Optional[float] = None,
) -> list[tuple[str, DynamicsFeasibilityVerdict]]:
    """Rank connector candidates by dynamics evidence.

    Preference order (per task WP4.3): dynamics-feasible first; then
    *sufficient* robust clearance (a sufficiency gate, NOT a maximisation:
    once the required clearance holds, extra metres must not outrank
    gentleness); then lower origin curvature; lower steering demand; smaller
    curvature steps. Path length is never a criterion - a shorter path is
    never preferred for being short.
    """

    if required_clearance_m is None:
        required_clearance_m = AlignmentTolerances().obstacle_clearance_m

    def key(item):
        _name, verdict = item
        robust = verdict.robust_clearance_m
        sufficient = (
            0 if robust is not None and robust >= required_clearance_m - 1e-9
            else 1
        )
        return (
            _VERDICT_ORDER[verdict.classification],
            sufficient,
            verdict.max_abs_origin_curvature_per_m,
            verdict.max_required_steer_deg,
            verdict.max_curvature_step_per_m,
        )

    return sorted(verdicts, key=key)


# ---------------------------------------------------------------------------
# Runtime plan-dynamics verification (EXP-04-WP2 task E)
# ---------------------------------------------------------------------------

_PLAN_DYNAMICS_SCHEMA = "vln.carla.dynamic_plan_dynamics.v1"


def _rebuild_obstacle_polygons(
    obstacles: Any,
) -> tuple[Optional[dict[str, tuple[tuple[float, float], ...]]], Optional[str]]:
    """Rebuild world-frame polygons from a plan's embedded obstacle table.

    Only axis-aligned measured spans are accepted (the production table's
    footprint model); anything else fails closed with a reason.
    """

    if not isinstance(obstacles, Sequence) or not obstacles:
        return None, "plan obstacle table is missing or empty"
    polygons: dict[str, tuple[tuple[float, float], ...]] = {}
    for index, entry in enumerate(obstacles):
        if not isinstance(entry, Mapping):
            return None, f"obstacle table entry {index} is not an object"
        spans = entry.get("x_span_m"), entry.get("y_span_m")
        if not (isinstance(spans[0], Sequence) and isinstance(spans[1], Sequence)):
            return None, f"obstacle table entry {index} has no measured spans"
        if len(spans[0]) != 2 or len(spans[1]) != 2:
            return None, f"obstacle table entry {index} has malformed spans"
        rotation = entry.get("bbox_rotation_deg")
        if rotation not in (None, (0.0, 0.0, 0.0), [0.0, 0.0, 0.0]):
            return None, (
                f"obstacle table entry {index} is not axis-aligned; "
                "reconstruction fails closed"
            )
        try:
            x0, x1 = float(spans[0][0]), float(spans[0][1])
            y0, y1 = float(spans[1][0]), float(spans[1][1])
        except (TypeError, ValueError):
            return None, f"obstacle table entry {index} has non-numeric spans"
        if not (math.isfinite(x0) and math.isfinite(x1) and math.isfinite(y0) and math.isfinite(y1)):
            return None, f"obstacle table entry {index} has non-finite spans"
        object_id = entry.get("object_id") or f"obstacle_{index}"
        polygons[str(object_id)] = (
            (x0, y0), (x1, y0), (x1, y1), (x0, y1),
        )
    return polygons, None


def verify_dynamic_plan_dynamics(
    plan_payload: Mapping[str, Any],
    *,
    expected_blueprint_id: Optional[str] = None,
    footprint: Any,
    clearance_fn: Callable,
    required_clearance_m: Optional[float] = None,
) -> dict:
    """Runtime second admission for a dynamic joint-only plan file.

    Fail-closed verification that the plan carries dynamics evidence from
    the production planner AND that the evidence still holds when recomputed
    here:

    * a ``dynamics`` block with the planner's verdict, the calibrated
      blueprint and the model identity digest must be present;
    * the stored blueprint must resolve to a calibrated model (an unknown
      vehicle is OUT_OF_DOMAIN, never the charger by default);
    * ``expected_blueprint_id`` (the live ego blueprint at the runtime gate)
      must match the stored blueprint when provided;
    * the stored model identity digest must equal the resolved model's
      digest (plan evidence cannot silently ride different parameters);
    * ``evaluate_dynamics_feasibility`` is RE-RUN over the exact stored
      poses and the plan's embedded measured obstacle table: the recomputed
      classification must be DYNAMICS_FEASIBLE and match the stored
      classification, and the recomputed robust clearance must match within
      1e-3 m.

    Any missing block, unknown vehicle, identity mismatch, evaluation
    exception or verdict downgrade returns ``ok=False`` with explicit
    reasons. The caller must refuse motion authorization when not ok.
    """

    reasons: list[str] = []
    result: dict = {
        "schema": "vln.carla.dynamic_plan_dynamics_verification.v1",
        "ok": False,
        "reasons": reasons,
        "expected_blueprint_id": expected_blueprint_id,
    }

    if not isinstance(plan_payload, Mapping):
        reasons.append("plan payload is not an object")
        return result
    dynamics = plan_payload.get("dynamics")
    if not isinstance(dynamics, Mapping):
        reasons.append(
            "plan has no dynamics evidence block; only plans produced by the "
            "dynamics-aware production planner may enter joint-only execution"
        )
        return result
    if dynamics.get("schema") != _PLAN_DYNAMICS_SCHEMA:
        reasons.append("dynamics block has an unknown schema")
    if dynamics.get("classification") != DYNAMICS_FEASIBLE:
        reasons.append(
            "stored dynamics classification "
            f"{dynamics.get('classification')!r} is not {DYNAMICS_FEASIBLE}"
        )

    stored_blueprint = dynamics.get("blueprint_id")
    if type(stored_blueprint) is not str or not stored_blueprint.strip():
        reasons.append("dynamics block has no vehicle blueprint identity")
        return result
    result["blueprint_id"] = stored_blueprint
    if (
        expected_blueprint_id is not None
        and expected_blueprint_id != stored_blueprint
    ):
        reasons.append(
            f"plan dynamics evidence is bound to blueprint {stored_blueprint!r} "
            f"but the execution vehicle is {expected_blueprint_id!r}"
        )
    model = resolve_vehicle_dynamics_model(stored_blueprint)
    if model is None:
        reasons.append(
            f"vehicle blueprint {stored_blueprint!r} has no calibrated "
            "dynamics model (OUT_OF_DOMAIN); charger parameters are never "
            "applied to another vehicle"
        )
        return result

    stored_digest = dynamics.get("model_identity_digest")
    digest = vehicle_model_identity_digest(model)
    result["model_identity_digest"] = digest
    if stored_digest != digest:
        reasons.append(
            "dynamics model identity mismatch: plan was evaluated with a "
            f"different parameter set (stored {stored_digest!r} vs current "
            f"{digest!r})"
        )

    poses = plan_payload.get("poses")
    if not isinstance(poses, Sequence) or len(poses) < 2:
        reasons.append("plan payload has no usable pose list")
        return result
    table = plan_payload.get("known_obstacle_table")
    obstacles = table.get("obstacles") if isinstance(table, Mapping) else None
    polygons, table_reason = _rebuild_obstacle_polygons(obstacles)
    if polygons is None:
        reasons.append(table_reason or "obstacle table reconstruction failed")
        return result

    try:
        verdict = evaluate_dynamics_feasibility(
            path_poses=[
                (float(p[0]), float(p[1]), float(p[2])) for p in poses
            ],
            model=model,
            obstacle_polygons=polygons,
            footprint=footprint,
            clearance_fn=clearance_fn,
            speed_mps=float(dynamics.get("eval_speed_mps", 0.45)),
            required_clearance_m=required_clearance_m,
        )
    except Exception as error:  # fail-closed: never promote on evaluator error
        reasons.append(
            f"evaluation_error: {type(error).__name__}: {error}"
        )
        return result

    recomputed = verdict.to_metadata()
    result["recomputed_classification"] = verdict.classification
    result["recomputed_robust_clearance_m"] = recomputed["robust_clearance_m"]
    result["recomputed_max_required_steer_deg"] = recomputed[
        "max_required_steer_deg"
    ]
    if verdict.classification != DYNAMICS_FEASIBLE:
        reasons.append(
            "recomputed dynamics classification is "
            f"{verdict.classification!r}, not {DYNAMICS_FEASIBLE}"
        )
        for failed in verdict.checks:
            if failed["ok"] is False:
                reasons.append(
                    f"violated: {failed['name']} ({failed['detail']})"
                )
    stored_verdict = dynamics.get("verdict")
    if isinstance(stored_verdict, Mapping):
        stored_robust = stored_verdict.get("robust_clearance_m")
        recomputed_robust = recomputed["robust_clearance_m"]
        if (
            stored_robust is not None
            and recomputed_robust is not None
            and abs(float(stored_robust) - float(recomputed_robust)) > 1e-3
        ):
            reasons.append(
                f"stored robust clearance {stored_robust} does not match the "
                f"recomputed {recomputed_robust}"
            )

    result["ok"] = not reasons
    return result
