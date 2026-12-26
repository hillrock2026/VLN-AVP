"""CAP-SIM-LOOP-13-WP4-A2-2: controlled calibration-only start-pose input.

The calibration staging pose is an explicit typed request.  It is never
derived from normal parking target selection/binding or the Alignment
reference pose, and it is never applied by teleporting the ego.  Production
callers stage through the existing reposition planner/executor (single-use
Kernel permits), then capture a fresh live scene/occupancy observation before
the unchanged calibration qualification runs.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, replace
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.dynamic_obstacle_constraint import (
    STATUS_CLEAR,
    DynamicActorObstacle,
    DynamicObstacleConstraint,
)
from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
)
from vln.carla.parking_geometry import Footprint
from vln.carla.reposition_maneuvers import (
    DEFAULT_ALIGNMENT_BUDGET_M,
    plan_reposition,
)

__all__ = [
    "CALIBRATION_START_POSE_SCHEMA",
    "CALIBRATION_REOBSERVATION_SCHEMA",
    "CALIBRATION_STAGING_MAX_DISTANCE_M",
    "CalibrationStartPoseError",
    "CalibrationStartPoseRequest",
    "CalibrationSceneObservation",
    "parse_calibration_start_pose_request",
    "load_calibration_start_pose_request",
    "build_calibration_scene_observation",
    "validate_calibration_scene_observation",
    "build_calibration_dynamic_constraint",
    "check_calibration_dynamic_occupancy",
    "with_calibration_scene_target",
    "plan_calibration_staging",
    "verify_calibration_pose_handoff",
]

CALIBRATION_START_POSE_SCHEMA = "vln.carla.calibration_start_pose.v1"
CALIBRATION_REOBSERVATION_SCHEMA = (
    "vln.carla.calibration_start_pose.reobservation.v1"
)
#: Existing production Entry distance budget, reused as the upper bound on a
#: calibration staging route.  Never widened here.
CALIBRATION_STAGING_MAX_DISTANCE_M = 15.0


class CalibrationStartPoseError(ValueError):
    """The calibration start-pose request/observation is invalid."""


def _finite(value: object, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise CalibrationStartPoseError(f"{name} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise CalibrationStartPoseError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise CalibrationStartPoseError(f"{name} must be a non-blank string")
    return value.strip()


def _utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _parse_utc(value: object) -> Optional[datetime]:
    if not isinstance(value, str) or not value.strip():
        return None
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    try:
        parsed = datetime.fromisoformat(text)
    except ValueError:
        return None
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


def _utc_text(value: Optional[datetime]) -> str:
    now = _utc_now() if value is None else value
    if now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    return now.astimezone(timezone.utc).isoformat()


@dataclass(frozen=True)
class CalibrationStartPoseRequest:
    """One explicit calibration-only staging pose (independent input)."""

    request_id: str
    pose: tuple[float, float, float]
    expected_vehicle_id: Optional[str] = None
    expected_map_name: Optional[str] = None
    source: str = "calibration_start_pose_request"

    def __post_init__(self) -> None:
        _nonblank(self.request_id, "request_id")
        if not isinstance(self.pose, (tuple, list)) or len(self.pose) != 3:
            raise CalibrationStartPoseError(
                "target pose must be (x_m, y_m, yaw_rad)"
            )
        x = _finite(self.pose[0], "pose.x_m")
        y = _finite(self.pose[1], "pose.y_m")
        yaw = _finite(self.pose[2], "pose.yaw_rad")
        object.__setattr__(self, "pose", (x, y, yaw))
        for name in ("expected_vehicle_id", "expected_map_name"):
            value = getattr(self, name)
            if value is not None:
                object.__setattr__(self, name, _nonblank(value, name))
        _nonblank(self.source, "source")

    @property
    def x_m(self) -> float:
        return float(self.pose[0])

    @property
    def y_m(self) -> float:
        return float(self.pose[1])

    @property
    def yaw_rad(self) -> float:
        return float(self.pose[2])

    def to_metadata(self) -> dict:
        return {
            "schema": CALIBRATION_START_POSE_SCHEMA,
            "request_id": self.request_id,
            "target_pose": {
                "x_m": round(self.x_m, 6),
                "y_m": round(self.y_m, 6),
                "yaw_rad": round(self.yaw_rad, 9),
                "yaw_deg": round(math.degrees(self.yaw_rad), 6),
            },
            "expected_vehicle_id": self.expected_vehicle_id,
            "expected_map_name": self.expected_map_name,
            "source": self.source,
            "non_claims": [
                "request input only; not staging evidence or motion authorization",
                "does not change parking target selection/binding or Alignment reference",
            ],
        }


def parse_calibration_start_pose_request(
    payload: Mapping[str, Any],
) -> CalibrationStartPoseRequest:
    if not isinstance(payload, Mapping):
        raise CalibrationStartPoseError("request payload must be a JSON object")
    allowed = {
        "schema",
        "request_id",
        "target_pose",
        "x_m",
        "y_m",
        "yaw_deg",
        "yaw_rad",
        "expected_vehicle_id",
        "expected_map_name",
        "source",
    }
    unexpected = sorted(set(str(key) for key in payload) - allowed)
    if unexpected:
        raise CalibrationStartPoseError(
            "unexpected calibration request field(s): " + ", ".join(unexpected)
        )
    schema = payload.get("schema")
    if schema is not None and schema != CALIBRATION_START_POSE_SCHEMA:
        raise CalibrationStartPoseError(
            f"unexpected schema {schema!r}; expected {CALIBRATION_START_POSE_SCHEMA!r}"
        )
    request_id = _nonblank(payload.get("request_id"), "request_id")
    target_pose = payload.get("target_pose")
    has_top = any(key in payload for key in ("x_m", "y_m", "yaw_deg", "yaw_rad"))
    if target_pose is not None and has_top:
        raise CalibrationStartPoseError(
            "provide either target_pose or top-level x_m/y_m/yaw, not both"
        )
    if target_pose is not None:
        if not isinstance(target_pose, Mapping):
            raise CalibrationStartPoseError("target_pose must be a JSON object")
        allowed_pose = {"x_m", "y_m", "yaw_deg", "yaw_rad"}
        unexpected_pose = sorted(
            set(str(key) for key in target_pose) - allowed_pose
        )
        if unexpected_pose:
            raise CalibrationStartPoseError(
                "unexpected target_pose field(s): "
                + ", ".join(unexpected_pose)
            )
        x_m = target_pose.get("x_m")
        y_m = target_pose.get("y_m")
        has_deg = target_pose.get("yaw_deg") is not None
        has_rad = target_pose.get("yaw_rad") is not None
        if has_deg == has_rad:
            raise CalibrationStartPoseError(
                "target_pose must set exactly one of yaw_deg or yaw_rad"
            )
        yaw_rad = (
            math.radians(_finite(target_pose.get("yaw_deg"), "target_pose.yaw_deg"))
            if has_deg
            else _finite(target_pose.get("yaw_rad"), "target_pose.yaw_rad")
        )
    else:
        x_m = payload.get("x_m")
        y_m = payload.get("y_m")
        has_deg = payload.get("yaw_deg") is not None
        has_rad = payload.get("yaw_rad") is not None
        if has_deg == has_rad:
            raise CalibrationStartPoseError(
                "request must set exactly one of yaw_deg or yaw_rad"
            )
        yaw_rad = (
            math.radians(_finite(payload.get("yaw_deg"), "yaw_deg"))
            if has_deg
            else _finite(payload.get("yaw_rad"), "yaw_rad")
        )
    return CalibrationStartPoseRequest(
        request_id=request_id,
        pose=(
            _finite(x_m, "x_m"),
            _finite(y_m, "y_m"),
            yaw_rad,
        ),
        expected_vehicle_id=payload.get("expected_vehicle_id"),
        expected_map_name=payload.get("expected_map_name"),
        source=(
            "calibration_start_pose_request"
            if payload.get("source") is None
            else payload.get("source")
        ),
    )


def load_calibration_start_pose_request(
    path: str | Path,
) -> CalibrationStartPoseRequest:
    if not isinstance(path, (str, Path)) or not str(path).strip():
        raise CalibrationStartPoseError("calibration request path is empty")
    target = Path(str(path))
    if not target.is_file():
        raise CalibrationStartPoseError(
            f"calibration request file is missing: {target}"
        )
    try:
        payload = json.loads(target.read_text(encoding="utf-8"))
    except Exception as error:  # noqa: BLE001 - fail closed
        raise CalibrationStartPoseError(
            f"calibration request is not valid JSON: {type(error).__name__}: {error}"
        ) from error
    return parse_calibration_start_pose_request(payload)


@dataclass(frozen=True)
class CalibrationSceneObservation:
    """Fresh post-staging ego + scene + occupancy observation."""

    request_id: str
    ego_state: Mapping[str, Any]
    scene_snapshot_id: str
    scene_frame: int
    scene_captured_at_utc: str
    scene_status: str
    scene_frame_consistency: str
    scene_map_identity_status: str
    scene_map_name: str
    scene_errors: tuple[str, ...]
    vehicle_id: str
    vehicle_configuration_hash: str
    obstacle_points: tuple[tuple[float, float], ...]
    obstacle_source_status: str
    dynamic_actor_geometry: tuple[Mapping[str, Any], ...]
    dynamic_actor_geometry_errors: tuple[str, ...]
    dynamic_occupancy_frame: Optional[int]
    dynamic_occupancy_captured_at_utc: Optional[str]
    dynamic_occupancy_status: str
    source: str
    phase: str = "post_staging"

    def __post_init__(self) -> None:
        _nonblank(self.request_id, "request_id")
        _nonblank(self.scene_snapshot_id, "scene_snapshot_id")
        _nonblank(self.scene_captured_at_utc, "scene_captured_at_utc")
        _nonblank(self.scene_status, "scene_status")
        _nonblank(self.scene_frame_consistency, "scene_frame_consistency")
        _nonblank(self.scene_map_identity_status, "scene_map_identity_status")
        _nonblank(self.scene_map_name, "scene_map_name")
        _nonblank(self.vehicle_id, "vehicle_id")
        _nonblank(self.vehicle_configuration_hash, "vehicle_configuration_hash")
        _nonblank(self.obstacle_source_status, "obstacle_source_status")
        _nonblank(self.dynamic_occupancy_status, "dynamic_occupancy_status")
        _nonblank(self.source, "source")
        _nonblank(self.phase, "phase")
        if not isinstance(self.ego_state, Mapping):
            raise CalibrationStartPoseError("ego_state must be a mapping")
        if type(self.scene_frame) is not int:
            raise CalibrationStartPoseError("scene_frame must be an int")
        if not isinstance(self.obstacle_points, (tuple, list)):
            raise CalibrationStartPoseError("obstacle_points must be a sequence")
        if not isinstance(self.dynamic_actor_geometry, (tuple, list)):
            raise CalibrationStartPoseError(
                "dynamic_actor_geometry must be a sequence"
            )

    def to_metadata(self) -> dict:
        return {
            "schema": CALIBRATION_REOBSERVATION_SCHEMA,
            "request_id": self.request_id,
            "phase": self.phase,
            "ego_state": {
                key: self.ego_state.get(key)
                for key in ("x", "y", "yaw_rad", "speed", "frame", "sim_time")
            },
            "scene": {
                "snapshot_id": self.scene_snapshot_id,
                "frame": self.scene_frame,
                "captured_at_utc": self.scene_captured_at_utc,
                "status": self.scene_status,
                "frame_consistency": self.scene_frame_consistency,
                "map_identity_status": self.scene_map_identity_status,
                "map_name": self.scene_map_name,
                "errors": list(self.scene_errors),
                "vehicle_id": self.vehicle_id,
                "vehicle_configuration_hash": self.vehicle_configuration_hash,
            },
            "obstacles": {
                "status": self.obstacle_source_status,
                "point_count": len(self.obstacle_points),
                "points": [
                    [round(float(x), 4), round(float(y), 4)]
                    for x, y in self.obstacle_points
                ],
            },
            "dynamic_occupancy": {
                "status": self.dynamic_occupancy_status,
                "frame": self.dynamic_occupancy_frame,
                "captured_at_utc": self.dynamic_occupancy_captured_at_utc,
                "actor_geometry_count": len(self.dynamic_actor_geometry),
                "errors": list(self.dynamic_actor_geometry_errors),
            },
            "source": self.source,
        }


def build_calibration_scene_observation(
    *,
    request: CalibrationStartPoseRequest,
    ego_state: Mapping[str, Any],
    scene_capture: Any,
    occupancy_capture: Any,
    obstacle_geometry: Mapping[str, Any],
    source: str,
    phase: str = "post_staging",
) -> CalibrationSceneObservation:
    """Assemble one typed observation from production read-only captures."""

    snapshot = getattr(scene_capture, "snapshot", None)
    if snapshot is None:
        raise CalibrationStartPoseError("scene_capture has no snapshot")
    association = dict(getattr(scene_capture, "association", {}) or {})
    vehicle_configuration = (
        getattr(scene_capture, "vehicle_configuration", None) or {}
    )
    vehicle_id = (
        association.get("ego_type_id")
        or getattr(getattr(snapshot, "ego_state", None), "type_id", None)
        or ""
    )
    configuration_hash = (
        association.get("vehicle_configuration_hash")
        or vehicle_configuration.get("configuration_hash")
        or ""
    )
    records = tuple(
        dict(record)
        for record in (getattr(occupancy_capture, "dynamic_actor_geometry", ()) or ())
        if isinstance(record, Mapping)
    )
    records_invalid_raw = len(
        list(getattr(occupancy_capture, "dynamic_actor_geometry", ()) or ())
    ) != len(records)
    errors = tuple(
        str(item)
        for item in (
            list(getattr(occupancy_capture, "dynamic_actor_geometry_errors", ()) or ())
            + (["non_mapping_dynamic_actor_record"] if records_invalid_raw else [])
        )
    )
    frame_before = getattr(occupancy_capture, "frame_before", None)
    frame_after = getattr(occupancy_capture, "frame_after", None)
    geometry_frame = getattr(occupancy_capture, "dynamic_actor_geometry_frame", None)
    frame_stable = (
        type(frame_before) is int
        and type(frame_after) is int
        and frame_before == frame_after
        and geometry_frame == frame_before
    )
    dynamic_status = (
        "COMPLETE"
        if frame_stable and records and not errors
        else "UNKNOWN"
    )
    raw_points = obstacle_geometry.get("points") if isinstance(obstacle_geometry, Mapping) else None
    points: list[tuple[float, float]] = []
    if isinstance(raw_points, (list, tuple)):
        for point in raw_points:
            if isinstance(point, (list, tuple)) and len(point) >= 2:
                try:
                    points.append(
                        (float(point[0]), float(point[1]))
                    )
                except (TypeError, ValueError):
                    continue
    errors_scene = tuple(
        str(item) for item in (getattr(scene_capture, "errors", ()) or ())
    )
    map_name = getattr(scene_capture, "map_name", None) or getattr(
        getattr(snapshot, "road_topology", None), "map_name", None
    )
    return CalibrationSceneObservation(
        request_id=request.request_id,
        ego_state=dict(ego_state),
        scene_snapshot_id=str(getattr(snapshot, "snapshot_id", "")),
        scene_frame=int(
            getattr(scene_capture, "frame", None)
            if getattr(scene_capture, "frame", None) is not None
            else (ego_state.get("frame") if isinstance(ego_state, Mapping) else -1)
        ),
        scene_captured_at_utc=str(
            getattr(snapshot, "timestamp_utc", None)
            or _utc_text()
        ),
        scene_status=str(getattr(scene_capture, "capture_status", "")),
        scene_frame_consistency=str(
            getattr(scene_capture, "frame_consistency", "")
        ),
        scene_map_identity_status=str(
            getattr(scene_capture, "map_identity_status", "")
        ),
        scene_map_name=str(map_name or ""),
        scene_errors=errors_scene,
        vehicle_id=str(vehicle_id or ""),
        vehicle_configuration_hash=str(configuration_hash or ""),
        obstacle_points=tuple(points),
        obstacle_source_status=str(
            obstacle_geometry.get("status")
            if isinstance(obstacle_geometry, Mapping)
            else ""
        ),
        dynamic_actor_geometry=records,
        dynamic_actor_geometry_errors=errors,
        dynamic_occupancy_frame=(
            int(frame_before) if type(frame_before) is int else None
        ),
        dynamic_occupancy_captured_at_utc=(
            None
            if getattr(occupancy_capture, "captured_at_utc", None) is None
            else str(getattr(occupancy_capture, "captured_at_utc"))
        ),
        dynamic_occupancy_status=dynamic_status,
        source=source,
        phase=phase,
    )


def validate_calibration_scene_observation(
    observation: Any,
    *,
    request: CalibrationStartPoseRequest,
    staging_final_frame: int,
    staging_completed_at_utc: str,
    expected_vehicle_id: str,
    expected_map_name: str,
    now_utc: Optional[datetime] = None,
    max_age_s: Optional[float] = None,
    max_future_skew_s: Optional[float] = None,
    stop_speed_mps: float = 0.05,
    require_staging_pose: bool = True,
    expected_phase: Optional[str] = None,
) -> tuple[bool, list[str]]:
    """Fail-closed freshness/identity/provenance validation after staging."""

    policy = DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY
    max_age = float(policy.max_age_s if max_age_s is None else max_age_s)
    skew = float(
        policy.max_future_skew_s if max_future_skew_s is None else max_future_skew_s
    )
    now = _utc_now() if now_utc is None else now_utc
    if now.tzinfo is None:
        now = now.replace(tzinfo=timezone.utc)
    now = now.astimezone(timezone.utc)
    reasons: list[str] = []
    if not isinstance(observation, CalibrationSceneObservation):
        return False, ["calibration_observation_missing_or_invalid"]
    if observation.request_id != request.request_id:
        reasons.append("calibration_observation_request_id_mismatch")
    if expected_phase is None:
        expected_phase = "post_staging" if require_staging_pose else "pre_staging"
    if observation.phase != expected_phase:
        reasons.append(
            f"calibration_observation_phase_invalid:{observation.phase}"
            f"!={expected_phase}"
        )
    expected_vehicle = _nonblank(expected_vehicle_id, "expected_vehicle_id")
    expected_map = _nonblank(expected_map_name, "expected_map_name")
    if request.expected_vehicle_id is not None and request.expected_vehicle_id != expected_vehicle:
        reasons.append("calibration_request_vehicle_expectation_mismatch")
    if request.expected_map_name is not None and request.expected_map_name != expected_map:
        reasons.append("calibration_request_map_expectation_mismatch")
    if observation.vehicle_id != expected_vehicle:
        reasons.append(
            f"calibration_vehicle_identity_mismatch:{observation.vehicle_id}!={expected_vehicle}"
        )
    if observation.scene_map_name != expected_map:
        reasons.append(
            f"calibration_map_identity_mismatch:{observation.scene_map_name}!={expected_map}"
        )
    if not observation.vehicle_configuration_hash.strip():
        reasons.append("calibration_vehicle_configuration_hash_missing")
    if observation.scene_status != "COMPLETE":
        reasons.append(f"calibration_scene_capture_not_complete:{observation.scene_status}")
    if observation.scene_frame_consistency != "COMPLETE":
        reasons.append(
            f"calibration_scene_frame_not_consistent:{observation.scene_frame_consistency}"
        )
    if observation.scene_map_identity_status != "COMPLETE":
        reasons.append(
            "calibration_scene_map_identity_not_complete:"
            f"{observation.scene_map_identity_status}"
        )
    if observation.scene_errors:
        reasons.extend(
            f"calibration_scene_error:{item}" for item in observation.scene_errors
        )
    if type(staging_final_frame) is not int:
        reasons.append("staging_final_frame_missing")
    else:
        if observation.scene_frame < staging_final_frame:
            reasons.append(
                f"calibration_scene_frame_stale:{observation.scene_frame}<{staging_final_frame}"
            )
        state_frame = observation.ego_state.get("frame")
        if type(state_frame) is not int:
            reasons.append("calibration_ego_frame_missing")
        elif state_frame != observation.scene_frame:
            reasons.append(
                f"calibration_ego_scene_frame_mismatch:{state_frame}!={observation.scene_frame}"
            )
    try:
        state_x = _finite(observation.ego_state.get("x"), "ego_state.x")
        state_y = _finite(observation.ego_state.get("y"), "ego_state.y")
        state_yaw = _finite(observation.ego_state.get("yaw_rad"), "ego_state.yaw_rad")
        state_speed = _finite(observation.ego_state.get("speed"), "ego_state.speed")
    except CalibrationStartPoseError as error:
        reasons.append(f"calibration_ego_state_invalid:{error}")
    else:
        if state_speed >= float(stop_speed_mps):
            reasons.append(
                f"calibration_ego_not_stopped:{state_speed:.4f}>={float(stop_speed_mps)}"
            )
        if require_staging_pose:
            target_x, target_y, target_yaw = request.pose
            if math.hypot(state_x - target_x, state_y - target_y) > 0.25 + 1e-9:
                reasons.append(
                    "calibration_ego_not_at_requested_staging_pose:"
                    f"position_error={math.hypot(state_x - target_x, state_y - target_y):.4f}m"
                )
            yaw_error = abs(
                math.degrees(
                    math.remainder(state_yaw - target_yaw, 2.0 * math.pi)
                )
            )
            if yaw_error > 5.0 + 1e-9:
                reasons.append(
                    f"calibration_ego_heading_not_at_requested_pose:{yaw_error:.3f}deg"
                )
    staging_time = _parse_utc(staging_completed_at_utc)
    if staging_time is None:
        reasons.append("staging_completed_at_utc_invalid")
    scene_time = _parse_utc(observation.scene_captured_at_utc)
    dynamic_time = _parse_utc(observation.dynamic_occupancy_captured_at_utc)
    for label, stamp in (
        ("scene_captured_at_utc", scene_time),
        ("dynamic_occupancy_captured_at_utc", dynamic_time),
    ):
        if stamp is None:
            reasons.append(f"calibration_{label}_missing_or_invalid")
            continue
        age = (now - stamp).total_seconds()
        if age < -skew:
            reasons.append(f"calibration_{label}_future:age={age:.3f}s")
        if age > max_age:
            reasons.append(
                f"calibration_{label}_stale:age={age:.3f}s>{max_age:.1f}s"
            )
        if staging_time is not None and stamp < staging_time:
            reasons.append(
                f"calibration_{label}_not_after_staging:{observation.scene_captured_at_utc}"
            )
    if observation.obstacle_source_status != "PROVIDED":
        reasons.append(
            f"calibration_obstacle_evidence_unavailable:{observation.obstacle_source_status}"
        )
    if not observation.obstacle_points:
        reasons.append("calibration_obstacle_points_empty")
    for index, point in enumerate(observation.obstacle_points):
        if not isinstance(point, (tuple, list)) or len(point) != 2:
            reasons.append(f"calibration_obstacle_point_invalid:{index}")
            continue
        try:
            _finite(point[0], f"obstacle_points[{index}].x")
            _finite(point[1], f"obstacle_points[{index}].y")
        except CalibrationStartPoseError:
            reasons.append(f"calibration_obstacle_point_invalid:{index}")
    if observation.dynamic_occupancy_status != "COMPLETE":
        reasons.append(
            f"calibration_dynamic_occupancy_not_complete:{observation.dynamic_occupancy_status}"
        )
    if observation.dynamic_actor_geometry_errors:
        reasons.extend(
            f"calibration_dynamic_actor_geometry_error:{item}"
            for item in observation.dynamic_actor_geometry_errors
        )
    if observation.dynamic_occupancy_frame is None:
        reasons.append("calibration_dynamic_occupancy_frame_missing")
    else:
        if observation.dynamic_occupancy_frame < staging_final_frame:
            reasons.append(
                "calibration_dynamic_occupancy_frame_stale:"
                f"{observation.dynamic_occupancy_frame}<{staging_final_frame}"
            )
        if observation.dynamic_occupancy_frame != observation.scene_frame:
            reasons.append(
                "calibration_dynamic_occupancy_frame_mismatch:"
                f"{observation.dynamic_occupancy_frame}!={observation.scene_frame}"
            )
    if not observation.dynamic_actor_geometry:
        reasons.append("calibration_dynamic_actor_geometry_missing")
    return not reasons, list(dict.fromkeys(reasons))


def _actor_footprint(value: object, name: str) -> tuple[tuple[float, float], ...]:
    if not isinstance(value, (list, tuple)) or len(value) < 3:
        raise CalibrationStartPoseError(
            f"{name} needs at least three points"
        )
    points: list[tuple[float, float]] = []
    for index, point in enumerate(value):
        if not isinstance(point, (list, tuple)) or len(point) < 2:
            raise CalibrationStartPoseError(
                f"{name}[{index}] must be an (x, y) pair"
            )
        points.append(
            (
                _finite(point[0], f"{name}[{index}].x"),
                _finite(point[1], f"{name}[{index}].y"),
            )
        )
    return tuple(points)


def build_calibration_dynamic_constraint(
    observation: CalibrationSceneObservation,
) -> DynamicObstacleConstraint:
    """Build the existing dynamic obstacle constraint from fresh evidence."""

    actors: list[DynamicActorObstacle] = []
    unresolved: list[str] = []
    records = tuple(observation.dynamic_actor_geometry or ())
    for index, record in enumerate(records):
        if not isinstance(record, Mapping):
            unresolved.append(f"invalid_record_{index}")
            continue
        if record.get("is_ego") is True:
            continue
        actor_id = record.get("actor_id")
        if actor_id is None:
            unresolved.append(f"missing_actor_id_{index}")
            continue
        actor_text = str(actor_id)
        if record.get("geometry_complete") is not True:
            unresolved.append(actor_text)
            continue
        if record.get("identity_complete") is False:
            unresolved.append(actor_text)
            continue
        try:
            footprint = _actor_footprint(
                record.get("ground_footprint_xy_m")
                or record.get("ground_footprint"),
                f"actor:{actor_text}.ground_footprint",
            )
        except CalibrationStartPoseError:
            unresolved.append(actor_text)
            continue
        world_box = record.get("world_bounding_box")
        world_aabb: Mapping[str, Any] = {}
        if isinstance(world_box, Mapping):
            world_aabb = {
                "x_span_m": world_box.get("x_span_m"),
                "y_span_m": world_box.get("y_span_m"),
                "z_span_m": world_box.get("z_span_m"),
                "center_m": world_box.get("center_m"),
                "half_extent_m": world_box.get("half_extent_m"),
                "rotation_deg": world_box.get("rotation_deg"),
            }
        frame = record.get("frame")
        actors.append(
            DynamicActorObstacle(
                actor_id=actor_text,
                type_id=str(record.get("type_id") or ""),
                role_name=str(record.get("role_name") or ""),
                kind=str(record.get("kind") or "UNKNOWN"),
                footprint_xy_m=footprint,
                world_aabb_m=world_aabb,
                world_location_m=record.get("world_location_m"),
                world_rotation_deg=record.get("world_rotation_deg"),
                linear_velocity_mps=record.get("linear_velocity_mps"),
                angular_velocity_deg_s=record.get("angular_velocity_deg_s"),
                frame=int(frame) if type(frame) is int else None,
                captured_at_utc=str(
                    record.get("captured_at_utc")
                    or observation.dynamic_occupancy_captured_at_utc
                    or ""
                ),
                geometry_ref=str(
                    record.get("geometry_ref") or f"actor:{actor_text}"
                ),
                geometry_complete=True,
                semantic_hit_count=0,
            )
        )
    trusted = bool(
        observation.dynamic_occupancy_status == "COMPLETE"
        and not observation.dynamic_actor_geometry_errors
        and records
    )
    if observation.dynamic_occupancy_status != "COMPLETE":
        unresolved.append("dynamic_occupancy_incomplete")
    if observation.dynamic_actor_geometry_errors:
        unresolved.extend(
            f"geometry_error:{index}"
            for index in range(len(observation.dynamic_actor_geometry_errors))
        )
    if not records:
        unresolved.append("dynamic_actor_geometry_missing")
    frame = observation.dynamic_occupancy_frame
    return DynamicObstacleConstraint(
        actors=tuple(actors),
        unresolved_actor_ids=tuple(sorted(set(unresolved))),
        evidence_digest=None,
        evidence_status=observation.dynamic_occupancy_status,
        probe_valid=None,
        frame_provenance_status=(
            "VALID"
            if observation.dynamic_occupancy_status == "COMPLETE"
            else "INVALID"
        ),
        evidence_frame_before=frame,
        evidence_frame_after=frame,
        capture_frame_before=frame,
        capture_frame_after=frame,
        captured_at_utc=observation.dynamic_occupancy_captured_at_utc,
        attribution_state_counts={},
        attribution_classification_counts={},
        unresolved_cell_count=0,
        evidence_reasons=list(observation.dynamic_actor_geometry_errors),
        trusted=trusted,
    )


def check_calibration_dynamic_occupancy(
    observation: CalibrationSceneObservation,
    candidate: Any,
    *,
    footprint: Footprint,
    required_clearance_m: float,
    stop_extension_m: float = 0.05,
) -> tuple[bool, dict]:
    """Check the predicted calibration trajectory against live dynamic actors."""

    if not isinstance(footprint, Footprint):
        raise CalibrationStartPoseError("footprint must be a Footprint")
    constraint = build_calibration_dynamic_constraint(observation)
    poses = list(getattr(candidate, "poses", ()) or ())
    if poses:
        end_x, end_y, end_yaw = poses[-1]
        if stop_extension_m > 0.0:
            for index in (1, 2):
                distance = float(stop_extension_m) * index / 2.0
                poses.append(
                    (
                        end_x + math.cos(end_yaw) * distance,
                        end_y + math.sin(end_yaw) * distance,
                        end_yaw,
                    )
                )
    report = constraint.check_poses(
        poses,
        footprint,
        required_clearance_m=float(required_clearance_m),
        scope="calibration_trajectory",
        candidate_id=getattr(candidate, "candidate_id", None),
        swept=True,
    )
    ok = bool(
        report.get("status") == STATUS_CLEAR
        and report.get("trusted") is True
        and not report.get("reasons")
    )
    return ok, report


def with_calibration_scene_target(
    target: Any,
    *,
    request: CalibrationStartPoseRequest,
    observation: CalibrationSceneObservation,
    phase_label: str,
) -> Any:
    """Copy the safety target with fresh obstacles and the requested pose."""

    updates = {
        "obstacle_points": tuple(observation.obstacle_points),
        "reference_xy": (request.x_m, request.y_m),
        "reference_heading_rad": request.yaw_rad,
        "approach_terminal_xy": (request.x_m, request.y_m),
        "region_x_min": min(
            float(getattr(target, "region_x_min", request.x_m - 0.75)),
            request.x_m - 0.75,
        ),
        "region_x_max": max(
            float(getattr(target, "region_x_max", request.x_m + 0.75)),
            request.x_m + 0.75,
        ),
        "region_y_min": min(
            float(getattr(target, "region_y_min", request.y_m - 0.75)),
            request.y_m - 0.75,
        ),
        "region_y_max": max(
            float(getattr(target, "region_y_max", request.y_m + 0.75)),
            request.y_m + 0.75,
        ),
        "source": (
            f"{getattr(target, 'source', 'measured_scene_geometry')} | "
            f"{phase_label} ({request.request_id}); fresh obstacle evidence "
            f"from {observation.scene_snapshot_id}; tolerances/footprint/bay "
            "polygon unchanged"
        ),
    }
    if isinstance(target, SimpleNamespace):
        return SimpleNamespace(**{**vars(target), **updates})
    try:
        return replace(target, **updates)
    except Exception:  # noqa: BLE001 - test fixture fallback
        data = dict(getattr(target, "__dict__", {}))
        data.update(updates)
        return SimpleNamespace(**data)


def plan_calibration_staging(
    *,
    current_pose: Sequence[float],
    request: CalibrationStartPoseRequest,
    target: Any,
    observation: CalibrationSceneObservation,
    dynamic_constraint: Optional[DynamicObstacleConstraint] = None,
    total_budget_m: float = CALIBRATION_STAGING_MAX_DISTANCE_M,
    alignment_budget_m: float = DEFAULT_ALIGNMENT_BUDGET_M,
) -> Any:
    """Plan the safe Current -> requested calibration pose staging route."""

    if not isinstance(request, CalibrationStartPoseRequest):
        raise CalibrationStartPoseError("calibration start pose request missing")
    if len(current_pose) != 3:
        raise CalibrationStartPoseError("current_pose must be (x, y, yaw)")
    if not observation.obstacle_points:
        raise CalibrationStartPoseError("fresh obstacle points are required")
    if dynamic_constraint is None:
        dynamic_constraint = build_calibration_dynamic_constraint(observation)
    tolerances = getattr(target, "tolerances", None)
    if tolerances is None:
        raise CalibrationStartPoseError("target tolerances are required")
    return plan_reposition(
        start_pose=(
            _finite(current_pose[0], "current_pose.x"),
            _finite(current_pose[1], "current_pose.y"),
            _finite(current_pose[2], "current_pose.yaw"),
        ),
        goal_pose=request.pose,
        footprint=target.footprint,
        obstacle_points=tuple(observation.obstacle_points),
        bay_polygon=tuple(getattr(target, "bay_polygon", ()) or ()),
        # This is a calibration-only staging leg, not a parking Entry
        # connection, so there is no Entry route length to reserve.  All
        # geometric/obstacle/boundary/dynamic checks remain in force.
        entry_route_length_m=0.0,
        total_budget_m=float(total_budget_m),
        alignment_budget_m=float(alignment_budget_m),
        required_clearance_m=float(tolerances.obstacle_clearance_m),
        boundary_clearance_m=float(tolerances.boundary_clearance_m),
        telemetry={
            "bootstrap_forward_unmeasured": True,
            "bootstrap_scope": "calibration_staging",
        },
        dynamic_obstacle_constraint=dynamic_constraint,
    )


def verify_calibration_pose_handoff(
    alignment_result: object,
) -> tuple[bool, list[str]]:
    """Verify continuous calibration handed the real CARLA pose to Alignment.

    Only the explicit ``calibration_start_pose_continuous`` path is checked; a
    run that did not stage/calibrate continuously is untouched.  Any missing
    or mismatched handoff record fails closed before Entry can be considered.
    """

    if not isinstance(alignment_result, Mapping):
        return False, ["alignment_result_missing"]
    continuous = alignment_result.get("calibration_start_pose_continuous")
    if not isinstance(continuous, Mapping) or continuous.get("enabled") is not True:
        return True, []

    reasons: list[str] = []
    post_state = alignment_result.get("post_calibration_state")
    post_reposition_state = alignment_result.get("post_reposition_state")
    initial_state = alignment_result.get("initial_state")
    if not isinstance(post_state, Mapping):
        reasons.append("post_calibration_state_missing")
    if not isinstance(initial_state, Mapping):
        reasons.append("initial_state_missing")

    handoff_state = post_state
    handoff_label = "post_calibration"
    if isinstance(post_reposition_state, Mapping):
        handoff_state = post_reposition_state
        handoff_label = "post_reposition"
        production_reposition = alignment_result.get("production_reposition")
        if not (
            isinstance(production_reposition, Mapping)
            and production_reposition.get("ok") is True
        ):
            reasons.append("production_reposition_not_verified")

    def _component(state: object, name: str) -> Optional[float]:
        if not isinstance(state, Mapping):
            return None
        value = state.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        number = float(value)
        return number if math.isfinite(number) else None

    if isinstance(handoff_state, Mapping) and isinstance(initial_state, Mapping):
        for name in ("x", "y", "yaw_rad"):
            expected_value = _component(handoff_state, name)
            initial_value = _component(initial_state, name)
            if expected_value is None or initial_value is None:
                reasons.append(f"{handoff_label}_pose_invalid:{name}")
                continue
            difference = abs(expected_value - initial_value)
            if name == "yaw_rad":
                difference = abs(
                    math.remainder(expected_value - initial_value, 2.0 * math.pi)
                )
            if difference > 1e-6:
                reasons.append(
                    f"{handoff_label}_pose_not_passed_to_alignment:{name}"
                )

    refresh = alignment_result.get("post_calibration_state_refresh")
    if not isinstance(refresh, Mapping) or refresh.get("ok") is not True:
        reasons.append("post_calibration_state_refresh_not_ok")

    reobservation = alignment_result.get(
        "calibration_post_calibration_reobservation"
    )
    if not isinstance(reobservation, Mapping):
        reasons.append("post_calibration_reobservation_missing")
    else:
        if reobservation.get("validation_ok") is not True:
            reasons.append("post_calibration_reobservation_invalid")
        if reobservation.get("consistency_ok") is not True:
            reasons.append("post_calibration_reobservation_inconsistent")
    return not reasons, list(dict.fromkeys(reasons))
