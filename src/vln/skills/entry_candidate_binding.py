"""Production EntryCandidate -> SkillGraph -> Entry executor handoff.

This module is the single immutable binding between the production planning
candidate (``vln.carla.entry_maneuvers.EntryCandidate`` / selected
``EntryRoute`` audit) and the live Entry stage. It never re-plans, smooths or
promotes a route: every geometric field, curvature/steering metric, terminal
tolerance, stop condition and provenance value is copied from the production
objects that produced it.

Execution rules are fail-closed:

* only a forward, execution-supported candidate may be dispatched;
* a pose drift from the staging pose invalidates the binding and requires a
  fresh observation/replan;
* a different route hash or terminal tolerance invalidates the binding;
* ``PLANNING_ONLY`` can never become execution-ready;
* unknown clearance/terminal evidence stays unknown, never CLEAR.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "ENTRY_CANDIDATE_BINDING_SCHEMA",
    "EntryCandidateBinding",
    "build_entry_candidate_binding",
    "binding_from_entry_candidate",
    "validate_entry_candidate_binding_runtime",
    "load_entry_candidate_binding",
]

ENTRY_CANDIDATE_BINDING_SCHEMA = "vln.skills.entry_candidate_binding.v1"

#: Production start-compatibility limits used by Entry selection
#: (``entry_maneuvers.ENTRY_MAX_START_HEADING_ERROR_DEG`` and 0.05 m).
_START_POSITION_TOLERANCE_M = 0.05
_START_HEADING_TOLERANCE_DEG = 5.0

_PLANNING_ONLY = "PLANNING_ONLY"
_PRODUCTION_FEASIBLE = "PRODUCTION_FEASIBLE"
_NOT_EVALUABLE = "NOT_EVALUABLE"
_SAFE_STOP = "SAFE_STOP"
_STATES = frozenset(
    {_PLANNING_ONLY, _PRODUCTION_FEASIBLE, _NOT_EVALUABLE, _SAFE_STOP}
)

_REQUIRED_STOP_KEYS = (
    "speed_cap_mps",
    "max_total_distance_m",
    "max_segments",
    "max_segment_distance_m",
    "stop_speed_mps",
    "route_deviation_m",
    "obstacle_clearance_m",
    "boundary_clearance_m",
)


def _finite(value: Any, name: str) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: Any, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _wrap_deg(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def _pose(value: Sequence[Any], name: str) -> tuple[float, float, float]:
    if len(value) != 3:
        raise ValueError(f"{name} must be (x, y, yaw)")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.yaw"),
    )


def _point(value: Sequence[Any], name: str) -> tuple[float, float]:
    if len(value) != 2:
        raise ValueError(f"{name} must be (x, y)")
    return (_finite(value[0], f"{name}.x"), _finite(value[1], f"{name}.y"))


def _round(value: Optional[float], digits: int = 6) -> Optional[float]:
    return None if value is None else round(float(value), digits)


def _r(value: Any, digits: int = 6) -> Optional[float]:
    if value is None:
        return None
    if type(value) not in (int, float):
        return None
    number = float(value)
    if not math.isfinite(number):
        return None
    return round(number, digits)


def _canonical_digest(payload: Any) -> str:
    return hashlib.sha256(
        json.dumps(
            payload,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()


def _stop_conditions(
    tolerances: Mapping[str, Any],
    budget: Mapping[str, Any],
) -> dict:
    return {
        "speed_cap_mps": _r(budget.get("speed_cap_mps")),
        "max_total_distance_m": _r(budget.get("max_total_distance_m")),
        "max_segments": budget.get("max_segments"),
        "max_segment_distance_m": _r(budget.get("max_segment_distance_m")),
        "max_segment_sim_seconds": _r(budget.get("max_segment_sim_seconds")),
        "max_total_sim_seconds": _r(budget.get("max_total_sim_seconds")),
        "stop_speed_mps": _r(tolerances.get("stop_speed_mps")),
        "route_deviation_m": _r(tolerances.get("route_deviation_m")),
        "obstacle_clearance_m": _r(tolerances.get("obstacle_clearance_m")),
        "boundary_clearance_m": _r(tolerances.get("boundary_clearance_m")),
        "position_m": _r(tolerances.get("position_m")),
        "heading_deg": _r(tolerances.get("heading_deg")),
        "stable_drift_m": _r(tolerances.get("stable_drift_m")),
        "stable_samples": tolerances.get("stable_samples"),
        "progress_tolerance_m": _r(tolerances.get("progress_tolerance_m")),
        "corridor_half_width_m": _r(tolerances.get("corridor_half_width_m")),
        "safety_gates": [
            "collision",
            "route_deviation",
            "obstacle_clearance",
            "outside_entry_corridor",
            "bay_boundary_prediction",
            "safety_ray_or_floor_blocked",
            "feedback_invalid",
            "route_progress_regression",
            "entry_authorization_inactive",
            "entry_budget_exhausted",
            "time_limit",
            "distance_overshoot",
        ],
    }


@dataclass(frozen=True)
class EntryCandidateBinding:
    """Immutable production Entry candidate binding carried by the graph."""

    schema: str
    binding_id: str
    task_id: str
    candidate_id: str
    family: str
    bay_id: str
    slot_node_id: str
    approach_node_id: str
    directions: tuple[str, ...]
    gear_transitions: int
    execution_supported: bool
    planning_state: str
    feasibility_state: str
    execution_ready: bool
    production_feasible: bool
    staging_pose: tuple[float, float, float]
    path_start_pose: tuple[float, float, float]
    path_start_offset_m: float
    path_start_heading_error_deg: float
    target_pose: tuple[float, float]
    target_heading_rad: float
    terminal_pose: tuple[float, float, float]
    terminal_position_error_m: float
    terminal_heading_error_deg: float
    terminal_tolerances: Mapping[str, Any]
    stop_conditions: Mapping[str, Any]
    route_id: str
    route_hash: str
    route_source: str
    route_geometry_status: str
    points: tuple[tuple[float, float], ...]
    cumulative: tuple[float, ...]
    segments: tuple[Mapping[str, Any], ...]
    route_length_m: float
    required_steer_deg: Optional[float]
    required_command: Optional[float]
    max_curvature_m1: Optional[float]
    min_curvature_radius_m: Optional[float]
    curvature_variation_m1: Optional[float]
    max_tangent_discontinuity_deg: Optional[float]
    min_obstacle_clearance_m: Optional[float]
    terminal_footprint_inside_bay: Optional[bool]
    terminal_boundary_clearance_m: Optional[float]
    tracking_preview: Optional[Mapping[str, Any]]
    reachability: Mapping[str, Any]
    observation_revision: Optional[int]
    pose_source: str
    pose_frame: Optional[int]
    pose_sim_time: Optional[float]
    captured_at_utc: Optional[str]
    evidence_timestamp: Optional[str]
    max_start_position_error_m: float = _START_POSITION_TOLERANCE_M
    max_start_heading_error_deg: float = _START_HEADING_TOLERANCE_DEG

    def __post_init__(self) -> None:
        if self.schema != ENTRY_CANDIDATE_BINDING_SCHEMA:
            raise ValueError(f"unsupported binding schema {self.schema!r}")
        for name in (
            "binding_id",
            "task_id",
            "candidate_id",
            "family",
            "bay_id",
            "slot_node_id",
            "approach_node_id",
            "route_id",
            "route_hash",
            "route_source",
            "route_geometry_status",
        ):
            _nonblank(getattr(self, name), name)
        if self.feasibility_state not in _STATES:
            raise ValueError(
                f"unknown feasibility_state {self.feasibility_state!r}"
            )
        if self.planning_state not in _STATES:
            raise ValueError(
                f"unknown planning_state {self.planning_state!r}"
            )
        if type(self.execution_supported) is not bool:
            raise ValueError("execution_supported must be a bool")
        if type(self.execution_ready) is not bool:
            raise ValueError("execution_ready must be a bool")
        if type(self.production_feasible) is not bool:
            raise ValueError("production_feasible must be a bool")
        if not self.directions or any(
            direction not in ("FORWARD", "REVERSE")
            for direction in self.directions
        ):
            raise ValueError("directions must be a non-empty FORWARD/REVERSE tuple")
        if type(self.gear_transitions) is not int or self.gear_transitions < 0:
            raise ValueError("gear_transitions must be a non-negative int")
        _pose(self.staging_pose, "staging_pose")
        _pose(self.path_start_pose, "path_start_pose")
        _point(self.target_pose, "target_pose")
        _pose(self.terminal_pose, "terminal_pose")
        _finite(self.path_start_offset_m, "path_start_offset_m")
        _finite(self.path_start_heading_error_deg, "path_start_heading_error_deg")
        _finite(self.terminal_position_error_m, "terminal_position_error_m")
        _finite(self.terminal_heading_error_deg, "terminal_heading_error_deg")
        _finite(self.target_heading_rad, "target_heading_rad")
        if len(self.points) < 2:
            raise ValueError("points must contain at least two points")
        if len(self.cumulative) != len(self.points):
            raise ValueError("cumulative must match points")
        if not self.segments:
            raise ValueError("segments must not be empty")
        for field_name in _REQUIRED_STOP_KEYS:
            if field_name not in self.stop_conditions:
                raise ValueError(f"stop_conditions missing {field_name!r}")
        if (
            self.production_feasible
            and not (
                self.execution_ready
                and self.feasibility_state == _PRODUCTION_FEASIBLE
            )
        ):
            raise ValueError(
                "production_feasible requires execution_ready and "
                "PRODUCTION_FEASIBLE state"
            )
        if self.execution_ready and not self.execution_supported:
            raise ValueError(
                "an execution-unsupported candidate cannot be execution-ready"
            )
        if self.execution_ready and self.feasibility_state != _PRODUCTION_FEASIBLE:
            raise ValueError(
                "execution_ready requires PRODUCTION_FEASIBLE state"
            )

    @property
    def direction_forward_only(self) -> bool:
        return bool(self.directions) and all(
            direction == "FORWARD" for direction in self.directions
        )

    @property
    def planner_digest(self) -> str:
        return _canonical_digest(
            {
                "candidate_id": self.candidate_id,
                "route_hash": self.route_hash,
                "points": self.points,
                "cumulative": self.cumulative,
                "segments": self.segments,
                "staging_pose": self.staging_pose,
                "target_pose": self.target_pose,
                "target_heading_rad": self.target_heading_rad,
                "terminal_pose": self.terminal_pose,
                "stop_conditions": self.stop_conditions,
            }
        )

    def to_metadata(self) -> dict:
        return {
            "schema": self.schema,
            "binding_id": self.binding_id,
            "task_id": self.task_id,
            "candidate_id": self.candidate_id,
            "family": self.family,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.approach_node_id,
            "directions": list(self.directions),
            "gear_transitions": int(self.gear_transitions),
            "execution_supported": bool(self.execution_supported),
            "planning_state": self.planning_state,
            "feasibility_state": self.feasibility_state,
            "execution_ready": bool(self.execution_ready),
            "production_feasible": bool(self.production_feasible),
            "staging_pose": [round(v, 6) for v in self.staging_pose],
            "path_start_pose": [round(v, 6) for v in self.path_start_pose],
            "path_start_offset_m": round(self.path_start_offset_m, 6),
            "path_start_heading_error_deg": round(
                self.path_start_heading_error_deg, 6
            ),
            "target_pose": [round(v, 6) for v in self.target_pose],
            "target_heading_rad": round(self.target_heading_rad, 9),
            "terminal_pose": [round(v, 6) for v in self.terminal_pose],
            "terminal_position_error_m": round(
                self.terminal_position_error_m, 6
            ),
            "terminal_heading_error_deg": round(
                self.terminal_heading_error_deg, 6
            ),
            "terminal_tolerances": dict(self.terminal_tolerances),
            "stop_conditions": dict(self.stop_conditions),
            "route_id": self.route_id,
            "route_hash": self.route_hash,
            "route_source": self.route_source,
            "route_geometry_status": self.route_geometry_status,
            "points": [[round(x, 6), round(y, 6)] for x, y in self.points],
            "cumulative": [round(v, 6) for v in self.cumulative],
            "segments": [dict(item) for item in self.segments],
            "route_length_m": round(self.route_length_m, 6),
            "required_steer_deg": _round(self.required_steer_deg),
            "required_command": _round(self.required_command),
            "max_curvature_m1": _round(self.max_curvature_m1),
            "min_curvature_radius_m": _round(self.min_curvature_radius_m),
            "curvature_variation_m1": _round(self.curvature_variation_m1),
            "max_tangent_discontinuity_deg": _round(
                self.max_tangent_discontinuity_deg
            ),
            "min_obstacle_clearance_m": _round(self.min_obstacle_clearance_m),
            "terminal_footprint_inside_bay": self.terminal_footprint_inside_bay,
            "terminal_boundary_clearance_m": _round(
                self.terminal_boundary_clearance_m
            ),
            "tracking_preview": (
                None
                if self.tracking_preview is None
                else dict(self.tracking_preview)
            ),
            "reachability": dict(self.reachability),
            "provenance": {
                "observation_revision": self.observation_revision,
                "pose_source": self.pose_source,
                "pose_frame": self.pose_frame,
                "pose_sim_time": _round(self.pose_sim_time),
                "captured_at_utc": self.captured_at_utc,
                "evidence_timestamp": self.evidence_timestamp,
                "planner_digest": self.planner_digest,
            },
            "invalidation": {
                "max_start_position_error_m": self.max_start_position_error_m,
                "max_start_heading_error_deg": (
                    self.max_start_heading_error_deg
                ),
            },
        }

    @classmethod
    def from_metadata(cls, payload: Mapping[str, Any]) -> "EntryCandidateBinding":
        if not isinstance(payload, Mapping):
            raise TypeError("binding payload must be a mapping")
        if payload.get("schema") != ENTRY_CANDIDATE_BINDING_SCHEMA:
            raise ValueError(
                f"unsupported binding schema {payload.get('schema')!r}"
            )
        segments = []
        for item in payload["segments"]:
            segment = dict(item)
            target_pose = segment.get("target_pose")
            if isinstance(target_pose, Mapping):
                segment["target_pose"] = {
                    key: target_pose.get(key) for key in target_pose
                }
            segments.append(segment)
        provenance = dict(payload.get("provenance") or {})
        invalidation = dict(payload.get("invalidation") or {})
        return cls(
            schema=str(payload["schema"]),
            binding_id=str(payload["binding_id"]),
            task_id=str(payload["task_id"]),
            candidate_id=str(payload["candidate_id"]),
            family=str(payload["family"]),
            bay_id=str(payload["bay_id"]),
            slot_node_id=str(payload["slot_node_id"]),
            approach_node_id=str(payload["approach_node_id"]),
            directions=tuple(str(item) for item in payload["directions"]),
            gear_transitions=int(payload["gear_transitions"]),
            execution_supported=bool(payload["execution_supported"]),
            planning_state=str(payload["planning_state"]),
            feasibility_state=str(payload["feasibility_state"]),
            execution_ready=bool(payload["execution_ready"]),
            production_feasible=bool(payload["production_feasible"]),
            staging_pose=_pose(payload["staging_pose"], "staging_pose"),
            path_start_pose=_pose(payload["path_start_pose"], "path_start_pose"),
            path_start_offset_m=float(payload["path_start_offset_m"]),
            path_start_heading_error_deg=float(
                payload["path_start_heading_error_deg"]
            ),
            target_pose=_point(payload["target_pose"], "target_pose"),
            target_heading_rad=float(payload["target_heading_rad"]),
            terminal_pose=_pose(payload["terminal_pose"], "terminal_pose"),
            terminal_position_error_m=float(
                payload["terminal_position_error_m"]
            ),
            terminal_heading_error_deg=float(
                payload["terminal_heading_error_deg"]
            ),
            terminal_tolerances=dict(payload.get("terminal_tolerances") or {}),
            stop_conditions=dict(payload.get("stop_conditions") or {}),
            route_id=str(payload["route_id"]),
            route_hash=str(payload["route_hash"]),
            route_source=str(payload["route_source"]),
            route_geometry_status=str(payload["route_geometry_status"]),
            points=tuple(
                _point(item, "point") for item in payload["points"]
            ),
            cumulative=tuple(float(v) for v in payload["cumulative"]),
            segments=tuple(segments),
            route_length_m=float(payload["route_length_m"]),
            required_steer_deg=(
                None
                if payload.get("required_steer_deg") is None
                else float(payload["required_steer_deg"])
            ),
            required_command=(
                None
                if payload.get("required_command") is None
                else float(payload["required_command"])
            ),
            max_curvature_m1=(
                None
                if payload.get("max_curvature_m1") is None
                else float(payload["max_curvature_m1"])
            ),
            min_curvature_radius_m=(
                None
                if payload.get("min_curvature_radius_m") is None
                else float(payload["min_curvature_radius_m"])
            ),
            curvature_variation_m1=(
                None
                if payload.get("curvature_variation_m1") is None
                else float(payload["curvature_variation_m1"])
            ),
            max_tangent_discontinuity_deg=(
                None
                if payload.get("max_tangent_discontinuity_deg") is None
                else float(payload["max_tangent_discontinuity_deg"])
            ),
            min_obstacle_clearance_m=(
                None
                if payload.get("min_obstacle_clearance_m") is None
                else float(payload["min_obstacle_clearance_m"])
            ),
            terminal_footprint_inside_bay=(
                None
                if payload.get("terminal_footprint_inside_bay") is None
                else bool(payload["terminal_footprint_inside_bay"])
            ),
            terminal_boundary_clearance_m=(
                None
                if payload.get("terminal_boundary_clearance_m") is None
                else float(payload["terminal_boundary_clearance_m"])
            ),
            tracking_preview=(
                None
                if payload.get("tracking_preview") is None
                else dict(payload["tracking_preview"])
            ),
            reachability=dict(payload.get("reachability") or {}),
            observation_revision=(
                None
                if provenance.get("observation_revision") is None
                else int(provenance["observation_revision"])
            ),
            pose_source=str(provenance.get("pose_source") or ""),
            pose_frame=(
                None
                if provenance.get("pose_frame") is None
                else int(provenance["pose_frame"])
            ),
            pose_sim_time=(
                None
                if provenance.get("pose_sim_time") is None
                else float(provenance["pose_sim_time"])
            ),
            captured_at_utc=(
                None
                if provenance.get("captured_at_utc") is None
                else str(provenance["captured_at_utc"])
            ),
            evidence_timestamp=(
                None
                if provenance.get("evidence_timestamp") is None
                else str(provenance["evidence_timestamp"])
            ),
            max_start_position_error_m=float(
                invalidation.get(
                    "max_start_position_error_m", _START_POSITION_TOLERANCE_M
                )
            ),
            max_start_heading_error_deg=float(
                invalidation.get(
                    "max_start_heading_error_deg", _START_HEADING_TOLERANCE_DEG
                )
            ),
        )

    def geometry_issues(self) -> tuple[str, ...]:
        """Independently recompute geometric consistency and invariants."""

        issues: list[str] = []
        first = self.points[0]
        second = self.points[1]
        path_tangent = math.atan2(second[1] - first[1], second[0] - first[0])
        start_offset = math.hypot(
            first[0] - self.staging_pose[0],
            first[1] - self.staging_pose[1],
        )
        start_heading_error = abs(
            _wrap_deg(
                math.degrees(path_tangent - float(self.staging_pose[2]))
            )
        )
        if start_offset > self.max_start_position_error_m + 1e-9:
            issues.append("STAGING_PATH_START_POSITION_MISMATCH")
        if start_heading_error > self.max_start_heading_error_deg + 1e-9:
            issues.append("STAGING_PATH_START_HEADING_MISMATCH")
        if abs(start_offset - self.path_start_offset_m) > 1e-3:
            issues.append("PATH_START_OFFSET_INCONSISTENT")
        if (
            abs(start_heading_error - self.path_start_heading_error_deg)
            > 1e-3
        ):
            issues.append("PATH_START_HEADING_INCONSISTENT")
        final_chord = math.atan2(
            self.points[-1][1] - self.points[-2][1],
            self.points[-1][0] - self.points[-2][0],
        )
        terminal_heading_error = abs(
            _wrap_deg(
                math.degrees(final_chord - self.target_heading_rad)
            )
        )
        tolerance_heading = float(
            self.terminal_tolerances.get("heading_deg", 5.0)
        )
        if terminal_heading_error > tolerance_heading + 1e-9:
            issues.append("TERMINAL_HEADING_MISMATCH")
        endpoint = self.points[-1]
        endpoint_error = math.hypot(
            endpoint[0] - self.target_pose[0],
            endpoint[1] - self.target_pose[1],
        )
        if endpoint_error > 0.05 + 1e-9:
            issues.append("TERMINAL_POSITION_MISMATCH")
        if (
            abs(self.terminal_pose[0] - self.target_pose[0]) > 1e-4
            or abs(self.terminal_pose[1] - self.target_pose[1]) > 1e-4
            or abs(
                _wrap_deg(
                    math.degrees(
                        self.terminal_pose[2] - self.target_heading_rad
                    )
                )
            )
            > 1e-4
        ):
            issues.append("TERMINAL_POSE_TARGET_MISMATCH")
        if not self.direction_forward_only:
            issues.append("EXECUTION_DIRECTION_UNSUPPORTED")
        if self.required_steer_deg is not None and (
            self.required_steer_deg > 45.0 + 1e-6
        ):
            issues.append("REQUIRED_STEER_EXCEEDS_PHYSICAL_LIMIT")
        if self.required_command is not None and (
            self.required_command > 0.9 + 1e-6
        ):
            issues.append("REQUIRED_COMMAND_EXCEEDS_CLAMP")
        if (
            self.min_obstacle_clearance_m is not None
            and self.min_obstacle_clearance_m
            < float(self.terminal_tolerances.get("obstacle_clearance_m", 0.2))
            - 1e-9
        ):
            issues.append("OBSTACLE_CLEARANCE_BELOW_TOLERANCE")
        if self.terminal_footprint_inside_bay is False:
            issues.append("TERMINAL_FOOTPRINT_OUTSIDE_BAY")
        if (
            self.terminal_boundary_clearance_m is not None
            and self.terminal_boundary_clearance_m
            < float(self.terminal_tolerances.get("boundary_clearance_m", 0.05))
            - 1e-9
        ):
            issues.append("TERMINAL_BOUNDARY_CLEARANCE_BELOW_TOLERANCE")
        if (
            self.route_length_m
            > float(self.stop_conditions.get("max_total_distance_m", 1e9))
            + 1e-9
        ):
            issues.append("ROUTE_LENGTH_EXCEEDS_BUDGET")
        if (
            self.stop_conditions.get("max_segments") is not None
            and len(self.segments) > int(self.stop_conditions["max_segments"])
        ):
            issues.append("ROUTE_SEGMENTS_EXCEED_BUDGET")
        if abs(self.cumulative[-1] - self.route_length_m) > 1e-3:
            issues.append("ROUTE_LENGTH_INCONSISTENT")
        return tuple(dict.fromkeys(issues))

    def validate_runtime(
        self,
        *,
        current_pose: Optional[Sequence[float]] = None,
        observation_revision: Optional[int] = None,
        current_route: Any = None,
        current_tolerances: Optional[Mapping[str, Any]] = None,
        current_target_pose: Optional[Sequence[float]] = None,
        current_target_heading_rad: Optional[float] = None,
        require_execution_ready: bool = True,
    ) -> dict:
        """Validate the binding against fresh runtime state/route."""

        reasons: list[str] = list(self.geometry_issues())
        pose_delta: Optional[float] = None
        pose_heading_delta: Optional[float] = None
        if current_pose is not None:
            x, y, yaw = _pose(current_pose, "current_pose")
            pose_delta = math.hypot(
                x - self.staging_pose[0], y - self.staging_pose[1]
            )
            pose_heading_delta = abs(
                _wrap_deg(
                    math.degrees(yaw - float(self.staging_pose[2]))
                )
            )
            if pose_delta > self.max_start_position_error_m + 1e-9:
                reasons.append(
                    f"stale_staging_pose_distance:{pose_delta:.4f}>"
                    f"{self.max_start_position_error_m:.2f}"
                )
            if pose_heading_delta > self.max_start_heading_error_deg + 1e-9:
                reasons.append(
                    f"stale_staging_pose_heading:{pose_heading_delta:.3f}>"
                    f"{self.max_start_heading_error_deg:.1f}"
                )
        if observation_revision is not None:
            if self.observation_revision is None:
                reasons.append(
                    f"stale_observation_revision:{observation_revision}!=missing"
                )
            elif int(observation_revision) != self.observation_revision:
                reasons.append(
                    f"stale_observation_revision:{observation_revision}!="
                    f"{self.observation_revision}"
                )
        if current_route is not None:
            route_hash = getattr(current_route, "route_hash", None)
            if route_hash != self.route_hash:
                reasons.append("route_hash_mismatch")
            start_pose = getattr(current_route, "start_pose", None)
            if start_pose is not None and not all(
                abs(float(a) - float(b)) <= 1e-6
                for a, b in zip(start_pose, self.staging_pose)
            ):
                reasons.append("route_start_pose_mismatch")
            target_pose = getattr(current_route, "target_pose", None)
            if target_pose is not None and not all(
                abs(float(a) - float(b)) <= 1e-6
                for a, b in zip(target_pose, self.target_pose)
            ):
                reasons.append("route_target_pose_mismatch")
            target_heading = getattr(current_route, "target_heading_rad", None)
            if target_heading is not None and abs(
                float(target_heading) - self.target_heading_rad
            ) > 1e-6:
                reasons.append("route_target_heading_mismatch")
            tolerances = getattr(current_route, "tolerances", None)
            if tolerances is not None and hasattr(tolerances, "to_metadata"):
                current_tolerances = dict(tolerances.to_metadata())
        if current_tolerances is not None:
            for key in (
                "position_m",
                "heading_deg",
                "boundary_clearance_m",
                "obstacle_clearance_m",
                "stop_speed_mps",
                "stable_drift_m",
                "stable_samples",
                "route_deviation_m",
                "progress_tolerance_m",
                "corridor_half_width_m",
            ):
                if key not in self.terminal_tolerances:
                    reasons.append(f"terminal_tolerance_missing:{key}")
                elif key in current_tolerances and (
                    self.terminal_tolerances.get(key) != current_tolerances.get(key)
                ):
                    reasons.append(f"terminal_tolerance_mismatch:{key}")
        if current_target_pose is not None:
            target = _point(current_target_pose, "current_target_pose")
            if not all(
                abs(a - b) <= 1e-6
                for a, b in zip(target, self.target_pose)
            ):
                reasons.append("target_pose_mismatch")
        if current_target_heading_rad is not None and abs(
            float(current_target_heading_rad) - self.target_heading_rad
        ) > 1e-6:
            reasons.append("target_heading_mismatch")
        if require_execution_ready:
            if not self.execution_supported:
                reasons.append("entry_direction_not_executable")
            if self.feasibility_state != _PRODUCTION_FEASIBLE:
                reasons.append(
                    "entry_candidate_not_production_feasible:"
                    f"{self.feasibility_state}"
                )
            if not self.execution_ready:
                reasons.append("entry_candidate_not_execution_ready")
            if self.min_obstacle_clearance_m is None:
                reasons.append("obstacle_clearance_unknown")
            if self.terminal_footprint_inside_bay is not True:
                reasons.append("terminal_footprint_not_confirmed_inside_bay")
            if self.terminal_boundary_clearance_m is None:
                reasons.append("terminal_boundary_clearance_unknown")
        ok = not reasons
        if not ok:
            state = _SAFE_STOP
        elif (
            self.execution_ready
            and self.production_feasible
            and self.feasibility_state == _PRODUCTION_FEASIBLE
        ):
            state = _PRODUCTION_FEASIBLE
        elif self.feasibility_state == _NOT_EVALUABLE:
            state = _NOT_EVALUABLE
        else:
            state = _PLANNING_ONLY
        return {
            "ok": ok,
            "binding_id": self.binding_id,
            "candidate_id": self.candidate_id,
            "route_hash": self.route_hash,
            "feasibility_state": state,
            "execution_ready": bool(
                ok and self.execution_ready and self.production_feasible
            ),
            "pose_delta_m": _round(pose_delta),
            "pose_heading_delta_deg": _round(pose_heading_delta),
            "reasons": list(dict.fromkeys(reasons)),
            "revalidated": True,
        }


def _route_segments(route: Any) -> tuple[dict, ...]:
    return tuple(
        segment.to_metadata() if hasattr(segment, "to_metadata") else dict(segment)
        for segment in route.segments
    )


def _route_tolerances(route: Any) -> dict:
    tolerances = getattr(route, "tolerances", None)
    if tolerances is None:
        raise ValueError("route has no EntryTolerances")
    if hasattr(tolerances, "to_metadata"):
        return dict(tolerances.to_metadata())
    return dict(vars(tolerances))


def _route_budget(route: Any, budget: Any) -> dict:
    if budget is None:
        from vln.parking.entry import EntryBudget

        budget = EntryBudget()
    if hasattr(budget, "to_metadata"):
        return dict(budget.to_metadata())
    return dict(budget)


def build_entry_candidate_binding(
    route: Any,
    route_audit: Mapping[str, Any],
    *,
    task_id: str,
    observation_revision: Optional[int] = None,
    pose_state: Optional[Mapping[str, Any]] = None,
    pose_source: str = "",
    captured_at_utc: Optional[str] = None,
    budget: Any = None,
    selected_metadata: Optional[Mapping[str, Any]] = None,
    family: Optional[str] = None,
    directions: Optional[Sequence[str]] = None,
    execution_supported: Optional[bool] = None,
    candidate_id: Optional[str] = None,
) -> EntryCandidateBinding:
    """Bind one selected production Entry route/audit into the graph contract."""

    if route is None:
        raise ValueError("route is required")
    for name in (
        "route_id",
        "route_hash",
        "start_pose",
        "points",
        "cumulative",
        "segments",
        "target_pose",
        "target_heading_rad",
        "tolerances",
        "length_m",
    ):
        if not hasattr(route, name):
            raise ValueError(f"route is missing {name!r}")
    audit = dict(route_audit or {})
    selection = audit.get("candidate_selection")
    selection = selection if isinstance(selection, Mapping) else {}
    selected = (
        dict(selected_metadata)
        if isinstance(selected_metadata, Mapping)
        else dict(selection.get("selected") or {})
    )
    candidate = str(selected.get("candidate_id") or candidate_id or "")
    if not candidate:
        raise ValueError("route audit has no selected Entry candidate id")
    family_value = str(
        selected.get("family") or family or getattr(route, "source", "") or ""
    ).strip()
    if not family_value:
        raise ValueError("Entry candidate family is unavailable")
    dirs = directions
    if dirs is None:
        raw = selected.get("directions")
        dirs = raw if raw else None
    if not dirs:
        raise ValueError("Entry candidate directions are missing")
    directions_tuple = tuple(str(item) for item in dirs)
    supported = execution_supported
    if supported is None:
        raw_supported = selected.get("execution_supported")
        supported = bool(raw_supported) if raw_supported is not None else False

    start_pose = _pose(route.start_pose, "route.start_pose")
    first = (float(route.points[0][0]), float(route.points[0][1]))
    second = (float(route.points[1][0]), float(route.points[1][1]))
    path_tangent = math.atan2(second[1] - first[1], second[0] - first[0])
    path_start_offset = math.hypot(
        first[0] - start_pose[0], first[1] - start_pose[1]
    )
    path_start_heading_error = abs(
        _wrap_deg(math.degrees(path_tangent - float(start_pose[2])))
    )
    target_pose = _point(route.target_pose, "route.target_pose")
    target_heading = _finite(route.target_heading_rad, "route.target_heading_rad")
    endpoint = (float(route.points[-1][0]), float(route.points[-1][1]))
    final_chord = math.atan2(
        route.points[-1][1] - route.points[-2][1],
        route.points[-1][0] - route.points[-2][0],
    )
    terminal_pose = (target_pose[0], target_pose[1], target_heading)
    terminal_position_error = math.hypot(
        endpoint[0] - target_pose[0], endpoint[1] - target_pose[1]
    )
    terminal_heading_error = abs(
        _wrap_deg(math.degrees(final_chord - target_heading))
    )
    tolerances = _route_tolerances(route)
    budget_meta = _route_budget(route, budget)
    stop_conditions = _stop_conditions(tolerances, budget_meta)

    turn = audit.get("turn")
    turn = turn if isinstance(turn, Mapping) else {}
    reachability = audit.get("reachability")
    if not isinstance(reachability, Mapping):
        reachability = selected.get("reachability")
    reachability = dict(reachability or {})
    required_steer = turn.get("max_required_steer_deg")
    if required_steer is None:
        required_steer = selected.get("required_steer_deg")
    if required_steer is None:
        required_steer = reachability.get("required_steer_deg")
    required_command = reachability.get("required_command")
    if required_command is None:
        required_command = selected.get("required_command")
    min_radius = turn.get("min_radius_m")
    if min_radius is None:
        min_radius = audit.get("min_curvature_radius_m")
    if min_radius is None:
        min_radius = selected.get("min_radius_m")
    min_obstacle = audit.get("min_obstacle_clearance_m")
    if min_obstacle is None:
        min_obstacle = selected.get("min_obstacle_clearance_m")
    terminal_inside = audit.get("terminal_footprint_inside_bay")
    if terminal_inside is None:
        terminal_inside = selected.get("terminal_footprint_inside_bay")
    terminal_boundary = audit.get("terminal_boundary_clearance_m")
    if terminal_boundary is None:
        terminal_boundary = selected.get("terminal_boundary_clearance_m")
    preview = audit.get("tracking_preview")
    if not isinstance(preview, Mapping):
        preview = selected.get("tracking_preview")
    preview = dict(preview) if isinstance(preview, Mapping) else None

    execution_ready = bool(
        audit.get("execution_ready") is True
        and reachability.get("overall_reachability") == "FEASIBLE_CLOSED_LOOP"
        and reachability.get("execution_ready") is True
    )
    planning_state = str(
        selected.get("planning_state")
        or selection.get("feasibility_state")
        or (_PRODUCTION_FEASIBLE if execution_ready else _PLANNING_ONLY)
    )
    if execution_ready and planning_state == _PRODUCTION_FEASIBLE:
        feasibility_state = _PRODUCTION_FEASIBLE
    elif planning_state in (_PLANNING_ONLY, _NOT_EVALUABLE):
        # Never upgrade an explicitly planning-only candidate from a stale
        # route audit flag alone.
        feasibility_state = planning_state
        execution_ready = False
    else:
        feasibility_state = _SAFE_STOP
        execution_ready = False
    production_feasible = bool(
        execution_ready
        and feasibility_state == _PRODUCTION_FEASIBLE
        and supported is True
    )
    if not supported:
        execution_ready = False
        production_feasible = False
        if feasibility_state == _PRODUCTION_FEASIBLE:
            feasibility_state = _SAFE_STOP

    revision = observation_revision
    frame = None
    sim_time = None
    if pose_state is not None:
        if revision is None and pose_state.get("context_revision") is not None:
            revision = int(pose_state["context_revision"])
        if pose_state.get("frame") is not None:
            frame = int(pose_state["frame"])
        if pose_state.get("sim_time") is not None:
            sim_time = float(pose_state["sim_time"])

    evidence_timestamp = selected.get("evidence_timestamp")
    if evidence_timestamp is None:
        evidence_timestamp = reachability.get("evidence_timestamp")

    payload = {
        "schema": ENTRY_CANDIDATE_BINDING_SCHEMA,
        "task_id": str(task_id),
        "candidate_id": candidate,
        "family": family_value,
        "bay_id": str(getattr(route, "bay_id")),
        "slot_node_id": str(getattr(route, "slot_node_id")),
        "approach_node_id": str(getattr(route, "approach_node_id")),
        "directions": list(directions_tuple),
        "gear_transitions": int(selected.get("gear_transitions") or 0),
        "execution_supported": bool(supported),
        "planning_state": planning_state,
        "feasibility_state": feasibility_state,
        "execution_ready": bool(execution_ready),
        "production_feasible": bool(production_feasible),
        "staging_pose": start_pose,
        "path_start_pose": (first[0], first[1], path_tangent),
        "path_start_offset_m": round(path_start_offset, 6),
        "path_start_heading_error_deg": round(path_start_heading_error, 6),
        "target_pose": target_pose,
        "target_heading_rad": target_heading,
        "terminal_pose": terminal_pose,
        "terminal_position_error_m": round(terminal_position_error, 6),
        "terminal_heading_error_deg": round(terminal_heading_error, 6),
        "terminal_tolerances": tolerances,
        "stop_conditions": stop_conditions,
        "route_id": str(route.route_id),
        "route_hash": str(route.route_hash),
        "route_source": str(getattr(route, "source", "")),
        "route_geometry_status": str(getattr(route, "geometry_status", "valid")),
        "points": tuple(
            (float(point[0]), float(point[1])) for point in route.points
        ),
        "cumulative": tuple(float(v) for v in route.cumulative),
        "segments": _route_segments(route),
        "route_length_m": float(route.length_m),
        "required_steer_deg": _r(required_steer),
        "required_command": _r(required_command),
        "max_curvature_m1": _r(audit.get("max_curvature_m1")),
        "min_curvature_radius_m": _r(
            audit.get("min_curvature_radius_m")
            if audit.get("min_curvature_radius_m") is not None
            else min_radius
        ),
        "curvature_variation_m1": _r(audit.get("curvature_variation_m1")),
        "max_tangent_discontinuity_deg": _r(
            audit.get("max_tangent_discontinuity_deg")
        ),
        "min_obstacle_clearance_m": _r(min_obstacle),
        "terminal_footprint_inside_bay": (
            None if terminal_inside is None else bool(terminal_inside)
        ),
        "terminal_boundary_clearance_m": _r(terminal_boundary),
        "tracking_preview": preview,
        "reachability": reachability,
        "observation_revision": (
            None if revision is None else int(revision)
        ),
        "pose_source": str(pose_source),
        "pose_frame": frame,
        "pose_sim_time": sim_time,
        "captured_at_utc": captured_at_utc,
        "evidence_timestamp": (
            None if evidence_timestamp is None else str(evidence_timestamp)
        ),
    }
    binding_id = "ecb-" + _canonical_digest(payload)[:24]
    payload["binding_id"] = binding_id
    return EntryCandidateBinding(
        schema=ENTRY_CANDIDATE_BINDING_SCHEMA,
        binding_id=binding_id,
        task_id=payload["task_id"],
        candidate_id=payload["candidate_id"],
        family=payload["family"],
        bay_id=payload["bay_id"],
        slot_node_id=payload["slot_node_id"],
        approach_node_id=payload["approach_node_id"],
        directions=directions_tuple,
        gear_transitions=payload["gear_transitions"],
        execution_supported=payload["execution_supported"],
        planning_state=payload["planning_state"],
        feasibility_state=payload["feasibility_state"],
        execution_ready=payload["execution_ready"],
        production_feasible=payload["production_feasible"],
        staging_pose=payload["staging_pose"],
        path_start_pose=payload["path_start_pose"],
        path_start_offset_m=payload["path_start_offset_m"],
        path_start_heading_error_deg=payload[
            "path_start_heading_error_deg"
        ],
        target_pose=payload["target_pose"],
        target_heading_rad=payload["target_heading_rad"],
        terminal_pose=payload["terminal_pose"],
        terminal_position_error_m=payload["terminal_position_error_m"],
        terminal_heading_error_deg=payload["terminal_heading_error_deg"],
        terminal_tolerances=payload["terminal_tolerances"],
        stop_conditions=payload["stop_conditions"],
        route_id=payload["route_id"],
        route_hash=payload["route_hash"],
        route_source=payload["route_source"],
        route_geometry_status=payload["route_geometry_status"],
        points=payload["points"],
        cumulative=payload["cumulative"],
        segments=payload["segments"],
        route_length_m=payload["route_length_m"],
        required_steer_deg=payload["required_steer_deg"],
        required_command=payload["required_command"],
        max_curvature_m1=payload["max_curvature_m1"],
        min_curvature_radius_m=payload["min_curvature_radius_m"],
        curvature_variation_m1=payload["curvature_variation_m1"],
        max_tangent_discontinuity_deg=payload[
            "max_tangent_discontinuity_deg"
        ],
        min_obstacle_clearance_m=payload["min_obstacle_clearance_m"],
        terminal_footprint_inside_bay=payload[
            "terminal_footprint_inside_bay"
        ],
        terminal_boundary_clearance_m=payload[
            "terminal_boundary_clearance_m"
        ],
        tracking_preview=payload["tracking_preview"],
        reachability=payload["reachability"],
        observation_revision=payload["observation_revision"],
        pose_source=payload["pose_source"],
        pose_frame=payload["pose_frame"],
        pose_sim_time=payload["pose_sim_time"],
        captured_at_utc=payload["captured_at_utc"],
        evidence_timestamp=payload["evidence_timestamp"],
    )


def binding_from_entry_candidate(
    candidate: Any,
    *,
    task_id: str,
    route_audit: Optional[Mapping[str, Any]] = None,
    observation_revision: Optional[int] = None,
    pose_state: Optional[Mapping[str, Any]] = None,
    pose_source: str = "",
    captured_at_utc: Optional[str] = None,
    budget: Any = None,
) -> EntryCandidateBinding:
    """Build the production binding from an ``entry_maneuvers.EntryCandidate``."""

    if candidate is None or getattr(candidate, "route", None) is None:
        raise ValueError("candidate must carry a production EntryRoute")
    metadata = (
        candidate.to_metadata()
        if hasattr(candidate, "to_metadata")
        else {}
    )
    audit = dict(route_audit) if isinstance(route_audit, Mapping) else {}
    candidate_audit = getattr(candidate, "audit", None)
    if isinstance(candidate_audit, Mapping):
        merged = dict(candidate_audit)
        merged.update(audit)
        audit = merged
    reachability = audit.get("reachability")
    if not isinstance(reachability, Mapping):
        reachability = metadata.get("reachability")
    if isinstance(reachability, Mapping):
        audit.setdefault("reachability", dict(reachability))
        if (
            reachability.get("overall_reachability")
            == "FEASIBLE_CLOSED_LOOP"
            and reachability.get("execution_ready") is True
        ):
            audit.setdefault("execution_ready", True)
    for key in ("turn", "min_obstacle_clearance_m", "terminal_footprint_inside_bay"):
        if key not in audit and key in candidate_audit:
            audit[key] = candidate_audit[key]
    selected = {
        "candidate_id": metadata.get("candidate_id")
        or getattr(candidate, "candidate_id", None),
        "family": metadata.get("family") or getattr(candidate, "family", None),
        "directions": list(
            metadata.get("directions")
            or getattr(candidate, "directions", ()) or ()
        ),
        "execution_supported": metadata.get("execution_supported"),
        "planning_state": metadata.get("planning_state"),
        "gear_transitions": metadata.get("gear_transitions"),
        "required_steer_deg": metadata.get("required_steer_deg"),
        "min_radius_m": metadata.get("min_radius_m"),
        "min_obstacle_clearance_m": metadata.get("min_obstacle_clearance_m"),
        "terminal_footprint_inside_bay": metadata.get(
            "terminal_footprint_inside_bay"
        ),
        "terminal_boundary_clearance_m": metadata.get(
            "terminal_boundary_clearance_m"
        ),
        "tracking_preview": metadata.get("tracking_preview"),
        "reachability": metadata.get("reachability"),
    }
    audit["candidate_selection"] = {
        "status": "SELECTED",
        "selected_candidate_id": selected["candidate_id"],
        "selected": selected,
    }
    return build_entry_candidate_binding(
        candidate.route,
        audit,
        task_id=task_id,
        observation_revision=observation_revision,
        pose_state=pose_state,
        pose_source=pose_source,
        captured_at_utc=captured_at_utc,
        budget=budget,
        selected_metadata=selected,
    )


def validate_entry_candidate_binding_runtime(
    binding: Any,
    *,
    current_pose: Optional[Sequence[float]] = None,
    observation_revision: Optional[int] = None,
    current_route: Any = None,
    current_tolerances: Optional[Mapping[str, Any]] = None,
    current_target_pose: Optional[Sequence[float]] = None,
    current_target_heading_rad: Optional[float] = None,
    require_execution_ready: bool = True,
) -> dict:
    if isinstance(binding, Mapping):
        binding = EntryCandidateBinding.from_metadata(binding)
    if not isinstance(binding, EntryCandidateBinding):
        raise TypeError("binding must be an EntryCandidateBinding or mapping")
    return binding.validate_runtime(
        current_pose=current_pose,
        observation_revision=observation_revision,
        current_route=current_route,
        current_tolerances=current_tolerances,
        current_target_pose=current_target_pose,
        current_target_heading_rad=current_target_heading_rad,
        require_execution_ready=require_execution_ready,
    )


def load_entry_candidate_binding(path: Any) -> EntryCandidateBinding:
    from pathlib import Path

    if isinstance(path, EntryCandidateBinding):
        return path
    if isinstance(path, Mapping):
        if path.get("schema") == ENTRY_CANDIDATE_BINDING_SCHEMA and "binding_id" in path:
            return EntryCandidateBinding.from_metadata(path)
        if isinstance(path.get("entry_candidate_binding"), Mapping):
            return EntryCandidateBinding.from_metadata(
                path["entry_candidate_binding"]
            )
        return EntryCandidateBinding.from_metadata(path)
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if isinstance(payload.get("binding"), Mapping):
        payload = payload["binding"]
    return EntryCandidateBinding.from_metadata(payload)
