"""Start-pose-driven joint parking planning.

The production connector planner starts from ``SearchInputs.w6.start``. This
module builds that measured scene descriptor from a real vehicle start pose and
a measured target, then runs the unchanged production chain:

``vehicle start -> connector -> staging endpoint -> Alignment prediction ->
Entry audit``.

Only measured inputs are used: the target's measured bay polygon, the measured
occupancy cells and the measured body-height obstacles. A start pose that is
missing, stale, moving or outside the measured coverage is refused instead of
being replaced by a fixed spawn pose.

Nothing here imports CARLA, creates a session or moves a vehicle.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.alignment_reachability import (
    AlignmentReachability,
    evaluate_alignment_reachability,
    terminal_kind_from_path,
)
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import Boundary, Obstacle, W6Inputs
from vln.carla.north_w6_connector_search import (
    CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY,
    CellGrid,
    SearchInputs,
)
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import (
    CLASS_FEASIBLE as APPROACH_FEASIBLE,
    CLASS_PENDING_BOUNDARY,
    CLASS_PENDING_DOWNSTREAM,
    CLASS_UNKNOWN,
    ApproachEndpoint,
    derive_approach_endpoints,
    plan_scene_approach,
    rank_feasible_candidates,
    scene_from_alignment_target,
)
from vln.carla.target_slot_geometry import ObservedEnvelope

__all__ = [
    "InvalidVehicleStartError",
    "JointParkingCandidate",
    "JointParkingPlan",
    "JointPlanningStatus",
    "VehicleStartPose",
    "assemble_joint_plan",
    "build_joint_scene_inputs",
    "candidate_from_evaluation",
    "live_ego_start",
    "obstacles_from_object_attribution",
    "plan_joint_parking",
    "plan_joint_scene",
    "require_valid_vehicle_start",
    "start_from_scenario",
]

_EPS = 1e-9
_STOPPED_SPEED_MPS = 0.05
_UNKNOWN_CLASSES = frozenset(
    {CLASS_UNKNOWN, CLASS_PENDING_DOWNSTREAM, CLASS_PENDING_BOUNDARY}
)


class JointPlanningStatus:
    FEASIBLE = "FEASIBLE"
    INFEASIBLE = "INFEASIBLE"
    UNKNOWN = "UNKNOWN"

    ALL = frozenset({FEASIBLE, INFEASIBLE, UNKNOWN})


class InvalidVehicleStartError(ValueError):
    """The supplied start pose may not be used for joint planning."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        super().__init__(f"{code}: {message}")


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _parse_utc(value: str) -> datetime:
    text = value.strip()
    if text.endswith("Z"):
        text = text[:-1] + "+00:00"
    parsed = datetime.fromisoformat(text)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=timezone.utc)
    return parsed.astimezone(timezone.utc)


@dataclass(frozen=True)
class VehicleStartPose:
    """A measured vehicle pose with explicit provenance."""

    x: float
    y: float
    z: float
    yaw_rad: float
    speed_mps: float
    source: str
    captured_at_utc: str
    frame: Optional[int] = None

    def __post_init__(self) -> None:
        for name in ("x", "y", "z", "yaw_rad"):
            object.__setattr__(self, name, _finite(getattr(self, name), name))
        speed = _finite(self.speed_mps, "speed_mps")
        if speed < 0.0:
            raise ValueError("speed_mps must be non-negative")
        object.__setattr__(self, "speed_mps", speed)
        _nonblank(self.source, "source")
        _nonblank(self.captured_at_utc, "captured_at_utc")
        _parse_utc(self.captured_at_utc)
        if self.frame is not None and (
            type(self.frame) is not int or self.frame < 0
        ):
            raise ValueError("frame must be a non-negative int or None")

    @property
    def stopped(self) -> bool:
        return self.speed_mps <= _STOPPED_SPEED_MPS

    def age_seconds(self, now_utc: Optional[datetime] = None) -> float:
        now = (
            datetime.now(timezone.utc)
            if now_utc is None
            else now_utc.astimezone(timezone.utc)
        )
        return (now - _parse_utc(self.captured_at_utc)).total_seconds()

    def to_metadata(self) -> dict:
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "z": round(self.z, 4),
            "yaw_rad": round(self.yaw_rad, 6),
            "yaw_deg": round(math.degrees(math.remainder(self.yaw_rad, 2 * math.pi)), 4),
            "speed_mps": round(self.speed_mps, 6),
            "stopped": self.stopped,
            "source": self.source,
            "captured_at_utc": self.captured_at_utc,
            "frame": self.frame,
        }


def start_from_scenario(
    scenario: Any,
    *,
    captured_at_utc: str,
    source: str = "scenario config spawn (recorded start)",
) -> VehicleStartPose:
    """Convert a real scenario spawn record into a start pose."""

    spawn = getattr(scenario, "spawn", None)
    if not isinstance(spawn, Mapping) or set(spawn) < {"x", "y", "z", "yaw_deg"}:
        raise ValueError("scenario.spawn must contain x, y, z, yaw_deg")
    return VehicleStartPose(
        x=float(spawn["x"]),
        y=float(spawn["y"]),
        z=float(spawn["z"]),
        yaw_rad=math.radians(float(spawn["yaw_deg"])),
        speed_mps=0.0,
        source=source,
        captured_at_utc=captured_at_utc,
    )


def live_ego_start(
    actor: Any,
    *,
    captured_at_utc: Optional[str] = None,
    source: str = "live CARLA ego actor",
) -> VehicleStartPose:
    """Build the start pose from a live CARLA ego actor.

    The actor is duck-typed (``get_transform``/``get_velocity``/``get_world``)
    so this module stays free of a CARLA import. The frame is the current world
    snapshot frame, which ties the pose to the observation it came from.
    """

    if actor is None:
        raise InvalidVehicleStartError(
            "start_pose_missing", "no live ego actor is available"
        )
    transform = actor.get_transform()
    velocity = actor.get_velocity()
    location = transform.location
    rotation = transform.rotation
    speed = math.sqrt(
        float(velocity.x) ** 2 + float(velocity.y) ** 2 + float(velocity.z) ** 2
    )
    frame: Optional[int] = None
    try:
        frame = int(actor.get_world().get_snapshot().frame)
    except Exception:
        frame = None
    return VehicleStartPose(
        x=float(location.x),
        y=float(location.y),
        z=float(location.z),
        yaw_rad=math.radians(float(rotation.yaw)),
        speed_mps=speed,
        source=source,
        captured_at_utc=(
            captured_at_utc
            or datetime.now(timezone.utc).isoformat()
        ),
        frame=frame,
    )


def require_valid_vehicle_start(
    pose: VehicleStartPose,
    *,
    now_utc: Optional[datetime] = None,
    max_age_s: Optional[float] = None,
    require_stopped: bool = True,
) -> None:
    """Refuse a missing, stale, moving or non-finite start pose."""

    if not isinstance(pose, VehicleStartPose):
        raise InvalidVehicleStartError(
            "start_pose_invalid_type", "start pose must be a VehicleStartPose"
        )
    if require_stopped and not pose.stopped:
        raise InvalidVehicleStartError(
            "start_pose_moving",
            f"vehicle speed {pose.speed_mps:.3f} m/s exceeds "
            f"{_STOPPED_SPEED_MPS:.3f} m/s",
        )
    if max_age_s is not None:
        age = pose.age_seconds(now_utc)
        if age < -1.0:
            raise InvalidVehicleStartError(
                "start_pose_future", f"capture time is {abs(age):.1f}s in the future"
            )
        if age > float(max_age_s):
            raise InvalidVehicleStartError(
                "start_pose_stale",
                f"capture age {age:.1f}s exceeds {float(max_age_s):.1f}s",
            )


def obstacles_from_object_attribution(
    payload: Mapping[str, Any],
    *,
    source_path: str,
) -> tuple[Obstacle, ...]:
    """Body-height ray-confirmed objects from a production capture record."""

    objects = payload.get("objects")
    if not isinstance(objects, list):
        raise ValueError("object attribution has no objects list")
    obstacles: list[Obstacle] = []
    for index, item in enumerate(objects):
        if not isinstance(item, Mapping):
            continue
        if not item.get("body_z_overlap") or not item.get("ray_confirmed"):
            continue
        box = item.get("world_bounding_box") or {}
        x_span = tuple(float(value) for value in box.get("x_span_m", ()))
        y_span = tuple(float(value) for value in box.get("y_span_m", ()))
        z_span = tuple(float(value) for value in box.get("z_span_m", ()))
        if (
            len(x_span) != 2
            or len(y_span) != 2
            or len(z_span) != 2
            or x_span[1] <= x_span[0]
            or y_span[1] <= y_span[0]
        ):
            continue
        obstacles.append(
            Obstacle(
                object_id=str(item.get("object_id")),
                name=str(item.get("name")),
                status="KNOWN_OBSTACLE",
                x_span_m=(x_span[0], x_span[1]),
                y_span_m=(y_span[0], y_span[1]),
                z_span_m=(z_span[0], z_span[1]),
                source_path=source_path,
                source_pointer=f"/objects/{index}",
                ray_confirmed=True,
                note=(
                    "body-height ray-confirmed world bbox; conservative "
                    "envelope, not the collision mesh"
                ),
            )
        )
    return tuple(obstacles)


def _polygon_edges(
    polygon: Sequence[Sequence[float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float]], ...]:
    points = tuple((float(x), float(y)) for x, y in polygon)
    return tuple(
        (points[index], points[(index + 1) % len(points)])
        for index in range(len(points))
    )


def _midpoint(edge) -> tuple[float, float]:
    return (0.5 * (edge[0][0] + edge[1][0]), 0.5 * (edge[0][1] + edge[1][1]))


def _boundaries_from_bay_polygon(target: Any) -> dict:
    polygon = getattr(target, "bay_polygon", None)
    if not polygon or len(polygon) < 3:
        raise ValueError("measurement target has no bay polygon")
    edges = _polygon_edges(polygon)
    mouth = min(edges, key=lambda edge: math.dist(_midpoint(edge), target.entry_xy))
    # The back wall is the edge farthest from the measured Entry point; for a
    # rectangular bay this is unambiguous and it is the wall the vehicle noses
    # toward. The remaining two edges are the side dividers.
    back = max(edges, key=lambda edge: math.dist(_midpoint(edge), target.entry_xy))
    rest = [edge for edge in edges if edge not in (mouth, back)]
    south_edge = min(rest, key=lambda edge: _midpoint(edge)[1])
    east_edge = next(edge for edge in rest if edge != south_edge)
    west_edge = back
    clearance = float(getattr(target.tolerances, "obstacle_clearance_m", 0.2))
    semantics = tuple(getattr(target, "boundary_semantics", ()) or ())

    def _semantic(edge):
        if not semantics:
            return None
        edge_mid = _midpoint(edge)
        record = min(
            semantics,
            key=lambda item: math.hypot(
                (float(item.start_m[0]) + float(item.end_m[0])) * 0.5 - edge_mid[0],
                (float(item.start_m[1]) + float(item.end_m[1])) * 0.5 - edge_mid[1],
            ),
        )
        distance = math.hypot(
            (float(record.start_m[0]) + float(record.end_m[0])) * 0.5 - edge_mid[0],
            (float(record.start_m[1]) + float(record.end_m[1])) * 0.5 - edge_mid[1],
        )
        return record if distance <= 0.75 else None

    back_semantic = _semantic(back)
    south_semantic = _semantic(south_edge)
    east_semantic = _semantic(east_edge)
    back_is_physical = bool(
        back_semantic is None
        or str(getattr(back_semantic, "boundary_type", "")) == "PHYSICAL_BOUNDARY"
    )
    south_is_physical = bool(
        south_semantic is not None
        and str(getattr(south_semantic, "boundary_type", "")) == "PHYSICAL_BOUNDARY"
    )
    east_is_physical = bool(
        east_semantic is not None
        and str(getattr(east_semantic, "boundary_type", "")) == "PHYSICAL_BOUNDARY"
    )
    back_clearance = clearance if back_is_physical else 0.0

    mouth_mid = _midpoint(mouth)
    back_mid = _midpoint(back)
    depth = math.dist(mouth_mid, back_mid)
    outward = (
        (back_mid[0] - mouth_mid[0]) / depth,
        (back_mid[1] - mouth_mid[1]) / depth,
    )
    thickness = max(back_clearance, 0.2) if back_is_physical else 0.001
    wheel_stop_polygon = (
        back[0],
        back[1],
        (
            back[1][0] + outward[0] * thickness,
            back[1][1] + outward[1] * thickness,
        ),
        (
            back[0][0] + outward[0] * thickness,
            back[0][1] + outward[1] * thickness,
        ),
    )
    return {
        "west_wall": Boundary(
            "west_wall",
            (
                "measured bay back edge"
                if back_semantic is None
                else f"back boundary {back_semantic.boundary_type}"
            ),
            west_edge[0],
            west_edge[1],
            back_clearance,
            back_is_physical,
        ),
        "south_line": Boundary(
            "south_divider",
            (
                "measured bay side edge"
                if south_semantic is None
                else f"side boundary {south_semantic.boundary_type}"
            ),
            south_edge[0],
            south_edge[1],
            clearance if south_is_physical else 0.0,
            south_is_physical,
        ),
        "east_visual_boundary": Boundary(
            "east_divider",
            (
                "measured bay side edge"
                if east_semantic is None
                else f"side boundary {east_semantic.boundary_type}"
            ),
            east_edge[0],
            east_edge[1],
            clearance if east_is_physical else 0.0,
            east_is_physical,
        ),
        "wheel_stop_polygon": wheel_stop_polygon,
        "edge_y_m": float(mouth_mid[1]),
    }


def build_joint_scene_inputs(
    target: Any,
    start: VehicleStartPose,
    cells: CellGrid,
    *,
    known_obstacles: Sequence[Obstacle] = (),
    unknown_obstacles: Sequence[Obstacle] = (),
    evidence_dir: str | Path = ".",
    corridor_geometry: Optional[Mapping[str, Any]] = None,
    source_hashes: Optional[Mapping[str, str]] = None,
    scene_id: str = "joint-parking",
) -> SearchInputs:
    """Build the production scene descriptor from a real start and target."""

    if not isinstance(start, VehicleStartPose):
        raise TypeError("start must be a VehicleStartPose")
    if not isinstance(cells, CellGrid):
        raise TypeError("cells must be a CellGrid")
    boundaries = _boundaries_from_bay_polygon(target)
    west = boundaries["west_wall"]
    south = boundaries["south_line"]
    east = boundaries["east_visual_boundary"]
    x0, x1, y0, y1 = cells.coverage_bounds
    w6 = W6Inputs(
        evidence_dir=Path(evidence_dir),
        start=ApproachStart(
            start_id="vehicle_start",
            x=start.x,
            y=start.y,
            yaw_rad=start.yaw_rad,
            source=start.source,
            description=(
                f"measured vehicle start ({start.captured_at_utc}"
                + (f", frame {start.frame}" if start.frame is not None else "")
                + ")"
            ),
        ),
        endpoints=(),
        known_obstacles=tuple(known_obstacles),
        unknown_obstacles=tuple(unknown_obstacles),
        envelope=ObservedEnvelope(x0, x1, y0, y1),
        target_center_xy=(float(target.bay_center[0]), float(target.bay_center[1])),
        target_heading_rad=float(target.reference_heading_rad),
        edge_y_m=boundaries["edge_y_m"],
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=west,
        south_line=south,
        east_visual_boundary=east,
        wheel_stop_polygon=boundaries["wheel_stop_polygon"],
        footprint=target.footprint,
        tolerances=target.tolerances,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note=(
            "joint scene: the grid is the measured corridor; bay boundaries "
            "come from the measured target polygon"
        ),
    )
    return SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry=dict(corridor_geometry or {}),
        source_hashes=dict(source_hashes or {}),
    )


@dataclass(frozen=True)
class JointParkingCandidate:
    """One complete start -> connector -> staging -> Entry candidate."""

    candidate_id: str
    connector_planner: str
    start_pose: Mapping[str, Any]
    connector: Mapping[str, Any]
    staging_pose: Mapping[str, Any]
    approach: Mapping[str, Any]
    alignment: Mapping[str, Any]
    entry: Mapping[str, Any]
    feasible: bool
    classification: str
    rejection_reasons: tuple[str, ...] = ()
    soft_costs: Mapping[str, Any] = field(default_factory=dict)
    alignment_reachability: Mapping[str, Any] = field(default_factory=dict)
    #: Explicit per-stage evidence so a geometric candidate is never confused
    #: with an evidence-complete, production-executable one.
    stage_evidence: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not self.candidate_id.strip():
            raise ValueError("candidate_id must be non-blank")
        if self.feasible and self.rejection_reasons:
            raise ValueError("a feasible candidate cannot carry rejection reasons")

    def to_metadata(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "connector_planner": self.connector_planner,
            "start_pose": dict(self.start_pose),
            "connector": dict(self.connector),
            "staging_pose": dict(self.staging_pose),
            "approach": dict(self.approach),
            "alignment": dict(self.alignment),
            "entry": dict(self.entry),
            "feasible": self.feasible,
            "classification": self.classification,
            "rejection_reasons": list(self.rejection_reasons),
            "soft_costs": dict(self.soft_costs),
            "alignment_reachability": dict(self.alignment_reachability),
            "stage_evidence": dict(self.stage_evidence),
        }


@dataclass(frozen=True)
class JointParkingPlan:
    """The bounded joint candidate set and the selected feasible candidate."""

    status: str
    scene_id: str
    target_id: str
    start_pose: VehicleStartPose
    selected: Optional[JointParkingCandidate]
    candidates: tuple[JointParkingCandidate, ...]
    reasons: tuple[str, ...] = ()
    inputs_metadata: Mapping[str, Any] = field(default_factory=dict)
    config: Mapping[str, Any] = field(default_factory=dict)
    #: CAP-18.03-02-05: bounded-search termination evidence (invocations,
    #: expansions, budget, reason).  Empty when no topology search ran.
    search_telemetry: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.status not in JointPlanningStatus.ALL:
            raise ValueError(f"unknown joint planning status {self.status!r}")
        if (self.status == JointPlanningStatus.FEASIBLE) != (self.selected is not None):
            raise ValueError("only a feasible plan carries a selected candidate")

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.joint_parking_plan.v1",
            "status": self.status,
            "scene_id": self.scene_id,
            "target_id": self.target_id,
            "start_pose": self.start_pose.to_metadata(),
            "selected": None if self.selected is None else self.selected.to_metadata(),
            "candidate_count": len(self.candidates),
            "feasible_count": sum(1 for item in self.candidates if item.feasible),
            "candidates": [item.to_metadata() for item in self.candidates],
            "reasons": list(self.reasons),
            "inputs": dict(self.inputs_metadata),
            "config": dict(self.config),
            "search_telemetry": dict(self.search_telemetry),
        }


def _stage_evidence(
    evaluation: Mapping[str, Any],
    reachability: AlignmentReachability,
) -> dict:
    """Separate connector geometry, Alignment and Entry evidence.

    ``classification`` is the production verdict; the booleans below say which
    stage produced it. A ``PENDING_BOUNDARY_VERIFICATION`` candidate can be
    geometrically valid at every stage and still be non-executable.
    """

    evaluator_classification = str(evaluation.get("evaluator_classification"))
    hard_failures = list(evaluation.get("evaluator_hard_failures") or ())
    known_pose_count = int(evaluation.get("known_obstacle_pose_count") or 0)
    unknown_pose_count = int(evaluation.get("unknown_pose_count") or 0)
    outside_pose_count = int(evaluation.get("outside_coverage_pose_count") or 0)
    downstream = evaluation.get("downstream") or {}
    connector_to_alignment = downstream.get("connector_to_alignment") or {}
    entry = downstream.get("alignment_to_entry") or {}
    connector_geometry_ok = bool(
        not hard_failures
        and known_pose_count == 0
        and unknown_pose_count == 0
        and outside_pose_count == 0
        and evaluator_classification
        == CLASS_FEASIBLE_UNDER_KNOWN_GEOMETRY
    )
    alignment_continuity_ok = (
        connector_to_alignment.get("status") == "GEOMETRIC_CONTINUITY_VALID"
    )
    entry_ok = entry.get("ok")
    return {
        "connector_geometry_ok": connector_geometry_ok,
        "connector_known_obstacle_pose_count": known_pose_count,
        "connector_unknown_pose_count": unknown_pose_count,
        "connector_outside_coverage_pose_count": outside_pose_count,
        "connector_unknown_occupancy": bool(
            unknown_pose_count or outside_pose_count
        ),
        "connector_hard_failures": hard_failures,
        "alignment_continuity_ok": bool(alignment_continuity_ok),
        "alignment_reachability_ok": bool(reachability.ok),
        "entry_status": entry.get("status"),
        "entry_ok": entry_ok,
        "entry_geometry_status": entry.get("geometry_status"),
        "entry_evidence_pending": entry_ok is None,
        "classification": str(evaluation.get("classification")),
        "evidence_sufficient": bool(
            str(evaluation.get("classification")) == APPROACH_FEASIBLE
            and reachability.ok
        ),
    }


def candidate_from_evaluation(
    evaluation: Mapping[str, Any],
    *,
    start: VehicleStartPose,
    endpoint: Any,
    target: Any,
) -> JointParkingCandidate:
    downstream = evaluation.get("downstream") or {}
    approach = dict(downstream.get("connector_to_alignment") or {})
    entry = dict(downstream.get("alignment_to_entry") or {})
    metrics = dict(entry.get("metrics") or {})
    classification = str(evaluation.get("classification"))
    terminal = terminal_kind_from_path(evaluation.get("execution_poses") or ())
    terminal_kind = str(terminal.get("kind") or "NONE")
    if terminal_kind in ("LINE", "ARC"):
        reachability = evaluate_alignment_reachability(
            target,
            (endpoint.x, endpoint.y, endpoint.yaw_rad),
            terminal_kind=terminal_kind,
        )
    else:
        # Fail closed: a candidate without an evaluated LINE/ARC terminal has
        # no production Alignment margin and cannot be executable.
        reachability = AlignmentReachability(
            ok=False,
            staging_pose=(endpoint.x, endpoint.y, endpoint.yaw_rad),
            terminal_kind=terminal_kind,
            region_margin_m=0.0,
            reasons=(
                f"alignment_terminal_kind_unknown:{terminal_kind}",
            ),
            calibration={
                "mode": "fail_closed",
                "note": (
                    "the evaluated connector has no LINE/ARC terminal, so the "
                    "Alignment tracking margin is undefined"
                ),
            },
        )
    feasible = classification == APPROACH_FEASIBLE and reachability.ok
    reasons: tuple[str, ...] = ()
    if classification != APPROACH_FEASIBLE:
        reasons = tuple(
            str(item) for item in evaluation.get("blocking_reasons") or ()
        )
    elif not reachability.ok:
        reasons = tuple(
            "ALIGNMENT_UNREACHABLE:" + reason
            for reason in reachability.reasons
        )
    family_id = str(evaluation.get("family_id") or "")
    return JointParkingCandidate(
        candidate_id=str(evaluation.get("candidate_id")),
        connector_planner=(
            "vln.connector.topology"
            if family_id.startswith("HYBRID")
            else "vln.connector.analytic"
        ),
        start_pose=start.to_metadata(),
        connector={
            "family_id": evaluation.get("family_id"),
            "path_length_m": evaluation.get("path_length_m"),
            "max_required_steer_deg": evaluation.get("max_required_steer_deg"),
            "steering_limit_deg": evaluation.get("steering_limit_deg"),
            "min_obstacle_clearance_m": evaluation.get("min_obstacle_clearance_m"),
            "min_boundary_clearance_m": evaluation.get("min_boundary_clearance_m"),
            "known_obstacle_pose_count": evaluation.get("known_obstacle_pose_count"),
            "unknown_pose_count": evaluation.get("unknown_pose_count"),
            "outside_coverage_pose_count": evaluation.get(
                "outside_coverage_pose_count"
            ),
            "unknown_cell_count": evaluation.get("unknown_cell_count"),
            "unknown_cell_indices": list(
                evaluation.get("unknown_cell_indices") or ()
            ),
            "known_obstacle_cells": list(
                evaluation.get("known_obstacle_cells") or ()
            ),
            "first_unknown_pose": evaluation.get("first_unknown_pose"),
            "endpoint_footprint_status": (
                evaluation.get("endpoint_footprint") or {}
            ).get("status"),
            "pose_count": (
                len(evaluation.get("pose_checks") or ())
                or evaluation.get("sample_count")
            ),
            # Per-pose footprint audit. Present when the caller requested
            # ``store_poses``; it is the raw evidence a planner UNKNOWN
            # observation requirement is derived from.
            "pose_checks": evaluation.get("pose_checks"),
            "forward_only": evaluation.get("forward_only"),
            "gear_transitions": evaluation.get("gear_transitions"),
            "reverse_segment_count": evaluation.get("reverse_segment_count"),
            "reverse_length_m": evaluation.get("reverse_length_m"),
            "motion_directions": list(evaluation.get("motion_directions") or ()),
            "steering_profile_deg": list(
                evaluation.get("steering_profile_deg") or ()
            ),
            "cusp_poses": list(evaluation.get("cusp_poses") or ()),
            "bidirectional": evaluation.get("bidirectional"),
            "execution_gears": list(evaluation.get("execution_gears") or ()),
            "primitive_sequence": list(
                evaluation.get("primitive_sequence") or ()
            ),
            "hard_failures": list(evaluation.get("evaluator_hard_failures") or ()),
            "blocking_reasons": list(evaluation.get("blocking_reasons") or ()),
            "terminal": dict(terminal),
            # Exact sampled execution trajectory from the evaluated
            # primitives. This is what the fixed-route execution entry
            # consumes; it is never re-planned.
            "path": list(evaluation.get("execution_poses") or ()),
        },
        staging_pose={
            "endpoint_id": endpoint.endpoint_id,
            "x": endpoint.x,
            "y": endpoint.y,
            "yaw_rad": endpoint.yaw_rad,
            "standoff_m": endpoint.standoff_m,
            "lateral_m": endpoint.lateral_m,
        },
        approach=approach,
        alignment={
            "status": metrics.get("alignment_status"),
            "phase": metrics.get("alignment_phase"),
            "lateral_error_m": metrics.get("alignment_lateral_m"),
            "longitudinal_error_m": metrics.get("alignment_longitudinal_m"),
            "heading_error_deg": metrics.get("alignment_heading_deg"),
            "correction_m": metrics.get("alignment_correction_m"),
        },
        entry=entry,
        feasible=feasible,
        classification=classification,
        rejection_reasons=reasons,
        soft_costs={
            "path_length_m": evaluation.get("path_length_m"),
            "steering_margin_deg": (
                None
                if evaluation.get("max_required_steer_deg") is None
                else float(evaluation.get("steering_limit_deg", 0.0))
                - float(evaluation.get("max_required_steer_deg", 0.0))
            ),
            "min_obstacle_clearance_m": evaluation.get("min_obstacle_clearance_m"),
            "alignment_correction_m": metrics.get("alignment_correction_m"),
            "entry_steer_margin_deg": metrics.get("entry_steer_margin_deg"),
            "entry_route_length_m": metrics.get("entry_route_length_m"),
            "entry_terminal_boundary_clearance_m": metrics.get(
                "entry_terminal_boundary_clearance_m"
            ),
        },
        alignment_reachability=reachability.to_metadata(),
        stage_evidence=_stage_evidence(evaluation, reachability),
    )


def _alignment_first(target: Any, endpoint: Any) -> tuple:
    """Search order only; per-candidate reachability is the gate."""

    reachability = evaluate_alignment_reachability(
        target,
        (endpoint.x, endpoint.y, endpoint.yaw_rad),
        terminal_kind="LINE",
    )
    return (
        0 if reachability.ok else 1,
        abs(float(endpoint.lateral_m)),
        -float(endpoint.standoff_m),
        endpoint.endpoint_id,
    )


def assemble_joint_plan(
    target: Any,
    start: VehicleStartPose,
    scene: Any,
    plan: Any,
    *,
    scene_id: str,
    inputs_metadata: Optional[Mapping[str, Any]] = None,
    config: Optional[Mapping[str, Any]] = None,
) -> JointParkingPlan:
    """Build, gate and rank joint candidates from an evaluated scene plan.

    This is the single assembly used by both the production-profile entry
    (:func:`plan_joint_parking`) and the measured-scene entry
    (:func:`vln.carla.scene_derived_planning.plan_scene_derived_parking`).
    """

    endpoints_by_id = {
        endpoint.endpoint_id: endpoint for endpoint in plan.searched_endpoints
    }
    candidates = tuple(
        candidate_from_evaluation(
            item,
            start=start,
            endpoint=endpoints_by_id[item["endpoint_id"]],
            target=target,
        )
        for item in plan.evaluations
    )
    feasible = [item for item in candidates if item.feasible]
    ranked = rank_feasible_candidates(plan.evaluations)
    selected: Optional[JointParkingCandidate] = None
    if feasible and ranked:
        ranked_ids = [
            str(item.get("candidate_id"))
            for item in ranked
            if item.get("classification") == APPROACH_FEASIBLE
        ]
        by_id = {item.candidate_id: item for item in feasible}
        for candidate_id in ranked_ids:
            if candidate_id in by_id:
                selected = by_id[candidate_id]
                break
        if selected is None:
            selected = feasible[0]

    counts = dict(plan.classification_counts)
    reasons: list[str] = []
    if selected is not None:
        status = JointPlanningStatus.FEASIBLE
    elif counts and all(key in _UNKNOWN_CLASSES for key in counts):
        status = JointPlanningStatus.UNKNOWN
        reasons.append("all connector candidates are UNKNOWN/pending evidence")
    else:
        status = JointPlanningStatus.INFEASIBLE
        reasons.append(
            "no complete candidate: "
            + ", ".join(f"{key}={value}" for key, value in sorted(counts.items()))
        )
    for candidate in candidates[:8]:
        if not candidate.feasible:
            reasons.append(
                f"{candidate.candidate_id}: "
                + (", ".join(candidate.rejection_reasons) or candidate.classification)
            )
    return JointParkingPlan(
        status=status,
        scene_id=scene_id,
        target_id=str(getattr(target, "target_id", "")),
        start_pose=start,
        selected=selected,
        candidates=candidates,
        reasons=tuple(reasons),
        inputs_metadata=dict(inputs_metadata or {}),
        config=dict(config or {}),
        search_telemetry=dict(getattr(plan, "search_telemetry", {}) or {}),
    )


def plan_joint_scene(
    scene: Any,
    target: Any,
    start: VehicleStartPose,
    *,
    scene_id: str,
    inputs_metadata: Optional[Mapping[str, Any]] = None,
    endpoints: Optional[Sequence[Any]] = None,
    max_endpoints: int = 5,
    max_candidates: int = 60,
    topology_search: bool = False,
    include_short_dubins: bool = True,
    store_poses: bool = False,
    now_utc: Optional[datetime] = None,
    max_start_age_s: Optional[float] = None,
    ego_self_exclusion: bool = False,
    entry_maneuver_search: bool = False,
    bidirectional: bool = False,
) -> JointParkingPlan:
    """Run the unchanged connector -> Alignment -> Entry chain on ``scene``.

    ``endpoints`` may carry externally derived staging poses (for example the
    measured, occupancy-cleared poses of a scene-derived Entry candidate).
    Nothing here reads a per-bay profile: the connector start, target and
    tolerances all come from the supplied scene.

    ``entry_maneuver_search`` (CAP-15-07-02B) makes the Entry stage evaluate a
    scene-derived maneuver family per endpoint instead of the one profile
    route; the selected maneuver is carried on the candidate.
    """

    require_valid_vehicle_start(
        start, now_utc=now_utc, max_age_s=max_start_age_s
    )
    if endpoints is None:
        derived_endpoints = derive_approach_endpoints(scene)
    else:
        derived_endpoints = tuple(endpoints)
        if not derived_endpoints or any(
            not isinstance(item, ApproachEndpoint) for item in derived_endpoints
        ):
            raise ValueError("endpoints must contain ApproachEndpoint records")
    ordered_endpoints = tuple(
        sorted(
            derived_endpoints,
            key=lambda endpoint: _alignment_first(target, endpoint),
        )
    )
    plan = plan_scene_approach(
        scene,
        max_endpoints=max_endpoints,
        max_candidates=max_candidates,
        store_poses=store_poses,
        topology_search=topology_search,
        include_short_dubins=include_short_dubins,
        include_lead_in_families=True,
        endpoints=ordered_endpoints,
        ego_self_exclusion=ego_self_exclusion,
        entry_maneuver_search=entry_maneuver_search,
        bidirectional=bidirectional,
    )
    return assemble_joint_plan(
        target,
        start,
        scene,
        plan,
        scene_id=scene_id,
        inputs_metadata=inputs_metadata,
        config={
            "max_endpoints": max_endpoints,
            "max_candidates": max_candidates,
            "topology_search": topology_search,
            "include_short_dubins": include_short_dubins,
            "entry_maneuver_search": entry_maneuver_search,
            "bidirectional": bidirectional,
            "connector_start": "SearchInputs.w6.start = measured vehicle start",
            "endpoint_source": (
                "scene-derived staging poses"
                if endpoints is not None
                else "scene acceptance envelope"
            ),
        },
    )


def plan_joint_parking(
    target: Any,
    start: VehicleStartPose,
    cells: CellGrid,
    *,
    known_obstacles: Sequence[Obstacle] = (),
    unknown_obstacles: Sequence[Obstacle] = (),
    evidence_dir: str | Path = ".",
    scene_id: str = "joint-parking",
    max_endpoints: int = 5,
    max_candidates: int = 60,
    topology_search: bool = False,
    include_short_dubins: bool = True,
    store_poses: bool = False,
    now_utc: Optional[datetime] = None,
    max_start_age_s: Optional[float] = None,
    ego_self_exclusion: bool = False,
    entry_maneuver_search: bool = False,
) -> JointParkingPlan:
    """Run the production connector -> Alignment -> Entry chain from ``start``."""

    require_valid_vehicle_start(
        start, now_utc=now_utc, max_age_s=max_start_age_s
    )
    inputs = build_joint_scene_inputs(
        target,
        start,
        cells,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
        evidence_dir=evidence_dir,
        scene_id=scene_id,
    )
    scene = scene_from_alignment_target(
        target,
        scene_id=scene_id,
        inputs=inputs,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    return plan_joint_scene(
        scene,
        target,
        start,
        scene_id=scene_id,
        inputs_metadata=inputs.to_metadata(),
        max_endpoints=max_endpoints,
        max_candidates=max_candidates,
        topology_search=topology_search,
        include_short_dubins=include_short_dubins,
        store_poses=store_poses,
        now_utc=now_utc,
        max_start_age_s=max_start_age_s,
        ego_self_exclusion=ego_self_exclusion,
        entry_maneuver_search=entry_maneuver_search,
    )