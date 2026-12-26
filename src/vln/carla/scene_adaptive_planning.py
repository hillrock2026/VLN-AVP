"""CAP-17.02-01: real Ego/occupancy evidence -> scene-adaptive parking skills.

The module is the smallest production seam that turns **one measured parking
target** plus **two real Ego observations** into different, pose-conditioned
parking plans. It owns no planner, no runtime and no execution authority:

    EgoObservation (real CARLA vehicle actor, frame + timestamp)
      + OccupancyEvidence (measured cell grid, UNKNOWN preserved)
      + MeasuredParkingTarget (measured bay polygon + Entry candidate)
      -> production joint planner (connector -> Alignment -> Entry audit)
      -> pose-conditioned JointParkingPlan (real candidates)
      -> production SkillComposer scene graph + SkillGraphValidator
      -> production EntryRoute reachability + swept-path clearance

The target is *not* bay03/bay11: it is a measured bay record produced from
real CARLA evidence (CAP-15-AUTO-SKILL-DEMO-01B, east stall 11). The module
never invents bay geometry: :func:`load_measured_target_from_evidence` only
reconstructs the exact production dataclasses from archived measured records.

Safety boundaries:

* the Ego pose is a real actor observation, never a synthetic pose object;
* a cell may only be reported CLEAR when the measured grid says so; UNKNOWN is
  preserved and is never promoted to CLEAR/VACANT/FEASIBLE;
* the model contributes understanding and requirements only; geometric
  feasibility, clearance, reachability and execution readiness stay with the
  production planners and validators;
* no CARLA tick, actor spawn, Kernel session, permit, HMAC or motion is created
  here; the caller captures evidence read-only and destroys it.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional, Sequence

from vln.carla.approach_feasibility import (
    ApproachEndpoint,
    ApproachEndpointPlan,
    ApproachPlanStatus,
    EndpointEvaluation,
)
from vln.carla.entry_clearance import (
    assess_entry_clearance,
    entry_trajectory_from_entry_route,
)
from vln.carla.entry_reachability import evaluate_entry_reachability
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    VehicleStartPose,
    build_joint_scene_inputs,
    plan_joint_scene,
)
from vln.carla.north_w6_connector_search import CellGrid
from vln.carla.parking_geometry import Footprint
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.runtime_occupancy import (
    ObservationView,
    RuntimeOccupancySnapshot,
    snapshot_from_cell_grid,
)
from vln.carla.scene_approach_planning import (
    ApproachScene,
    scene_from_alignment_target,
)
from vln.carla.scene_snapshot import COORDINATE_FRAME
from vln.carla.scene_understanding import (
    EGO_AVAILABLE,
    TARGET_GROUNDED,
    SceneEvidenceBundle,
    TaichuPlannerAdvisor,
    TaichuSceneUnderstanding,
    build_scene_skill_requirements,
)
from vln.carla.parking_target_descriptor import resolve_target_descriptor
from vln.carla.target_entry_geometry import (
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    BayGeometry,
    BoundarySpec,
    EntryCandidate,
    EntryDirection,
    build_alignment_target,
    build_entry_route,
    entry_handoff,
)
from vln.parking.alignment import AlignmentTarget, AlignmentTolerances
from vln.carla.terminal_approach import (
    TERMINAL_FINE_HEADING_TOLERANCE_DEG,
    TERMINAL_FINE_POSITION_TOLERANCE_M,
)
from vln.skills.candidate_contract import (
    AlignmentParameters,
    ApproachParameters,
    CandidateContract,
    CandidateProvenance,
    EntryParameters,
    EntryRouteGeometry,
)
from vln.skills.composer import (
    ParkingTaskSpec,
    TaskConstraints,
    VehicleSnapshot,
)
from vln.carla.evidence_revalidation import (
    CandidateEvidenceDecision,
    EvidenceRevalidationBundle,
    GraphRevalidationResult,
    build_revision_proofs_from_observations,
    decide_candidate_evidence,
    revalidate_graph_with_fusion,
)
from vln.skills.evidence_gap import (
    AnalysisStatus,
    EvidenceGapAnalyzer,
    EvidenceGapReport,
    ReobservationRequest,
    SceneEvidenceContext,
    SensorCapabilities,
)
from vln.skills.planning import (
    JointCandidateEvidence,
    PlanVerdict,
    PlanningEvidence,
)
from vln.skills.production_stages import build_production_registry
from vln.skills.registry import SkillRegistry
from vln.skills.requirement_composition import compose_requirement_graph
from vln.skills.scene_pipeline import (
    MeasuredTargetEvidence,
    plan_scene_skill_graph,
)
from vln.skills.validator import SkillGraphValidator, ValidationResult

__all__ = [
    "EGO_OBSERVATION_SCHEMA",
    "OCCUPANCY_EVIDENCE_SCHEMA",
    "MEASURED_TARGET_SCHEMA",
    "POSE_CONDITIONED_PLAN_SCHEMA",
    "POSE_SKILL_INTEGRATION_SCHEMA",
    "CELL_CLEAR",
    "CELL_OCCUPIED",
    "CELL_UNKNOWN",
    "CELL_STATUSES",
    "INTEGRATION_INTEGRATED",
    "INTEGRATION_EVIDENCE_PENDING",
    "INTEGRATION_NO_CANDIDATE",
    "INTEGRATION_TARGET_CONFLICT",
    "INTEGRATION_SAFE_STOP",
    "EgoEvidenceError",
    "OccupancyEvidenceError",
    "MeasuredTargetError",
    "EgoObservation",
    "OccupancyEvidence",
    "MeasuredParkingTarget",
    "PoseConditionedPlan",
    "PoseConditionedScene",
    "PoseSkillIntegration",
    "build_pose_conditioned_plan",
    "build_pose_conditioned_scene",
    "load_measured_target_from_evidence",
    "measured_target_from_records",
    "associate_ego_images",
    "plan_pose_conditioned_target",
    "compare_pose_conditioned_plans",
    "integrate_pose_conditioned_skills",
    "revalidate_integration_graph",
]

EGO_OBSERVATION_SCHEMA = "vln.carla.ego_observation.v1"
OCCUPANCY_EVIDENCE_SCHEMA = "vln.carla.scene_adaptive_occupancy.v1"
MEASURED_TARGET_SCHEMA = "vln.carla.scene_adaptive_target.v1"
POSE_CONDITIONED_PLAN_SCHEMA = "vln.carla.pose_conditioned_plan.v1"
POSE_SKILL_INTEGRATION_SCHEMA = "vln.carla.pose_skill_integration.v1"

CELL_CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
CELL_OCCUPIED = "KNOWN_OBSTACLE"
CELL_UNKNOWN = "UNKNOWN"
CELL_STATUSES = frozenset({CELL_CLEAR, CELL_OCCUPIED, CELL_UNKNOWN})

INTEGRATION_INTEGRATED = "INTEGRATED"
INTEGRATION_EVIDENCE_PENDING = "EVIDENCE_PENDING"
INTEGRATION_NO_CANDIDATE = "NO_POSE_CONDITIONED_CANDIDATE"
INTEGRATION_TARGET_CONFLICT = "TARGET_CONFLICT"
INTEGRATION_SAFE_STOP = "MODEL_SAFE_STOP"

#: A real frame and a sensor frame may be a few simulation frames apart because
#: the camera listener and the actor read happen on different callbacks.
MAX_EGO_IMAGE_FRAME_SKEW = 30


class EgoEvidenceError(ValueError):
    """A real Ego observation or its frame association is inconsistent."""


class OccupancyEvidenceError(ValueError):
    """A measured occupancy grid is malformed or promotes UNKNOWN."""


class MeasuredTargetError(ValueError):
    """A measured target record is missing or internally inconsistent."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _nonblank(value: object, name: str) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError(f"{name} must be a non-blank string")
    return value


def _finite(value: object, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise TypeError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    return number


def _jsonable(value: Any) -> Any:
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, Mapping):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    to_metadata = getattr(value, "to_metadata", None)
    if callable(to_metadata):
        return _jsonable(to_metadata())
    return str(value)


def _sha256_file(path: str | Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


# --------------------------------------------------------------------------- #
# Real Ego observation
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class EgoObservation:
    """One real CARLA vehicle actor state, tied to a frame and timestamp."""

    actor_id: int
    type_id: str
    role_name: str
    map_name: str
    x: float
    y: float
    z: float
    yaw_deg: float
    pitch_deg: float
    roll_deg: float
    linear_velocity_mps: Mapping[str, float]
    angular_velocity_deg_s: Mapping[str, float]
    acceleration_mps2: Mapping[str, float]
    speed_mps: float
    bounding_box: Mapping[str, Any]
    frame: int
    captured_at_utc: str
    source: str = "carla.vehicle.actor"
    coordinate_frame: str = COORDINATE_FRAME

    def __post_init__(self) -> None:
        if type(self.actor_id) is not int or self.actor_id <= 0:
            raise EgoEvidenceError("actor_id must be a positive int")
        for name in ("type_id", "role_name", "map_name", "captured_at_utc", "source"):
            _nonblank(getattr(self, name), name)
        for name in ("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg", "speed_mps"):
            _finite(getattr(self, name), name)
        if self.speed_mps < 0.0:
            raise EgoEvidenceError("speed_mps must be non-negative")
        if type(self.frame) is not int or self.frame < 0:
            raise EgoEvidenceError("frame must be a non-negative int")
        if self.coordinate_frame != COORDINATE_FRAME:
            raise EgoEvidenceError(
                f"unexpected coordinate frame {self.coordinate_frame!r}"
            )
        for name in (
            "linear_velocity_mps",
            "angular_velocity_deg_s",
            "acceleration_mps2",
            "bounding_box",
        ):
            if not isinstance(getattr(self, name), Mapping):
                raise EgoEvidenceError(f"{name} must be an object")

    @property
    def yaw_rad(self) -> float:
        return math.radians(self.yaw_deg)

    @property
    def stopped(self) -> bool:
        return self.speed_mps <= 0.05

    def pose_tuple(self) -> tuple[float, float, float]:
        return (self.x, self.y, self.yaw_rad)

    def to_vehicle_start(self) -> VehicleStartPose:
        return VehicleStartPose(
            x=self.x,
            y=self.y,
            z=self.z,
            yaw_rad=self.yaw_rad,
            speed_mps=self.speed_mps,
            source=f"real_carla_actor:{self.actor_id}:{self.type_id}",
            captured_at_utc=self.captured_at_utc,
            frame=self.frame,
        )

    def to_metadata(self) -> dict:
        return {
            "schema": EGO_OBSERVATION_SCHEMA,
            "actor_id": self.actor_id,
            "type_id": self.type_id,
            "role_name": self.role_name,
            "map_name": self.map_name,
            "pose": {
                "x": round(self.x, 6),
                "y": round(self.y, 6),
                "z": round(self.z, 6),
                "yaw_deg": round(self.yaw_deg, 6),
                "pitch_deg": round(self.pitch_deg, 6),
                "roll_deg": round(self.roll_deg, 6),
            },
            "transform": {
                "location_m": {
                    "x": round(self.x, 6),
                    "y": round(self.y, 6),
                    "z": round(self.z, 6),
                },
                "rotation_deg": {
                    "pitch": round(self.pitch_deg, 6),
                    "yaw": round(self.yaw_deg, 6),
                    "roll": round(self.roll_deg, 6),
                },
            },
            "linear_velocity_mps": _jsonable(self.linear_velocity_mps),
            "angular_velocity_deg_s": _jsonable(self.angular_velocity_deg_s),
            "acceleration_mps2": _jsonable(self.acceleration_mps2),
            "speed_mps": round(self.speed_mps, 6),
            "stopped": self.stopped,
            "bounding_box": _jsonable(self.bounding_box),
            "frame": self.frame,
            "captured_at_utc": self.captured_at_utc,
            "source": self.source,
            "coordinate_frame": self.coordinate_frame,
        }

    @classmethod
    def from_actor(
        cls,
        actor: Any,
        *,
        map_name: str,
        frame: int,
        captured_at_utc: Optional[str] = None,
        role_name: Optional[str] = None,
    ) -> "EgoObservation":
        """Read a live CARLA actor; no control or transform is applied."""

        transform = actor.get_transform()
        velocity = actor.get_velocity()
        angular = actor.get_angular_velocity()
        acceleration = actor.get_acceleration()
        bbox = actor.bounding_box
        extent = bbox.extent
        bbox_location = bbox.location
        bbox_rotation = bbox.rotation
        attributes = getattr(actor, "attributes", {}) or {}
        return cls(
            actor_id=int(actor.id),
            type_id=str(actor.type_id),
            role_name=str(
                role_name if role_name is not None else attributes.get("role_name", "")
            ),
            map_name=str(map_name),
            x=float(transform.location.x),
            y=float(transform.location.y),
            z=float(transform.location.z),
            yaw_deg=float(transform.rotation.yaw),
            pitch_deg=float(transform.rotation.pitch),
            roll_deg=float(transform.rotation.roll),
            linear_velocity_mps={
                "x": float(velocity.x),
                "y": float(velocity.y),
                "z": float(velocity.z),
            },
            angular_velocity_deg_s={
                "x": float(angular.x),
                "y": float(angular.y),
                "z": float(angular.z),
            },
            acceleration_mps2={
                "x": float(acceleration.x),
                "y": float(acceleration.y),
                "z": float(acceleration.z),
            },
            speed_mps=math.sqrt(
                float(velocity.x) ** 2
                + float(velocity.y) ** 2
                + float(velocity.z) ** 2
            ),
            bounding_box={
                "extent_m": {
                    "x": float(extent.x),
                    "y": float(extent.y),
                    "z": float(extent.z),
                },
                "location_m": {
                    "x": float(bbox_location.x),
                    "y": float(bbox_location.y),
                    "z": float(bbox_location.z),
                },
                "rotation_deg": {
                    "pitch": float(bbox_rotation.pitch),
                    "yaw": float(bbox_rotation.yaw),
                    "roll": float(bbox_rotation.roll),
                },
            },
            frame=int(frame),
            captured_at_utc=captured_at_utc or _utc_now(),
        )


def associate_ego_images(
    ego: EgoObservation,
    images: Sequence[Any],
    *,
    max_frame_skew: int = MAX_EGO_IMAGE_FRAME_SKEW,
) -> dict:
    """Associate real camera frames with one real Ego state.

    Every image must carry a frame, timestamp and camera transform, and its
    simulation frame must be within ``max_frame_skew`` of the Ego frame. A
    mismatch raises instead of being silently repaired.
    """

    if not isinstance(ego, EgoObservation):
        raise TypeError("ego must be an EgoObservation")
    if type(max_frame_skew) is not int or max_frame_skew < 0:
        raise ValueError("max_frame_skew must be a non-negative int")
    if not images:
        raise EgoEvidenceError("at least one camera image is required")
    associations: list[dict] = []
    for image in images:
        for name in ("image_id", "frame_id", "sim_frame", "timestamp_s", "camera_transform"):
            if not hasattr(image, name):
                raise EgoEvidenceError(f"image is missing {name!r}")
        if not isinstance(image.camera_transform, Mapping):
            raise EgoEvidenceError("camera_transform must be an object")
        delta = int(image.sim_frame) - int(ego.frame)
        if abs(delta) > max_frame_skew:
            raise EgoEvidenceError(
                f"image {image.image_id} frame {image.sim_frame} is {delta} "
                f"frames from ego frame {ego.frame}"
            )
        associations.append(
            {
                "image_id": image.image_id,
                "image_frame": int(image.frame_id),
                "image_sim_frame": int(image.sim_frame),
                "ego_frame": int(ego.frame),
                "frame_delta": delta,
                "image_timestamp_s": round(float(image.timestamp_s), 6),
                "ego_captured_at_utc": ego.captured_at_utc,
                "image_sha256": str(getattr(image, "sha256", "")),
                "camera_transform": _jsonable(image.camera_transform),
                "ego_actor_id": ego.actor_id,
                "ego_pose": {
                    "x": round(ego.x, 6),
                    "y": round(ego.y, 6),
                    "yaw_deg": round(ego.yaw_deg, 6),
                },
            }
        )
    return {
        "schema": "vln.carla.ego_image_association.v1",
        "ego_actor_id": ego.actor_id,
        "ego_frame": ego.frame,
        "max_frame_skew": max_frame_skew,
        "images": associations,
    }


# --------------------------------------------------------------------------- #
# Measured occupancy evidence
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class OccupancyEvidence:
    """A measured cell grid that keeps OCCUPIED / CLEAR / UNKNOWN distinct."""

    scene_id: str
    origin_xy: tuple[float, float]
    step_m: float
    nx: int
    ny: int
    statuses: tuple[str, ...]
    captured_at_utc: str
    source_run_id: str
    frame_before: int
    frame_after: int
    source: str
    views: tuple[ObservationView, ...]
    evidence_refs: tuple[str, ...] = ()
    coordinate_frame: str = COORDINATE_FRAME
    merge_notes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        for name in ("scene_id", "captured_at_utc", "source_run_id", "source"):
            _nonblank(getattr(self, name), name)
        if self.coordinate_frame != COORDINATE_FRAME:
            raise OccupancyEvidenceError(
                f"unexpected coordinate frame {self.coordinate_frame!r}"
            )
        _finite(self.origin_xy[0], "origin_x")
        _finite(self.origin_xy[1], "origin_y")
        step = _finite(self.step_m, "step_m")
        if step <= 0.0:
            raise OccupancyEvidenceError("step_m must be positive")
        if type(self.nx) is not int or type(self.ny) is not int:
            raise OccupancyEvidenceError("nx/ny must be ints")
        if self.nx <= 0 or self.ny <= 0:
            raise OccupancyEvidenceError("nx/ny must be positive")
        if len(self.statuses) != self.nx * self.ny:
            raise OccupancyEvidenceError("statuses length does not match nx*ny")
        unknown = [item for item in self.statuses if item not in CELL_STATUSES]
        if unknown:
            raise OccupancyEvidenceError(
                f"unknown cell status/statuses {sorted(set(unknown))!r}"
            )
        if type(self.frame_before) is not int or type(self.frame_after) is not int:
            raise OccupancyEvidenceError("frame bounds must be ints")
        if self.frame_after < self.frame_before:
            raise OccupancyEvidenceError("frame window is reversed")
        if not self.views:
            raise OccupancyEvidenceError("occupancy evidence needs a view")

    # -- construction ---------------------------------------------------- #

    @classmethod
    def from_cell_grid(
        cls,
        grid: CellGrid,
        *,
        scene_id: str,
        captured_at_utc: str,
        source_run_id: str,
        frame_before: int,
        frame_after: int,
        source: str,
        views: Sequence[ObservationView],
        evidence_refs: Sequence[str] = (),
        coordinate_frame: str = COORDINATE_FRAME,
        merge_notes: Sequence[str] = (),
    ) -> "OccupancyEvidence":
        if not isinstance(grid, CellGrid):
            raise TypeError("grid must be a CellGrid")
        return cls(
            scene_id=scene_id,
            origin_xy=(float(grid.origin_x), float(grid.origin_y)),
            step_m=float(grid.step_m),
            nx=int(grid.nx),
            ny=int(grid.ny),
            statuses=tuple(str(item) for item in grid.statuses),
            captured_at_utc=captured_at_utc,
            source_run_id=source_run_id,
            frame_before=int(frame_before),
            frame_after=int(frame_after),
            source=source,
            views=tuple(views),
            evidence_refs=tuple(evidence_refs),
            coordinate_frame=coordinate_frame,
            merge_notes=tuple(merge_notes),
        )

    # -- grid access ----------------------------------------------------- #

    @property
    def coverage_bounds(self) -> tuple[float, float, float, float]:
        # Production ``coverage_xy_m`` order is (x_min, x_max, y_min, y_max).
        return (
            self.origin_xy[0],
            self.origin_xy[0] + (self.nx - 1) * self.step_m,
            self.origin_xy[1],
            self.origin_xy[1] + (self.ny - 1) * self.step_m,
        )

    def status_at(self, x: float, y: float) -> str:
        ix = int(round((x - self.origin_xy[0]) / self.step_m))
        iy = int(round((y - self.origin_xy[1]) / self.step_m))
        if not (0 <= ix < self.nx and 0 <= iy < self.ny):
            return "OUTSIDE_COVERAGE"
        return self.statuses[iy * self.nx + ix]

    def counts(self) -> dict[str, int]:
        return {
            CELL_CLEAR: sum(1 for item in self.statuses if item == CELL_CLEAR),
            CELL_OCCUPIED: sum(1 for item in self.statuses if item == CELL_OCCUPIED),
            CELL_UNKNOWN: sum(1 for item in self.statuses if item == CELL_UNKNOWN),
        }

    @property
    def clear_cell_count(self) -> int:
        return self.counts()[CELL_CLEAR]

    @property
    def occupied_cell_count(self) -> int:
        return self.counts()[CELL_OCCUPIED]

    @property
    def unknown_cell_count(self) -> int:
        return self.counts()[CELL_UNKNOWN]

    def cells_with_status(self, status: str) -> list[dict]:
        if status not in CELL_STATUSES:
            raise ValueError(f"unknown status {status!r}")
        cells = []
        for index, item in enumerate(self.statuses):
            if item != status:
                continue
            iy, ix = divmod(index, self.nx)
            cells.append(
                {
                    "ix": ix,
                    "iy": iy,
                    "x": round(self.origin_xy[0] + ix * self.step_m, 6),
                    "y": round(self.origin_xy[1] + iy * self.step_m, 6),
                }
            )
        return cells

    def to_cell_grid(self) -> CellGrid:
        return CellGrid(
            origin_x=self.origin_xy[0],
            origin_y=self.origin_xy[1],
            step_m=self.step_m,
            nx=self.nx,
            ny=self.ny,
            statuses=self.statuses,
        )

    def to_runtime_snapshot(self) -> RuntimeOccupancySnapshot:
        grid = self.to_cell_grid()
        view = self.views[0]
        return snapshot_from_cell_grid(
            grid,
            scene_id=self.scene_id,
            view=view,
            source_run_id=self.source_run_id,
            captured_at_utc=self.captured_at_utc,
            merge_notes=self.merge_notes,
        )

    def to_metadata(self, *, include_cells: bool = True) -> dict:
        counts = self.counts()
        payload = {
            "schema": OCCUPANCY_EVIDENCE_SCHEMA,
            "scene_id": self.scene_id,
            "coordinate_frame": self.coordinate_frame,
            "origin_xy_m": [round(v, 6) for v in self.origin_xy],
            "step_m": round(self.step_m, 6),
            "nx": self.nx,
            "ny": self.ny,
            "cell_count": len(self.statuses),
            "coverage_xy_m": [round(v, 6) for v in self.coverage_bounds],
            "status_counts": {
                "clear": counts[CELL_CLEAR],
                "occupied": counts[CELL_OCCUPIED],
                "unknown": counts[CELL_UNKNOWN],
            },
            "status_digest_sha256": hashlib.sha256(
                ";".join(self.statuses).encode("utf-8")
            ).hexdigest(),
            "captured_at_utc": self.captured_at_utc,
            "source_run_id": self.source_run_id,
            "frame_before": self.frame_before,
            "frame_after": self.frame_after,
            "source": self.source,
            "views": [view.to_metadata() for view in self.views],
            "evidence_refs": list(self.evidence_refs),
            "merge_notes": list(self.merge_notes),
        }
        if include_cells:
            payload["occupied_cells"] = self.cells_with_status(CELL_OCCUPIED)
            payload["clear_cells"] = self.cells_with_status(CELL_CLEAR)
            payload["unknown_cells"] = self.cells_with_status(CELL_UNKNOWN)
        return payload

    def save(self, path: str | Path, *, include_cells: bool = True) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(
                self.to_metadata(include_cells=include_cells),
                indent=1,
                ensure_ascii=False,
            )
            + "\n",
            encoding="utf-8",
        )
        return destination


# --------------------------------------------------------------------------- #
# Measured parking target (non bay03 / non bay11)
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class MeasuredParkingTarget:
    """One measured bay + its measured Entry candidate, bound as a target."""

    bay: BayGeometry
    entry_candidate: EntryCandidate
    alignment_target: AlignmentTarget
    registration_id: str
    source_evidence: tuple[str, ...]
    evidence_sha256: Mapping[str, str] = field(default_factory=dict)
    measured_at_utc: str = ""
    instruction_terms: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.bay, BayGeometry):
            raise TypeError("bay must be a BayGeometry")
        if not isinstance(self.entry_candidate, EntryCandidate):
            raise TypeError("entry_candidate must be an EntryCandidate")
        if not isinstance(self.alignment_target, AlignmentTarget):
            raise TypeError("alignment_target must be an AlignmentTarget")
        _nonblank(self.registration_id, "registration_id")
        if not self.source_evidence:
            raise MeasuredTargetError("a measured target needs source evidence")
        if self.bay.bay_id != self.alignment_target.bay_id:
            raise MeasuredTargetError("bay and alignment target ids disagree")
        if self.bay.slot_node_id != self.alignment_target.slot_node_id:
            raise MeasuredTargetError("slot node ids disagree")
        if self.entry_candidate.bay_id != self.bay.bay_id:
            raise MeasuredTargetError("Entry candidate belongs to another bay")
        for term in self.instruction_terms:
            _nonblank(term, "instruction term")

    @property
    def bay_id(self) -> str:
        return self.bay.bay_id

    @property
    def slot_node_id(self) -> str:
        return self.bay.slot_node_id

    @property
    def identity(self) -> dict:
        return {
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "approach_node_id": self.alignment_target.approach_node_id,
            "identity_source": (
                "measured_scene_geometry+measured_entry_candidate"
            ),
            "registration_id": self.registration_id,
        }

    def handoff(self, inputs: Any):
        return entry_handoff(self.bay, self.entry_candidate, inputs)

    @property
    def all_endpoints(self):
        return self.entry_candidate.staging_endpoints

    @property
    def verified_boundary(self) -> bool:
        return bool(self.bay.verified_boundary)

    @property
    def boundary_kind(self) -> str:
        return (
            BOUNDARY_PAINTED
            if self.verified_boundary
            else BOUNDARY_VISUAL_UNVERIFIED
        )

    def entry_route_for_staging(self, staging_pose, inputs, task_id: str):
        return build_entry_route(
            self.bay,
            self.entry_candidate,
            staging_pose,
            inputs,
        )

    def to_metadata(self) -> dict:
        return {
            "schema": MEASURED_TARGET_SCHEMA,
            "identity": self.identity,
            "registration_id": self.registration_id,
            "measured_at_utc": self.measured_at_utc,
            "instruction_terms": list(self.instruction_terms),
            "source_evidence": list(self.source_evidence),
            "evidence_sha256": dict(self.evidence_sha256),
            "bay": self.bay.to_metadata(),
            "entry_candidate": self.entry_candidate.to_metadata(),
            "alignment_target": {
                "target_id": self.alignment_target.target_id,
                "bay_id": self.alignment_target.bay_id,
                "slot_node_id": self.alignment_target.slot_node_id,
                "entry_xy_m": [round(v, 6) for v in self.alignment_target.entry_xy],
                "reference_xy_m": [
                    round(v, 6) for v in self.alignment_target.reference_xy
                ],
                "reference_heading_deg": round(
                    math.degrees(self.alignment_target.reference_heading_rad), 6
                ),
                "standoff_m": round(float(self.alignment_target.standoff_m), 6),
                "geometry_status": self.alignment_target.geometry_status,
                "tolerances": self.alignment_target.tolerances.to_metadata(),
            },
            "semantic_note": (
                "measured target geometry only; it is not a fixed route and it "
                "is not bay03/bay11"
            ),
        }


def _boundary_from_record(record: Mapping[str, Any]) -> BoundarySpec:
    return BoundarySpec(
        edge_id=str(record["edge_id"]),
        start=(float(record["start_m"][0]), float(record["start_m"][1])),
        end=(float(record["end_m"][0]), float(record["end_m"][1])),
        kind=str(record["kind"]),
        source=str(record["source"]),
    )


def _direction_from_record(record: Mapping[str, Any]) -> EntryDirection:
    boundary = record.get("boundary")
    mouth_segment = record.get("mouth_segment_m")
    return EntryDirection(
        direction_id=str(record["direction_id"]),
        mouth_xy=(
            float(record["mouth_xy_m"][0]),
            float(record["mouth_xy_m"][1]),
        ),
        entry_heading_rad=math.radians(float(record["entry_heading_deg"])),
        boundary=None if boundary is None else _boundary_from_record(boundary),
        legal=bool(record["legal"]),
        reasons=tuple(str(item) for item in record.get("reasons") or ()),
        unverified=bool(record.get("unverified", True)),
        mouth_segment=(
            None
            if mouth_segment is None
            else (
                (float(mouth_segment[0][0]), float(mouth_segment[0][1])),
                (float(mouth_segment[1][0]), float(mouth_segment[1][1])),
            )
        ),
        source_object_ids=tuple(
            str(item) for item in record.get("source_object_ids") or ()
        ),
        face_status=str(record.get("face_status") or "LEGACY_ENVELOPE_FACE"),
    )


def _endpoint_from_record(record: Mapping[str, Any]) -> ApproachEndpoint:
    return ApproachEndpoint(
        endpoint_id=str(record["endpoint_id"]),
        x=float(record["x"]),
        y=float(record["y"]),
        yaw_rad=float(record["yaw_rad"]),
        standoff_m=float(record["standoff_m"]),
        lateral_m=float(record["lateral_m"]),
        source=str(record.get("source") or "measured_clear_staging_envelope"),
    )


def measured_target_from_records(
    *,
    bay_record: Mapping[str, Any],
    entry_candidate_record: Mapping[str, Any],
    registration_id: Optional[str] = None,
    source_evidence: Sequence[str] = (),
    evidence_sha256: Optional[Mapping[str, str]] = None,
    measured_at_utc: str = "",
    instruction_terms: Sequence[str] = (),
) -> MeasuredParkingTarget:
    """Rebuild the production dataclasses from measured records; no defaults."""

    footprint_record = bay_record["footprint"]
    tolerances = AlignmentTolerances(
        **{
            key: bay_record["tolerances"][key]
            for key in (
                "lateral_m",
                "heading_deg",
                "longitudinal_m",
                "boundary_clearance_m",
                "obstacle_clearance_m",
                "stop_speed_mps",
                "stable_drift_m",
                "stable_samples",
            )
        }
    )
    envelope = bay_record["envelope_m"]
    usable = bay_record["usable_region_m"]
    target_pose = bay_record["target_pose"]
    bay = BayGeometry(
        bay_id=str(bay_record["bay_id"]),
        slot_node_id=str(bay_record["slot_node_id"]),
        center_xy=tuple(float(v) for v in bay_record["center_xy_m"]),
        heading_rad=math.radians(float(bay_record["heading_deg"])),
        envelope=(
            float(envelope["x_m"][0]),
            float(envelope["x_m"][1]),
            float(envelope["y_m"][0]),
            float(envelope["y_m"][1]),
        ),
        boundary_segments=tuple(
            _boundary_from_record(item)
            for item in bay_record.get("boundary_segments") or ()
        ),
        wheel_stops=(),
        usable_region=(
            float(usable["x_m"][0]),
            float(usable["x_m"][1]),
            float(usable["y_m"][0]),
            float(usable["y_m"][1]),
        ),
        slot_polygon=tuple(
            (float(point[0]), float(point[1]))
            for point in bay_record["slot_polygon"]
        ),
        footprint=Footprint(
            half_length=float(footprint_record["half_length_m"]),
            half_width=float(footprint_record["half_width_m"]),
            front_margin=float(footprint_record["front_margin_m"]),
        ),
        tolerances=tolerances,
        sources=tuple(str(item) for item in bay_record.get("sources") or ()),
        unresolved=tuple(str(item) for item in bay_record.get("unresolved") or ()),
        verified_boundary=bool(bay_record.get("verified_boundary", False)),
        target_pose=(
            float(target_pose["x_m"]),
            float(target_pose["y_m"]),
            math.radians(float(target_pose["yaw_deg"])),
        ),
    )
    region = entry_candidate_record["alignment_region_m"]
    candidate_target = entry_candidate_record["target_pose"]
    candidate = EntryCandidate(
        candidate_id=str(entry_candidate_record["candidate_id"]),
        direction=_direction_from_record(entry_candidate_record["direction"]),
        bay_id=str(entry_candidate_record["bay_id"]),
        target_pose=(
            float(candidate_target["x_m"]),
            float(candidate_target["y_m"]),
            math.radians(float(candidate_target["yaw_deg"])),
        ),
        reference_xy=tuple(
            float(v) for v in entry_candidate_record["reference_xy_m"]
        ),
        standoff_m=float(entry_candidate_record["standoff_m"]),
        standoffs_m=tuple(
            float(v) for v in entry_candidate_record["standoffs_m"]
        ),
        lateral_offsets_m=tuple(
            float(v) for v in entry_candidate_record["lateral_offsets_m"]
        ),
        staging_endpoints=tuple(
            _endpoint_from_record(item)
            for item in entry_candidate_record.get("staging_endpoints") or ()
        ),
        alignment_region=(
            float(region["x_m"][0]),
            float(region["x_m"][1]),
            float(region["y_m"][0]),
            float(region["y_m"][1]),
        ),
        slot_polygon=tuple(
            (float(point[0]), float(point[1]))
            for point in entry_candidate_record["slot_polygon"]
        ),
        fully_outside_standoff_m=float(
            entry_candidate_record["fully_outside_standoff_m"]
        ),
        fully_outside_pose_clear=bool(
            entry_candidate_record["fully_outside_pose_clear"]
        ),
        fully_outside_pose_detail=dict(
            entry_candidate_record.get("fully_outside_pose_detail") or {}
        ),
        standoff_search=tuple(
            dict(item) for item in entry_candidate_record.get("standoff_search") or ()
        ),
        geometry_status=str(entry_candidate_record["geometry_status"]),
        unresolved=tuple(
            str(item) for item in entry_candidate_record.get("unresolved") or ()
        ),
        sources=tuple(
            str(item) for item in entry_candidate_record.get("sources") or ()
        ),
    )
    alignment_target = build_alignment_target(bay, candidate)
    return MeasuredParkingTarget(
        bay=bay,
        entry_candidate=candidate,
        alignment_target=alignment_target,
        registration_id=registration_id or f"{bay.bay_id}:{bay.slot_node_id}",
        source_evidence=tuple(source_evidence)
        or (
            "archived measured bay geometry",
            "archived measured Entry candidate",
        ),
        evidence_sha256=dict(evidence_sha256 or {}),
        measured_at_utc=measured_at_utc,
        instruction_terms=tuple(instruction_terms),
    )


def load_measured_target_from_evidence(
    bay_geometry_path: str | Path,
    entry_plan_path: str | Path,
    *,
    registration_id: Optional[str] = None,
    measured_at_utc: str = "",
    instruction_terms: Sequence[str] = (),
    candidate_id: Optional[str] = None,
) -> MeasuredParkingTarget:
    """Load one measured bay + Entry plan from real archived evidence."""

    bay_path = Path(bay_geometry_path)
    entry_path = Path(entry_plan_path)
    bay_payload = json.loads(bay_path.read_text(encoding="utf-8"))
    entry_payload = json.loads(entry_path.read_text(encoding="utf-8"))
    bay_record = bay_payload.get("bay") or bay_payload
    candidates = entry_payload.get("entry_candidates") or ()
    if not candidates:
        raise MeasuredTargetError("Evidence Entry plan has no Entry candidate")
    if candidate_id is None:
        legal = [item for item in candidates if item.get("direction", {}).get("legal")]
        selected = legal[0] if legal else candidates[0]
    else:
        selected = next(
            (item for item in candidates if item.get("candidate_id") == candidate_id),
            None,
        )
        if selected is None:
            raise MeasuredTargetError(
                f"Entry candidate {candidate_id!r} is not in the plan"
            )
    return measured_target_from_records(
        bay_record=bay_record,
        entry_candidate_record=selected,
        registration_id=registration_id,
        source_evidence=(
            f"bay_geometry:{bay_path}",
            f"entry_plan:{entry_path}",
        ),
        evidence_sha256={
            str(bay_path): _sha256_file(bay_path),
            str(entry_path): _sha256_file(entry_path),
        },
        measured_at_utc=measured_at_utc,
        instruction_terms=instruction_terms,
    )


# --------------------------------------------------------------------------- #
# Pose-conditioned planning
# --------------------------------------------------------------------------- #


@dataclass(frozen=True)
class PoseConditionedPlan:
    """One real Ego observation -> production joint candidate set."""

    scene_id: str
    task_id: str
    target: Any
    ego: EgoObservation
    occupancy: OccupancyEvidence
    start: VehicleStartPose
    joint_plan: JointParkingPlan
    selected: Optional[JointParkingCandidate]
    focus: Optional[JointParkingCandidate]
    entry_route: Any
    entry_audit: Mapping[str, Any]
    reachability: Any
    clearance: Any
    scene_metadata: Mapping[str, Any] = field(default_factory=dict)
    image_association: Mapping[str, Any] = field(default_factory=dict)
    regeneration: Mapping[str, Any] = field(default_factory=dict)
    generation_round: int = 1

    def __post_init__(self) -> None:
        if type(self.generation_round) is not int or not 1 <= self.generation_round <= 2:
            raise ValueError("generation_round must be 1 or 2")

    @property
    def feasible(self) -> bool:
        return self.selected is not None

    def candidate_summary(self) -> list[dict]:
        return [
            {
                "candidate_id": candidate.candidate_id,
                "feasible": candidate.feasible,
                "classification": candidate.classification,
                "connector_planner": candidate.connector_planner,
                "connector_family": candidate.connector.get("family_id"),
                "connector_path_length_m": candidate.connector.get("path_length_m"),
                "staging_endpoint_id": candidate.staging_pose.get("endpoint_id"),
                "staging_x": candidate.staging_pose.get("x"),
                "staging_y": candidate.staging_pose.get("y"),
                "alignment_status": candidate.alignment.get("status"),
                "alignment_phase": candidate.alignment.get("phase"),
                "entry_status": candidate.entry.get("status"),
                "entry_ok": candidate.entry.get("ok"),
                "rejection_reasons": list(candidate.rejection_reasons),
            }
            for candidate in self.joint_plan.candidates
        ]

    def to_metadata(self) -> dict:
        selected = self.selected
        return {
            "schema": POSE_CONDITIONED_PLAN_SCHEMA,
            "scene_id": self.scene_id,
            "task_id": self.task_id,
            "generation_round": self.generation_round,
            "target_identity": self.target.identity,
            "ego": self.ego.to_metadata(),
            "start_pose": self.start.to_metadata(),
            "image_association": _jsonable(self.image_association),
            "occupancy": self.occupancy.to_metadata(include_cells=False),
            "scene": dict(self.scene_metadata),
            "joint_plan_status": self.joint_plan.status,
            "candidate_count": len(self.joint_plan.candidates),
            "feasible_count": sum(
                1 for item in self.joint_plan.candidates if item.feasible
            ),
            "selected": None if selected is None else selected.to_metadata(),
            "focus_candidate_id": (
                None if self.focus is None else self.focus.candidate_id
            ),
            "focus_is_feasible": (
                None if self.focus is None else bool(self.focus.feasible)
            ),
            "candidates": self.candidate_summary(),
            "entry_route": (
                None
                if self.entry_route is None
                else {
                    "route_id": getattr(self.entry_route, "route_id", None),
                    "route_hash": getattr(self.entry_route, "route_hash", None),
                    "length_m": round(float(self.entry_route.length_m), 6),
                    "point_count": len(self.entry_route.points),
                    "points": [
                        [round(float(p[0]), 6), round(float(p[1]), 6)]
                        for p in self.entry_route.points
                    ],
                }
            ),
            "entry_audit": _jsonable(self.entry_audit),
            "entry_reachability": _jsonable(self.reachability),
            "entry_clearance": _jsonable(self.clearance),
            "regeneration": _jsonable(self.regeneration),
            "semantic_note": (
                "planning/validation evidence only; no Kernel session, permit, "
                "vehicle motion or parking completion"
            ),
        }

    def save(self, path: str | Path) -> Path:
        destination = Path(path)
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(
            json.dumps(self.to_metadata(), indent=1, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return destination


@dataclass(frozen=True)
class PoseConditionedScene:
    """The production scene descriptor built from one real Ego observation."""

    start: VehicleStartPose
    inputs: Any
    scene: ApproachScene


def build_pose_conditioned_scene(
    target: Any,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    *,
    scene_id: str,
    known_obstacles: Sequence[Any] = (),
    unknown_obstacles: Sequence[Any] = (),
) -> PoseConditionedScene:
    """Build the production scene once, for reuse by planning rounds.

    A measured target additionally overrides the Entry handoff with the
    measured-geometry evaluator; a registered production target keeps the
    registered Entry route builder. No target geometry is invented.
    """

    if not isinstance(ego, EgoObservation):
        raise TypeError("ego must be an EgoObservation")
    if not isinstance(occupancy, OccupancyEvidence):
        raise TypeError("occupancy must be an OccupancyEvidence")
    if not hasattr(target, "alignment_target"):
        raise TypeError("target must expose alignment_target")
    _nonblank(scene_id, "scene_id")
    if not ego.stopped:
        raise EgoEvidenceError(
            f"the Ego actor is not stopped ({ego.speed_mps:.3f} m/s)"
        )
    start = ego.to_vehicle_start()
    cells = occupancy.to_cell_grid()
    inputs = build_joint_scene_inputs(
        target.alignment_target,
        start,
        cells,
        known_obstacles=tuple(known_obstacles),
        unknown_obstacles=tuple(unknown_obstacles),
        scene_id=scene_id,
    )
    scene = scene_from_alignment_target(
        target.alignment_target,
        scene_id=scene_id,
        inputs=inputs,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
    )
    entry_candidate = getattr(target, "entry_candidate", None)
    bay = getattr(target, "bay", None)
    if entry_candidate is not None and bay is not None:
        scene = replace(
            scene, handoff=entry_handoff(bay, entry_candidate, inputs)
        )
    return PoseConditionedScene(start=start, inputs=inputs, scene=scene)


def _staging_pose(candidate: JointParkingCandidate) -> tuple[float, float, float]:
    mapping = candidate.staging_pose
    return (
        float(mapping["x"]),
        float(mapping["y"]),
        float(mapping["yaw_rad"]),
    )


def build_pose_conditioned_plan(
    target: Any,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    joint_plan: JointParkingPlan,
    *,
    scene_id: str,
    task_id: str,
    inputs: Any,
    scene: Optional[ApproachScene] = None,
    image_association: Optional[Mapping[str, Any]] = None,
    regeneration: Optional[Mapping[str, Any]] = None,
    generation_round: int = 1,
) -> PoseConditionedPlan:
    """Build the focus, Entry route, reachability and clearance for a plan.

    The caller has already run the production joint planner. This helper only
    reads that plan; it never re-ranks or promotes a candidate.
    """

    if not isinstance(joint_plan, JointParkingPlan):
        raise TypeError("joint_plan must be a JointParkingPlan")
    _nonblank(scene_id, "scene_id")
    _nonblank(task_id, "task_id")
    selected = joint_plan.selected
    focus = (
        selected
        if selected is not None
        else (
            None if not joint_plan.candidates else _best_pending(joint_plan)
        )
    )
    entry_route = None
    entry_audit: Mapping[str, Any] = {
        "status": "NOT_EVALUATED",
        "reason": "no pose-conditioned joint candidate was produced",
    }
    reachability = None
    clearance = None
    if focus is not None:
        try:
            entry_route, entry_audit = target.entry_route_for_staging(
                _staging_pose(focus), inputs, task_id
            )
        except Exception as error:  # noqa: BLE001 - evidence failure is explicit
            entry_route = None
            entry_audit = {
                "status": "ENTRY_ROUTE_UNAVAILABLE",
                "ok": False,
                "error": f"{type(error).__name__}: {error}",
            }
        if entry_route is not None:
            reachability = evaluate_entry_reachability(entry_route)
            trajectory = entry_trajectory_from_entry_route(
                entry_route,
                candidate_id=focus.candidate_id,
                planner_candidate_id=focus.candidate_id,
                scene_id=scene_id,
                observation_revision=occupancy.captured_at_utc,
                observation_frame=occupancy.frame_after,
                evidence_refs=tuple(occupancy.evidence_refs)
                or (f"occupancy_run:{occupancy.source_run_id}",),
                bay_id=target.bay_id,
                slot_node_id=target.slot_node_id,
            )
            clearance = assess_entry_clearance(
                trajectory,
                occupancy.to_runtime_snapshot(),
                footprint=target.alignment_target.footprint,
                expected_captured_at_utc=occupancy.captured_at_utc,
                expected_frame_range=(
                    occupancy.frame_before,
                    occupancy.frame_after,
                ),
                ego_actor_id=ego.actor_id,
            )
    scene_metadata: dict[str, Any] = {}
    if scene is not None:
        scene_metadata = {
            "mode": scene.mode,
            "entry_reference_xy_m": [
                round(float(v), 6) for v in scene.entry_reference_xy
            ],
            "alignment_reference_xy_m": [
                round(float(v), 6) for v in scene.alignment_reference_xy
            ],
            "connector_start_source": "real_carla_ego_actor",
        }
    return PoseConditionedPlan(
        scene_id=scene_id,
        task_id=task_id,
        target=target,
        ego=ego,
        occupancy=occupancy,
        start=ego.to_vehicle_start(),
        joint_plan=joint_plan,
        selected=selected,
        focus=focus,
        entry_route=entry_route,
        entry_audit=entry_audit,
        reachability=reachability,
        clearance=clearance,
        scene_metadata=scene_metadata,
        image_association=dict(image_association or {}),
        regeneration=dict(regeneration or {}),
        generation_round=int(generation_round),
    )


def plan_pose_conditioned_target(
    target: MeasuredParkingTarget,
    ego: EgoObservation,
    occupancy: OccupancyEvidence,
    *,
    scene_id: str,
    task_id: str,
    max_endpoints: int = 5,
    max_candidates: int = 80,
    known_obstacles: Sequence[Any] = (),
    unknown_obstacles: Sequence[Any] = (),
    image_association: Optional[Mapping[str, Any]] = None,
) -> PoseConditionedPlan:
    """Run one production joint-plan round from one real Ego observation."""

    if not isinstance(target, MeasuredParkingTarget):
        raise TypeError("target must be a MeasuredParkingTarget")
    if not isinstance(ego, EgoObservation):
        raise TypeError("ego must be an EgoObservation")
    if not isinstance(occupancy, OccupancyEvidence):
        raise TypeError("occupancy must be an OccupancyEvidence")
    _nonblank(task_id, "task_id")
    context = build_pose_conditioned_scene(
        target,
        ego,
        occupancy,
        scene_id=scene_id,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
    )
    joint_plan = plan_joint_scene(
        context.scene,
        target.alignment_target,
        context.start,
        scene_id=scene_id,
        max_endpoints=max_endpoints,
        max_candidates=max_candidates,
    )
    return build_pose_conditioned_plan(
        target,
        ego,
        occupancy,
        joint_plan,
        scene_id=scene_id,
        task_id=task_id,
        inputs=context.inputs,
        scene=context.scene,
        image_association=image_association,
    )


_PENDING_RANK = {
    "PENDING_BOUNDARY_VERIFICATION": 0,
    "PENDING_DOWNSTREAM": 1,
    "UNKNOWN": 2,
    "INFEASIBLE_KNOWN_OBSTACLE": 3,
    "INFEASIBLE_GEOMETRY": 4,
    "INFEASIBLE_KINEMATICS": 5,
    "OUTSIDE_GRID": 6,
}


def _best_pending(joint_plan: JointParkingPlan) -> JointParkingCandidate:
    if not joint_plan.candidates:
        raise ValueError("the joint plan has no candidate to rank")
    return min(
        joint_plan.candidates,
        key=lambda candidate: (
            _PENDING_RANK.get(candidate.classification, 9),
            len(candidate.rejection_reasons),
            float(candidate.connector.get("path_length_m") or math.inf),
            candidate.candidate_id,
        ),
    )


def _planning_signature(plan: PoseConditionedPlan) -> dict:
    selected = plan.selected
    classification_counts: dict[str, int] = {}
    family_counts: dict[str, int] = {}
    staging_counts: dict[str, int] = {}
    path_lengths: dict[str, float] = {}
    for candidate in plan.joint_plan.candidates:
        classification_counts[candidate.classification] = (
            classification_counts.get(candidate.classification, 0) + 1
        )
        family = str(candidate.connector.get("family_id") or "")
        family_counts[family] = family_counts.get(family, 0) + 1
        endpoint_id = str(candidate.staging_pose.get("endpoint_id") or "")
        staging_counts[endpoint_id] = staging_counts.get(endpoint_id, 0) + 1
        length = candidate.connector.get("path_length_m")
        if length is not None:
            path_lengths[candidate.candidate_id] = round(float(length), 4)
    common = {
        "candidate_count": len(plan.joint_plan.candidates),
        "feasible_count": sum(
            1 for item in plan.joint_plan.candidates if item.feasible
        ),
        "classification_counts": classification_counts,
        "connector_family_counts": family_counts,
        "staging_endpoint_counts": staging_counts,
        "connector_path_lengths_m": path_lengths,
        "selected_candidate_id": (
            None if selected is None else selected.candidate_id
        ),
        "best_pending_candidate_id": (
            None
            if selected is not None
            else (None if not plan.joint_plan.candidates else _best_pending(plan.joint_plan).candidate_id)
        ),
    }
    focus = plan.focus
    turn = (plan.entry_audit or {}).get("turn") or {}
    base = {
        **common,
        "has_candidate": selected is not None,
        "joint_plan_status": plan.joint_plan.status,
        "classifications": classification_counts,
        "focus_candidate_id": None if focus is None else focus.candidate_id,
        "focus_is_feasible": None if focus is None else bool(focus.feasible),
        "focus_connector_planner": (
            None if focus is None else focus.connector_planner
        ),
        "focus_connector_family": (
            None if focus is None else focus.connector.get("family_id")
        ),
        "focus_connector_path_length_m": (
            None if focus is None else focus.connector.get("path_length_m")
        ),
        "focus_connector_min_obstacle_clearance_m": (
            None if focus is None else focus.connector.get("min_obstacle_clearance_m")
        ),
        "focus_staging_endpoint_id": (
            None if focus is None else focus.staging_pose.get("endpoint_id")
        ),
        "focus_staging_pose": (
            None
            if focus is None
            else {
                "x": focus.staging_pose.get("x"),
                "y": focus.staging_pose.get("y"),
                "yaw_rad": focus.staging_pose.get("yaw_rad"),
            }
        ),
        "focus_alignment_status": (
            None if focus is None else focus.alignment.get("status")
        ),
        "focus_alignment_phase": (
            None if focus is None else focus.alignment.get("phase")
        ),
        "focus_alignment_lateral_m": (
            None if focus is None else focus.alignment.get("lateral_error_m")
        ),
        "focus_alignment_heading_deg": (
            None if focus is None else focus.alignment.get("heading_error_deg")
        ),
        "focus_entry_status": (
            None if focus is None else focus.entry.get("status")
        ),
        "focus_entry_route_length_m": (
            None
            if plan.entry_route is None
            else round(float(plan.entry_route.length_m), 6)
        ),
        "focus_entry_required_steer_deg": turn.get("max_required_steer_deg"),
        "focus_entry_clearance_status": (
            None if plan.clearance is None else plan.clearance.status
        ),
        "focus_entry_clearance_blocked_cell_count": (
            None if plan.clearance is None else plan.clearance.blocked_cell_count
        ),
        "focus_entry_clearance_unknown_cell_count": (
            None if plan.clearance is None else plan.clearance.unknown_cell_count
        ),
    }
    if selected is not None:
        base.update(
            {
                "selected_endpoint_id": selected.staging_pose.get("endpoint_id"),
                "connector_planner": selected.connector_planner,
                "connector_family": selected.connector.get("family_id"),
                "connector_path_length_m": selected.connector.get("path_length_m"),
            }
        )
    return base


_COMPARED_FIELDS = (
    "has_candidate",
    "joint_plan_status",
    "candidate_count",
    "feasible_count",
    "classification_counts",
    "connector_family_counts",
    "staging_endpoint_counts",
    "connector_path_lengths_m",
    "selected_candidate_id",
    "best_pending_candidate_id",
    "classifications",
    "focus_candidate_id",
    "focus_is_feasible",
    "focus_connector_planner",
    "focus_connector_family",
    "focus_connector_path_length_m",
    "focus_connector_min_obstacle_clearance_m",
    "focus_staging_endpoint_id",
    "focus_staging_pose",
    "focus_alignment_status",
    "focus_alignment_phase",
    "focus_alignment_lateral_m",
    "focus_alignment_heading_deg",
    "focus_entry_status",
    "focus_entry_route_length_m",
    "focus_entry_required_steer_deg",
    "focus_entry_clearance_status",
    "focus_entry_clearance_blocked_cell_count",
    "focus_entry_clearance_unknown_cell_count",
)


def compare_pose_conditioned_plans(
    trial_a: PoseConditionedPlan,
    trial_b: PoseConditionedPlan,
    *,
    length_tolerance_m: float = 0.10,
    angle_tolerance_deg: float = 0.50,
) -> dict:
    """Compare two real-pose plans; start coordinates alone never count."""

    if trial_a.target.bay_id != trial_b.target.bay_id:
        raise ValueError("the two trials must share one target")
    if trial_a.target.registration_id != trial_b.target.registration_id:
        raise ValueError("the two trials must share one target registration")
    sig_a = _planning_signature(trial_a)
    sig_b = _planning_signature(trial_b)
    differences: list[dict] = []
    for name in _COMPARED_FIELDS:
        value_a = sig_a.get(name)
        value_b = sig_b.get(name)
        if isinstance(value_a, float) and isinstance(value_b, float):
            if name.endswith("_m"):
                different = abs(value_a - value_b) > length_tolerance_m
            else:
                different = abs(value_a - value_b) > angle_tolerance_deg
        elif isinstance(value_a, dict) and isinstance(value_b, dict):
            different = value_a != value_b
        else:
            different = value_a != value_b
        if different:
            differences.append(
                {"field": name, "trial_a": value_a, "trial_b": value_b}
            )
    meaningful = [item for item in differences if item["field"] != "has_candidate"]
    return {
        "schema": "vln.carla.pose_adaptation_comparison.v1",
        "target_identity": trial_a.target.identity,
        "trial_a_ego": {
            "actor_id": trial_a.ego.actor_id,
            "pose": [trial_a.ego.x, trial_a.ego.y, trial_a.ego.yaw_deg],
        },
        "trial_b_ego": {
            "actor_id": trial_b.ego.actor_id,
            "pose": [trial_b.ego.x, trial_b.ego.y, trial_b.ego.yaw_deg],
        },
        "signatures": {"trial_a": sig_a, "trial_b": sig_b},
        "differences": differences,
        "meaningful_pose_conditioned_difference": bool(meaningful),
        "note": (
            "Ego coordinates alone are excluded; a difference is only counted "
            "when a candidate/connector/alignment/entry/clearance value changes"
        ),
    }


# --------------------------------------------------------------------------- #
# Candidate -> production SkillGraph
# --------------------------------------------------------------------------- #


def _iter_mappings(value: Any):
    if isinstance(value, Mapping):
        yield value
        for item in value.values():
            yield from _iter_mappings(item)
    elif isinstance(value, (list, tuple)):
        for item in value:
            yield from _iter_mappings(item)


def _find_number(value: Any, keys: Sequence[str]) -> Optional[float]:
    for mapping in _iter_mappings(value):
        for key in keys:
            item = mapping.get(key)
            if type(item) in (int, float) and math.isfinite(float(item)):
                return float(item)
    return None


def _candidate_for_plan(plan: PoseConditionedPlan) -> Optional[JointParkingCandidate]:
    return plan.selected if plan.selected is not None else plan.focus


def build_candidate_contract(
    plan: PoseConditionedPlan,
) -> Optional[CandidateContract]:
    """Build the final candidate's authoritative contract from the real plan.

    The EntryRoute is the route this plan actually audited; it is never
    re-planned or smoothed here. Missing required values are recorded, not
    defaulted.
    """

    if not isinstance(plan, PoseConditionedPlan):
        raise TypeError("plan must be a PoseConditionedPlan")
    candidate = _candidate_for_plan(plan)
    if candidate is None:
        return None
    alignment = plan.target.alignment_target
    tolerances = alignment.tolerances
    regeneration = dict(plan.regeneration or {})
    generation_round = int(
        getattr(plan, "generation_round", 1)
        or regeneration.get("final_round", 1)
        or 1
    )
    final_candidate_id = regeneration.get("final_candidate_id")
    notes: list[str] = []
    missing: list[str] = []
    regeneration_round = regeneration.get("final_round")
    if regeneration_round is not None and int(regeneration_round) != generation_round:
        notes.append(
            "GENERATION_ROUND_MISMATCH:"
            f"plan={generation_round}!={regeneration_round}"
        )

    connector_family = candidate.connector.get("family_id")
    connector_family = "" if connector_family is None else str(connector_family)
    if not connector_family:
        missing.append("connector_family")
    connector_planner = str(candidate.connector_planner or "")
    if not connector_planner:
        missing.append("connector_planner")
    staging = candidate.staging_pose
    staging_pose = (
        float(staging["x"]),
        float(staging["y"]),
        float(staging["yaw_rad"]),
    )
    staging_endpoint_id = str(staging.get("endpoint_id") or "")
    if not staging_endpoint_id:
        missing.append("staging_endpoint_id")
    turn_radius = None
    turn_radius_source = "unavailable"
    audit_turn = None
    if isinstance(plan.entry_audit, Mapping):
        candidate_turn = plan.entry_audit.get("turn")
        if isinstance(candidate_turn, Mapping):
            audit_turn = candidate_turn
    if audit_turn is not None:
        observed = audit_turn.get("min_radius_m")
        if (
            type(observed) in (int, float)
            and math.isfinite(float(observed))
            and float(observed) > 0.0
        ):
            turn_radius = float(observed)
            turn_radius_source = "route_audit_minimum_radius"
        elif (
            audit_turn.get("kinematically_feasible") is True
            and type(audit_turn.get("limit_radius_m")) in (int, float)
            and math.isfinite(float(audit_turn["limit_radius_m"]))
        ):
            # A straight Entry route has no observed minimum radius. The
            # production legal minimum is the binding safety value; recording
            # it is not a substitute for a missing curve measurement.
            turn_radius = float(audit_turn["limit_radius_m"])
            turn_radius_source = (
                "production_legal_minimum_radius_straight_route"
            )
    if turn_radius is None:
        turn_radius = _find_number(plan.entry_audit, ("min_radius_m",))
        if turn_radius is not None:
            turn_radius_source = "recursive_route_audit_minimum_radius"
    if turn_radius is None:
        turn_radius = _find_number(candidate.entry, ("min_radius_m",))
        if turn_radius is not None:
            turn_radius_source = "candidate_entry_metric_minimum_radius"
    if turn_radius is None:
        missing.append("turn_radius_m")
    reference_xy = (
        float(alignment.reference_xy[0]),
        float(alignment.reference_xy[1]),
    )
    entry_xy = (float(alignment.entry_xy[0]), float(alignment.entry_xy[1]))
    reference_heading_deg = math.degrees(alignment.reference_heading_rad)
    entry_direction_deg = reference_heading_deg
    standoff_m = float(alignment.standoff_m)
    route = plan.entry_route
    entry_geometry: Optional[EntryRouteGeometry] = None
    if route is None:
        missing.append("entry_route")
    else:
        try:
            entry_geometry = EntryRouteGeometry.from_entry_route(
                route,
                connector_family=connector_family or "UNRESOLVED",
                turn_radius_m=turn_radius,
                entry_direction_deg=entry_direction_deg,
                entry_xy=entry_xy,
                turn_radius_source=turn_radius_source,
            )
        except Exception as error:  # noqa: BLE001 - missing geometry is explicit
            notes.append(f"ENTRY_ROUTE_GEOMETRY_UNAVAILABLE:{type(error).__name__}")
            missing.append("entry_route_geometry")
    if entry_geometry is not None:
        target_pose = entry_geometry.target_pose
        target_heading_deg = math.degrees(entry_geometry.target_heading_rad)
    else:
        target_pose = entry_xy
        target_heading_deg = reference_heading_deg
    if final_candidate_id is not None and str(final_candidate_id) != candidate.candidate_id:
        notes.append(
            "FINAL_CANDIDATE_ID_MISMATCH:"
            f"{final_candidate_id}!={candidate.candidate_id}"
        )

    clearance_status = (
        "UNKNOWN"
        if plan.clearance is None
        else str(getattr(plan.clearance, "status", "UNKNOWN"))
    )
    reachability_status = (
        "UNAVAILABLE"
        if plan.reachability is None
        else str(
            getattr(plan.reachability, "overall_reachability", "UNKNOWN")
        )
    )
    evidence_refs = {
        "scene_id": plan.scene_id,
        "ego_actor_id": plan.ego.actor_id,
        "ego_frame": plan.ego.frame,
        "occupancy_source_run_id": plan.occupancy.source_run_id,
        "occupancy_frame_before": plan.occupancy.frame_before,
        "occupancy_frame_after": plan.occupancy.frame_after,
        "target_registration_id": getattr(
            plan.target, "registration_id", ""
        ),
        "candidate_id": candidate.candidate_id,
        "generation_round": generation_round,
    }
    approach = ApproachParameters(
        staging_pose=staging_pose,
        staging_endpoint_id=staging_endpoint_id,
        connector_family=connector_family,
        connector_planner=connector_planner,
        connector_path_length_m=_find_number(
            candidate.connector, ("path_length_m",)
        ),
        reference_xy=reference_xy,
        reference_heading_deg=reference_heading_deg,
        position_tolerance_m=float(tolerances.lateral_m),
        heading_tolerance_deg=float(tolerances.heading_deg),
        longitudinal_tolerance_m=float(tolerances.longitudinal_m),
        boundary_clearance_m=float(tolerances.boundary_clearance_m),
        terminal_position_tolerance_m=float(TERMINAL_FINE_POSITION_TOLERANCE_M),
        terminal_heading_tolerance_deg=float(TERMINAL_FINE_HEADING_TOLERANCE_DEG),
        source="final_candidate+production_alignment_tolerances",
        evidence=evidence_refs,
    )
    alignment_parameters = AlignmentParameters(
        entry_xy=entry_xy,
        reference_xy=reference_xy,
        reference_heading_deg=reference_heading_deg,
        standoff_m=standoff_m,
        staging_pose=staging_pose,
        orientation_deg=math.degrees(staging_pose[2]),
        lateral_tolerance_m=float(tolerances.lateral_m),
        heading_tolerance_deg=float(tolerances.heading_deg),
        longitudinal_tolerance_m=float(tolerances.longitudinal_m),
        route_status="NOT_PROVIDED",
        route_reason=(
            "production Alignment is a closed-loop staging controller; this "
            "planning-only path has no precomputed alignment waypoint route"
        ),
        source="final_candidate+production_alignment_target",
    )
    entry = EntryParameters(
        geometry=entry_geometry,
        connector_family=connector_family,
        turn_radius_m=turn_radius,
        staging_endpoint_id=staging_endpoint_id,
        staging_pose=staging_pose,
        entry_xy=entry_xy,
        target_pose=target_pose,
        target_heading_deg=target_heading_deg,
        entry_direction_deg=entry_direction_deg,
        clearance_status=clearance_status,
        reachability_status=reachability_status,
        route_source=(
            "unavailable" if route is None else str(getattr(route, "source", ""))
        ),
        turn_radius_source=turn_radius_source,
    )
    provenance = CandidateProvenance(
        scene_id=plan.scene_id,
        task_id=plan.task_id,
        ego_actor_id=plan.ego.actor_id,
        ego_type_id=plan.ego.type_id,
        ego_frame=plan.ego.frame,
        ego_captured_at_utc=plan.ego.captured_at_utc,
        ego_pose={
            "x": round(plan.ego.x, 6),
            "y": round(plan.ego.y, 6),
            "z": round(plan.ego.z, 6),
            "yaw_deg": round(plan.ego.yaw_deg, 6),
        },
        occupancy_source_run_id=plan.occupancy.source_run_id,
        occupancy_frame_before=plan.occupancy.frame_before,
        occupancy_frame_after=plan.occupancy.frame_after,
        occupancy_status_digest=plan.occupancy.to_metadata(
            include_cells=False
        )["status_digest_sha256"],
        occupancy_status_counts=plan.occupancy.counts(),
        target_registration_id=str(
            getattr(plan.target, "registration_id", "")
        ),
        target_geometry_status=str(alignment.geometry_status),
        target_verified_boundary=bool(
            getattr(plan.target, "verified_boundary", False)
        ),
        generation_round=generation_round,
        parent_candidate_ids=tuple(
            str(item)
            for item in regeneration.get("final_parent_candidate_ids") or ()
        ),
        source_rejection_ids=tuple(
            str(item)
            for item in regeneration.get("final_source_rejection_ids") or ()
        ),
        regeneration_strategy=(
            regeneration.get("final_strategy")
            or (
                (regeneration.get("strategy") or {}).get("strategy_id")
                if isinstance(regeneration.get("strategy"), Mapping)
                else None
            )
        ),
        candidate_start_source=str(plan.start.source),
    )
    missing_tuple = tuple(dict.fromkeys(missing))
    contract = CandidateContract(
        candidate_id=candidate.candidate_id,
        generation_round=generation_round,
        feasible=plan.selected is not None,
        parameter_complete=not missing_tuple,
        approach=approach,
        alignment=alignment_parameters,
        entry=entry,
        provenance=provenance,
        geometry_sha256=(
            None if entry_geometry is None else entry_geometry.canonical_sha256
        ),
        missing_required=missing_tuple,
        notes=tuple(dict.fromkeys(notes)),
    )
    return contract


def _build_candidate_source(
    plan: PoseConditionedPlan,
    candidate: JointParkingCandidate,
    contract: Optional[CandidateContract],
) -> JointCandidateEvidence:
    entry_route = (
        None
        if contract is None or contract.entry.geometry is None
        else contract.entry.geometry.to_metadata()
    )
    return JointCandidateEvidence(
        candidate_id=candidate.candidate_id,
        feasible=plan.selected is not None,
        start_pose=dict(candidate.start_pose),
        connector=dict(candidate.connector),
        staging_pose=dict(candidate.staging_pose),
        approach=dict(candidate.approach),
        alignment=dict(candidate.alignment),
        entry=dict(candidate.entry),
        rejection_reasons=(
            ()
            if plan.selected is not None
            else tuple(candidate.rejection_reasons)
            or (candidate.classification,)
        ),
        soft_costs=dict(candidate.soft_costs),
        connector_planner=candidate.connector_planner,
        source="vln.carla.scene_adaptive_planning:final_candidate",
        generation_round=(
            1
            if contract is None
            else contract.generation_round
        ),
        parent_candidate_ids=(
            () if contract is None else contract.provenance.parent_candidate_ids
        ),
        source_rejection_ids=(
            () if contract is None else contract.provenance.source_rejection_ids
        ),
        regeneration_strategy=(
            None if contract is None else contract.provenance.regeneration_strategy
        ),
        connector_family=(
            None if contract is None else contract.entry.connector_family
        ),
        staging_endpoint_id=(
            None if contract is None else contract.entry.staging_endpoint_id
        ),
        turn_radius_m=(
            None if contract is None else contract.entry.turn_radius_m
        ),
        entry_direction_deg=(
            None if contract is None else contract.entry.entry_direction_deg
        ),
        entry_route=entry_route,
        geometry_sha256=(
            None if contract is None else contract.geometry_sha256
        ),
        evidence=(
            {} if contract is None else contract.provenance.to_metadata()
        ),
    )


def _planning_evidence_from_plan(
    plan: PoseConditionedPlan,
    contract: Optional[CandidateContract],
    source: Optional[JointCandidateEvidence],
) -> PlanningEvidence:
    """Adapt the real final candidate to the composer's evidence types.

    For a pending plan the joint verdict stays absent (so the composer cannot
    claim readiness) while the candidate source/contract are still carried for
    the validator.
    """

    entry_binding = None
    raw_binding = None
    if isinstance(plan.entry_audit, Mapping):
        raw_binding = plan.entry_audit.get("entry_candidate_binding")
    if raw_binding is not None:
        try:
            from vln.skills.entry_candidate_binding import (
                EntryCandidateBinding,
            )

            entry_binding = EntryCandidateBinding.from_metadata(raw_binding)
        except Exception:  # noqa: BLE001 - invalid binding fails validator
            entry_binding = None
    joint_plan = plan.joint_plan
    candidate = _candidate_for_plan(plan)
    if candidate is None:
        return PlanningEvidence(
            candidate_contract=contract,
            candidate_source=source,
            entry_candidate_binding=entry_binding,
        )
    if plan.selected is None:
        verdict = PlanVerdict(
            planner=candidate.connector_planner,
            status=candidate.classification,
            candidate_count=len(joint_plan.candidates),
            feasible_count=0,
            feasible_ids=(),
            selected_id=candidate.candidate_id,
            blocking_reasons=tuple(candidate.rejection_reasons)
            or (candidate.classification,),
            joint_entry_ok=False,
            metrics={
                "staging_pose": dict(candidate.staging_pose),
                "alignment": dict(candidate.alignment),
                "entry": dict(candidate.entry),
                "best_pending_candidate_id": candidate.candidate_id,
            },
            source="vln.carla.joint_parking:plan_joint_scene",
        )
        return PlanningEvidence(
            connectors={candidate.connector_planner: verdict},
            candidate_contract=contract,
            candidate_source=source,
            entry_candidate_binding=entry_binding,
        )
    feasible = tuple(item for item in joint_plan.candidates if item.feasible)
    verdict = PlanVerdict(
        planner=candidate.connector_planner,
        status="FEASIBLE",
        candidate_count=len(joint_plan.candidates),
        feasible_count=len(feasible),
        feasible_ids=tuple(item.candidate_id for item in feasible)[:12],
        selected_id=candidate.candidate_id,
        blocking_reasons=(),
        joint_entry_ok=bool(candidate.feasible),
        metrics={
            "staging_pose": dict(candidate.staging_pose),
            "alignment": dict(candidate.alignment),
            "entry": dict(candidate.entry),
        },
        source="vln.carla.joint_parking:plan_joint_scene",
    )
    return PlanningEvidence(
        connectors={candidate.connector_planner: verdict},
        joint=source,
        candidate_contract=contract,
        candidate_source=source,
        entry_candidate_binding=entry_binding,
    )


def _approach_plan_from_joint(
    joint_plan: JointParkingPlan,
) -> ApproachEndpointPlan:
    """Read-only adapter so the existing requirement builder can consume it."""

    evaluations: list[EndpointEvaluation] = []
    selected_id = (
        None if joint_plan.selected is None else joint_plan.selected.candidate_id
    )
    selected_evaluation: Optional[EndpointEvaluation] = None
    for candidate in joint_plan.candidates:
        staging = candidate.staging_pose
        endpoint = ApproachEndpoint(
            endpoint_id=candidate.candidate_id,
            x=float(staging["x"]),
            y=float(staging["y"]),
            yaw_rad=float(staging["yaw_rad"]),
            standoff_m=float(staging.get("standoff_m") or 0.0),
            lateral_m=float(staging.get("lateral_m") or 0.0),
            source=f"joint:{candidate.connector_planner}",
        )
        evaluation = EndpointEvaluation(
            endpoint=endpoint,
            ok=bool(candidate.feasible),
            reasons=(
                ()
                if candidate.feasible
                else tuple(candidate.rejection_reasons)
                or (candidate.classification,)
            ),
            alignment_status=str(candidate.alignment.get("status") or "UNKNOWN"),
            alignment_phase=candidate.alignment.get("phase"),
            alignment_prediction_source=str(
                candidate.stage_evidence.get("classification")
                or "joint_planner"
            ),
            alignment_start=dict(candidate.alignment),
            entry_start_pose=(
                float(staging["x"]),
                float(staging["y"]),
                float(staging["yaw_rad"]),
            ),
            entry_audit=dict(candidate.entry),
            metrics=dict(candidate.soft_costs),
        )
        evaluations.append(evaluation)
        if candidate.candidate_id == selected_id:
            selected_evaluation = evaluation
    if selected_evaluation is not None and selected_evaluation.ok:
        status = ApproachPlanStatus.SELECTED
        reason = f"joint planner selected {selected_id}"
    else:
        status = ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
        reason = "the joint planner selected no feasible candidate"
        selected_evaluation = None
    return ApproachEndpointPlan(
        status=status,
        selected=selected_evaluation,
        evaluations=tuple(evaluations),
        reason=reason,
    )


@dataclass(frozen=True)
class PoseSkillIntegration:
    """Production requirements + composed graph + validator for one trial."""

    status: str
    reasons: tuple[str, ...]
    plan: PoseConditionedPlan
    understanding: TaichuSceneUnderstanding
    planning_evidence: PlanningEvidence
    requirement_extraction: Any
    requirement_composition: Any
    scene_graph_result: Any
    graph_validation: Any
    candidate_contract: Optional[CandidateContract] = None
    evidence_gap_report: Optional[EvidenceGapReport] = None
    reobservation_requests: tuple[ReobservationRequest, ...] = ()
    evidence_gap_analysis_status: str = "NOT_ANALYZED"
    graph_revalidation: Optional[GraphRevalidationResult] = None
    candidate_evidence_decision: Optional[CandidateEvidenceDecision] = None

    def to_metadata(self) -> dict:
        composition = self.scene_graph_result
        return {
            "schema": POSE_SKILL_INTEGRATION_SCHEMA,
            "status": self.status,
            "reasons": list(self.reasons),
            "target_identity": self.plan.target.identity,
            "ego_actor_id": self.plan.ego.actor_id,
            "understanding": self.understanding.to_metadata(),
            "candidate_contract": (
                None
                if self.candidate_contract is None
                else self.candidate_contract.to_metadata()
            ),
            "candidate_source": (
                None
                if self.planning_evidence.candidate_source is None
                else self.planning_evidence.candidate_source.to_dict()
            ),
            "planning_evidence": self.planning_evidence.to_dict(),
            "requirement_extraction": (
                None
                if self.requirement_extraction is None
                else self.requirement_extraction.to_metadata()
            ),
            "requirement_composition": (
                None
                if self.requirement_composition is None
                else {
                    "status": self.requirement_composition.status,
                    "unresolved_requirements": list(
                        self.requirement_composition.unresolved_requirements
                    ),
                    "graph": self.requirement_composition.graph is not None,
                }
            ),
            "scene_graph_composition": (
                None
                if composition is None
                else {
                    "status": composition.composition.status,
                    "selected_skills": dict(
                        composition.composition.selected_skills
                    ),
                    "rationale": list(composition.composition.rationale),
                    "evidence_gaps": list(
                        composition.composition.evidence_gaps
                    ),
                    "unresolved_constraints": list(
                        composition.composition.unresolved_constraints
                    ),
                    "rejected_advice": list(
                        composition.composition.rejected_advice
                    ),
                    "graph_nodes": (
                        None
                        if composition.composition.graph is None
                        else [
                            node.node_id
                            for node in composition.composition.graph.nodes
                        ]
                    ),
                }
            ),
            "graph_validation": (
                None
                if self.graph_validation is None
                else self.graph_validation.to_dict()
            ),
            "evidence_gap_analysis_status": self.evidence_gap_analysis_status,
            "evidence_gap_report": (
                None
                if self.evidence_gap_report is None
                else self.evidence_gap_report.to_metadata()
            ),
            "reobservation_requests": [
                request.to_dict() for request in self.reobservation_requests
            ],
            "graph_revalidation": (
                None
                if self.graph_revalidation is None
                else self.graph_revalidation.to_metadata()
            ),
            "candidate_evidence_decision": (
                None
                if self.candidate_evidence_decision is None
                else self.candidate_evidence_decision.to_metadata()
            ),
            "semantic_note": (
                "planning/validation only; no Kernel session, permit, motion, "
                "execution readiness or parking completion is claimed"
            ),
        }


def revalidate_integration_graph(
    *,
    graph: Any,
    validation: ValidationResult,
    evidence_revalidation: EvidenceRevalidationBundle,
    registry: SkillRegistry,
    facts: Mapping[str, str],
    context_types: Optional[Mapping[str, str]] = None,
    planning: Optional[PlanningEvidence] = None,
    candidate_id: str = "unselected",
) -> tuple[
    Optional[GraphRevalidationResult],
    Optional[CandidateEvidenceDecision],
    tuple[str, ...],
]:
    """Run 02D against an already composed production graph.

    This is the single production call point. The caller keeps the original
    ``ValidationResult``; the returned decision may only accept a candidate
    when the production validator says ``execution_ready``.
    """

    try:
        proofs = evidence_revalidation.revision_proofs or (
            build_revision_proofs_from_observations(
                evidence_revalidation.report,
                evidence_revalidation.observations,
            )
        )
        revalidation = revalidate_graph_with_fusion(
            graph=graph,
            registry=registry,
            report=evidence_revalidation.report,
            fusion=evidence_revalidation.fusion,
            observations=evidence_revalidation.observations,
            previous_validation=validation,
            requests=evidence_revalidation.requests or None,
            revision_proofs=proofs,
            occupancy_frames=evidence_revalidation.occupancy_frames,
            facts=facts,
            context_types=context_types,
            planning=planning,
            repo_root=evidence_revalidation.repo_root,
            verify_files=evidence_revalidation.verify_files,
        )
        decision = decide_candidate_evidence(
            revalidation,
            candidate_id=candidate_id,
        )
        return (
            revalidation,
            decision,
            tuple(
                f"REVALIDATION:{code}"
                for code in decision.rejection_codes
            ),
        )
    except Exception as error:  # noqa: BLE001 - fail closed, never hide
        return (
            None,
            None,
            (
                "REVALIDATION_FAILED:"
                f"{type(error).__name__}: {error}",
            ),
        )


def integrate_pose_conditioned_skills(
    plan: PoseConditionedPlan,
    bundle: SceneEvidenceBundle,
    understanding: TaichuSceneUnderstanding,
    *,
    instruction: str,
    registry: Optional[SkillRegistry] = None,
    advisor: bool = True,
    evidence_revalidation: Optional[EvidenceRevalidationBundle] = None,
) -> PoseSkillIntegration:
    """Feed the selected pose-conditioned candidate into the production graph.

    When a real evidence bundle is supplied, CAP-17.02-03-02D is invoked
    automatically against the graph and the original production validation.
    No fusion result means the previous path is unchanged.
    """

    if not isinstance(plan, PoseConditionedPlan):
        raise TypeError("plan must be a PoseConditionedPlan")
    if not isinstance(bundle, SceneEvidenceBundle):
        raise TypeError("bundle must be a SceneEvidenceBundle")
    if not isinstance(understanding, TaichuSceneUnderstanding):
        raise TypeError("understanding must be a TaichuSceneUnderstanding")
    _nonblank(instruction, "instruction")
    registry = registry or build_production_registry()
    reasons: list[str] = []

    if bundle.target_bay_id != plan.target.bay_id:
        return PoseSkillIntegration(
            status=INTEGRATION_TARGET_CONFLICT,
            reasons=(f"BUNDLE_TARGET_MISMATCH:{bundle.target_bay_id}",),
            plan=plan,
            understanding=understanding,
            planning_evidence=PlanningEvidence(),
            requirement_extraction=None,
            requirement_composition=None,
            scene_graph_result=None,
            graph_validation=None,
        )
    if bundle.ego_status != EGO_AVAILABLE:
        reasons.append("EGO_EVIDENCE_UNAVAILABLE")
    else:
        pose = bundle.ego.get("pose") or {}
        try:
            consistent = (
                abs(float(pose["x"]) - plan.ego.x) <= 1e-3
                and abs(float(pose["y"]) - plan.ego.y) <= 1e-3
                and abs(float(pose["yaw_deg"]) - plan.ego.yaw_deg) <= 1e-3
            )
        except (KeyError, TypeError, ValueError):
            consistent = False
        if not consistent:
            reasons.append("EGO_POSE_BUNDLE_MISMATCH")
            return PoseSkillIntegration(
                status=INTEGRATION_EVIDENCE_PENDING,
                reasons=tuple(dict.fromkeys(reasons)),
                plan=plan,
                understanding=understanding,
                planning_evidence=PlanningEvidence(),
                requirement_extraction=None,
                requirement_composition=None,
                scene_graph_result=None,
                graph_validation=None,
            )
    if understanding.target_grounding != TARGET_GROUNDED:
        return PoseSkillIntegration(
            status=INTEGRATION_TARGET_CONFLICT,
            reasons=(
                f"MODEL_TARGET_NOT_GROUNDED:{understanding.target_grounding}",
            ),
            plan=plan,
            understanding=understanding,
            planning_evidence=PlanningEvidence(),
            requirement_extraction=None,
            requirement_composition=None,
            scene_graph_result=None,
            graph_validation=None,
        )
    if understanding.target_bay_id in ("NONE", "UNKNOWN"):
        return PoseSkillIntegration(
            status=INTEGRATION_TARGET_CONFLICT,
            reasons=("MODEL_TARGET_UNRESOLVED",),
            plan=plan,
            understanding=understanding,
            planning_evidence=PlanningEvidence(),
            requirement_extraction=None,
            requirement_composition=None,
            scene_graph_result=None,
            graph_validation=None,
        )
    if understanding.target_bay_id != plan.target.bay_id:
        return PoseSkillIntegration(
            status=INTEGRATION_TARGET_CONFLICT,
            reasons=(
                "MODEL_TARGET_MISMATCH:"
                f"{understanding.target_bay_id}!={plan.target.bay_id}",
            ),
            plan=plan,
            understanding=understanding,
            planning_evidence=PlanningEvidence(),
            requirement_extraction=None,
            requirement_composition=None,
            scene_graph_result=None,
            graph_validation=None,
        )
    if understanding.safe_stop:
        return PoseSkillIntegration(
            status=INTEGRATION_SAFE_STOP,
            reasons=("MODEL_SAFE_STOP", *reasons),
            plan=plan,
            understanding=understanding,
            planning_evidence=PlanningEvidence(),
            requirement_extraction=None,
            requirement_composition=None,
            scene_graph_result=None,
            graph_validation=None,
        )

    contract = build_candidate_contract(plan)
    source = (
        None
        if contract is None
        else _build_candidate_source(
            plan, _candidate_for_plan(plan), contract
        )
    )
    contract_issues = () if contract is None else contract.validate()
    if contract is None:
        reasons.append("NO_FINAL_CANDIDATE_FOR_CONTRACT")
    elif contract_issues:
        reasons.extend(f"CANDIDATE_CONTRACT:{item}" for item in contract_issues)
    approach_plan = _approach_plan_from_joint(plan.joint_plan)
    target_identity = plan.target.identity
    digest = hashlib.sha256(
        json.dumps(
            {
                "target": plan.target.to_metadata(),
                "ego": plan.ego.to_metadata(),
                "occupancy_digest": plan.occupancy.to_metadata(
                    include_cells=False
                )["status_digest_sha256"],
                "joint_plan": plan.joint_plan.to_metadata(),
                "candidate_contract": (
                    None if contract is None else contract.to_metadata()
                ),
            },
            sort_keys=True,
            ensure_ascii=False,
            default=str,
        ).encode("utf-8")
    ).hexdigest()
    extraction = build_scene_skill_requirements(
        bundle,
        understanding,
        task_id=plan.task_id,
        target_identity=target_identity,
        approach_plan=approach_plan,
        registry=registry,
        source_plan_status=(
            f"joint:{plan.joint_plan.status};"
            f"approach:{approach_plan.status}"
        ),
        source_plan_digest=digest,
    )
    requirement_composition = compose_requirement_graph(
        extraction, registry, task_id=plan.task_id
    )

    planning = _planning_evidence_from_plan(plan, contract, source)
    pending_connector = (
        None
        if plan.selected is not None
        else (
            None
            if not plan.joint_plan.candidates
            else _best_pending(plan.joint_plan).connector_planner
        )
    )
    descriptor = resolve_target_descriptor(str(plan.target.bay_id))
    evidence = MeasuredTargetEvidence(
        target=plan.target.alignment_target,
        obstacle_count=plan.occupancy.occupied_cell_count,
        unknown_cell_count=plan.occupancy.unknown_cell_count,
        occupancy_grid_available=True,
        boundary_kind=_target_boundary_kind(plan.target),
        boundary_unverified=(
            descriptor is None or not descriptor.boundary_verified
        ),
        geometry_production_ready=(
            descriptor is not None and descriptor.geometry_production_ready
        ),
        boundary_semantics=(
            ()
            if descriptor is None
            else tuple(getattr(descriptor, "boundary_semantics", ()) or ())
        ),
        source=(
            "vln.carla.scene_adaptive_planning:"
            f"{plan.target.registration_id}"
        ),
    )
    scene_advisor = (
        _SceneAdaptiveAdvisor(understanding, pending_connector)
        if advisor
        else None
    )
    focus = plan.focus
    clearance_status = (
        "UNKNOWN" if plan.clearance is None else str(plan.clearance.status)
    )
    extra_facts = {
        "pose_conditioned_candidate_feasible": (
            "SATISFIED" if plan.selected is not None else "UNSATISFIED"
        ),
        "pose_conditioned_entry_reachability": (
            "SATISFIED"
            if plan.reachability is not None
            and bool(getattr(plan.reachability, "execution_ready", False))
            else (
                "UNSATISFIED"
                if plan.reachability is not None
                else "UNKNOWN"
            )
        ),
        "pose_conditioned_entry_clearance": (
            "SATISFIED"
            if clearance_status == "CLEAR"
            else (
                "UNSATISFIED"
                if clearance_status in ("BLOCKED", "INFEASIBLE")
                else "UNKNOWN"
            )
        ),
        "candidate_contract_complete": (
            "SATISFIED"
            if contract is not None
            and contract.parameter_complete
            and not contract_issues
            else "UNSATISFIED"
        ),
        "candidate_contract_consistent": (
            "SATISFIED" if contract is not None and not contract_issues else "UNSATISFIED"
        ),
    }
    scene_graph_result = plan_scene_skill_graph(
        f"cap17-02:{plan.scene_id}",
        evidence,
        None,
        registry,
        task=_parking_task_spec(plan.task_id, plan.target, instruction),
        constraints=TaskConstraints(),
        vehicle=VehicleSnapshot(
            stopped=plan.ego.stopped, speed_mps=plan.ego.speed_mps
        ),
        planning=planning,
        target_identity_verified=True,
        advisor=scene_advisor,
        extra_facts=extra_facts,
    )
    graph = scene_graph_result.composition.graph
    validation = None
    if graph is not None:
        validation = SkillGraphValidator(
            registry,
            context_types=scene_graph_result.composition.context_types,
            facts=scene_graph_result.composition.facts,
            planning=planning,
            require_executable=True,
        ).validate(graph)
    if graph is None:
        status = "GRAPH_NOT_COMPOSED"
        reasons.append("SCENE_COMPOSER_PRODUCED_NO_GRAPH")
    elif plan.selected is None:
        reasons.extend(
            ("NO_FEASIBLE_POSE_CONDITIONED_CANDIDATE",)
            + tuple(plan.joint_plan.reasons[:8])
        )
        reasons.extend(() if validation is None else validation.error_codes())
        status = INTEGRATION_NO_CANDIDATE
    elif contract is None or contract_issues:
        status = INTEGRATION_EVIDENCE_PENDING
        reasons.extend(() if validation is None else validation.error_codes())
    elif validation is None or not validation.ok:
        status = INTEGRATION_EVIDENCE_PENDING
        reasons.extend(() if validation is None else validation.error_codes())
    else:
        status = INTEGRATION_INTEGRATED

    # A real Ego still has no Kernel session; the requirement is pending even
    # if the graph composes and validates.
    if extraction.status not in ("READY",):
        reasons.extend(str(item) for item in extraction.unresolved_reasons)

    # CAP-17.02-03-02A: explain the validator's outcome as consumable evidence
    # gaps. The analyzer reads the validator result; it never changes it.
    evidence_gap_report: Optional[EvidenceGapReport] = None
    reobservation_requests: tuple[ReobservationRequest, ...] = ()
    evidence_gap_analysis_status = "NOT_ANALYZED"
    scene_context: Optional[SceneEvidenceContext] = None
    if graph is not None and validation is not None:
        try:
            scene_context = SceneEvidenceContext.from_plan(
                plan,
                bundle=bundle,
                frame_skew_limit=MAX_EGO_IMAGE_FRAME_SKEW,
            )
            evidence_gap_report = EvidenceGapAnalyzer(
                planning=planning,
                composition=scene_graph_result.composition,
                scene=scene_context,
                sensor_capabilities=SensorCapabilities.from_bundle(bundle),
                registry=registry,
            ).analyze(graph, validation)
            reobservation_requests = evidence_gap_report.reobservation_requests
            evidence_gap_analysis_status = evidence_gap_report.analysis_status
        except Exception as error:  # noqa: BLE001 - fail closed, never hide
            evidence_gap_report = EvidenceGapReport.analysis_failed(
                graph=graph,
                validation=validation,
                scene=scene_context,
                composition_status=scene_graph_result.composition.status,
                error=error,
            )
            reobservation_requests = ()
            evidence_gap_analysis_status = AnalysisStatus.FAILED
    else:
        evidence_gap_report = EvidenceGapReport.not_analyzed(
            graph=graph,
            validation=validation,
            scene=scene_context,
            reason="NO_COMPOSED_GRAPH_WITH_VALIDATION_RESULT",
            composition_status=(
                None
                if scene_graph_result is None
                else scene_graph_result.composition.status
            ),
        )

    # CAP-17.02-03-02E: automatic production evidence revalidation.
    graph_revalidation: Optional[GraphRevalidationResult] = None
    candidate_evidence_decision: Optional[CandidateEvidenceDecision] = None
    if evidence_revalidation is not None:
        if graph is not None and validation is not None:
            focus_candidate = plan.selected or plan.focus
            (
                graph_revalidation,
                candidate_evidence_decision,
                revalidation_reasons,
            ) = revalidate_integration_graph(
                graph=graph,
                validation=validation,
                evidence_revalidation=evidence_revalidation,
                registry=registry,
                facts=scene_graph_result.composition.facts,
                context_types=scene_graph_result.composition.context_types,
                planning=planning,
                candidate_id=(
                    "unselected"
                    if focus_candidate is None
                    else focus_candidate.candidate_id
                ),
            )
            reasons.extend(revalidation_reasons)
            if candidate_evidence_decision is not None:
                if candidate_evidence_decision.accepted:
                    if status == INTEGRATION_EVIDENCE_PENDING:
                        status = INTEGRATION_INTEGRATED
                elif status != INTEGRATION_NO_CANDIDATE:
                    status = INTEGRATION_EVIDENCE_PENDING
            elif status != INTEGRATION_NO_CANDIDATE:
                status = INTEGRATION_EVIDENCE_PENDING
        elif status != INTEGRATION_NO_CANDIDATE:
            status = INTEGRATION_EVIDENCE_PENDING
            reasons.append("REVALIDATION_UNAVAILABLE:NO_GRAPH_OR_VALIDATION")

    return PoseSkillIntegration(
        status=status,
        reasons=tuple(dict.fromkeys(reasons)),
        plan=plan,
        understanding=understanding,
        planning_evidence=planning,
        requirement_extraction=extraction,
        requirement_composition=requirement_composition,
        scene_graph_result=scene_graph_result,
        graph_validation=validation,
        candidate_contract=contract,
        evidence_gap_report=evidence_gap_report,
        reobservation_requests=reobservation_requests,
        evidence_gap_analysis_status=evidence_gap_analysis_status,
        graph_revalidation=graph_revalidation,
        candidate_evidence_decision=candidate_evidence_decision,
    )


class _SceneAdaptiveAdvisor:
    """Taichu advice plus the connector planner that produced the candidate.

    The connector planner is a real planner id read from the joint plan; it is
    never a guess. The composer still validates every advised skill id.
    """

    def __init__(
        self,
        understanding: TaichuSceneUnderstanding,
        connector_planner: Optional[str],
    ) -> None:
        self._base = TaichuPlannerAdvisor(understanding)
        self._connector_planner = connector_planner

    def suggest(self, request: Any, registry: SkillRegistry) -> Optional[Mapping[str, Any]]:
        advice = self._base.suggest(request, registry)
        if advice is None or self._connector_planner is None:
            return advice
        payload = dict(advice)
        payload["skill_sequence"] = list(
            dict.fromkeys(
                (self._connector_planner, *advice.get("skill_sequence", ()))
            )
        )
        return payload


def _target_boundary_kind(target: Any) -> str:
    kind = getattr(target, "boundary_kind", None)
    if kind is not None:
        return str(kind)
    bay = getattr(target, "bay", None)
    verified = bool(getattr(bay, "verified_boundary", False))
    return BOUNDARY_PAINTED if verified else BOUNDARY_VISUAL_UNVERIFIED


def _parking_task_spec(
    task_id: str,
    target: Any,
    instruction: str,
) -> ParkingTaskSpec:
    return ParkingTaskSpec(
        task_id=task_id,
        target_id=target.bay_id,
        slot_node_id=target.slot_node_id,
        instruction=instruction,
    )