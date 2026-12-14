"""CAP-15-05-04: Entry swept-region clearance from runtime evidence.

This module answers one question for one actual production candidate:

    can the complete vehicle footprint traverse the Approach / Alignment /
    Entry pose sequence without intersecting measured obstacle space, without
    leaving the captured coverage, and without violating the existing vehicle
    kinematic limits?

It is a dataflow, not a controller:

``candidate pose sequence -> footprint at every sampled pose -> conservative
swept cell union -> runtime cell evidence association -> Entry Clearance``.

Everything reused, nothing re-invented:

* the trajectory is the selected joint candidate's own sampled execution
  poses plus the production Entry route built by
  :data:`vln.carla.entry_scene.ENTRY_ROUTE_BUILDERS`;
* the footprint is :data:`vln.carla.parking_verdict.PARKING_FOOTPRINT`
  (``half_length=2.503``, ``half_width=0.94``, ``front_margin=0.3``) and the
  pose is the CARLA actor origin used by every other parking-geometry module
  (``Footprint.corners`` rotates about that origin);
* cell intersection is :func:`vln.carla.north_w6_alternative_connector.intersected_cells`,
  the same conservative query the runtime association and connector
  evaluator use;
* steering feasibility is :func:`vln.carla.parking_geometry.turn_metrics`
  with the production wheelbase/steer limit (:data:`WHEELBASE`,
  :data:`MAX_STEER_EFF`).

Between-pose coverage
---------------------
Each consecutive input pose pair is subdivided so that every substep moves at
most :data:`SWEEP_TRANSLATION_STEP_M` and rotates at most
:data:`SWEEP_ROTATION_STEP_RAD`. For every substep pair the swept query uses
the convex hull of *both* rotated footprint rectangles plus
``intersected_cells``' own one-cell bounding-box expansion. Any intermediate
footprint is inside that hull inflated by at most
``sqrt(half_length**2 + half_width**2) * (1 - cos(step/2))`` (~4e-4 m at a
2 deg step), which is far below the one-cell (>= 0.1 m) expansion, so a cell
can not be skipped between discrete poses. Rotation-only pose pairs (same
position, different heading) are swept the same way, so corner collisions
during a heading change are caught.

Evidence semantics
------------------
A swept cell is ``CLEAR`` only when the measured grid says ``CLEAR`` *and* the
capture kept a processed, non-conflicting ``CLEAR`` record from this same run
for that cell. Ego-footprint-excluded cells are self-occupied at the start
pose, never environment-clear; an ego-excluded cell that previously carried an
obstacle record stays ``UNKNOWN``. A grid-only snapshot without per-cell
evidence is refused: every clear cell becomes ``UNTRUSTED_CLEAR`` (``UNKNOWN``).
Conflicting records are preserved as ``CONFLICT``. A stale record (different
capture run) is ``STALE``. ``OUTSIDE`` coverage is ``UNKNOWN``.

CAP-15-05-03 floor evidence proves ground measurement coverage only. It is not
consumed here and never promotes obstacle clearance. The final parking envelope
is a separate query; this module never reads it.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from types import SimpleNamespace
from typing import Any, Mapping, Optional, Sequence

from vln.carla.entry_route import ENTRY_STEP_M, _pose_at
from vln.carla.scene_entry_maneuvers import maneuver_record_geometry_hash
from vln.carla.entry_scene import ENTRY_ROUTE_BUILDERS
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_geometry import (
    Footprint,
    point_to_segment_distance,
    turn_metrics,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE, cumulative_lengths
from vln.carla.runtime_occupancy import RuntimeOccupancySnapshot
from vln.parking.entry import EntryBudget, EntryTolerances

__all__ = [
    "ENTRY_CLEARANCE_CLEAR",
    "ENTRY_CLEARANCE_BLOCKED",
    "ENTRY_CLEARANCE_UNKNOWN",
    "ENTRY_CLEARANCE_INFEASIBLE",
    "ENTRY_CLEARANCE_STATUSES",
    "ENTRY_STAGE_APPROACH",
    "ENTRY_STAGE_ALIGNMENT",
    "ENTRY_STAGE_ENTRY",
    "ENTRY_STAGE_ORDER",
    "SWEEP_TRANSLATION_STEP_M",
    "SWEEP_ROTATION_STEP_RAD",
    "CELL_CLEAR",
    "CELL_BLOCKED",
    "CELL_UNKNOWN",
    "CELL_EGO_SELF",
    "TrajectoryStage",
    "EntrySweptTrajectory",
    "SweptCellAssessment",
    "StageClearance",
    "EntryClearanceAssessment",
    "assess_entry_clearance",
    "entry_trajectory_from_entry_route",
    "entry_trajectory_from_joint_candidate",
    "entry_trajectory_from_joint_plan",
]

ENTRY_CLEARANCE_CLEAR = "CLEAR"
ENTRY_CLEARANCE_BLOCKED = "BLOCKED"
ENTRY_CLEARANCE_UNKNOWN = "UNKNOWN"
ENTRY_CLEARANCE_INFEASIBLE = "INFEASIBLE"
ENTRY_CLEARANCE_STATUSES = frozenset(
    {
        ENTRY_CLEARANCE_CLEAR,
        ENTRY_CLEARANCE_BLOCKED,
        ENTRY_CLEARANCE_UNKNOWN,
        ENTRY_CLEARANCE_INFEASIBLE,
    }
)

ENTRY_STAGE_APPROACH = "APPROACH"
ENTRY_STAGE_ALIGNMENT = "ALIGNMENT"
ENTRY_STAGE_ENTRY = "ENTRY"
ENTRY_STAGE_ORDER = (
    ENTRY_STAGE_APPROACH,
    ENTRY_STAGE_ALIGNMENT,
    ENTRY_STAGE_ENTRY,
)

CELL_CLEAR = "CLEAR"
CELL_BLOCKED = "BLOCKED"
CELL_UNKNOWN = "UNKNOWN"
CELL_EGO_SELF = "EGO_SELF"
#: Why a swept cell's status was chosen; retained per cell for diagnostics.
PROVENANCE_TRUSTED_CLEAR = "TRUSTED_CLEAR"
PROVENANCE_UNTRUSTED_CLEAR = "UNTRUSTED_CLEAR"
PROVENANCE_OBSTACLE = "OBSTACLE"
PROVENANCE_UNKNOWN = "UNKNOWN"
PROVENANCE_CONFLICT = "CONFLICT"
PROVENANCE_STALE = "STALE"
PROVENANCE_EGO_SELF = "EGO_SELF"

#: Per-cell ego-attribution vocabulary retained with every swept cell.
EGO_ATTRIBUTION_EGO_SELF = "EGO_SELF_CONFIRMED"
EGO_ATTRIBUTION_EGO_SELF_DENIED = "EGO_SELF_DENIED"
EGO_ATTRIBUTION_NON_EGO = "NON_EGO"
EGO_ATTRIBUTION_NON_EGO_OBSTACLE = "NON_EGO_OBSTACLE"
EGO_ATTRIBUTION_UNATTRIBUTED = "UNATTRIBUTED"

KINEMATIC_FEASIBLE = "FEASIBLE"
KINEMATIC_INFEASIBLE = "INFEASIBLE"
KINEMATIC_INVALID = "INVALID_POSE_SEQUENCE"

IDENTITY_MATCH = "MATCH"
IDENTITY_MISMATCH = "MISMATCH"
REVISION_MATCH = "MATCH"
REVISION_MISMATCH = "MISMATCH"

COVERAGE_COMPLETE = "COMPLETE"
COVERAGE_INCOMPLETE = "INCOMPLETE"

#: Substep bounds. ``ENTRY_STEP_M`` is the production Entry sweep step; the
#: rotation bound keeps the convex-hull arc margin below the cell expansion.
SWEEP_TRANSLATION_STEP_M = ENTRY_STEP_M
SWEEP_ROTATION_STEP_RAD = math.radians(2.0)
SWEEP_MAX_SAMPLED_POSES = 20000

#: Input pose-pair sanity bounds. A sparse but continuous candidate is
#: interpolated (never rejected); a jump beyond these bounds is not a
#: trajectory and fails closed as INFEASIBLE.
MAX_INPUT_STEP_M = 2.5
MAX_INPUT_HEADING_STEP_RAD = math.radians(90.0)

#: A stage join may carry the bounded Alignment correction; anything larger is
#: not a continuous candidate.
MAX_STAGE_JOIN_M = 0.30
MAX_STAGE_JOIN_HEADING_RAD = math.radians(10.0)

_EGO_EXCLUSION_CAPTURE_STATUS = "EGO_FOOTPRINT_EXCLUDED"
#: Capture cause produced when a dynamic actor's axis-aligned box overlaps a
#: cell but no body-band hit exists in it. For the vehicle's own footprint this
#: is the ego's rounded, mesh-free collision-box corner (CAP-15-06-03-07); it is
#: the only non-ego-exclusion evidence that may be re-read as the ego itself.
_EGO_CORNER_CAUSE = "DYNAMIC_HIT_NO_BODY_BAND_HIT"
#: Capture causes that describe a distinct third-party or unverified object. A
#: cell carrying any of these is never reclassified as the ego, even when its
#: footprint overlaps the ego (partial-overlap fail-closed).
_THIRD_PARTY_CAUSE_PREFIXES = (
    "DYNAMIC_HIT_NON_EGO",
    "DYNAMIC_HIT_UNATTRIBUTED",
    "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED",
)
#: CAP-15-07-02A H-1: causes that carry a third-party body hit, a static body
#: hit or an unresolved hit reference. An ego-exclusion record only explains
#: the ego's own hit, so a cell that also carries one of these can never be the
#: ego: a mixed cell holds an additional non-ego hit, a static-body cell holds
#: geometry that needs static evidence, and an invalid cell has a hit whose
#: actor can not be resolved. Fail closed on every ego-self path.
_EGO_SELF_DENIED_CAUSES = frozenset(
    {
        "DYNAMIC_HIT_MIXED_HITS",
        "DYNAMIC_HIT_STATIC_BODY_HIT_PRESENT",
        "DYNAMIC_HIT_INVALID_HIT",
    }
)
_EPS = 1e-9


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


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _pose(value: Any, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 3:
        raise ValueError(f"{name} must be an (x, y, yaw_rad) triple")
    return (
        _finite(value[0], f"{name}.x"),
        _finite(value[1], f"{name}.y"),
        _finite(value[2], f"{name}.yaw_rad"),
    )


@dataclass(frozen=True)
class TrajectoryStage:
    """One labelled piece of the candidate trajectory.

    ``path_points`` are the production waypoints the candidate was evaluated
    on (connector execution sampling / Entry polyline). Kinematic feasibility
    is computed on these, not on the fine sweep resampling: resampling a
    coarse arc polyline at 0.05 m makes vertex discretisation look like a
    tighter radius. When ``path_points`` is empty the pose centres are used.
    """

    stage: str
    poses: tuple[tuple[float, float, float], ...]
    source: str
    path_points: tuple[tuple[float, float], ...] = ()

    def __post_init__(self) -> None:
        if self.stage not in ENTRY_STAGE_ORDER:
            raise ValueError(f"unknown trajectory stage {self.stage!r}")
        _nonblank(self.source, "stage source")
        if not self.poses:
            raise ValueError("a trajectory stage needs at least one pose")
        checked = tuple(
            _pose(value, f"{self.stage} pose") for value in self.poses
        )
        object.__setattr__(self, "poses", checked)
        points: list[tuple[float, float]] = []
        for value in self.path_points:
            if not isinstance(value, (tuple, list)) or len(value) != 2:
                raise ValueError("path_points must be (x, y) pairs")
            points.append(
                (
                    _finite(value[0], "path point x"),
                    _finite(value[1], "path point y"),
                )
            )
        object.__setattr__(self, "path_points", tuple(points))

    def to_metadata(self) -> dict:
        return {
            "stage": self.stage,
            "source": self.source,
            "pose_count": len(self.poses),
            "path_point_count": len(self.path_points),
            "first_pose": [round(v, 6) for v in self.poses[0]],
            "last_pose": [round(v, 6) for v in self.poses[-1]],
        }


@dataclass(frozen=True)
class EntrySweptTrajectory:
    """The actual candidate pose sequence with explicit identity/provenance.

    A missing candidate/scene/bay identity, a missing observation revision or
    an empty evidence reference list raises here: an unattributable trajectory
    can never become a clearance claim.
    """

    candidate_id: str
    planner_candidate_id: str
    scene_id: str
    bay_id: str
    slot_node_id: str
    observation_revision: str
    observation_frame: Optional[int]
    source: str
    stages: tuple[TrajectoryStage, ...]
    evidence_refs: tuple[str, ...]
    constraint_candidate_key: Optional[str] = None

    def __post_init__(self) -> None:
        for name in (
            "candidate_id",
            "planner_candidate_id",
            "scene_id",
            "bay_id",
            "slot_node_id",
            "observation_revision",
            "source",
        ):
            _nonblank(getattr(self, name), name)
        if self.constraint_candidate_key is not None:
            _nonblank(self.constraint_candidate_key, "constraint_candidate_key")
        if self.observation_frame is not None and (
            type(self.observation_frame) is not int
            or self.observation_frame < 0
        ):
            raise ValueError("observation_frame must be a non-negative int")
        stages = tuple(self.stages)
        if not stages:
            raise ValueError("a trajectory needs at least one stage")
        for stage in stages:
            if not isinstance(stage, TrajectoryStage):
                raise TypeError("stages must contain TrajectoryStage records")
        names = [stage.stage for stage in stages]
        if len(names) != len(set(names)):
            raise ValueError("duplicate trajectory stage")
        if names != sorted(names, key=ENTRY_STAGE_ORDER.index):
            raise ValueError(
                "trajectory stages must follow APPROACH, ALIGNMENT, ENTRY order"
            )
        if ENTRY_STAGE_ENTRY not in names:
            raise ValueError("a trajectory needs an ENTRY stage")
        refs = tuple(self.evidence_refs)
        if not refs:
            raise ValueError("a trajectory needs at least one evidence reference")
        for ref in refs:
            _nonblank(ref, "evidence_ref")

    @property
    def poses(self) -> tuple[tuple[float, float, float], ...]:
        return tuple(pose for stage in self.stages for pose in stage.poses)

    def stage_of(self, index: int) -> str:
        remaining = index
        for stage in self.stages:
            remaining -= len(stage.poses)
            if remaining < 0:
                return stage.stage
        return self.stages[-1].stage

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.entry_swept_trajectory.v1",
            "candidate_id": self.candidate_id,
            "planner_candidate_id": self.planner_candidate_id,
            "constraint_candidate_key": self.constraint_candidate_key,
            "scene_id": self.scene_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "observation_revision": self.observation_revision,
            "observation_frame": self.observation_frame,
            "source": self.source,
            "evidence_refs": list(self.evidence_refs),
            "stages": [stage.to_metadata() for stage in self.stages],
            "pose_count": len(self.poses),
        }


@dataclass(frozen=True)
class SweptCellAssessment:
    """One swept cell and the evidence that decided its status."""

    ix: int
    iy: int
    cell: str
    provenance: str
    grid_status: str
    conflicts: bool
    stages: tuple[str, ...]
    run_ids: tuple[str, ...] = ()
    observation_ids: tuple[str, ...] = ()
    evidence_timestamps_utc: tuple[str, ...] = ()
    query_ids: tuple[str, ...] = ()
    capture_statuses: tuple[str, ...] = ()
    sources: tuple[str, ...] = ()
    capture_causes: tuple[str, ...] = ()
    ego_attribution: str = EGO_ATTRIBUTION_UNATTRIBUTED
    cell_reason: str = ""

    def to_metadata(self) -> dict:
        return {
            "ix": self.ix,
            "iy": self.iy,
            "cell": self.cell,
            "provenance": self.provenance,
            "grid_status": self.grid_status,
            "conflicts": self.conflicts,
            "stages": list(self.stages),
            "run_ids": list(self.run_ids),
            "observation_ids": list(self.observation_ids),
            "evidence_timestamps_utc": list(self.evidence_timestamps_utc),
            "query_ids": list(self.query_ids),
            "capture_statuses": list(self.capture_statuses),
            "sources": list(self.sources),
            "capture_causes": list(self.capture_causes),
            "ego_attribution": self.ego_attribution,
            "cell_reason": self.cell_reason,
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "SweptCellAssessment":
        return cls(
            ix=int(value["ix"]),
            iy=int(value["iy"]),
            cell=str(value["cell"]),
            provenance=str(value["provenance"]),
            grid_status=str(value["grid_status"]),
            conflicts=bool(value["conflicts"]),
            stages=tuple(str(item) for item in value.get("stages", ())),
            run_ids=tuple(str(item) for item in value.get("run_ids", ())),
            observation_ids=tuple(
                str(item) for item in value.get("observation_ids", ())
            ),
            evidence_timestamps_utc=tuple(
                str(item) for item in value.get("evidence_timestamps_utc", ())
            ),
            query_ids=tuple(str(item) for item in value.get("query_ids", ())),
            capture_statuses=tuple(
                str(item) for item in value.get("capture_statuses", ())
            ),
            sources=tuple(str(item) for item in value.get("sources", ())),
            capture_causes=tuple(
                str(item) for item in value.get("capture_causes", ())
            ),
            ego_attribution=str(
                value.get("ego_attribution", EGO_ATTRIBUTION_UNATTRIBUTED)
            ),
            cell_reason=str(value.get("cell_reason", "")),
        )


@dataclass(frozen=True)
class StageClearance:
    """Stage-level aggregation so one clear stage cannot hide another."""

    stage: str
    status: str
    pose_count: int
    sampled_pair_count: int
    cell_count: int
    clear_cell_count: int
    blocked_cell_count: int
    unknown_cell_count: int
    ego_self_cell_count: int
    outside_coverage_pair_count: int
    blocked_cell_ids: tuple[str, ...]
    unknown_cell_ids: tuple[str, ...]
    reasons: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.status not in ENTRY_CLEARANCE_STATUSES:
            raise ValueError(f"unknown stage clearance status {self.status!r}")

    def to_metadata(self) -> dict:
        return {
            "stage": self.stage,
            "status": self.status,
            "pose_count": self.pose_count,
            "sampled_pair_count": self.sampled_pair_count,
            "cell_count": self.cell_count,
            "clear_cell_count": self.clear_cell_count,
            "blocked_cell_count": self.blocked_cell_count,
            "unknown_cell_count": self.unknown_cell_count,
            "ego_self_cell_count": self.ego_self_cell_count,
            "outside_coverage_pair_count": self.outside_coverage_pair_count,
            "blocked_cell_ids": list(self.blocked_cell_ids),
            "unknown_cell_ids": list(self.unknown_cell_ids),
            "reasons": list(self.reasons),
        }

    @classmethod
    def from_metadata(cls, value: Mapping[str, Any]) -> "StageClearance":
        return cls(
            stage=str(value["stage"]),
            status=str(value["status"]),
            pose_count=int(value["pose_count"]),
            sampled_pair_count=int(value["sampled_pair_count"]),
            cell_count=int(value["cell_count"]),
            clear_cell_count=int(value["clear_cell_count"]),
            blocked_cell_count=int(value["blocked_cell_count"]),
            unknown_cell_count=int(value["unknown_cell_count"]),
            ego_self_cell_count=int(value["ego_self_cell_count"]),
            outside_coverage_pair_count=int(
                value["outside_coverage_pair_count"]
            ),
            blocked_cell_ids=tuple(
                str(item) for item in value.get("blocked_cell_ids", ())
            ),
            unknown_cell_ids=tuple(
                str(item) for item in value.get("unknown_cell_ids", ())
            ),
            reasons=tuple(str(item) for item in value.get("reasons", ())),
        )


@dataclass(frozen=True)
class EntryClearanceAssessment:
    """The production Entry Clearance result for one candidate trajectory."""

    status: str
    candidate_id: str
    planner_candidate_id: str
    constraint_candidate_key: Optional[str]
    scene_id: str
    bay_id: str
    slot_node_id: str
    observation_revision: str
    observation_frame: Optional[int]
    evidence_scene_id: str
    evidence_run_id: str
    evidence_captured_at_utc: str
    identity_status: str
    revision_status: str
    kinematic_status: str
    kinematics: Mapping[str, Any]
    footprint: Mapping[str, Any]
    sampling: Mapping[str, Any]
    coverage_status: str
    stages: tuple[StageClearance, ...]
    cells: tuple[SweptCellAssessment, ...]
    intersected_cell_count: int
    clear_cell_count: int
    blocked_cell_count: int
    unknown_cell_count: int
    ego_self_cell_count: int
    conflict_cell_count: int
    untrusted_clear_cell_count: int
    stale_cell_count: int
    blocked_cell_ids: tuple[str, ...]
    unknown_cell_ids: tuple[str, ...]
    conflict_cell_ids: tuple[str, ...]
    issues: tuple[str, ...]
    trajectory_source: str
    evidence_refs: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.status not in ENTRY_CLEARANCE_STATUSES:
            raise ValueError(f"unknown entry clearance status {self.status!r}")
        if self.identity_status not in (IDENTITY_MATCH, IDENTITY_MISMATCH):
            raise ValueError("unknown identity status")
        if self.revision_status not in (REVISION_MATCH, REVISION_MISMATCH):
            raise ValueError("unknown revision status")
        if self.kinematic_status not in (
            KINEMATIC_FEASIBLE,
            KINEMATIC_INFEASIBLE,
            KINEMATIC_INVALID,
        ):
            raise ValueError("unknown kinematic status")

    @property
    def clear(self) -> bool:
        return self.status == ENTRY_CLEARANCE_CLEAR

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.entry_clearance_assessment.v1",
            "status": self.status,
            "candidate_id": self.candidate_id,
            "planner_candidate_id": self.planner_candidate_id,
            "constraint_candidate_key": self.constraint_candidate_key,
            "scene_id": self.scene_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "observation_revision": self.observation_revision,
            "observation_frame": self.observation_frame,
            "evidence": {
                "scene_id": self.evidence_scene_id,
                "run_id": self.evidence_run_id,
                "captured_at_utc": self.evidence_captured_at_utc,
            },
            "identity_status": self.identity_status,
            "revision_status": self.revision_status,
            "kinematic_status": self.kinematic_status,
            "kinematics": dict(self.kinematics),
            "footprint": dict(self.footprint),
            "sampling": dict(self.sampling),
            "coverage_status": self.coverage_status,
            "stages": [stage.to_metadata() for stage in self.stages],
            "counts": {
                "intersected_cell_count": self.intersected_cell_count,
                "clear_cell_count": self.clear_cell_count,
                "blocked_cell_count": self.blocked_cell_count,
                "unknown_cell_count": self.unknown_cell_count,
                "ego_self_cell_count": self.ego_self_cell_count,
                "conflict_cell_count": self.conflict_cell_count,
                "untrusted_clear_cell_count": self.untrusted_clear_cell_count,
                "stale_cell_count": self.stale_cell_count,
            },
            "blocked_cell_ids": list(self.blocked_cell_ids),
            "unknown_cell_ids": list(self.unknown_cell_ids),
            "conflict_cell_ids": list(self.conflict_cell_ids),
            "issues": list(self.issues),
            "trajectory_source": self.trajectory_source,
            "evidence_refs": list(self.evidence_refs),
            "cells": [cell.to_metadata() for cell in self.cells],
            "semantic_note": (
                "CLEAR requires every swept cell to be trusted clear in this "
                "capture; the final parking envelope and CAP-15-05-03 floor "
                "coverage are independent evidence and are not reused here"
            ),
        }

    def to_summary(self) -> dict:
        """Metadata that retains per-cell evidence and causes."""

        data = self.to_metadata()
        data["cell_evidence_note"] = (
            "per-cell provenance, capture causes and ego attribution are "
            "retained in this summary and in the runtime scene state"
        )
        return data

    @classmethod
    def from_metadata(
        cls, value: Mapping[str, Any]
    ) -> "EntryClearanceAssessment":
        counts = value.get("counts") or {}
        evidence = value.get("evidence") or {}
        return cls(
            status=str(value["status"]),
            candidate_id=str(value["candidate_id"]),
            planner_candidate_id=str(value["planner_candidate_id"]),
            constraint_candidate_key=value.get("constraint_candidate_key"),
            scene_id=str(value["scene_id"]),
            bay_id=str(value["bay_id"]),
            slot_node_id=str(value["slot_node_id"]),
            observation_revision=str(value["observation_revision"]),
            observation_frame=value.get("observation_frame"),
            evidence_scene_id=str(evidence.get("scene_id", "")),
            evidence_run_id=str(evidence.get("run_id", "")),
            evidence_captured_at_utc=str(evidence.get("captured_at_utc", "")),
            identity_status=str(value["identity_status"]),
            revision_status=str(value["revision_status"]),
            kinematic_status=str(value["kinematic_status"]),
            kinematics=dict(value.get("kinematics") or {}),
            footprint=dict(value.get("footprint") or {}),
            sampling=dict(value.get("sampling") or {}),
            coverage_status=str(value["coverage_status"]),
            stages=tuple(
                StageClearance.from_metadata(item)
                for item in value.get("stages", ())
            ),
            cells=tuple(
                SweptCellAssessment.from_metadata(item)
                for item in value.get("cells", ())
            ),
            intersected_cell_count=int(
                counts.get("intersected_cell_count", 0)
            ),
            clear_cell_count=int(counts.get("clear_cell_count", 0)),
            blocked_cell_count=int(counts.get("blocked_cell_count", 0)),
            unknown_cell_count=int(counts.get("unknown_cell_count", 0)),
            ego_self_cell_count=int(counts.get("ego_self_cell_count", 0)),
            conflict_cell_count=int(counts.get("conflict_cell_count", 0)),
            untrusted_clear_cell_count=int(
                counts.get("untrusted_clear_cell_count", 0)
            ),
            stale_cell_count=int(counts.get("stale_cell_count", 0)),
            blocked_cell_ids=tuple(
                str(item) for item in value.get("blocked_cell_ids", ())
            ),
            unknown_cell_ids=tuple(
                str(item) for item in value.get("unknown_cell_ids", ())
            ),
            conflict_cell_ids=tuple(
                str(item) for item in value.get("conflict_cell_ids", ())
            ),
            issues=tuple(str(item) for item in value.get("issues", ())),
            trajectory_source=str(value["trajectory_source"]),
            evidence_refs=tuple(
                str(item) for item in value.get("evidence_refs", ())
            ),
        )


# --------------------------------------------------------------------------- #
# Swept-region geometry
# --------------------------------------------------------------------------- #


def _convex_hull(
    points: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    ordered = sorted(set(points))
    if len(ordered) <= 2:
        return tuple(ordered)

    def cross(
        origin: tuple[float, float],
        a: tuple[float, float],
        b: tuple[float, float],
    ) -> float:
        return (a[0] - origin[0]) * (b[1] - origin[1]) - (
            a[1] - origin[1]
        ) * (b[0] - origin[0])

    lower: list[tuple[float, float]] = []
    for point in ordered:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], point) <= 0.0:
            lower.pop()
        lower.append(point)
    upper: list[tuple[float, float]] = []
    for point in reversed(ordered):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], point) <= 0.0:
            upper.pop()
        upper.append(point)
    return tuple(lower[:-1] + upper[:-1])


def _interpolate_pose(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
    fraction: float,
) -> tuple[float, float, float]:
    return (
        first[0] + (second[0] - first[0]) * fraction,
        first[1] + (second[1] - first[1]) * fraction,
        first[2] + _wrap(second[2] - first[2]) * fraction,
    )


def _substep_count(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
) -> int:
    distance = math.hypot(second[0] - first[0], second[1] - first[1])
    rotation = abs(_wrap(second[2] - first[2]))
    return max(
        1,
        int(math.ceil(distance / SWEEP_TRANSLATION_STEP_M - _EPS)),
        int(math.ceil(rotation / SWEEP_ROTATION_STEP_RAD - _EPS)),
    )


def _polygon_axes(
    polygon: Sequence[tuple[float, float]],
) -> tuple[tuple[float, float], ...]:
    axes: list[tuple[float, float]] = []
    count = len(polygon)
    for index in range(count):
        x1, y1 = polygon[index]
        x2, y2 = polygon[(index + 1) % count]
        dx, dy = x2 - x1, y2 - y1
        norm = math.hypot(dx, dy)
        if norm > _EPS:
            axes.append((-dy / norm, dx / norm))
    return tuple(axes)


def _convex_polygons_intersect(
    first: Sequence[tuple[float, float]],
    second: Sequence[tuple[float, float]],
) -> bool:
    """Exact separating-axis test for two convex polygons.

    ``_swept_pair_cells`` builds the convex hull of two footprint poses. That
    hull has more than four vertices when the vehicle rotates, so the shared
    rectangle helper (x/y + one yaw pair) is not sufficient: its AABB overlap
    can report a cell the hull never touches. Every edge normal of both
    polygons is required for an exact answer.
    """

    for axis_x, axis_y in (
        *_polygon_axes(first),
        *_polygon_axes(second),
    ):
        first_projection = [
            point[0] * axis_x + point[1] * axis_y for point in first
        ]
        second_projection = [
            point[0] * axis_x + point[1] * axis_y for point in second
        ]
        if max(first_projection) < min(second_projection) - _EPS:
            return False
        if max(second_projection) < min(first_projection) - _EPS:
            return False
    return True


def _swept_pair_cells(
    footprint: Footprint,
    grid: CellGrid,
    first: tuple[float, float, float],
    second: tuple[float, float, float],
) -> Optional[list[tuple[int, int, str]]]:
    """Cells intersecting the conservative hull of two footprint poses."""

    hull = _convex_hull(
        footprint.corners(*first) + footprint.corners(*second)
    )
    if len(hull) < 3:
        # Degenerate hull: keep the rectangle-only path (fail-closed at the
        # pose itself rather than inventing a swept area).
        proxy = SimpleNamespace(
            cells=grid, w6=SimpleNamespace(footprint=footprint)
        )
        return intersected_cells(proxy, *first)
    x_min = min(point[0] for point in hull)
    x_max = max(point[0] for point in hull)
    y_min = min(point[1] for point in hull)
    y_max = max(point[1] for point in hull)
    coverage_x0, coverage_x1, coverage_y0, coverage_y1 = grid.coverage_bounds
    if (
        x_min < coverage_x0 - _EPS
        or x_max > coverage_x1 + _EPS
        or y_min < coverage_y0 - _EPS
        or y_max > coverage_y1 + _EPS
    ):
        return None
    ix0 = max(0, int(math.floor((x_min - grid.origin_x) / grid.step_m)) - 1)
    ix1 = min(
        grid.nx - 1,
        int(math.ceil((x_max - grid.origin_x) / grid.step_m)) + 1,
    )
    iy0 = max(0, int(math.floor((y_min - grid.origin_y) / grid.step_m)) - 1)
    iy1 = min(
        grid.ny - 1,
        int(math.ceil((y_max - grid.origin_y) / grid.step_m)) + 1,
    )
    half = 0.5 * grid.step_m
    result: list[tuple[int, int, str]] = []
    for ix in range(ix0, ix1 + 1):
        for iy in range(iy0, iy1 + 1):
            center_x, center_y = grid.center(ix, iy)
            cell_corners = (
                (center_x - half, center_y - half),
                (center_x + half, center_y - half),
                (center_x + half, center_y + half),
                (center_x - half, center_y + half),
            )
            if _convex_polygons_intersect(hull, cell_corners):
                result.append((ix, iy, grid.status(ix, iy)))
    return result


# --------------------------------------------------------------------------- #
# Evidence association
# --------------------------------------------------------------------------- #


def _is_ego_record(record: Any) -> bool:
    return (
        str(getattr(record, "capture_status", ""))
        == _EGO_EXCLUSION_CAPTURE_STATUS
        or str(getattr(record, "source", "")).endswith(":ego_exclusion")
    )


def _cause_denies_ego_self(record: Any) -> bool:
    """Does this record carry a hit the ego exclusion does not explain?

    Both the live cause and the pre-exclusion cause recorded on an
    ego-exclusion record are checked: an excluded ego cell whose measured
    classification was ``MIXED_HITS`` / ``STATIC_BODY_HIT_PRESENT`` /
    ``INVALID_HIT`` still has a third-party or unresolved hit in it.
    """

    cause = str(getattr(record, "cause", "") or "")
    prior_cause = str(getattr(record, "prior_cause", "") or "")
    return (
        cause in _EGO_SELF_DENIED_CAUSES
        or prior_cause in _EGO_SELF_DENIED_CAUSES
    )


def _ego_start_cells(
    footprint: Footprint,
    grid: CellGrid,
    pose: tuple[float, float, float],
) -> frozenset[tuple[int, int]]:
    proxy = SimpleNamespace(cells=grid, w6=SimpleNamespace(footprint=footprint))
    cells = intersected_cells(proxy, pose[0], pose[1], pose[2])
    if cells is None:
        return frozenset()
    return frozenset((ix, iy) for ix, iy, _status in cells)


def _record_dynamic_ego_only(record: Any, ego_actor_id: Optional[int]) -> bool:
    """Is the record's dynamic AABB overlap solely the measured ego actor?

    This uses the capture's real actor-overlap identity. It is not a spatial
    widening: the cell must already be inside the measured start footprint and
    the record must carry the ego's own actor id with no other dynamic actor.
    """

    if ego_actor_id is None:
        return False
    overlap_ids = {
        str(value)
        for value in getattr(record, "dynamic_actor_overlap_ids", ()) or ()
    }
    if not overlap_ids:
        return False
    if str(ego_actor_id) not in overlap_ids:
        return False
    if len(overlap_ids) != 1:
        return False
    return not tuple(getattr(record, "dynamic_non_ego_overlap_ids", ()) or ())


def _record_dynamic_non_ego(record: Any, ego_actor_id: Optional[int]) -> bool:
    """Does the record explicitly carry a non-ego dynamic actor overlap?"""

    non_ego = tuple(
        getattr(record, "dynamic_non_ego_overlap_ids", ()) or ()
    )
    if non_ego:
        return True
    overlap_ids = {
        str(value)
        for value in getattr(record, "dynamic_actor_overlap_ids", ()) or ()
    }
    if ego_actor_id is not None and overlap_ids:
        return bool(overlap_ids - {str(ego_actor_id)})
    return False


def _ego_self_identity(
    *,
    ego_records: Sequence[Any],
    environment_records: Sequence[Any],
    run_id: str,
    conflict: bool,
    prior_known: bool,
    ego_actor_id: Optional[int] = None,
) -> bool:
    """Is a swept cell legitimately the vehicle itself, not the environment?

    True only when the cell is covered by the measured start footprint (the
    caller already checked ``(ix, iy) in ego_cells``), no record is in conflict,
    no record was a previously known obstacle, every environment record is from
    the current run and none names a third-party / unverified object, and
    either an authoritative ego-exclusion record exists or the only remaining
    evidence is the ego's own AABB-overlap-without-body-hit signature.

    A cell that carries a mixed / static-body / invalid hit (on either an
    environment record or the ego-exclusion record's pre-exclusion cause) is
    never the ego, even when an ego-exclusion record exists: the exclusion
    only explains the ego's own hit. See :data:`_EGO_SELF_DENIED_CAUSES`.
    """

    if conflict or prior_known:
        return False
    for record in (*ego_records, *environment_records):
        if _cause_denies_ego_self(record):
            return False
    for record in environment_records:
        if record.status == STATUS_KNOWN:
            return False
        if bool(getattr(record, "conflict", False)):
            return False
        if str(getattr(record, "run_id", "")) != run_id:
            return False
        cause = str(getattr(record, "cause", "") or "")
        if cause.startswith(_THIRD_PARTY_CAUSE_PREFIXES):
            # CAP-15-ENTRY-CLEARANCE-EVIDENCE-FIX-01: the capture's dynamic
            # overlap ids can attribute this exact cell to the measured ego
            # actor. Only the unverified AABB-overlap cause is re-read; a
            # confirmed non-ego / unattributed / mixed hit is never.
            if (
                cause == "DYNAMIC_ACTOR_OVERLAP_UNVERIFIED_STATIC_SPACE"
                and _record_dynamic_ego_only(record, ego_actor_id)
            ):
                continue
            return False
        if _record_dynamic_non_ego(record, ego_actor_id):
            return False
    if ego_records:
        # Production already tagged this cell as the ego footprint; residual
        # unknown capture records for the same cell are the pre-exclusion
        # measurement and are subsumed.
        return True
    # No authoritative ego-exclusion record: recognise only the ego's own
    # collision-box-corner signature or a capture record whose dynamic AABB
    # overlap is exclusively the measured ego actor. Any other unknown stays
    # fail-closed.
    return bool(environment_records) and all(
        str(getattr(record, "cause", "") or "") == _EGO_CORNER_CAUSE
        or _record_dynamic_ego_only(record, ego_actor_id)
        for record in environment_records
    )


def _resolve_cell(
    *,
    ix: int,
    iy: int,
    grid_status: str,
    records: Sequence[Any],
    run_id: str,
    ego_cells: frozenset[tuple[int, int]],
    ego_actor_id: Optional[int] = None,
) -> tuple[str, str, bool]:
    """Return ``(cell_status, provenance, conflicts)`` for one swept cell."""

    conflict = any(bool(getattr(record, "conflict", False)) for record in records)
    if grid_status == STATUS_KNOWN:
        return CELL_BLOCKED, PROVENANCE_OBSTACLE, conflict
    ego_records = [record for record in records if _is_ego_record(record)]
    environment_records = [
        record for record in records if not _is_ego_record(record)
    ]
    prior_known = any(
        str(getattr(record, "prior_status", "")) == STATUS_KNOWN
        for record in records
    )
    # CAP-15-07-02A: a grid-UNKNOWN cell the vehicle's own measured start
    # footprint covers is the ego itself, unless it carries conflict /
    # third-party / stale / prior-known evidence. Every other UNKNOWN stays
    # fail-closed; only this exact case is re-read.
    if grid_status == STATUS_UNKNOWN:
        if (ix, iy) in ego_cells and _ego_self_identity(
            ego_records=ego_records,
            environment_records=environment_records,
            run_id=run_id,
            conflict=conflict,
            prior_known=prior_known,
            ego_actor_id=ego_actor_id,
        ):
            return CELL_EGO_SELF, PROVENANCE_EGO_SELF, False
        return CELL_UNKNOWN, PROVENANCE_UNKNOWN, conflict
    if conflict:
        return CELL_UNKNOWN, PROVENANCE_CONFLICT, True
    if not environment_records:
        # The pre-existing CLEAR-branch ego-self path. It bypasses the
        # environment-record loop above, so the denied-cause gate must be
        # applied here as well (H-1: no ego-self path may skip it).
        if (
            records
            and (ix, iy) in ego_cells
            and not any(_cause_denies_ego_self(record) for record in records)
        ):
            if prior_known:
                return CELL_UNKNOWN, PROVENANCE_UNKNOWN, False
            return CELL_EGO_SELF, PROVENANCE_EGO_SELF, False
        return CELL_UNKNOWN, PROVENANCE_UNTRUSTED_CLEAR, False
    if any(str(record.run_id) != run_id for record in environment_records):
        return CELL_UNKNOWN, PROVENANCE_STALE, False
    if any(
        record.status == STATUS_CLEAR
        and bool(record.processed)
        and bool(record.in_template)
        for record in environment_records
    ):
        return CELL_CLEAR, PROVENANCE_TRUSTED_CLEAR, False
    # Grid CLEAR but not genuinely clear: this is where the ego's own body cells
    # land when the ego-exclusion record is accompanied by a residual unknown
    # capture record. Recognise them only with the same guarded identity test.
    if (ix, iy) in ego_cells and _ego_self_identity(
        ego_records=ego_records,
        environment_records=environment_records,
        run_id=run_id,
        conflict=conflict,
        prior_known=prior_known,
        ego_actor_id=ego_actor_id,
    ):
        return CELL_EGO_SELF, PROVENANCE_EGO_SELF, False
    return CELL_UNKNOWN, PROVENANCE_UNTRUSTED_CLEAR, False


def _cell_ego_attribution(
    *,
    ix: int,
    iy: int,
    cell_status: str,
    records: Sequence[Any],
    ego_cells: frozenset[tuple[int, int]],
    ego_actor_id: Optional[int],
) -> tuple[str, str]:
    """Classify why a cell is (or is not) the ego, for retention only."""

    if cell_status == CELL_EGO_SELF:
        return (
            EGO_ATTRIBUTION_EGO_SELF,
            "measured_start_footprint_with_ego_evidence",
        )
    if (ix, iy) not in ego_cells:
        return EGO_ATTRIBUTION_NON_EGO, "outside_measured_start_footprint"
    if any(str(getattr(record, "status", "")) == STATUS_KNOWN for record in records):
        return (
            EGO_ATTRIBUTION_NON_EGO_OBSTACLE,
            "known_obstacle_inside_start_footprint",
        )
    if any(bool(getattr(record, "conflict", False)) for record in records):
        return EGO_ATTRIBUTION_EGO_SELF_DENIED, "conflict_evidence"
    if any(_record_dynamic_non_ego(record, ego_actor_id) for record in records):
        return (
            EGO_ATTRIBUTION_EGO_SELF_DENIED,
            "non_ego_dynamic_overlap",
        )
    causes = [
        str(getattr(record, "cause", "") or "") for record in records
    ]
    if any(cause in _EGO_SELF_DENIED_CAUSES for cause in causes):
        return (
            EGO_ATTRIBUTION_EGO_SELF_DENIED,
            "third_party_or_unresolved_hit",
        )
    if any(cause.startswith(_THIRD_PARTY_CAUSE_PREFIXES) for cause in causes):
        if not any(_record_dynamic_ego_only(record, ego_actor_id) for record in records):
            return (
                EGO_ATTRIBUTION_UNATTRIBUTED,
                "ego_actor_id_unavailable_for_dynamic_overlap",
            )
        return (
            EGO_ATTRIBUTION_EGO_SELF_DENIED,
            "residual_non_ego_or_static_evidence",
        )
    if not records:
        return EGO_ATTRIBUTION_UNATTRIBUTED, "no_per_cell_evidence"
    return (
        EGO_ATTRIBUTION_EGO_SELF_DENIED,
        "residual_unknown_evidence",
    )


def _evidence_index(
    snapshot: RuntimeOccupancySnapshot,
) -> dict[tuple[int, int], list[Any]]:
    index: dict[tuple[int, int], list[Any]] = {}
    for record in snapshot.cell_evidence:
        if not getattr(record, "in_template", True):
            continue
        index.setdefault((record.ix, record.iy), []).append(record)
    return index


def _grid_rank(status: str) -> int:
    if status == STATUS_KNOWN:
        return 2
    if status == STATUS_UNKNOWN:
        return 1
    return 0


def _stage_status(
    *,
    stage: str,
    pose_count: int,
    pair_count: int,
    outside_pairs: int,
    cells: Sequence[tuple[int, int, str]],
) -> StageClearance:
    blocked = sorted(
        f"x{ix}_y{iy}" for ix, iy, status in cells if status == CELL_BLOCKED
    )
    unknown = sorted(
        f"x{ix}_y{iy}" for ix, iy, status in cells if status == CELL_UNKNOWN
    )
    ego_self = sum(1 for _ix, _iy, status in cells if status == CELL_EGO_SELF)
    clear = sum(1 for _ix, _iy, status in cells if status == CELL_CLEAR)
    reasons: list[str] = []
    if blocked:
        reasons.append(f"obstacle_cells={len(blocked)}")
    if unknown:
        reasons.append(f"unknown_cells={len(unknown)}")
    if outside_pairs:
        reasons.append(f"outside_coverage_pairs={outside_pairs}")
    if blocked:
        status = ENTRY_CLEARANCE_BLOCKED
    elif unknown or outside_pairs:
        status = ENTRY_CLEARANCE_UNKNOWN
    else:
        status = ENTRY_CLEARANCE_CLEAR
    return StageClearance(
        stage=stage,
        status=status,
        pose_count=pose_count,
        sampled_pair_count=pair_count,
        cell_count=len(cells),
        clear_cell_count=clear,
        blocked_cell_count=len(blocked),
        unknown_cell_count=len(unknown),
        ego_self_cell_count=ego_self,
        outside_coverage_pair_count=outside_pairs,
        blocked_cell_ids=tuple(blocked),
        unknown_cell_ids=tuple(unknown),
        reasons=tuple(reasons),
    )


# --------------------------------------------------------------------------- #
# Assessment
# --------------------------------------------------------------------------- #


#: Consecutive kinematic waypoints closer than this are the same point. The
#: joint (connector end -> Entry route start) is the same staging pose written
#: by two components, and a 1e-6 m duplicate makes ``turn_metrics`` see a
#: zero-length chord (spurious sub-decimetre radius).
_KINEMATIC_POINT_TOL_M = 1e-3


def _kinematic_polyline(
    trajectory: "EntrySweptTrajectory",
) -> tuple[tuple[float, float], ...]:
    points: list[tuple[float, float]] = []
    for stage in trajectory.stages:
        source = stage.path_points or tuple(
            (pose[0], pose[1]) for pose in stage.poses
        )
        for point in source:
            if not points or (
                math.hypot(
                    point[0] - points[-1][0], point[1] - points[-1][1]
                )
                > _KINEMATIC_POINT_TOL_M
            ):
                points.append(point)
    return tuple(points)


def _kinematics(
    trajectory: "EntrySweptTrajectory",
) -> tuple[str, dict, tuple[str, ...]]:
    issues: list[str] = []
    poses = trajectory.poses
    for index in range(1, len(poses)):
        pose = poses[index]
        previous = poses[index - 1]
        distance = math.hypot(pose[0] - previous[0], pose[1] - previous[1])
        heading = abs(_wrap(pose[2] - previous[2]))
        if distance > MAX_INPUT_STEP_M + _EPS:
            issues.append(f"pose_gap_too_large:{index}:{distance:.3f}")
        if heading > MAX_INPUT_HEADING_STEP_RAD + _EPS:
            issues.append(
                f"pose_heading_gap_too_large:{index}:"
                f"{math.degrees(heading):.3f}"
            )
    positions = list(_kinematic_polyline(trajectory))
    if issues:
        return KINEMATIC_INVALID, {}, tuple(issues)
    if len(positions) < 3:
        return (
            KINEMATIC_FEASIBLE,
            {
                "vertices_evaluated": 0,
                "max_required_steer_deg": 0.0,
                "min_radius_m": None,
                "kinematically_feasible": True,
                "note": "fewer than three distinct positions; no curvature",
            },
            (),
        )
    turn = turn_metrics(
        positions, wheelbase=WHEELBASE, max_steer_rad=MAX_STEER_EFF
    )
    summary = {
        "vertices_evaluated": len(turn["vertices"]),
        "max_required_steer_deg": turn["max_required_steer_deg"],
        "min_radius_m": turn["min_radius_m"],
        "limit_radius_m": turn["limit_radius_m"],
        "max_steer_deg": turn["max_steer_deg"],
        "wheelbase_m": turn["wheelbase_m"],
        "kinematically_feasible": turn["kinematically_feasible"],
    }
    if not turn["kinematically_feasible"]:
        return (
            KINEMATIC_INFEASIBLE,
            summary,
            (
                "required_steer_exceeds_limit:"
                f"{turn['max_required_steer_deg']}>{turn['max_steer_deg']}",
            ),
        )
    return KINEMATIC_FEASIBLE, summary, ()


def assess_entry_clearance(
    trajectory: EntrySweptTrajectory,
    occupancy: RuntimeOccupancySnapshot,
    *,
    footprint: Footprint = PARKING_FOOTPRINT,
    expected_constraint_candidate_key: Optional[str] = None,
    expected_captured_at_utc: Optional[str] = None,
    expected_frame_range: Optional[tuple[int, int]] = None,
    evidence_context_issues: Sequence[str] = (),
    ego_actor_id: Optional[int] = None,
) -> EntryClearanceAssessment:
    """Assess the complete swept footprint of one candidate trajectory.

    ``occupancy`` must be the measured snapshot the sweep is evaluated
    against. No cell is promoted above its measured status; a trajectory or
    evidence that can not be attributed (identity, capture revision, frame) is
    reported ``UNKNOWN``, never ``CLEAR``.
    """

    if not isinstance(trajectory, EntrySweptTrajectory):
        raise TypeError("trajectory must be an EntrySweptTrajectory")
    if not isinstance(occupancy, RuntimeOccupancySnapshot):
        raise TypeError("occupancy must be a RuntimeOccupancySnapshot")
    if not isinstance(footprint, Footprint):
        raise TypeError("footprint must be a parking_geometry.Footprint")
    if expected_captured_at_utc is not None:
        _nonblank(expected_captured_at_utc, "expected_captured_at_utc")
    if expected_frame_range is not None and len(expected_frame_range) != 2:
        raise ValueError("expected_frame_range must be (before, after)")
    if ego_actor_id is not None and type(ego_actor_id) is not int:
        raise ValueError("ego_actor_id must be an int or None")
    context_issues = tuple(str(item) for item in evidence_context_issues)
    for item in context_issues:
        if not item.strip():
            raise ValueError("evidence_context_issues must be non-blank")

    grid = occupancy.cells
    identity_status = IDENTITY_MATCH
    identity_issues: list[str] = []
    if trajectory.scene_id != occupancy.scene_id:
        identity_status = IDENTITY_MISMATCH
        identity_issues.append("EVIDENCE_SCENE_MISMATCH")
    if (
        expected_constraint_candidate_key is not None
        and trajectory.constraint_candidate_key is not None
        and expected_constraint_candidate_key
        != trajectory.constraint_candidate_key
    ):
        identity_status = IDENTITY_MISMATCH
        identity_issues.append("CANDIDATE_IDENTITY_MISMATCH")

    revision_status = REVISION_MATCH
    revision_issues: list[str] = []
    if (
        expected_captured_at_utc is not None
        and trajectory.observation_revision != expected_captured_at_utc
    ):
        revision_status = REVISION_MISMATCH
        revision_issues.append("OBSERVATION_REVISION_MISMATCH")
    if (
        expected_frame_range is not None
        and trajectory.observation_frame is not None
    ):
        before, after = expected_frame_range
        if not before <= trajectory.observation_frame <= after:
            revision_status = REVISION_MISMATCH
            revision_issues.append("OBSERVATION_FRAME_MISMATCH")

    poses = trajectory.poses
    kinematic_status, kinematics, feasibility_issues = _kinematics(trajectory)
    poses_usable = kinematic_status != KINEMATIC_INVALID

    stage_issues: list[str] = []
    for first_stage, second_stage in zip(trajectory.stages, trajectory.stages[1:]):
        last = first_stage.poses[-1]
        start = second_stage.poses[0]
        distance = math.hypot(start[0] - last[0], start[1] - last[1])
        heading = abs(_wrap(start[2] - last[2]))
        if (
            distance > MAX_STAGE_JOIN_M + _EPS
            or heading > MAX_STAGE_JOIN_HEADING_RAD + _EPS
        ):
            stage_issues.append(
                f"stage_discontinuity:{first_stage.stage}->{second_stage.stage}:"
                f"{distance:.3f}m/{math.degrees(heading):.3f}deg"
            )
    if stage_issues:
        poses_usable = False
        kinematic_status = KINEMATIC_INVALID

    # cell -> (worst cell status rank, stages, representative grid status)
    merged: dict[tuple[int, int], dict[str, Any]] = {}
    stage_cells: dict[str, set[tuple[int, int]]] = {
        stage.stage: set() for stage in trajectory.stages
    }
    stage_pairs: dict[str, int] = {stage.stage: 0 for stage in trajectory.stages}
    stage_outside: dict[str, int] = {
        stage.stage: 0 for stage in trajectory.stages
    }
    sampled_pose_count = 0
    outside_pairs = 0
    sampling_exhausted = False
    ego_cells = (
        _ego_start_cells(footprint, grid, poses[0]) if poses else frozenset()
    )
    if poses_usable:
        stage_index = 0
        consumed = 0
        for index in range(len(poses) - 1):
            # The pair belongs to the stage of its later pose.
            while (
                stage_index < len(trajectory.stages) - 1
                and consumed + len(trajectory.stages[stage_index].poses)
                <= index + 1
            ):
                consumed += len(trajectory.stages[stage_index].poses)
                stage_index += 1
            stage_name = trajectory.stages[stage_index].stage
            steps = _substep_count(poses[index], poses[index + 1])
            stage_pairs[stage_name] += 1
            previous = poses[index]
            for step in range(1, steps + 1):
                current = _interpolate_pose(
                    poses[index], poses[index + 1], step / steps
                )
                sampled_pose_count += 1
                if sampled_pose_count > SWEEP_MAX_SAMPLED_POSES:
                    sampling_exhausted = True
                    break
                cells = _swept_pair_cells(footprint, grid, previous, current)
                if cells is None:
                    stage_outside[stage_name] += 1
                    outside_pairs += 1
                    previous = current
                    continue
                for ix, iy, status in cells:
                    key = (ix, iy)
                    stage_cells[stage_name].add(key)
                    record = merged.get(key)
                    if record is None:
                        merged[key] = {
                            "grid_status": status,
                            "stages": {stage_name},
                        }
                    else:
                        record["stages"].add(stage_name)
                        if _grid_rank(status) > _grid_rank(
                            record["grid_status"]
                        ):
                            record["grid_status"] = status
                previous = current
            if sampling_exhausted:
                break

    if sampling_exhausted:
        poses_usable = False
        kinematic_status = KINEMATIC_INVALID
        stage_issues.append("SWEEP_SAMPLING_BUDGET_EXCEEDED")

    evidence = _evidence_index(occupancy)
    cells: list[SweptCellAssessment] = []
    counts = {
        CELL_CLEAR: 0,
        CELL_BLOCKED: 0,
        CELL_UNKNOWN: 0,
        CELL_EGO_SELF: 0,
    }
    provenance_counts = {
        PROVENANCE_UNTRUSTED_CLEAR: 0,
        PROVENANCE_STALE: 0,
    }
    blocked_ids: list[str] = []
    unknown_ids: list[str] = []
    conflict_ids: list[str] = []
    for (ix, iy), record in sorted(merged.items()):
        records = evidence.get((ix, iy), ())
        cell_status, provenance, conflict = _resolve_cell(
            ix=ix,
            iy=iy,
            grid_status=record["grid_status"],
            records=records,
            run_id=occupancy.source_run_id,
            ego_cells=ego_cells,
            ego_actor_id=ego_actor_id,
        )
        ego_attribution, cell_reason = _cell_ego_attribution(
            ix=ix,
            iy=iy,
            cell_status=cell_status,
            records=records,
            ego_cells=ego_cells,
            ego_actor_id=ego_actor_id,
        )
        counts[cell_status] += 1
        if provenance in provenance_counts:
            provenance_counts[provenance] += 1
        cell_id = f"x{ix}_y{iy}"
        if cell_status == CELL_BLOCKED:
            blocked_ids.append(cell_id)
        elif cell_status == CELL_UNKNOWN:
            unknown_ids.append(cell_id)
        if conflict:
            conflict_ids.append(cell_id)
        cells.append(
            SweptCellAssessment(
                ix=ix,
                iy=iy,
                cell=cell_status,
                provenance=provenance,
                grid_status=record["grid_status"],
                conflicts=conflict,
                stages=tuple(
                    stage
                    for stage in ENTRY_STAGE_ORDER
                    if stage in record["stages"]
                ),
                run_ids=tuple(
                    sorted({str(item.run_id) for item in records})
                ),
                observation_ids=tuple(
                    sorted({str(item.observation_id) for item in records})
                ),
                evidence_timestamps_utc=tuple(
                    sorted(
                        {str(item.evidence_timestamp_utc) for item in records}
                    )
                ),
                query_ids=tuple(
                    dict.fromkeys(
                        query
                        for item in records
                        for query in (
                            tuple(item.query_ids) + tuple(item.targeted_query_ids)
                        )
                    )
                ),
                capture_statuses=tuple(
                    sorted({str(item.capture_status) for item in records})
                ),
                sources=tuple(
                    sorted({str(item.source) for item in records})
                ),
                capture_causes=tuple(
                    sorted(
                        {
                            str(item.cause)
                            for item in records
                            if item.cause is not None
                        }
                    )
                ),
                ego_attribution=ego_attribution,
                cell_reason=cell_reason,
            )
        )

    stage_results: list[StageClearance] = []
    for stage in trajectory.stages:
        stage_cell_records = [
            (cell.ix, cell.iy, cell.cell)
            for cell in cells
            if (cell.ix, cell.iy) in stage_cells[stage.stage]
        ]
        result = _stage_status(
            stage=stage.stage,
            pose_count=len(stage.poses),
            pair_count=stage_pairs[stage.stage],
            outside_pairs=stage_outside[stage.stage],
            cells=stage_cell_records,
        )
        if not poses_usable:
            result = StageClearance(
                stage=result.stage,
                status=ENTRY_CLEARANCE_INFEASIBLE,
                pose_count=result.pose_count,
                sampled_pair_count=result.sampled_pair_count,
                cell_count=result.cell_count,
                clear_cell_count=result.clear_cell_count,
                blocked_cell_count=result.blocked_cell_count,
                unknown_cell_count=result.unknown_cell_count,
                ego_self_cell_count=result.ego_self_cell_count,
                outside_coverage_pair_count=(
                    result.outside_coverage_pair_count
                ),
                blocked_cell_ids=result.blocked_cell_ids,
                unknown_cell_ids=result.unknown_cell_ids,
                reasons=result.reasons
                + ("trajectory_not_executable",),
            )
        stage_results.append(result)

    issues: list[str] = []
    issues.extend(identity_issues)
    issues.extend(revision_issues)
    issues.extend(feasibility_issues)
    issues.extend(stage_issues)
    if outside_pairs:
        issues.append(f"outside_coverage_pairs={outside_pairs}")
    if blocked_ids:
        issues.append(f"obstacle_cells={len(blocked_ids)}")
    if unknown_ids:
        issues.append(f"unknown_cells={len(unknown_ids)}")
    if counts[CELL_EGO_SELF]:
        issues.append(f"ego_self_cells={counts[CELL_EGO_SELF]}")
    if not merged:
        issues.append("no_swept_cells")

    if not poses_usable:
        status = ENTRY_CLEARANCE_INFEASIBLE
    elif kinematic_status == KINEMATIC_INFEASIBLE:
        status = ENTRY_CLEARANCE_INFEASIBLE
    elif identity_status != IDENTITY_MATCH or revision_status != REVISION_MATCH:
        status = ENTRY_CLEARANCE_UNKNOWN
    elif blocked_ids:
        status = ENTRY_CLEARANCE_BLOCKED
    elif unknown_ids or outside_pairs or not merged:
        status = ENTRY_CLEARANCE_UNKNOWN
    elif context_issues:
        # The capture context (ego/identity/temporal/floor/conflict) is not
        # fully associated; individually clear cells are not a trusted sweep.
        status = ENTRY_CLEARANCE_UNKNOWN
        issues.extend(f"EVIDENCE_CONTEXT:{item}" for item in context_issues)
    else:
        status = ENTRY_CLEARANCE_CLEAR
    # A stage can only be reported worse than the aggregate, never better.
    if status == ENTRY_CLEARANCE_CLEAR and any(
        stage.status != ENTRY_CLEARANCE_CLEAR for stage in stage_results
    ):
        status = ENTRY_CLEARANCE_UNKNOWN
        issues.append("stage_clearance_disagrees_with_aggregate")

    coverage_status = (
        COVERAGE_COMPLETE if outside_pairs == 0 else COVERAGE_INCOMPLETE
    )

    return EntryClearanceAssessment(
        status=status,
        candidate_id=trajectory.candidate_id,
        planner_candidate_id=trajectory.planner_candidate_id,
        constraint_candidate_key=trajectory.constraint_candidate_key,
        scene_id=trajectory.scene_id,
        bay_id=trajectory.bay_id,
        slot_node_id=trajectory.slot_node_id,
        observation_revision=trajectory.observation_revision,
        observation_frame=trajectory.observation_frame,
        evidence_scene_id=occupancy.scene_id,
        evidence_run_id=occupancy.source_run_id,
        evidence_captured_at_utc=occupancy.captured_at_utc,
        identity_status=identity_status,
        revision_status=revision_status,
        kinematic_status=kinematic_status,
        kinematics=kinematics,
        footprint=footprint.to_metadata(),
        sampling={
            "translation_step_m": SWEEP_TRANSLATION_STEP_M,
            "rotation_step_deg": round(
                math.degrees(SWEEP_ROTATION_STEP_RAD), 6
            ),
            "input_pose_count": len(poses),
            "sampled_pose_count": sampled_pose_count,
            "grid_step_m": grid.step_m,
            "cell_expansion_cells": 1,
        },
        coverage_status=coverage_status,
        stages=tuple(stage_results),
        cells=tuple(cells),
        intersected_cell_count=len(cells),
        clear_cell_count=counts[CELL_CLEAR],
        blocked_cell_count=counts[CELL_BLOCKED],
        unknown_cell_count=counts[CELL_UNKNOWN],
        ego_self_cell_count=counts[CELL_EGO_SELF],
        conflict_cell_count=sum(1 for item in cells if item.conflicts),
        untrusted_clear_cell_count=provenance_counts[
            PROVENANCE_UNTRUSTED_CLEAR
        ],
        stale_cell_count=provenance_counts[PROVENANCE_STALE],
        blocked_cell_ids=tuple(blocked_ids),
        unknown_cell_ids=tuple(unknown_ids),
        conflict_cell_ids=tuple(conflict_ids),
        issues=tuple(dict.fromkeys(issues)),
        trajectory_source=trajectory.source,
        evidence_refs=tuple(trajectory.evidence_refs),
    )


# --------------------------------------------------------------------------- #
# Production trajectory intake
# --------------------------------------------------------------------------- #


def _entry_stage_from_maneuver(
    maneuver: Mapping[str, Any],
    *,
    entry_start: tuple[float, float, float],
    production_route: Any,
) -> TrajectoryStage:
    """Build the ENTRY stage from a planner-selected scene maneuver.

    The maneuver is accepted only when it starts at the Entry start pose this
    trajectory uses and ends at the production route's measured final pose;
    anything else fails closed instead of being swept as a different route.
    """

    points_raw = maneuver.get("points")
    if not isinstance(points_raw, (list, tuple)) or len(points_raw) < 2:
        raise ValueError("selected Entry maneuver has no route points")
    points: list[tuple[float, float]] = []
    for item in points_raw:
        if not isinstance(item, (list, tuple)) or len(item) != 2:
            raise ValueError("selected Entry maneuver points must be (x, y)")
        x = _finite(item[0], "maneuver point x")
        y = _finite(item[1], "maneuver point y")
        if points and math.hypot(x - points[-1][0], y - points[-1][1]) <= 1e-9:
            continue
        points.append((x, y))
    if len(points) < 2:
        raise ValueError("selected Entry maneuver has no distinct points")
    recorded_hash = maneuver.get("geometry_hash")
    if recorded_hash is None or not str(recorded_hash).strip():
        # Verification is mandatory: a record without a recorded identity can
        # not be confirmed as the planned maneuver, so it fails closed rather
        # than being swept unverified.
        raise ValueError(
            "selected Entry maneuver has no recorded geometry hash"
        )
    # The planner hashes the maneuver identity (direction included); grounding
    # re-derives it from the selected record so an altered record can never be
    # swept as the planned trajectory. A record that cannot even be re-hashed
    # is unverifiable and is refused.
    try:
        recomputed_hash = maneuver_record_geometry_hash(maneuver)
    except (TypeError, ValueError) as error:
        raise ValueError(
            "selected Entry maneuver geometry hash can not be verified"
        ) from error
    if recomputed_hash != str(recorded_hash):
        raise ValueError(
            "selected Entry maneuver geometry hash does not match its "
            "recorded identity"
        )
    start_pose = maneuver.get("start_pose")
    if not isinstance(start_pose, Mapping):
        raise ValueError("selected Entry maneuver has no start pose")
    start_x = _finite(start_pose.get("x_m"), "maneuver start x")
    start_y = _finite(start_pose.get("y_m"), "maneuver start y")
    start_yaw = _finite(start_pose.get("yaw_rad"), "maneuver start yaw")
    if (
        math.hypot(start_x - entry_start[0], start_y - entry_start[1]) > 1e-6
        or abs(_wrap(start_yaw - entry_start[2])) > 1e-6
    ):
        raise ValueError(
            "selected Entry maneuver does not start at the predicted Entry "
            "start pose"
        )
    target_x, target_y = production_route.target_pose
    if (
        math.hypot(points[-1][0] - float(target_x), points[-1][1] - float(target_y))
        > 1e-6
    ):
        raise ValueError(
            "selected Entry maneuver does not end at the production final pose"
        )
    terminal_heading = float(production_route.target_heading_rad)
    poses_raw = maneuver.get("poses")
    if poses_raw is not None:
        poses = _directed_poses(
            poses_raw,
            direction_sections=maneuver.get("direction_sections"),
            entry_start=entry_start,
            terminal_pose=(
                float(production_route.target_pose[0]),
                float(production_route.target_pose[1]),
                terminal_heading,
            ),
            reference_points=points,
        )
    else:
        motion = [
            str(item)
            for item in (maneuver.get("motion_directions") or ())
        ]
        if any(item != "FORWARD" for item in motion):
            # A gear sequence can not be reconstructed from points alone.
            raise ValueError(
                "selected Entry maneuver has no directed poses for a "
                "non-forward gear sequence"
            )
        cumulative = cumulative_lengths(points)
        total = float(cumulative[-1])
        stations = [
            min(total, index * ENTRY_STEP_M)
            for index in range(int(total / ENTRY_STEP_M) + 1)
        ]
        if stations[-1] < total - 1e-9:
            stations.append(total)
        poses = tuple(
            _pose_at(points, cumulative, station, terminal_heading)
            for station in stations
        )
    maneuver_id = str(maneuver.get("maneuver_id") or "ENTRY_MANEUVER")
    strategy = str(maneuver.get("strategy") or "")
    return TrajectoryStage(
        stage=ENTRY_STAGE_ENTRY,
        poses=poses,
        source=(
            f"scene-derived Entry maneuver {maneuver_id}"
            + (f" ({strategy})" if strategy else "")
        ),
        path_points=tuple(points),
    )


def _directed_poses(
    poses_raw: Sequence[Any],
    *,
    direction_sections: Optional[Sequence[Any]],
    entry_start: tuple[float, float, float],
    terminal_pose: tuple[float, float, float],
    reference_points: Sequence[Sequence[float]],
) -> tuple[tuple[float, float, float], ...]:
    """Validate a planner-selected directed pose sequence (vehicle yaw).

    Every pose keeps the vehicle heading, so a reverse section is represented
    by poses whose yaw differs from the motion bearing by pi. The declared
    direction sections must cover the sequence and agree with the actual
    motion; a direction that contradicts the geometry fails closed.
    """

    if not isinstance(poses_raw, (list, tuple)) or len(poses_raw) < 2:
        raise ValueError("selected Entry maneuver directed poses are invalid")
    poses: list[tuple[float, float, float]] = []
    for item in poses_raw:
        if not isinstance(item, (list, tuple)) or len(item) != 3:
            raise ValueError("directed poses must be (x, y, yaw)")
        poses.append(
            (
                _finite(item[0], "directed pose x"),
                _finite(item[1], "directed pose y"),
                _finite(item[2], "directed pose yaw"),
            )
        )
    if (
        math.hypot(poses[0][0] - entry_start[0], poses[0][1] - entry_start[1])
        > 1e-6
        or abs(_wrap(poses[0][2] - entry_start[2])) > 1e-6
    ):
        raise ValueError(
            "selected Entry maneuver does not start at the predicted Entry "
            "start pose"
        )
    if (
        math.hypot(
            poses[-1][0] - terminal_pose[0], poses[-1][1] - terminal_pose[1]
        )
        > 1e-6
        or abs(_wrap(poses[-1][2] - terminal_pose[2])) > 1e-6
    ):
        raise ValueError(
            "selected Entry maneuver does not end at the production final pose"
        )
    for first, second in zip(poses, poses[1:]):
        distance = math.hypot(second[0] - first[0], second[1] - first[1])
        if distance > MAX_INPUT_STEP_M + _EPS:
            raise ValueError("selected Entry maneuver pose gap is too large")
        heading = abs(_wrap(second[2] - first[2]))
        if heading > MAX_INPUT_HEADING_STEP_RAD + _EPS:
            raise ValueError(
                "selected Entry maneuver heading gap is too large"
            )
    # The sampled poses must stay on the same geometry the planner recorded.
    for pose in poses:
        deviation = min(
            point_to_segment_distance(
                pose[0],
                pose[1],
                reference_points[index - 1][0],
                reference_points[index - 1][1],
                reference_points[index][0],
                reference_points[index][1],
            )
            for index in range(1, len(reference_points))
        )
        if deviation > 0.20:
            raise ValueError(
                "selected Entry maneuver pose is off its recorded geometry"
            )
    sections = list(direction_sections or ())
    if not sections:
        raise ValueError(
            "selected Entry maneuver needs explicit direction sections"
        )
    expected = 0
    directions: list[str] = []
    for section in sections:
        if not isinstance(section, Mapping):
            raise ValueError("direction section must be a mapping")
        start = section.get("start_index")
        end = section.get("end_index")
        direction = str(section.get("direction") or "")
        if type(start) is not int or type(end) is not int:
            raise ValueError("direction section indices must be ints")
        if start != expected or end < start:
            raise ValueError("direction sections are not contiguous")
        if direction not in ("FORWARD", "REVERSE"):
            raise ValueError(f"unknown maneuver direction {direction!r}")
        directions.extend([direction] * (end - start + 1))
        expected = end + 1
    if expected != len(poses):
        raise ValueError("direction sections do not cover the pose sequence")
    for index, (first, second) in enumerate(zip(poses, poses[1:])):
        dx = second[0] - first[0]
        dy = second[1] - first[1]
        if math.hypot(dx, dy) <= 1e-9:
            continue
        bearing = math.atan2(dy, dx)
        # Each sampled pose carries the gear that produced it, so the segment
        # from pose ``index`` to ``index + 1`` is driven under the *later*
        # pose's direction. At a cusp the earlier pose still carries the
        # incoming gear while the segment past it belongs to the new gear;
        # reading ``directions[index]`` would extend the previous gear across
        # the cusp and reject a legal Forward -> Cusp -> Reverse trajectory.
        direction = directions[index + 1]
        expected_yaw = (
            bearing if direction == "FORWARD" else _wrap(bearing + math.pi)
        )
        if abs(_wrap(second[2] - expected_yaw)) > 0.25:
            raise ValueError(
                "selected Entry maneuver direction contradicts its geometry"
            )
    return tuple(poses)


def entry_trajectory_from_entry_route(
    route: Any,
    *,
    candidate_id: str,
    planner_candidate_id: str,
    scene_id: str,
    observation_revision: str,
    observation_frame: Optional[int],
    source: Optional[str] = None,
    evidence_refs: Sequence[str] = (),
    constraint_candidate_key: Optional[str] = None,
    bay_id: Optional[str] = None,
    slot_node_id: Optional[str] = None,
) -> EntrySweptTrajectory:
    """Wrap one production ``EntryRoute`` as an ENTRY-only trajectory."""

    for attribute in ("points", "cumulative", "target_heading_rad", "bay_id", "slot_node_id"):
        if not hasattr(route, attribute):
            raise ValueError(f"route is missing {attribute!r}")
    start_yaw = float(route.start_pose[2]) if hasattr(route, "start_pose") else None
    positions = [
        min(float(route.cumulative[-1]), step * ENTRY_STEP_M)
        for step in range(int(math.floor(float(route.cumulative[-1]) / ENTRY_STEP_M)) + 1)
    ]
    if not positions or positions[-1] < float(route.cumulative[-1]) - 1e-9:
        positions.append(float(route.cumulative[-1]))
    poses: list[tuple[float, float, float]] = []
    for index, s in enumerate(positions):
        x, y, yaw = _pose_at(
            route.points, route.cumulative, s, float(route.target_heading_rad)
        )
        if index == 0 and start_yaw is not None:
            yaw = start_yaw
        poses.append((float(x), float(y), float(yaw)))
    return EntrySweptTrajectory(
        candidate_id=candidate_id,
        planner_candidate_id=planner_candidate_id,
        scene_id=scene_id,
        bay_id=bay_id or str(route.bay_id),
        slot_node_id=slot_node_id or str(route.slot_node_id),
        observation_revision=observation_revision,
        observation_frame=observation_frame,
        source=(
            source
            or "vln.carla.entry_scene production Entry route "
            f"{route.route_id}"
        ),
        stages=(
            TrajectoryStage(
                stage=ENTRY_STAGE_ENTRY,
                poses=tuple(poses),
                source=f"production Entry route {route.route_id}",
                path_points=tuple(
                    (float(point[0]), float(point[1]))
                    for point in route.points
                ),
            ),
        ),
        evidence_refs=tuple(evidence_refs)
        or (f"entry_route:{route.route_id}",),
        constraint_candidate_key=constraint_candidate_key,
    )


def entry_trajectory_from_joint_candidate(
    selected: Any,
    target: Any,
    *,
    plan_target_id: Optional[str] = None,
    plan_status: Optional[str] = None,
    scene_id: str,
    observation_revision: str,
    observation_frame: Optional[int],
    task_id: str,
    evidence_refs: Sequence[str] = (),
    constraint_candidate_key: Optional[str] = None,
) -> EntrySweptTrajectory:
    """Build the swept trajectory of one planner-generated joint candidate.

    The APPROACH stage is the candidate's own ``connector["path"]`` execution
    poses (the same list the fixed-route execution consumes). The ALIGNMENT
    stage is the bounded correction from the connector end to the production
    Entry start pose (only when it is not already inside the acceptance
    envelope). The ENTRY stage is the production Entry route rebuilt from the
    measured target geometry with the same builder the Entry audit uses.

    ``plan_target_id`` is the plan's target, when the caller has one; a
    mismatch with the measured target fails closed.
    """

    if selected is None:
        raise ValueError("joint candidate is missing")
    target_bay_id = str(getattr(target, "bay_id", "") or "")
    if plan_target_id is not None and str(plan_target_id) != target_bay_id:
        raise ValueError(
            f"joint plan target {plan_target_id!r} does not match the measured "
            f"target {target_bay_id!r}"
        )
    connector = getattr(selected, "connector", None) or {}
    raw_path = connector.get("path") or ()
    connector_poses = tuple(
        _pose(value, "connector path pose") for value in raw_path
    )
    if len(connector_poses) < 2:
        raise ValueError("joint candidate has no connector execution path")
    staging = getattr(selected, "staging_pose", None) or {}
    staging_pose = (
        _finite(staging["x"], "staging x"),
        _finite(staging["y"], "staging y"),
        _finite(staging["yaw_rad"], "staging yaw_rad"),
    )
    connector_end_pose = connector_poses[-1]
    if (
        math.hypot(
            connector_end_pose[0] - staging_pose[0],
            connector_end_pose[1] - staging_pose[1],
        )
        > 0.10
        or abs(_wrap(connector_end_pose[2] - staging_pose[2]))
        > math.radians(2.0)
    ):
        raise ValueError(
            "connector execution path does not end at the candidate's "
            "staging pose"
        )
    alignment = getattr(selected, "alignment", None) or {}
    alignment_status = str(alignment.get("status") or "")
    bay_id = str(getattr(target, "bay_id", "") or "")
    slot_node_id = str(getattr(target, "slot_node_id", "") or "")
    builder = ENTRY_ROUTE_BUILDERS.get((bay_id, slot_node_id))
    if builder is None:
        raise ValueError(
            f"no production Entry route for {bay_id}/{slot_node_id}"
        )
    reference_xy = getattr(target, "reference_xy", None)
    reference_heading = getattr(target, "reference_heading_rad", None)
    if reference_xy is None or reference_heading is None:
        raise ValueError("target has no alignment reference pose")
    if alignment_status == "ALREADY_ALIGNED":
        entry_start = staging_pose
    else:
        entry_start = (
            float(reference_xy[0]),
            float(reference_xy[1]),
            float(reference_heading),
        )
    route, _audit = builder(
        task_id=task_id,
        actual_pose=entry_start,
        obstacle_points=tuple(getattr(target, "obstacle_points", ()) or ()),
        tolerances=EntryTolerances(),
        budget=EntryBudget(),
    )
    entry_trajectory = entry_trajectory_from_entry_route(
        route,
        candidate_id=str(getattr(selected, "candidate_id", "")),
        planner_candidate_id=str(getattr(selected, "candidate_id", "")),
        scene_id=scene_id,
        observation_revision=observation_revision,
        observation_frame=observation_frame,
        source=(
            "vln.carla.joint_parking selected connector path + production "
            "Entry route"
        ),
        evidence_refs=tuple(evidence_refs),
        constraint_candidate_key=constraint_candidate_key,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
    )
    connector_end = connector_poses[-1]
    join_distance = math.hypot(
        entry_start[0] - connector_end[0], entry_start[1] - connector_end[1]
    )
    join_heading = abs(_wrap(entry_start[2] - connector_end[2]))
    stages: list[TrajectoryStage] = [
        TrajectoryStage(
            stage=ENTRY_STAGE_APPROACH,
            poses=connector_poses,
            source="joint candidate connector execution path",
            path_points=tuple(
                (pose[0], pose[1]) for pose in connector_poses
            ),
        )
    ]
    if join_distance > 1e-2 or join_heading > math.radians(0.5):
        stages.append(
            TrajectoryStage(
                stage=ENTRY_STAGE_ALIGNMENT,
                poses=(connector_end, entry_start),
                source=(
                    "bounded Alignment correction to the production Entry "
                    f"start pose ({alignment_status or 'NOT_EVALUATED'})"
                ),
                path_points=(
                    (connector_end[0], connector_end[1]),
                    (entry_start[0], entry_start[1]),
                ),
            )
        )
    maneuver = None
    candidate_entry = getattr(selected, "entry", None)
    if isinstance(candidate_entry, Mapping):
        candidate_maneuver = candidate_entry.get("selected_maneuver")
        if isinstance(candidate_maneuver, Mapping):
            maneuver = candidate_maneuver
    if maneuver is not None:
        # CAP-15-07-02B: sweep the planner-selected scene-derived maneuver
        # instead of rebuilding the single profile route.
        stages.append(
            _entry_stage_from_maneuver(
                maneuver,
                entry_start=entry_start,
                production_route=route,
            )
        )
    else:
        stages.extend(entry_trajectory.stages)
    return EntrySweptTrajectory(
        candidate_id=entry_trajectory.candidate_id,
        planner_candidate_id=entry_trajectory.planner_candidate_id,
        scene_id=scene_id,
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        observation_revision=observation_revision,
        observation_frame=observation_frame,
        source=(
            "joint candidate connector path + production Entry route; "
            f"plan status {plan_status or 'UNKNOWN'}"
        ),
        stages=tuple(stages),
        evidence_refs=tuple(evidence_refs),
        constraint_candidate_key=constraint_candidate_key,
    )


def entry_trajectory_from_joint_plan(
    plan: Any,
    target: Any,
    *,
    scene_id: str,
    observation_revision: str,
    observation_frame: Optional[int],
    task_id: str,
    evidence_refs: Sequence[str],
    constraint_candidate_key: Optional[str] = None,
) -> EntrySweptTrajectory:
    """Selected-candidate wrapper around the candidate trajectory builder."""

    selected = getattr(plan, "selected", None)
    if selected is None:
        raise ValueError("joint plan has no selected candidate")
    return entry_trajectory_from_joint_candidate(
        selected,
        target,
        plan_target_id=getattr(plan, "target_id", None),
        plan_status=getattr(plan, "status", None),
        scene_id=scene_id,
        observation_revision=observation_revision,
        observation_frame=observation_frame,
        task_id=task_id,
        evidence_refs=evidence_refs,
        constraint_candidate_key=constraint_candidate_key,
    )
