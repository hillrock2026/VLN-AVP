"""CAP-15-02-03: measured scene geometry -> existing Joint Planner.

The chain implemented here is explicitly an extension of the existing planner,
not a second one:

``LiveBayGeometryResult`` (CAP-15-02-01/02)
    -> ``BayGeometry`` / ``MeasuredEntryFace`` / ``DirectionalUsableRegion`` /
       ``DerivedSlot`` / ``EntryPlan`` / ``EntryCandidate`` / ``AlignmentTarget``
    -> :class:`SceneDerivedPlanningInput` (measured ``SearchInputs``)
    -> :func:`vln.carla.joint_parking.plan_joint_scene`
       (the unchanged connector / Alignment / Entry chain)
    -> :class:`SceneDerivedParkingPlan`

What the planning input actually feeds into candidate generation:

* connector search start: the measured vehicle start pose;
* connector target and staging poses: the measured Entry mouth,
  ``EntryCandidate.standoffs_m`` / ``lateral_offsets_m`` and
  ``EntryCandidate.alignment_region`` (no bay profile, no preset route);
* boundary feasibility: the measured wheel stops and the measured collision
  back boundary are hard connector constraints, exactly like the production
  contract; the other measured boundaries constrain the bay polygon, the
  directional region and the Entry route audit. Painted / visual-unverified
  lines are never promoted to physical obstacles, and a measured beam line is
  not turned into a continuous wall;
* occupancy feasibility: the measured occupancy grid (KNOWN / UNKNOWN / OUTSIDE);
* downstream feasibility: the production ``evaluate_entry_pose`` audit bound to
  the same measured bay and grid.

Evidence state is never upgraded here. ``UNKNOWN``, ``CONFLICT`` and
``PARTIAL`` stay as they are, and a candidate is only
``production_executable`` when the measured geometry is verified, the Entry
face and directional region are production-ready and the joint plan selected a
candidate. In particular ``DirectionalUsableRegion.production_ready`` is
``False`` in the current code base, so this entry cannot report an executable
production candidate yet; it reports the geometric chain and the pending
evidence separately.

Nothing here imports CARLA, starts a session, moves a vehicle or changes a
production threshold.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from typing import Any, Mapping, Optional, Sequence

from vln.carla.directional_usability import DirectionalUsableRegion
from vln.carla.joint_parking import (
    JointParkingPlan,
    JointPlanningStatus,
    VehicleStartPose,
    plan_joint_scene,
    require_valid_vehicle_start,
)
from vln.carla.live_bay_geometry import LiveBayGeometryResult
from vln.carla.north_strip_approach_feasibility import ApproachStart
from vln.carla.north_strip_w6_reassessment import Boundary, Obstacle, W6Inputs
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_approach_planning import (
    HANDOFF_STAGING_ENTRY,
    ApproachScene,
)
from vln.carla.scene_target_geometry import (
    SLOT_GEOMETRY_MEASURED,
    SLOT_OCCUPANCY_CLEAR,
    DerivedSlot,
    build_slot_entry_handoff,
    slot_wheel_stop_polygon,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    BOUNDARY_VISUAL_UNVERIFIED,
    GEOMETRY_STATUS_PRODUCTION,
    BayGeometry,
    BoundarySpec,
    EntryCandidate,
    EntryPlan,
    build_alignment_target,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.carla.target_slot_usability import AxisAlignedRegion

__all__ = [
    "INPUT_BLOCKED",
    "INPUT_READY",
    "STATUS_BLOCKED",
    "STATUS_CANDIDATES_ONLY",
    "STATUS_CONNECTOR_GEOMETRIC_ONLY",
    "STATUS_ENTRY_REJECTED",
    "STATUS_EVIDENCE_PENDING",
    "STATUS_NO_CANDIDATES",
    "STATUS_PRODUCTION_EXECUTABLE",
    "SceneDerivedParkingPlan",
    "SceneDerivedPlanningInput",
    "build_scene_derived_planning_input",
    "plan_scene_derived_parking",
    "vehicle_start_from_scene_inputs",
]

INPUT_READY = "READY"
INPUT_BLOCKED = "BLOCKED"

#: Planning outcome vocabulary. Each value states how far the existing chain
#: got; only the last one is a production-executable parking candidate.
STATUS_BLOCKED = "BLOCKED_INPUT_NOT_PLANNABLE"
STATUS_NO_CANDIDATES = "NO_CONNECTOR_CANDIDATES"
STATUS_CANDIDATES_ONLY = "CANDIDATES_GENERATED_CONNECTOR_INFEASIBLE"
STATUS_CONNECTOR_GEOMETRIC_ONLY = "CONNECTOR_GEOMETRIC_ALIGNMENT_NOT_CONFIRMED"
STATUS_ENTRY_REJECTED = "ALIGNMENT_CONFIRMED_ENTRY_REJECTED"
STATUS_EVIDENCE_PENDING = "GEOMETRIC_CHAIN_OK_EVIDENCE_PENDING"
STATUS_PRODUCTION_EXECUTABLE = "PRODUCTION_EXECUTABLE"

_EPS = 1e-9


def _start_pose(
    start: ApproachStart,
    *,
    captured_at_utc: Optional[str] = None,
) -> VehicleStartPose:
    """Convert a measured corridor start record into a planning start pose."""

    return VehicleStartPose(
        x=float(start.x),
        y=float(start.y),
        z=0.0,
        yaw_rad=float(start.yaw_rad),
        speed_mps=0.0,
        source=str(start.source),
        captured_at_utc=captured_at_utc or datetime.now(timezone.utc).isoformat(),
    )


def vehicle_start_from_scene_inputs(
    inputs: SearchInputs,
    *,
    captured_at_utc: Optional[str] = None,
) -> VehicleStartPose:
    """Start pose from the measured ``SearchInputs.w6.start`` record.

    The corridor scene already carries the recorded start pose. It is used
    verbatim; no spawn pose is fabricated.
    """

    if not isinstance(inputs, SearchInputs):
        raise TypeError("inputs must be a SearchInputs")
    start = inputs.w6.start
    if not isinstance(start, ApproachStart):
        raise ValueError("SearchInputs.w6.start must be an ApproachStart record")
    return _start_pose(start, captured_at_utc=captured_at_utc)


def _boundary_midpoint(boundary: BoundarySpec) -> tuple[float, float]:
    return (
        0.5 * (boundary.start[0] + boundary.end[0]),
        0.5 * (boundary.start[1] + boundary.end[1]),
    )


def _unit(dx: float, dy: float) -> tuple[float, float]:
    length = math.hypot(dx, dy)
    if length <= _EPS:
        raise ValueError("cannot normalise a zero-length segment")
    return (dx / length, dy / length)


def _dot(a: tuple[float, float], b: tuple[float, float]) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _polygon_edges(
    polygon: Sequence[Sequence[float]],
) -> tuple[tuple[tuple[float, float], tuple[float, float]], ...]:
    points = tuple((float(x), float(y)) for x, y in polygon)
    return tuple(
        (points[index], points[(index + 1) % len(points)])
        for index in range(len(points))
    )


def _back_collision_boundary(
    bay: BayGeometry,
    mouth_xy: tuple[float, float],
) -> Optional[BoundarySpec]:
    """The measured collision wall that closes the end opposite the mouth."""

    forward = bay.forward
    lateral = bay.lateral
    lateral_extent = max(
        abs(_dot((point[0] - bay.center_xy[0], point[1] - bay.center_xy[1]), lateral))
        for point in bay.slot_polygon
    )
    candidates: list[tuple[float, BoundarySpec]] = []
    for boundary in bay.boundary_segments:
        if boundary.kind != BOUNDARY_COLLISION:
            continue
        try:
            axis = _unit(
                boundary.end[0] - boundary.start[0],
                boundary.end[1] - boundary.start[1],
            )
        except ValueError:
            continue
        # A back wall is roughly perpendicular to the bay axis; a side wall is
        # parallel to it and must not be mistaken for the end wall.
        if abs(_dot(axis, forward)) > 0.3:
            continue
        midpoint = _boundary_midpoint(boundary)
        lateral_offset = abs(
            _dot(
                (
                    midpoint[0] - bay.center_xy[0],
                    midpoint[1] - bay.center_xy[1],
                ),
                lateral,
            )
        )
        if lateral_offset > lateral_extent + 0.25:
            continue
        projection = _dot(
            (midpoint[0] - mouth_xy[0], midpoint[1] - mouth_xy[1]), forward
        )
        candidates.append((projection, boundary))
    if not candidates:
        return None
    return max(candidates, key=lambda item: item[0])[1]


def _polygon_back_edge(
    bay: BayGeometry,
    mouth_xy: tuple[float, float],
) -> tuple[tuple[float, float], tuple[float, float]]:
    forward = bay.forward
    return max(
        _polygon_edges(bay.slot_polygon),
        key=lambda edge: _dot(
            (
                0.5 * (edge[0][0] + edge[1][0]) - mouth_xy[0],
                0.5 * (edge[0][1] + edge[1][1]) - mouth_xy[1],
            ),
            forward,
        ),
    )


def _side_line(
    bay: BayGeometry,
    *,
    excluded_ids: Sequence[str],
) -> Optional[BoundarySpec]:
    """A measured side line for reporting (never a hard physical barrier)."""

    forward = bay.forward
    best: Optional[BoundarySpec] = None
    best_length = 0.0
    for boundary in bay.boundary_segments:
        if boundary.edge_id in excluded_ids:
            continue
        try:
            axis = _unit(
                boundary.end[0] - boundary.start[0],
                boundary.end[1] - boundary.start[1],
            )
        except ValueError:
            continue
        if abs(_dot(axis, forward)) < 0.9:
            continue
        length = math.dist(boundary.start, boundary.end)
        if length > best_length:
            best_length = length
            best = boundary
    return best


def _build_scene_search_inputs(
    bay: BayGeometry,
    slot: DerivedSlot,
    candidate: EntryCandidate,
    start: VehicleStartPose,
    cells: CellGrid,
    *,
    known_obstacles: Sequence[Obstacle],
    unknown_obstacles: Sequence[Obstacle],
    evidence_dir: str,
    corridor_geometry: Optional[Mapping[str, Any]],
    source_hashes: Optional[Mapping[str, str]],
) -> tuple[SearchInputs, dict]:
    """Measured geometry -> the production ``SearchInputs`` contract."""

    tolerance = bay.tolerances
    mouth_xy = candidate.direction.mouth_xy
    back = _back_collision_boundary(bay, mouth_xy)
    back_edge = _polygon_back_edge(bay, mouth_xy)
    if back is not None:
        back_wall = Boundary(
            boundary_id=f"scene_back_collision:{back.edge_id}",
            source=back.source,
            start=back.start,
            end=back.end,
            required_clearance_m=tolerance.obstacle_clearance_m,
            is_collision_boundary=True,
            note="measured collision boundary closing the end opposite the mouth",
        )
    else:
        back_wall = Boundary(
            boundary_id="scene_polygon_back_edge",
            source="slot polygon back edge (no measured collision back boundary)",
            start=back_edge[0],
            end=back_edge[1],
            required_clearance_m=0.0,
            is_collision_boundary=False,
            note=(
                "conservative fallback: the back limit is the measured slot "
                "polygon edge, not a verified collision wall"
            ),
        )
    side = _side_line(
        bay, excluded_ids=(back.edge_id,) if back is not None else ()
    )
    if side is not None:
        south_line = Boundary(
            boundary_id=f"scene_side:{side.edge_id}",
            source=side.source,
            start=side.start,
            end=side.end,
            required_clearance_m=0.0,
            is_collision_boundary=side.kind == BOUNDARY_COLLISION,
            note=f"measured side line, kind={side.kind}; not a hard barrier",
        )
    else:
        south_line = back_wall
    mouth_boundary = candidate.direction.boundary
    if mouth_boundary is not None:
        east_visual = Boundary(
            boundary_id=f"scene_mouth:{mouth_boundary.edge_id}",
            source=mouth_boundary.source,
            start=mouth_boundary.start,
            end=mouth_boundary.end,
            required_clearance_m=0.0,
            is_collision_boundary=mouth_boundary.kind == BOUNDARY_COLLISION,
            note=f"measured mouth line, kind={mouth_boundary.kind}",
        )
    else:
        east_visual = Boundary(
            boundary_id="scene_mouth_polygon_edge",
            source="slot polygon mouth edge (no measured mouth segment)",
            start=slot.mouth_segment[0],
            end=slot.mouth_segment[1],
            required_clearance_m=0.0,
            is_collision_boundary=False,
            note="measured slot polygon mouth edge; Entry direction stays unresolved",
        )

    # The production evaluator enforces exactly two measured bay boundaries in
    # the connector stage: the back wall and the wheel stop. Other measured
    # collision segments (columns/beams) are reported, not turned into a
    # continuous barrier: the north-strip evidence explicitly shows a measured
    # beam line that is not a wall, and a full-line AABB would over-constrain
    # the connector. The bay polygon still constrains the Entry route and the
    # directional region, so side geometry is not dropped.
    w6 = W6Inputs(
        evidence_dir=evidence_dir,
        start=ApproachStart(
            start_id="scene_derived_start",
            x=start.x,
            y=start.y,
            yaw_rad=start.yaw_rad,
            source=start.source,
            description=(
                "measured vehicle start pose"
                + (f" (frame {start.frame})" if start.frame is not None else "")
            ),
        ),
        endpoints=(),
        known_obstacles=tuple(known_obstacles),
        unknown_obstacles=tuple(unknown_obstacles),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=(float(candidate.reference_xy[0]), float(candidate.reference_xy[1])),
        target_heading_rad=float(candidate.direction.entry_heading_rad),
        edge_y_m=float(0.5 * (slot.mouth_segment[0][1] + slot.mouth_segment[1][1])),
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=back_wall,
        south_line=south_line,
        east_visual_boundary=east_visual,
        wheel_stop_polygon=slot_wheel_stop_polygon(bay),
        footprint=bay.footprint,
        tolerances=tolerance,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note=(
            "scene-derived planning input: the connector start, target, wheel "
            "stop, back wall and collision barriers come from the measured bay"
        ),
    )
    bounds = cells.coverage_bounds
    inputs = SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry=dict(corridor_geometry or {}),
        source_hashes=dict(source_hashes or {}),
        center_region=AxisAlignedRegion(*candidate.alignment_region),
        usable_region=AxisAlignedRegion(*bounds),
    )
    constraints = {
        "start_pose": start.to_metadata(),
        "target_reference_xy_m": [
            round(float(candidate.reference_xy[0]), 6),
            round(float(candidate.reference_xy[1]), 6),
        ],
        "target_heading_deg": round(
            math.degrees(candidate.direction.entry_heading_rad), 6
        ),
        "wheel_stop_polygon": [
            [round(x, 6), round(y, 6)] for x, y in slot_wheel_stop_polygon(bay)
        ],
        "back_boundary": back_wall.to_metadata(),
        "side_line": south_line.to_metadata(),
        "mouth_line": east_visual.to_metadata(),
        "measured_collision_boundaries": [
            item.to_metadata()
            for item in bay.boundary_segments
            if item.kind == BOUNDARY_COLLISION
        ],
        "hard_connector_constraints": [
            "west_wall(measured back collision boundary or polygon back edge)",
            "wheel_stop_polygon(measured wheel stops)",
            "known_obstacles(measured body-height objects)",
            "occupancy_grid(KNOWN/UNKNOWN/OUTSIDE)",
        ],
        "painted_or_visual_boundaries": [
            item.to_metadata()
            for item in bay.boundary_segments
            if item.kind in (BOUNDARY_PAINTED, BOUNDARY_VISUAL_UNVERIFIED)
        ],
        "known_obstacle_count": len(w6.known_obstacles),
        "unknown_obstacle_count": len(w6.unknown_obstacles),
        "occupancy_cells": {
            "coverage_xy_m": [round(value, 6) for value in bounds],
            "cell_count": len(cells.statuses),
        },
        "alignment_region_m": [round(float(value), 6) for value in candidate.alignment_region],
        "legacy_axis_aligned_usability_diagnostics": [
            item
            for item in bay.unresolved
            if item.startswith("usable_region_assessment_failed:")
        ],
        "usability_assessment_authority": (
            "directional_region"
            if candidate.direction.direction_id
            in (slot.evidence.get("directional_region_statuses") or {})
            else "legacy_axis_aligned"
        ),
    }
    return inputs, constraints


def _production_blockers(
    geometry: LiveBayGeometryResult,
    bay: BayGeometry,
    slot: DerivedSlot,
    candidate: EntryCandidate,
    face_by_id: Mapping[str, Any],
    region_by_id: Mapping[str, DirectionalUsableRegion],
) -> tuple[str, ...]:
    """Every reason the input cannot be a production-executable parking target."""

    blockers: list[str] = []
    if not bay.verified_boundary:
        blockers.append("bay_boundary_not_verified")
    if slot.geometry_status != SLOT_GEOMETRY_MEASURED:
        blockers.append(f"slot_geometry_status:{slot.geometry_status}")
    if slot.occupancy_status != SLOT_OCCUPANCY_CLEAR:
        blockers.append(f"slot_occupancy_status:{slot.occupancy_status}")
    if candidate.geometry_status != GEOMETRY_STATUS_PRODUCTION:
        blockers.append(f"entry_geometry_status:{candidate.geometry_status}")
    face = face_by_id.get(candidate.direction.direction_id)
    if face is None:
        blockers.append("entry_face_missing_from_measured_plan")
    elif getattr(face, "unverified", True):
        blockers.append("entry_face_unverified")
    region = region_by_id.get(candidate.direction.direction_id)
    if region is None:
        blockers.append("directional_region_missing")
    else:
        if not region.production_ready:
            blockers.append("directional_region_not_production_ready")
        if region.status != "FEASIBLE_CANDIDATE":
            blockers.append(f"directional_region_status:{region.status}")
        for constraint_id in region.unverified_constraint_ids:
            blockers.append(f"unverified_boundary_constraint:{constraint_id}")
    for unresolved in bay.unresolved:
        # The legacy axis-aligned usability assessment is a diagnostic when a
        # directional usability assessment exists for this candidate. The
        # directional region and its own blockers are authoritative; the
        # legacy diagnostic stays in bay.unresolved / planning-input evidence.
        if (
            unresolved.startswith("usable_region_assessment_failed:")
            and region is not None
        ):
            continue
        blockers.append(f"bay_geometry_unresolved:{unresolved}")
    if not geometry.production_eligible:
        blockers.append("live_geometry_not_production_eligible")
    return tuple(dict.fromkeys(blockers))


@dataclass(frozen=True)
class SceneDerivedPlanningInput:
    """One measured-scene planning input with its evidence state preserved."""

    scene_id: str
    bay_id: str
    slot_node_id: str
    status: str
    start: VehicleStartPose
    bay: Optional[BayGeometry] = None
    slot: Optional[DerivedSlot] = None
    entry_plan: Optional[EntryPlan] = None
    entry_candidate: Optional[EntryCandidate] = None
    entry_faces: tuple[Any, ...] = ()
    directional_regions: tuple[DirectionalUsableRegion, ...] = ()
    alignment_target: Any = None
    inputs: Optional[SearchInputs] = None
    constraints: Mapping[str, Any] = field(default_factory=dict)
    production_ready: bool = False
    production_blockers: tuple[str, ...] = ()
    unresolved: tuple[str, ...] = ()
    evidence: Mapping[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if self.status not in (INPUT_READY, INPUT_BLOCKED):
            raise ValueError(f"unknown planning input status {self.status!r}")
        if not self.scene_id.strip():
            raise ValueError("scene_id must be non-blank")
        if not isinstance(self.start, VehicleStartPose):
            raise ValueError("start must be a VehicleStartPose")
        if self.status == INPUT_READY:
            for name in ("bay", "slot", "entry_candidate", "alignment_target", "inputs"):
                if getattr(self, name) is None:
                    raise ValueError(
                        f"a READY planning input requires {name}"
                    )
        if self.production_ready and self.production_blockers:
            raise ValueError(
                "a production-ready input cannot carry production blockers"
            )

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.scene_derived_planning_input.v1",
            "scene_id": self.scene_id,
            "bay_id": self.bay_id,
            "slot_node_id": self.slot_node_id,
            "status": self.status,
            "start_pose": self.start.to_metadata(),
            "production_ready": self.production_ready,
            "production_blockers": list(self.production_blockers),
            "unresolved": list(self.unresolved),
            "consumed_objects": [
                "BayGeometry",
                "MeasuredEntryFace",
                "EntryDirection",
                "DirectionalUsableRegion",
                "DerivedSlot",
                "EntryPlan",
                "EntryCandidate",
                "AlignmentTarget",
                "SearchInputs (measured occupancy grid + derived W6 constraints)",
            ],
            "bay_geometry": (
                None
                if self.bay is None
                else {
                    "bay_id": self.bay.bay_id,
                    "slot_node_id": self.bay.slot_node_id,
                    "center_xy_m": [
                        round(float(value), 6) for value in self.bay.center_xy
                    ],
                    "heading_deg": round(
                        math.degrees(self.bay.heading_rad), 6
                    ),
                    "slot_polygon": [
                        [round(float(x), 6), round(float(y), 6)]
                        for x, y in self.bay.slot_polygon
                    ],
                    "verified_boundary": self.bay.verified_boundary,
                    "boundary_segments": [
                        item.to_metadata()
                        for item in self.bay.boundary_segments
                    ],
                    "wheel_stops": [
                        item.to_metadata() for item in self.bay.wheel_stops
                    ],
                    "unresolved": list(self.bay.unresolved),
                }
            ),
            "entry_plan": (
                None
                if self.entry_plan is None
                else {
                    "status": self.entry_plan.status,
                    "direction_count": len(self.entry_plan.directions),
                    "legal_direction_count": sum(
                        1 for item in self.entry_plan.directions if item.legal
                    ),
                    "candidate_count": len(self.entry_plan.candidates),
                    "reasons": list(self.entry_plan.reasons),
                }
            ),
            "geometry_status": (
                None if self.slot is None else self.slot.geometry_status
            ),
            "occupancy_status": (
                None if self.slot is None else self.slot.occupancy_status
            ),
            "entry_status": (
                None if self.slot is None else self.slot.entry_status
            ),
            "entry_geometry_status": (
                None if self.entry_candidate is None else self.entry_candidate.geometry_status
            ),
            "entry_face_statuses": {
                str(getattr(face, "direction_id", "")): {
                    "legal": bool(getattr(face, "legal", False)),
                    "unverified": bool(getattr(face, "unverified", True)),
                    "face_status": str(getattr(face, "face_status", "")),
                    "reasons": list(getattr(face, "reasons", ()) or ()),
                }
                for face in self.entry_faces
            },
            "directional_region_statuses": {
                region.direction_id: {
                    "status": region.status,
                    "production_ready": region.production_ready,
                    "unknown_occupancy": region.unknown_occupancy,
                    "outside_coverage": region.outside_coverage,
                    "blockers": list(region.blockers),
                }
                for region in self.directional_regions
            },
            "entry_candidate": (
                None if self.entry_candidate is None else {
                    "candidate_id": self.entry_candidate.candidate_id,
                    "direction_id": self.entry_candidate.direction.direction_id,
                    "entry_heading_deg": round(
                        math.degrees(
                            self.entry_candidate.direction.entry_heading_rad
                        ),
                        6,
                    ),
                    "mouth_xy_m": [
                        round(value, 6)
                        for value in self.entry_candidate.direction.mouth_xy
                    ],
                    "reference_xy_m": [
                        round(value, 6)
                        for value in self.entry_candidate.reference_xy
                    ],
                    "standoff_m": round(self.entry_candidate.standoff_m, 6),
                    "standoffs_m": [
                        round(value, 6)
                        for value in self.entry_candidate.standoffs_m
                    ],
                    "lateral_offsets_m": [
                        round(value, 6)
                        for value in self.entry_candidate.lateral_offsets_m
                    ],
                    "alignment_region_m": [
                        round(float(value), 6)
                        for value in self.entry_candidate.alignment_region
                    ],
                    "staging_endpoint_count": len(
                        self.entry_candidate.staging_endpoints
                    ),
                    "geometry_status": self.entry_candidate.geometry_status,
                    "unresolved": list(self.entry_candidate.unresolved),
                }
            ),
            "alignment_target": (
                None
                if self.alignment_target is None
                else {
                    "entry_xy_m": [
                        round(float(value), 6)
                        for value in self.alignment_target.entry_xy
                    ],
                    "reference_xy_m": [
                        round(float(value), 6)
                        for value in self.alignment_target.reference_xy
                    ],
                    "reference_heading_deg": round(
                        math.degrees(
                            self.alignment_target.reference_heading_rad
                        ),
                        6,
                    ),
                    "standoff_m": round(
                        float(self.alignment_target.standoff_m), 6
                    ),
                    "geometry_status": self.alignment_target.geometry_status,
                }
            ),
            "consumed_scene_constraints": dict(self.constraints),
            "evidence": dict(self.evidence),
        }


def build_scene_derived_planning_input(
    geometry: LiveBayGeometryResult,
    start: VehicleStartPose,
    cells: CellGrid,
    *,
    known_obstacles: Sequence[Obstacle] = (),
    unknown_obstacles: Sequence[Obstacle] = (),
    evidence_dir: str = ".",
    scene_id: Optional[str] = None,
    corridor_geometry: Optional[Mapping[str, Any]] = None,
    source_hashes: Optional[Mapping[str, str]] = None,
) -> SceneDerivedPlanningInput:
    """Turn the CAP-15-02-01/02 measured geometry into a planning input.

    A missing bay, slot or Entry candidate is reported as ``BLOCKED`` with the
    reasons; it is never filled in with a profile default.
    """

    if not isinstance(geometry, LiveBayGeometryResult):
        raise TypeError("geometry must be a LiveBayGeometryResult")
    if not isinstance(start, VehicleStartPose):
        raise TypeError("start must be a VehicleStartPose")
    if not isinstance(cells, CellGrid):
        raise TypeError("cells must be a measured CellGrid")

    evidence = {
        "source": "vln.carla.scene_derived_planning",
        "live_geometry_provenance": dict(geometry.provenance),
        "live_geometry_unresolved": list(geometry.unresolved),
        "live_geometry_production_eligible": geometry.production_eligible,
        "boundary_count": len(geometry.boundaries),
        "wheel_stop_count": len(geometry.wheel_stops),
    }
    bay = geometry.bay
    slot = geometry.slot
    candidate = None if slot is None else slot.entry_candidate
    blockers: list[str] = []
    if bay is None:
        blockers.append("measured_bay_geometry_unavailable")
    if slot is None:
        blockers.append("derived_slot_unavailable")
    if slot is not None and candidate is None:
        blockers.append("entry_candidate_unavailable")
        blockers.extend(f"entry:{item}" for item in slot.unresolved)
    if bay is None or slot is None or candidate is None:
        return SceneDerivedPlanningInput(
            scene_id=scene_id or "scene-derived:unavailable",
            bay_id="" if bay is None else bay.bay_id,
            slot_node_id=(
                "" if bay is None else str(getattr(bay, "slot_node_id", ""))
            ),
            status=INPUT_BLOCKED,
            start=start,
            bay=bay,
            slot=slot,
            entry_plan=None if slot is None else slot.entry_plan,
            entry_candidate=candidate,
            alignment_target=None if slot is None else slot.alignment_target,
            entry_faces=geometry.entry_faces,
            directional_regions=geometry.directional_regions,
            unresolved=tuple(geometry.unresolved),
            production_blockers=tuple(blockers),
            evidence=evidence,
        )

    face_by_id = {
        str(getattr(face, "direction_id", "")): face
        for face in geometry.entry_faces
    }
    region_by_id = {
        region.direction_id: region for region in geometry.directional_regions
    }
    production_blockers = _production_blockers(
        geometry, bay, slot, candidate, face_by_id, region_by_id
    )
    alignment_target = (
        slot.alignment_target
        if slot.alignment_target is not None
        else build_alignment_target(bay, candidate)
    )
    resolved_scene_id = scene_id or f"scene-derived:{bay.bay_id}"
    inputs, constraints = _build_scene_search_inputs(
        bay,
        slot,
        candidate,
        start,
        cells,
        known_obstacles=known_obstacles,
        unknown_obstacles=unknown_obstacles,
        evidence_dir=evidence_dir,
        corridor_geometry=corridor_geometry,
        source_hashes=source_hashes,
    )
    return SceneDerivedPlanningInput(
        scene_id=resolved_scene_id,
        bay_id=bay.bay_id,
        slot_node_id=bay.slot_node_id,
        status=INPUT_READY,
        start=start,
        bay=bay,
        slot=slot,
        entry_plan=slot.entry_plan,
        entry_candidate=candidate,
        entry_faces=geometry.entry_faces,
        directional_regions=geometry.directional_regions,
        alignment_target=alignment_target,
        inputs=inputs,
        constraints=constraints,
        production_ready=not production_blockers,
        production_blockers=production_blockers,
        unresolved=tuple(dict.fromkeys((*geometry.unresolved, *slot.unresolved))),
        evidence=evidence,
    )


def _approach_scene_from_input(
    planning_input: SceneDerivedPlanningInput,
) -> ApproachScene:
    """The measured bay/Entry handoff scene the existing planner consumes."""

    if planning_input.inputs is None:
        raise ValueError("planning input has no measured SearchInputs")
    bay = planning_input.bay
    slot = planning_input.slot
    candidate = planning_input.entry_candidate
    if bay is None or slot is None or candidate is None:
        raise ValueError("planning input is missing measured bay/Entry geometry")
    source = planning_input.inputs
    bounds = source.cells.coverage_bounds
    w6 = replace(
        source.w6,
        target_center_xy=(
            float(candidate.reference_xy[0]),
            float(candidate.reference_xy[1]),
        ),
        target_heading_rad=float(candidate.direction.entry_heading_rad),
        wheel_stop_polygon=slot_wheel_stop_polygon(bay),
    )
    scene_inputs = SearchInputs(
        w6=w6,
        cells=source.cells,
        corridor_geometry=source.corridor_geometry,
        source_hashes=source.source_hashes,
        center_region=AxisAlignedRegion(*candidate.alignment_region),
        usable_region=AxisAlignedRegion(*bounds),
    )
    handoff = build_slot_entry_handoff(bay, candidate, source)
    return ApproachScene(
        scene_id=planning_input.scene_id,
        inputs=scene_inputs,
        bay_center_xy=bay.center_xy,
        bay_heading_rad=bay.heading_rad,
        footprint=bay.footprint,
        tolerances=bay.tolerances,
        wheelbase_m=source.w6.wheelbase_m,
        max_steer_rad=source.w6.max_steer_rad,
        mode=HANDOFF_STAGING_ENTRY,
        source="scene-derived measured bay geometry and measured Entry handoff",
        handoff=handoff,
    )


@dataclass(frozen=True)
class SceneDerivedParkingPlan:
    """Scene-derived planning input + the existing joint plan + stage evidence."""

    status: str
    planning_input: SceneDerivedPlanningInput
    joint_plan: Optional[JointParkingPlan]
    stage_status: Mapping[str, Any]
    reasons: tuple[str, ...] = ()
    scene_metadata: Mapping[str, Any] = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.carla.scene_derived_parking_plan.v1",
            "status": self.status,
            "planning_input": self.planning_input.to_metadata(),
            "stage_status": dict(self.stage_status),
            "reasons": list(self.reasons),
            "scene": dict(self.scene_metadata),
            "joint_plan": (
                None if self.joint_plan is None else self.joint_plan.to_metadata()
            ),
        }


def _stage_status(
    planning_input: SceneDerivedPlanningInput,
    joint_plan: Optional[JointParkingPlan],
) -> tuple[str, dict]:
    if joint_plan is None:
        return STATUS_BLOCKED, {
            "candidates_generated": False,
            "candidate_count": 0,
            "connector_geometry_feasible_count": 0,
            "alignment_confirmed_count": 0,
            "entry_confirmed_count": 0,
            "entry_rejected_count": 0,
            "feasible_count": 0,
            "evidence_sufficient": False,
            "production_ready_input": planning_input.production_ready,
            "production_executable": False,
            "joint_plan_status": None,
        }
    candidates = joint_plan.candidates
    connector_ok = [
        item
        for item in candidates
        if item.stage_evidence.get("connector_geometry_ok")
    ]
    alignment_ok = [
        item
        for item in connector_ok
        if item.stage_evidence.get("alignment_continuity_ok")
    ]
    entry_confirmed = [
        item
        for item in alignment_ok
        if item.stage_evidence.get("entry_ok") is True
    ]
    entry_rejected = [
        item
        for item in alignment_ok
        if item.stage_evidence.get("entry_ok") is False
    ]
    feasible = [item for item in candidates if item.feasible]
    evidence_sufficient = bool(feasible)
    production_executable = bool(
        planning_input.production_ready
        and joint_plan.status == JointPlanningStatus.FEASIBLE
        and joint_plan.selected is not None
        and evidence_sufficient
    )
    if production_executable:
        status = STATUS_PRODUCTION_EXECUTABLE
    elif not candidates:
        status = STATUS_NO_CANDIDATES
    elif not connector_ok:
        status = STATUS_CANDIDATES_ONLY
    elif not alignment_ok:
        status = STATUS_CONNECTOR_GEOMETRIC_ONLY
    elif entry_rejected and not entry_confirmed:
        status = STATUS_ENTRY_REJECTED
    else:
        status = STATUS_EVIDENCE_PENDING
    return status, {
        "candidates_generated": bool(candidates),
        "candidate_count": len(candidates),
        "connector_geometry_feasible_count": len(connector_ok),
        "alignment_confirmed_count": len(alignment_ok),
        "entry_confirmed_count": len(entry_confirmed),
        "entry_rejected_count": len(entry_rejected),
        "feasible_count": len(feasible),
        "evidence_sufficient": evidence_sufficient,
        "production_ready_input": planning_input.production_ready,
        "production_executable": production_executable,
        "joint_plan_status": joint_plan.status,
    }


def plan_scene_derived_parking(
    planning_input: SceneDerivedPlanningInput,
    *,
    max_endpoints: int = 5,
    max_candidates: int = 60,
    topology_search: bool = False,
    include_short_dubins: bool = True,
    now_utc: Optional[datetime] = None,
    max_start_age_s: Optional[float] = None,
    bidirectional: bool = False,
) -> SceneDerivedParkingPlan:
    """Run the existing joint planner on a measured-scene planning input."""

    if not isinstance(planning_input, SceneDerivedPlanningInput):
        raise TypeError("planning_input must be a SceneDerivedPlanningInput")
    if planning_input.status != INPUT_READY:
        return SceneDerivedParkingPlan(
            status=STATUS_BLOCKED,
            planning_input=planning_input,
            joint_plan=None,
            stage_status=_stage_status(planning_input, None)[1],
            reasons=tuple(
                ("planning_input_blocked", *planning_input.production_blockers)
            ),
        )
    require_valid_vehicle_start(
        planning_input.start, now_utc=now_utc, max_age_s=max_start_age_s
    )
    scene = _approach_scene_from_input(planning_input)
    slot = planning_input.slot
    endpoints = (
        tuple(slot.approach_endpoints)
        if slot is not None and slot.approach_endpoints
        else None
    )
    joint_plan = plan_joint_scene(
        scene,
        planning_input.alignment_target,
        planning_input.start,
        scene_id=planning_input.scene_id,
        inputs_metadata=planning_input.inputs.to_metadata(),
        endpoints=endpoints,
        max_endpoints=max_endpoints,
        max_candidates=max_candidates,
        topology_search=topology_search,
        include_short_dubins=include_short_dubins,
        now_utc=now_utc,
        max_start_age_s=max_start_age_s,
        bidirectional=bidirectional,
    )
    status, stage = _stage_status(planning_input, joint_plan)
    counts: dict[str, int] = {}
    for item in joint_plan.candidates:
        counts[item.classification] = counts.get(item.classification, 0) + 1
    stage["classification_counts"] = counts
    stage["searched_endpoint_count"] = len(joint_plan.candidates)
    stage["connector_candidate_count"] = len(joint_plan.candidates)
    reasons = list(planning_input.production_blockers)
    reasons.extend(joint_plan.reasons)
    return SceneDerivedParkingPlan(
        status=status,
        planning_input=planning_input,
        joint_plan=joint_plan,
        stage_status=stage,
        reasons=tuple(dict.fromkeys(reasons)),
        scene_metadata={
            "scene_id": planning_input.scene_id,
            "mode": scene.mode,
            "entry_reference_xy_m": [
                round(float(value), 6) for value in scene.entry_reference_xy
            ],
            "alignment_reference_xy_m": [
                round(float(value), 6) for value in scene.alignment_reference_xy
            ],
        },
    )