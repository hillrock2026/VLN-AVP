"""CAP-15-03-04-02-02: real production planner output -> scene-derived plan.

The CAP-15 requirement framework consumes a
:class:`~vln.carla.scene_derived_planning.SceneDerivedParkingPlan` whose Entry
geometry is a straight, bay-axis pre-entry candidate. The validated bay03/bay11
production profiles instead enter through a forward arc from ``park_entry``
(staging heading south, arc turning west into the stall). The generic
``derive_measured_entry_faces`` model cannot represent that arc: a prototype on
the measured bay03 profile produces ``usable_region_empty`` / ``INFEASIBLE`` and
a straight candidate at a different pose.

This module is the explicit adapter between the two. It takes the *real*
production planner output (a ``PlannerAdapterResult`` carrying the already
evaluated ``JointParkingPlan``), the *measured* target profile, the live ego
start and the live occupancy grid, and builds a ``SceneDerivedParkingPlan``
that:

* carries the planner's own ``JointParkingPlan`` unchanged (it never re-plans);
* represents the production Entry with a ``production_route``
  ``EntryCandidate``/``EntryDirection`` taken from the measured AlignmentTarget;
* summarises Entry feasibility in a ``DirectionalUsableRegion`` backed by the
  production EntryRoute geometry audit and the live occupancy cells along the
  route (never by an invented status).

It owns no session, no vehicle control and no completion authority, and it
never promotes a non-production planner verdict: a missing planner verdict,
identity mismatch, failed route audit or UNKNOWN/OUTSIDE occupancy produces a
BLOCKED plan with the real reasons instead of an executable one.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Sequence

from vln.carla.directional_usability import DirectionalUsableRegion
from vln.carla.joint_parking import JointParkingCandidate, JointParkingPlan
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.north_w6_alternative_connector import intersected_cells
from vln.carla.north_w6_connector_search import (
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
    SearchInputs,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.planner_adapter import PlannerAdapterResult
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_derived_planning import (
    INPUT_BLOCKED,
    INPUT_READY,
    STATUS_BLOCKED,
    STATUS_ENTRY_REJECTED,
    STATUS_EVIDENCE_PENDING,
    STATUS_PRODUCTION_EXECUTABLE,
    SceneDerivedParkingPlan,
    SceneDerivedPlanningInput,
)
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_DERIVED,
    SLOT_GEOMETRY_MEASURED,
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_OCCUPIED,
    SLOT_OCCUPANCY_UNKNOWN,
    DerivedSlot,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_PAINTED,
    GEOMETRY_STATUS_PRODUCTION,
    BayGeometry,
    BoundarySpec,
    EntryCandidate,
    EntryDirection,
    EntryPlan,
)
from vln.carla.target_profiles import ParkingTargetProfile
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTarget, measure_alignment

__all__ = [
    "ProductionEntryAdaptationError",
    "build_production_scene_plan",
    "production_profile_bay_geometry",
]

PRODUCTION_ENTRY_DIRECTION_ID = "production_entry"
PRODUCTION_ENTRY_FACE_STATUS = "PRODUCTION_ROUTE"
#: A production route is validated by the existing Entry audit; the measured
#: profile polygon is the validated containment polygon for the same stall.
_PROFILE_GEOMETRY_SOURCE = (
    "vln.carla.target_profiles measured parking target profile"
)

_PLANNED = "PLANNED"


class ProductionEntryAdaptationError(ValueError):
    """The real planner output cannot be wrapped without inventing evidence."""


@dataclass(frozen=True)
class _EntryEvidence:
    feasible: bool
    entry_ok: Optional[bool]
    entry_geometry_status: Optional[str]
    connector_geometry_ok: Optional[bool]
    connector_unknown_occupancy: Optional[bool]
    reasons: tuple[str, ...]

    @property
    def production_entry(self) -> bool:
        return bool(
            self.feasible
            and self.entry_ok is True
            and self.entry_geometry_status == GEOMETRY_STATUS_PRODUCTION
            and self.connector_geometry_ok is True
            and self.connector_unknown_occupancy is not True
        )


def _finite(value: Any, name: str) -> float:
    if type(value) is not int and type(value) is not float:
        raise ProductionEntryAdaptationError(f"{name} must be a number")
    number = float(value)
    if not math.isfinite(number):
        raise ProductionEntryAdaptationError(f"{name} must be finite")
    return number


def _polygon_edges(
    polygon: Sequence[tuple[float, float]],
) -> tuple[BoundarySpec, ...]:
    edges = []
    for index in range(len(polygon)):
        start = polygon[index]
        end = polygon[(index + 1) % len(polygon)]
        edges.append(
            BoundarySpec(
                edge_id=f"{_PROFILE_GEOMETRY_SOURCE}:edge_{index}",
                start=(float(start[0]), float(start[1])),
                end=(float(end[0]), float(end[1])),
                kind=BOUNDARY_PAINTED,
                source=_PROFILE_GEOMETRY_SOURCE,
            )
        )
    return tuple(edges)


def production_profile_bay_geometry(
    profile: ParkingTargetProfile,
    target: AlignmentTarget,
) -> BayGeometry:
    """Measured ``BayGeometry`` for one production profile.

    The polygon, centre, heading and footprint are the measured production
    records. The profile does not record per-stall wheel stops, so the wheel
    stop tuple stays empty instead of being synthesised.
    """

    if not isinstance(profile, ParkingTargetProfile):
        raise ProductionEntryAdaptationError(
            "profile must be a ParkingTargetProfile"
        )
    if not isinstance(target, AlignmentTarget):
        raise ProductionEntryAdaptationError(
            "target must be an AlignmentTarget"
        )
    if target.bay_id != profile.bay_id or (
        target.slot_node_id != profile.slot_node_id
    ):
        raise ProductionEntryAdaptationError(
            "target identity does not match the production profile"
        )
    polygon = tuple(
        (float(point[0]), float(point[1])) for point in profile.bay_polygon
    )
    if len(polygon) < 3:
        raise ProductionEntryAdaptationError(
            "production profile polygon is incomplete"
        )
    xs = [point[0] for point in polygon]
    ys = [point[1] for point in polygon]
    heading = float(profile.slot_pose[2])
    return BayGeometry(
        bay_id=profile.bay_id,
        slot_node_id=profile.slot_node_id,
        center_xy=(float(profile.bay_center[0]), float(profile.bay_center[1])),
        heading_rad=heading,
        envelope=(min(xs), max(xs), min(ys), max(ys)),
        boundary_segments=_polygon_edges(polygon),
        wheel_stops=(),
        usable_region=(min(xs), max(xs), min(ys), max(ys)),
        slot_polygon=polygon,
        footprint=PARKING_FOOTPRINT,
        tolerances=target.tolerances,
        sources=(_PROFILE_GEOMETRY_SOURCE,),
        unresolved=(),
        verified_boundary=True,
        target_pose=(
            float(profile.slot_pose[0]),
            float(profile.slot_pose[1]),
            heading,
        ),
    )


def _entry_evidence(selected: JointParkingCandidate) -> _EntryEvidence:
    stage = dict(selected.stage_evidence or {})
    return _EntryEvidence(
        feasible=bool(selected.feasible),
        entry_ok=stage.get("entry_ok"),
        entry_geometry_status=stage.get("entry_geometry_status"),
        connector_geometry_ok=stage.get("connector_geometry_ok"),
        connector_unknown_occupancy=stage.get("connector_unknown_occupancy"),
        reasons=tuple(
            str(item)
            for item in (
                *selected.rejection_reasons,
                *(stage.get("connector_hard_failures") or ()),
            )
        ),
    )


def _search_inputs(
    target: AlignmentTarget,
    bay: BayGeometry,
    cells: CellGrid,
) -> SearchInputs:
    """Measured occupancy + footprint inputs; no planning is re-run."""

    w6 = W6Inputs(
        evidence_dir=".",
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=(
            float(target.reference_xy[0]),
            float(target.reference_xy[1]),
        ),
        target_heading_rad=float(target.reference_heading_rad),
        edge_y_m=float(bay.center_xy[1]),
        swept_band_y_m=None,
        swept_band_x_m=None,
        west_wall=None,
        south_line=None,
        east_visual_boundary=None,
        wheel_stop_polygon=(),
        footprint=bay.footprint,
        tolerances=bay.tolerances,
        wheelbase_m=WHEELBASE,
        max_steer_rad=MAX_STEER_EFF,
        stripped_north_segment_note=(
            "production planner output wrapper: occupancy/footprint only; "
            "connector and Entry planning are not re-run"
        ),
    )
    return SearchInputs(
        w6=w6,
        cells=cells,
        corridor_geometry={},
        source_hashes={},
    )


def _pose_occupancy(
    inputs: SearchInputs, x: float, y: float, yaw_rad: float
) -> str:
    cells = intersected_cells(
        _Proxy(cells=inputs.cells, w6=_W6Proxy(footprint=inputs.w6.footprint)),
        x,
        y,
        yaw_rad,
    )
    if cells is None:
        return "OUTSIDE"
    if any(status == STATUS_KNOWN for _ix, _iy, status in cells):
        return "OCCUPIED"
    if any(status == STATUS_UNKNOWN for _ix, _iy, status in cells):
        return "UNKNOWN"
    return "CLEAR"


@dataclass(frozen=True)
class _W6Proxy:
    footprint: Any


@dataclass(frozen=True)
class _Proxy:
    cells: CellGrid
    w6: _W6Proxy


def _route_occupancy(
    inputs: SearchInputs,
    poses: Sequence[tuple[float, float, float]],
) -> dict[str, Any]:
    statuses: set[str] = set()
    outside = False
    occupied = False
    unknown = False
    for x, y, yaw_rad in poses:
        status = _pose_occupancy(inputs, float(x), float(y), float(yaw_rad))
        statuses.add(status)
        if status == "OUTSIDE":
            outside = True
        elif status == "OCCUPIED":
            occupied = True
        elif status == "UNKNOWN":
            unknown = True
    return {
        "statuses": sorted(statuses),
        "outside_coverage": outside,
        "occupied": occupied,
        "unknown": unknown,
        "sample_count": len(poses),
    }


def _slot_occupancy(inputs: SearchInputs, bay: BayGeometry) -> str:
    status = _pose_occupancy(
        inputs, bay.center_xy[0], bay.center_xy[1], bay.heading_rad
    )
    if status == "CLEAR":
        return SLOT_OCCUPANCY_CLEAR
    if status == "OCCUPIED":
        return SLOT_OCCUPANCY_OCCUPIED
    # OUTSIDE and UNKNOWN both stay unresolved; a centre outside the captured
    # grid is never reported as clear. Mapping OUTSIDE to UNKNOWN keeps the
    # requirement extractor's UNKNOWN gate closed.
    return SLOT_OCCUPANCY_UNKNOWN


def _blocked_plan(
    adapter_result: PlannerAdapterResult,
    start: Any,
    scene_id: str,
    reasons: Sequence[str],
    *,
    bay: Optional[BayGeometry] = None,
    evidence: Optional[Mapping[str, Any]] = None,
) -> SceneDerivedParkingPlan:
    planning_input = SceneDerivedPlanningInput(
        scene_id=scene_id,
        bay_id="" if bay is None else bay.bay_id,
        slot_node_id="" if bay is None else bay.slot_node_id,
        status=INPUT_BLOCKED,
        start=start,
        bay=bay,
        slot=None,
        entry_candidate=None,
        alignment_target=None,
        inputs=None,
        production_ready=False,
        production_blockers=tuple(dict.fromkeys(str(item) for item in reasons)),
        unresolved=tuple(dict.fromkeys(str(item) for item in reasons)),
        evidence=dict(evidence or {}),
    )
    return SceneDerivedParkingPlan(
        status=STATUS_BLOCKED,
        planning_input=planning_input,
        joint_plan=adapter_result.plan,
        stage_status={
            "production_executable": False,
            "evidence_sufficient": False,
            "reason": "production planner output cannot be wrapped",
        },
        reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
        scene_metadata={"scene_id": scene_id, "mode": "PRODUCTION_ENTRY_ADAPTATION"},
    )


def build_production_scene_plan(
    adapter_result: PlannerAdapterResult,
    profile: ParkingTargetProfile,
    target: AlignmentTarget,
    start: Any,
    cells: CellGrid,
    *,
    scene_id: str,
    task_id: str,
    obstacle_points: Sequence[tuple[float, float]] = (),
) -> SceneDerivedParkingPlan:
    """Wrap one real planner result into a scene-derived requirement plan.

    ``adapter_result.plan`` is used verbatim; the function never calls the
    planner, a model, the Kernel or CARLA. Any precondition that cannot be
    supported by real evidence produces a BLOCKED plan.
    """

    if not isinstance(adapter_result, PlannerAdapterResult):
        raise ProductionEntryAdaptationError(
            "adapter_result must be a PlannerAdapterResult"
        )
    if not isinstance(profile, ParkingTargetProfile):
        raise ProductionEntryAdaptationError(
            "profile must be a ParkingTargetProfile"
        )
    if not isinstance(target, AlignmentTarget):
        raise ProductionEntryAdaptationError(
            "target must be an AlignmentTarget"
        )
    if not isinstance(cells, CellGrid):
        raise ProductionEntryAdaptationError("cells must be a CellGrid")
    if type(scene_id) is not str or not scene_id.strip():
        raise ProductionEntryAdaptationError("scene_id must be non-blank")
    if type(task_id) is not str or not task_id.strip():
        raise ProductionEntryAdaptationError("task_id must be non-blank")

    evidence: dict[str, Any] = {
        "source": "vln.carla.production_entry_adaptation",
        "data_class": "REAL_PRODUCTION_PLANNER_OUTPUT",
        "planner_adapter_status": adapter_result.status,
        "planner_status": adapter_result.planner_status,
        "selected_plan_candidate_id": adapter_result.selected_plan_candidate_id,
        "profile": profile.to_metadata(),
        "replanning_suppressed": True,
        "note": (
            "the joint plan is the planner's own evaluated result; the scene "
            "geometry only summarises Entry evidence for requirement extraction"
        ),
    }

    if adapter_result.status != _PLANNED or adapter_result.plan is None:
        return _blocked_plan(
            adapter_result,
            start,
            scene_id,
            tuple(adapter_result.blocking_reasons)
            or (f"PLANNER_STATUS:{adapter_result.status}",),
            evidence=evidence,
        )
    if (
        adapter_result.bay_id != profile.bay_id
        or adapter_result.slot_node_id != profile.slot_node_id
    ):
        return _blocked_plan(
            adapter_result,
            start,
            scene_id,
            (
                "PLANNER_TARGET_MISMATCH:"
                f"{adapter_result.bay_id}/{adapter_result.slot_node_id}"
                f"!={profile.bay_id}/{profile.slot_node_id}",
            ),
            evidence=evidence,
        )

    plan: JointParkingPlan = adapter_result.plan
    selected = plan.selected
    if selected is None:
        return _blocked_plan(
            adapter_result,
            start,
            scene_id,
            ("SELECTED_PLAN_CANDIDATE_MISSING",),
            evidence=evidence,
        )
    entry_evidence = _entry_evidence(selected)
    try:
        bay = production_profile_bay_geometry(profile, target)
    except ProductionEntryAdaptationError as error:
        return _blocked_plan(
            adapter_result, start, scene_id, (str(error),), evidence=evidence
        )

    staging_value = selected.staging_pose or {}
    try:
        staging_xy = (
            _finite(staging_value.get("x"), "staging.x"),
            _finite(staging_value.get("y"), "staging.y"),
            _finite(staging_value.get("yaw_rad"), "staging.yaw_rad"),
        )
        staging_standoff = _finite(
            staging_value.get("standoff_m", target.standoff_m),
            "staging.standoff_m",
        )
        staging_lateral = _finite(
            staging_value.get("lateral_m", 0.0), "staging.lateral_m"
        )
    except ProductionEntryAdaptationError as error:
        return _blocked_plan(
            adapter_result, start, scene_id, (str(error),), evidence=evidence
        )

    try:
        route, route_audit = profile.entry_route(
            task_id=task_id,
            actual_pose=staging_xy,
            obstacle_points=tuple(
                (float(point[0]), float(point[1]))
                for point in obstacle_points
            ),
        )
    except Exception as error:  # noqa: BLE001 - reported, never hidden
        return _blocked_plan(
            adapter_result,
            start,
            scene_id,
            (f"ENTRY_ROUTE_BUILD_FAILED:{type(error).__name__}:{error}",),
            bay=bay,
            evidence=evidence,
        )
    route_audit = dict(route_audit)
    evidence["entry_route_audit"] = route_audit

    inputs = _search_inputs(target, bay, cells)
    # Sample the real route's own poses (staging + each segment target), so the
    # footprint orientation matches the arc/straight tangent instead of one
    # fixed heading for the whole route.
    route_poses = [
        (staging_xy[0], staging_xy[1], staging_xy[2]),
        *[
            (
                float(segment.target_x),
                float(segment.target_y),
                float(segment.target_heading_rad),
            )
            for segment in route.segments
        ],
    ]
    occupancy = _route_occupancy(inputs, route_poses)
    occupancy.update(
        {
            "staging_occupancy": _pose_occupancy(
                inputs, staging_xy[0], staging_xy[1], staging_xy[2]
            ),
            "bay_occupancy": _pose_occupancy(
                inputs, bay.center_xy[0], bay.center_xy[1], bay.heading_rad
            ),
        }
    )
    evidence["route_occupancy"] = occupancy

    blockers: list[str] = []
    if not entry_evidence.feasible:
        blockers.append("PLANNER_CANDIDATE_NOT_FEASIBLE")
    if entry_evidence.entry_ok is not True:
        blockers.append("PLANNER_ENTRY_NOT_CONFIRMED")
    if entry_evidence.entry_geometry_status != GEOMETRY_STATUS_PRODUCTION:
        blockers.append(
            "PLANNER_ENTRY_GEOMETRY_NOT_PRODUCTION:"
            f"{entry_evidence.entry_geometry_status}"
        )
    if not route_audit.get("ok"):
        blockers.extend(
            f"ENTRY_ROUTE_AUDIT_FAILED:{reason}"
            for reason in route_audit.get("reasons") or ()
        )
    if occupancy["occupied"] or occupancy["staging_occupancy"] == "OCCUPIED":
        blockers.append("ENTRY_ROUTE_OCCUPIED")
    if occupancy["outside_coverage"] or occupancy["staging_occupancy"] == "OUTSIDE":
        blockers.append("ENTRY_ROUTE_OUTSIDE_COVERAGE")
    if occupancy["unknown"] or occupancy["staging_occupancy"] == "UNKNOWN":
        blockers.append("ENTRY_ROUTE_UNKNOWN_OCCUPANCY")

    hard_blockers = tuple(
        item
        for item in blockers
        if not item.startswith(
            (
                "ENTRY_ROUTE_OUTSIDE_COVERAGE",
                "ENTRY_ROUTE_UNKNOWN_OCCUPANCY",
            )
        )
    )
    unresolved_evidence = tuple(
        item
        for item in blockers
        if item.startswith(
            (
                "ENTRY_ROUTE_OUTSIDE_COVERAGE",
                "ENTRY_ROUTE_UNKNOWN_OCCUPANCY",
            )
        )
    )
    production_ready = bool(not blockers and entry_evidence.production_entry)

    if hard_blockers:
        region_status = "INFEASIBLE"
    elif unresolved_evidence:
        region_status = "UNRESOLVED"
    elif production_ready:
        region_status = "FEASIBLE_CANDIDATE"
    else:
        region_status = "UNRESOLVED"

    direction = EntryDirection(
        direction_id=f"{profile.bay_id}:{PRODUCTION_ENTRY_DIRECTION_ID}",
        mouth_xy=(float(target.entry_xy[0]), float(target.entry_xy[1])),
        entry_heading_rad=float(target.reference_heading_rad),
        boundary=None,
        legal=True,
        reasons=(),
        unverified=False,
        mouth_segment=None,
        source_object_ids=(profile.approach_node_id,),
        face_status=PRODUCTION_ENTRY_FACE_STATUS,
    )
    staging_measure = measure_alignment(
        target,
        x=staging_xy[0],
        y=staging_xy[1],
        yaw_rad=staging_xy[2],
        speed_mps=0.0,
        stopped=True,
    )
    candidate = EntryCandidate(
        candidate_id=(
            f"production:{profile.bay_id}:"
            f"{adapter_result.selected_plan_candidate_id or 'selected'}"
        ),
        direction=direction,
        bay_id=profile.bay_id,
        target_pose=(
            float(profile.slot_pose[0]),
            float(profile.slot_pose[1]),
            float(profile.slot_pose[2]),
        ),
        reference_xy=(staging_xy[0], staging_xy[1]),
        standoff_m=staging_standoff,
        standoffs_m=(staging_standoff,),
        lateral_offsets_m=(staging_lateral,),
        staging_endpoints=(),
        alignment_region=(
            float(target.region_x_min),
            float(target.region_x_max),
            float(target.region_y_min),
            float(target.region_y_max),
        ),
        slot_polygon=tuple(
            (float(x), float(y)) for x, y in profile.bay_polygon
        ),
        fully_outside_standoff_m=staging_standoff,
        fully_outside_pose_clear=bool(
            not staging_measure.reference_inside_bay
            and staging_measure.boundary_clearance_m is not None
            and staging_measure.boundary_clearance_m
            >= target.tolerances.boundary_clearance_m
        ),
        fully_outside_pose_detail=staging_measure.to_metadata(),
        standoff_search=(),
        geometry_status=(
            GEOMETRY_STATUS_PRODUCTION
            if entry_evidence.production_entry
            else "planner_entry_not_production"
        ),
        unresolved=tuple(blockers),
        sources=(
            _PROFILE_GEOMETRY_SOURCE,
            "measured AlignmentTarget (park_entry + arc tangent)",
            "production EntryRoute geometry audit",
        ),
    )

    staging_region = (
        (float(target.region_x_min), float(target.region_y_min)),
        (float(target.region_x_max), float(target.region_y_min)),
        (float(target.region_x_max), float(target.region_y_max)),
        (float(target.region_x_min), float(target.region_y_max)),
    )
    region = DirectionalUsableRegion(
        direction_id=direction.direction_id,
        entry_heading_rad=direction.entry_heading_rad,
        status=region_status,
        center_region=tuple(candidate.slot_polygon),
        center_aabb=(
            float(bay.envelope[0]),
            float(bay.envelope[1]),
            float(bay.envelope[2]),
            float(bay.envelope[3]),
        ),
        staging_region=staging_region,
        staging_aabb=(
            float(target.region_x_min),
            float(target.region_x_max),
            float(target.region_y_min),
            float(target.region_y_max),
        ),
        staging_poses=(staging_xy,),
        staging_keys=frozenset(
            {(round(staging_xy[0], 4), round(staging_xy[1], 4))}
        ),
        clearance_checks=(),
        unverified_constraint_ids=(),
        unknown_occupancy=bool(
            occupancy["unknown"] or occupancy["staging_occupancy"] == "UNKNOWN"
        ),
        outside_coverage=bool(
            occupancy["outside_coverage"]
            or occupancy["staging_occupancy"] == "OUTSIDE"
        ),
        occupancy_checked=True,
        blockers=tuple(blockers),
        provenance={
            "source": "vln.carla.production_entry_adaptation",
            "entry_model": "production arc from measured park_entry",
            "route_audit": route_audit,
            "route_occupancy": occupancy,
            "staging_measurement": staging_measure.to_metadata(),
            "selected_candidate_id": selected.candidate_id,
            "selected_stage_evidence": dict(selected.stage_evidence or {}),
            "note": (
                "production Entry model summarised for requirement extraction; "
                "the straight-axis DirectionalUsableRegion model does not "
                "describe this arc and is not used to derive the status"
            ),
        },
        production_ready=production_ready,
    )

    slot_occupancy = _slot_occupancy(inputs, bay)
    entry_plan = EntryPlan(
        bay=bay,
        status="PRODUCTION_ROUTE",
        directions=(direction,),
        candidates=(candidate,),
        reasons=(),
    )
    slot = DerivedSlot(
        slot_id=f"{profile.bay_id}:slot",
        geometry_status=SLOT_GEOMETRY_MEASURED,
        occupancy_status=slot_occupancy,
        entry_status=SLOT_ENTRY_DERIVED,
        center_xy=bay.center_xy,
        heading_rad=bay.heading_rad,
        width_m=math.dist(
            candidate.slot_polygon[0], candidate.slot_polygon[1]
        ),
        depth_m=math.dist(
            candidate.slot_polygon[1], candidate.slot_polygon[2]
        ),
        slot_polygon=candidate.slot_polygon,
        mouth_segment=(
            candidate.slot_polygon[0],
            candidate.slot_polygon[1],
        ),
        back_segment=(
            candidate.slot_polygon[2],
            candidate.slot_polygon[3],
        ),
        boundary_segments=bay.boundary_segments,
        wheel_stops=(),
        bay=bay,
        entry_plan=entry_plan,
        entry_candidate=candidate,
        alignment_target=target,
        approach_endpoints=(),
        unresolved=tuple(blockers),
        evidence={
            "source": "vln.carla.production_entry_adaptation",
            "entry_model": "production arc from measured park_entry",
            "route_audit_ok": bool(route_audit.get("ok")),
            "route_occupancy": occupancy,
        },
    )

    if hard_blockers:
        status = STATUS_ENTRY_REJECTED
    elif unresolved_evidence:
        status = STATUS_EVIDENCE_PENDING
    elif production_ready:
        status = STATUS_PRODUCTION_EXECUTABLE
    else:
        status = STATUS_EVIDENCE_PENDING

    planning_input = SceneDerivedPlanningInput(
        scene_id=scene_id,
        bay_id=profile.bay_id,
        slot_node_id=profile.slot_node_id,
        status=INPUT_READY,
        start=start,
        bay=bay,
        slot=slot,
        entry_plan=entry_plan,
        entry_candidate=candidate,
        entry_faces=(direction,),
        directional_regions=(region,),
        alignment_target=target,
        inputs=inputs,
        constraints={
            "entry_model": "production arc from measured park_entry",
            "selected_candidate_id": selected.candidate_id,
            "alignment_region_m": [
                round(float(value), 6) for value in region.staging_aabb
            ],
        },
        production_ready=production_ready,
        production_blockers=tuple(blockers),
        unresolved=tuple(blockers),
        evidence=evidence,
    )
    return SceneDerivedParkingPlan(
        status=status,
        planning_input=planning_input,
        joint_plan=plan,
        stage_status={
            "production_executable": production_ready,
            "evidence_sufficient": bool(not blockers),
            "entry_route_audit_ok": bool(route_audit.get("ok")),
            "entry_route_length_m": route_audit.get("route_length_m"),
            "directional_region_status": region_status,
            "slot_occupancy_status": slot_occupancy,
            "selected_candidate_id": selected.candidate_id,
            "connector_geometry_ok": entry_evidence.connector_geometry_ok,
            "entry_ok": entry_evidence.entry_ok,
            "entry_geometry_status": entry_evidence.entry_geometry_status,
        },
        reasons=tuple(dict.fromkeys(blockers)),
        scene_metadata={
            "scene_id": scene_id,
            "mode": "PRODUCTION_ENTRY_ADAPTATION",
            "entry_route_id": getattr(route, "route_id", None),
            "entry_route_hash": getattr(route, "route_hash", None),
        },
    )