"""CAP-15-03-01: planner output -> skill requirement extraction.

Two data classes are kept apart:

* **real fixture** - the controlled CAP-15-02-03 bay/corridor fixture on the
  measured north-strip dimensions, driven through the real
  ``build_scene_derived_planning_input`` + ``plan_scene_derived_parking``. Its
  planner verdict is whatever the real chain returns.
* **controlled planner verdict** - a ``SceneDerivedParkingPlan`` whose bay,
  entry candidate, directional region and joint candidate are declared once so
  the extraction decisions (which capability is needed, which is executable)
  can be tested in isolation. It is labelled ``CONTROLLED_REQUIREMENT_FIXTURE``
  and never reported as a real CARLA result.

No CARLA, model or Kernel call is involved.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import replace
from datetime import datetime, timezone
from types import SimpleNamespace

from vln.carla.directional_usability import assess_directional_usable_region
from vln.carla.joint_parking import (
    JointParkingCandidate,
    JointParkingPlan,
    JointPlanningStatus,
    VehicleStartPose,
)
from vln.carla.live_bay_geometry import LiveBayGeometryResult
from vln.carla.measured_entry_geometry import derive_measured_entry_faces
from vln.carla.north_strip_w6_reassessment import W6Inputs
from vln.carla.north_w6_connector_search import CellGrid, SearchInputs
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.route_control import MAX_STEER_EFF, WHEELBASE
from vln.carla.scene_derived_planning import (
    INPUT_READY,
    STATUS_PRODUCTION_EXECUTABLE,
    SceneDerivedParkingPlan,
    build_scene_derived_planning_input,
    plan_scene_derived_parking,
)
from vln.carla.scene_target_geometry import (
    SLOT_ENTRY_DERIVED,
    SLOT_GEOMETRY_MEASURED,
    SLOT_OCCUPANCY_CLEAR,
    SLOT_OCCUPANCY_UNKNOWN,
    derive_slot_from_bay_geometry,
)
from vln.carla.target_entry_geometry import (
    BOUNDARY_COLLISION,
    BOUNDARY_PAINTED,
    GEOMETRY_STATUS_PRODUCTION,
    BayGeometry,
    BoundarySpec,
    WheelStopSpec,
    build_alignment_target,
)
from vln.carla.target_slot_geometry import ObservedEnvelope
from vln.parking.alignment import AlignmentTolerances
from vln.skills import (
    CAPABILITY_ALIGNMENT,
    CAPABILITY_APPROACH,
    CAPABILITY_ENTRY,
    CAPABILITY_POSE_REFINEMENT,
    CAPABILITY_RECOVERY,
    CAPABILITY_REOBSERVATION,
    PlannerRequirementEvidence,
    RequirementBlockingState,
    RequirementExtractionStatus,
    RequirementStatus,
    SkillRegistry,
    assess_complete_route_feasibility,
    extract_skill_requirements,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)

CENTER_Y = -13.025
CLEAR = "KNOWN_CLEAR_AT_TESTED_QUERY"
FEASIBLE_CANDIDATE = "FEASIBLE_CANDIDATE"


# --------------------------------------------------------------------------- #
# Real CAP-15 fixture (in-memory, measured north-strip dimensions)
# --------------------------------------------------------------------------- #


def _grid(
    *,
    x_min: float = -25.0,
    x_max: float = 25.0,
    y_min: float = -30.0,
    y_max: float = 0.0,
    step_m: float = 0.4,
    status: str = CLEAR,
) -> CellGrid:
    nx = int(round((x_max - x_min) / step_m)) + 1
    ny = int(round((y_max - y_min) / step_m)) + 1
    return CellGrid(x_min, y_min, step_m, nx, ny, (status,) * (nx * ny))


def _fixture_bay(
    *,
    mouth_x: float = -2.0,
    heading_deg: float = 180.0,
    depth_m: float = 6.0,
    width_m: float = 3.8,
) -> BayGeometry:
    heading = math.radians(heading_deg)
    forward = (math.cos(heading), math.sin(heading))
    lateral = (-math.sin(heading), math.cos(heading))
    half_width = 0.5 * width_m
    mouth = (mouth_x, CENTER_Y)
    back = (
        mouth[0] + forward[0] * depth_m,
        mouth[1] + forward[1] * depth_m,
    )
    mouth_a = (mouth[0] + lateral[0] * half_width, mouth[1] + lateral[1] * half_width)
    mouth_b = (mouth[0] - lateral[0] * half_width, mouth[1] - lateral[1] * half_width)
    back_a = (back[0] + lateral[0] * half_width, back[1] + lateral[1] * half_width)
    back_b = (back[0] - lateral[0] * half_width, back[1] - lateral[1] * half_width)
    corners = (mouth_a, back_a, back_b, mouth_b)
    center = (0.5 * (mouth[0] + back[0]), 0.5 * (mouth[1] + back[1]))
    stop_center = (
        back[0] - forward[0] * 0.6,
        back[1] - forward[1] * 0.6,
    )
    stop = WheelStopSpec(
        center=stop_center,
        start=(
            stop_center[0] + lateral[0] * 0.9,
            stop_center[1] + lateral[1] * 0.9,
        ),
        end=(
            stop_center[0] - lateral[0] * 0.9,
            stop_center[1] - lateral[1] * 0.9,
        ),
    )
    xs = [point[0] for point in corners]
    ys = [point[1] for point in corners]
    return BayGeometry(
        bay_id="fixture_bay",
        slot_node_id="fixture_slot",
        center_xy=center,
        heading_rad=heading,
        envelope=(min(xs), max(xs), min(ys), max(ys)),
        boundary_segments=(
            BoundarySpec("fixture_mouth", mouth_a, mouth_b, BOUNDARY_PAINTED, "fixture:mouth"),
            BoundarySpec("fixture_back", back_a, back_b, BOUNDARY_COLLISION, "fixture:back"),
            BoundarySpec("fixture_side_a", mouth_a, back_a, BOUNDARY_PAINTED, "fixture:side_a"),
            BoundarySpec("fixture_side_b", mouth_b, back_b, BOUNDARY_PAINTED, "fixture:side_b"),
        ),
        wheel_stops=(stop,),
        usable_region=(min(xs) + 0.1, max(xs) - 0.1, min(ys) + 0.1, max(ys) - 0.1),
        slot_polygon=corners,
        footprint=PARKING_FOOTPRINT,
        tolerances=AlignmentTolerances(),
        sources=("CAP-15-03-01 controlled fixture on measured north-strip dimensions",),
        unresolved=(),
        verified_boundary=True,
        target_pose=(center[0], center[1], heading),
    )


def _search_inputs(bay: BayGeometry, cells: CellGrid) -> SearchInputs:
    w6 = W6Inputs(
        evidence_dir=".",
        start=None,
        endpoints=(),
        known_obstacles=(),
        unknown_obstacles=(),
        envelope=ObservedEnvelope(*cells.coverage_bounds),
        target_center_xy=bay.center_xy,
        target_heading_rad=bay.heading_rad,
        edge_y_m=bay.slot_polygon[0][1],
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
        stripped_north_segment_note="CAP-15-03-01 fixture",
    )
    return SearchInputs(w6=w6, cells=cells, corridor_geometry={}, source_hashes={})


def _geometry(bay: BayGeometry, cells: CellGrid) -> LiveBayGeometryResult:
    inputs = _search_inputs(bay, cells)
    face_plan = derive_measured_entry_faces(bay)
    directions = face_plan.to_directions()
    regions = tuple(
        assess_directional_usable_region(bay, direction, inputs=inputs)
        for direction in directions
    )
    slot = derive_slot_from_bay_geometry(
        bay,
        inputs,
        slot_id=f"{bay.bay_id}:slot",
        entry_directions=directions,
        directional_regions={region.direction_id: region for region in regions},
    )
    return LiveBayGeometryResult(
        bay=bay,
        slot=slot,
        inventory=None,
        boundaries=(),
        wheel_stops=(),
        entry_faces=directions,
        directional_regions=regions,
        provenance={"source": "CAP-15-03-01 in-memory fixture"},
        unresolved=tuple(bay.unresolved),
        production_eligible=False,
    )


def _start(
    x: float = 9.0, y: float = CENTER_Y, yaw_deg: float = 180.0
) -> VehicleStartPose:
    return VehicleStartPose(
        x=x,
        y=y,
        z=0.0,
        yaw_rad=math.radians(yaw_deg),
        speed_mps=0.0,
        source="CAP-15-03-01 test start",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def _real_plan(*, cells: CellGrid | None = None):
    """The real CAP-15 chain on the in-memory fixture bay."""

    grid = _grid() if cells is None else cells
    bay = _fixture_bay()
    geometry = _geometry(bay, grid)
    start = _start()
    planning_input = build_scene_derived_planning_input(
        geometry, start, grid, scene_id="cap15-03-01-real-fixture"
    )
    plan = plan_scene_derived_parking(planning_input, max_candidates=16)
    return plan


# --------------------------------------------------------------------------- #
# Controlled planner verdict (explicitly labelled)
# --------------------------------------------------------------------------- #


def _controlled_plan(
    *,
    candidate_id: str = "candidate:controlled",
    region_status: str = FEASIBLE_CANDIDATE,
    region_production_ready: bool = True,
    slot_occupancy: str = SLOT_OCCUPANCY_CLEAR,
    slot_geometry: str = SLOT_GEOMETRY_MEASURED,
    entry_geometry: str = GEOMETRY_STATUS_PRODUCTION,
    stage_evidence: dict | None = None,
    with_selected: bool = True,
) -> SceneDerivedParkingPlan:
    grid = _grid()
    bay = _fixture_bay()
    geometry = _geometry(bay, grid)
    start = _start()
    base = build_scene_derived_planning_input(
        geometry, start, grid, scene_id="cap15-03-01-controlled-fixture"
    )
    assert base.entry_candidate is not None
    candidate = replace(base.entry_candidate, geometry_status=entry_geometry)
    regions = tuple(
        replace(
            region,
            status=region_status,
            production_ready=region_production_ready,
            unknown_occupancy=False,
            outside_coverage=False,
        )
        if region.direction_id == candidate.direction.direction_id
        else region
        for region in base.directional_regions
    )
    slot = replace(
        base.slot,
        geometry_status=slot_geometry,
        occupancy_status=slot_occupancy,
        entry_status=SLOT_ENTRY_DERIVED,
        entry_candidate=candidate,
    )
    alignment_target = build_alignment_target(bay, candidate)
    planning_input = replace(
        base,
        status=INPUT_READY,
        slot=slot,
        entry_candidate=candidate,
        alignment_target=alignment_target,
        directional_regions=regions,
        production_ready=True,
        production_blockers=(),
        evidence={
            **dict(base.evidence),
            "data_class": "CONTROLLED_REQUIREMENT_FIXTURE",
            "note": (
                "controlled planner verdict for requirement extraction tests; "
                "not a real CARLA success"
            ),
        },
    )
    evidence = {
        "connector_geometry_ok": True,
        "connector_known_obstacle_pose_count": 0,
        "connector_unknown_pose_count": 0,
        "connector_outside_coverage_pose_count": 0,
        "connector_unknown_occupancy": False,
        "connector_hard_failures": [],
        "alignment_continuity_ok": True,
        "alignment_reachability_ok": True,
        "entry_status": "ENTRY_AUDIT_OK",
        "entry_ok": True,
        "entry_geometry_status": entry_geometry,
        "entry_evidence_pending": False,
        "classification": "FEASIBLE",
        "evidence_sufficient": True,
    }
    if stage_evidence:
        evidence.update(stage_evidence)
    joint_candidate = JointParkingCandidate(
        candidate_id=candidate_id,
        connector_planner="vln.connector.analytic",
        start_pose=start.to_metadata(),
        connector={"path": [[start.x, start.y, start.yaw_rad]], "path_length_m": 1.0},
        staging_pose={
            "endpoint_id": "staging:controlled",
            "x": candidate.reference_xy[0],
            "y": candidate.reference_xy[1],
            "yaw_rad": candidate.direction.entry_heading_rad,
            "standoff_m": candidate.standoff_m,
            "lateral_m": 0.0,
        },
        approach={"status": "GEOMETRIC_CONTINUITY_VALID"},
        alignment={"status": "ALIGNMENT_OK"},
        entry={"status": "ENTRY_AUDIT_OK"},
        feasible=True,
        classification="FEASIBLE",
        stage_evidence=evidence,
    )
    selected = joint_candidate if with_selected else None
    joint_plan = JointParkingPlan(
        status=(
            JointPlanningStatus.FEASIBLE
            if selected is not None
            else JointPlanningStatus.INFEASIBLE
        ),
        scene_id=planning_input.scene_id,
        target_id=bay.bay_id,
        start_pose=start,
        selected=selected,
        candidates=(joint_candidate,),
        reasons=() if selected is not None else ("no feasible candidate",),
    )
    return SceneDerivedParkingPlan(
        status=STATUS_PRODUCTION_EXECUTABLE if selected is not None else "NO_CONNECTOR_CANDIDATES",
        planning_input=planning_input,
        joint_plan=joint_plan,
        stage_status={
            "production_executable": selected is not None,
            "evidence_sufficient": selected is not None,
        },
        reasons=(),
    )


def _registry(*, with_motion: bool = True) -> SkillRegistry:
    registry = build_production_registry()
    if not with_motion:
        return registry
    link = KernelSessionLink(
        SimpleNamespace(send=lambda request: None),
        session_id="cap15-03-01-test-session",
    )
    delegates = {
        skill_id: KernelMotionDelegate(
            link, lambda inputs: {"outcome": "OK"}, stage_name=skill_id
        )
        for skill_id in (
            "vln.motion.approach",
            "vln.motion.alignment",
            "vln.motion.entry",
            "vln.motion.refinement",
        )
    }
    delegates["vln.scene.reobserve"] = lambda inputs: {"observation": {}}
    attach_stage_executors(registry, delegates)
    return registry


def _plan_metadata_digest(plan: SceneDerivedParkingPlan) -> str:
    return hashlib.sha256(
        json.dumps(
            plan.to_metadata(), sort_keys=True, ensure_ascii=False, default=str
        ).encode("utf-8")
    ).hexdigest()


# --------------------------------------------------------------------------- #
# 1. Complete feasible plan
# --------------------------------------------------------------------------- #


def test_complete_feasible_plan_yields_the_executable_requirement_chain() -> None:
    plan = _controlled_plan()
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(require_refinement=True),
        registry=_registry(),
    )

    assert extraction.status == RequirementExtractionStatus.READY
    for capability in (
        CAPABILITY_APPROACH,
        CAPABILITY_ALIGNMENT,
        CAPABILITY_ENTRY,
        CAPABILITY_POSE_REFINEMENT,
    ):
        requirement = extraction.requirement(capability)
        assert requirement.status == RequirementStatus.REQUIRED_EXECUTABLE
        assert requirement.skill_id
        assert requirement.source_planner_candidate_id == "candidate:controlled"

    edges = set(extraction.dependencies)
    approach_id = extraction.requirement(CAPABILITY_APPROACH).requirement_id
    alignment_id = extraction.requirement(CAPABILITY_ALIGNMENT).requirement_id
    entry_id = extraction.requirement(CAPABILITY_ENTRY).requirement_id
    refine_id = extraction.requirement(CAPABILITY_POSE_REFINEMENT).requirement_id
    assert (approach_id, alignment_id) in edges
    assert (approach_id, entry_id) in edges
    assert (alignment_id, entry_id) in edges
    assert (entry_id, refine_id) in edges
    assert extraction.requirement(CAPABILITY_REOBSERVATION).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert extraction.requirement(CAPABILITY_RECOVERY).status == (
        RequirementStatus.NOT_REQUIRED
    )


# --------------------------------------------------------------------------- #
# 2-3. State already satisfies staging / alignment
# --------------------------------------------------------------------------- #


def test_vehicle_already_at_staging_does_not_produce_approach() -> None:
    plan = _controlled_plan()
    staging = plan.joint_plan.selected.staging_pose
    pose = VehicleStartPose(
        x=staging["x"],
        y=staging["y"],
        z=0.0,
        yaw_rad=staging["yaw_rad"],
        speed_mps=0.0,
        source="test: already at staging",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )

    extraction = extract_skill_requirements(
        plan, current_pose=pose, registry=_registry()
    )

    assert extraction.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert extraction.evidence["staging_satisfied"] is True


def test_satisfied_alignment_does_not_produce_alignment() -> None:
    plan = _controlled_plan()
    target = plan.planning_input.alignment_target
    pose = VehicleStartPose(
        x=target.reference_xy[0],
        y=target.reference_xy[1],
        z=0.0,
        yaw_rad=target.reference_heading_rad,
        speed_mps=0.0,
        source="test: already aligned",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )

    extraction = extract_skill_requirements(
        plan, current_pose=pose, registry=_registry()
    )

    assert extraction.requirement(CAPABILITY_ALIGNMENT).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert extraction.evidence["alignment_satisfied"] is True
    assert extraction.evidence["pose_occupancy"] == "CLEAR"


# --------------------------------------------------------------------------- #
# 4-6. Entry feasibility and missing occupancy evidence
# --------------------------------------------------------------------------- #


def test_unknown_entry_evidence_blocks_entry() -> None:
    plan = _controlled_plan(
        stage_evidence={
            "entry_ok": None,
            "entry_evidence_pending": True,
            "connector_unknown_occupancy": True,
            "connector_geometry_ok": False,
            "classification": "PENDING_BOUNDARY_VERIFICATION",
            "evidence_sufficient": False,
        }
    )
    extraction = extract_skill_requirements(plan, registry=_registry())

    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert entry.status == RequirementStatus.REQUIRED_BLOCKED
    assert entry.blocking_state == RequirementBlockingState.UNKNOWN
    assert "ENTRY_EVIDENCE_PENDING" in entry.unresolved_reasons
    assert extraction.status == RequirementExtractionStatus.EVIDENCE_PENDING


def test_infeasible_entry_geometry_blocks_execution() -> None:
    plan = _controlled_plan(
        region_status="INFEASIBLE", region_production_ready=False
    )
    extraction = extract_skill_requirements(plan, registry=_registry())

    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert entry.status == RequirementStatus.REQUIRED_BLOCKED
    assert entry.blocking_state == RequirementBlockingState.INFEASIBLE
    assert any(
        reason.startswith("DIRECTIONAL_REGION_") for reason in entry.unresolved_reasons
    )
    assert extraction.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.REQUIRED_BLOCKED
    )
    assert extraction.status == RequirementExtractionStatus.INFEASIBLE


def test_missing_slot_occupancy_is_unknown_and_not_clear() -> None:
    plan = _controlled_plan(slot_occupancy=SLOT_OCCUPANCY_UNKNOWN)
    extraction = extract_skill_requirements(plan, registry=_registry())

    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert entry.status == RequirementStatus.REQUIRED_BLOCKED
    assert "SLOT_OCCUPANCY_UNKNOWN" in entry.unresolved_reasons
    assert entry.blocking_state == RequirementBlockingState.UNKNOWN
    reobs = extraction.requirement(CAPABILITY_REOBSERVATION)
    assert reobs.status == RequirementStatus.REQUIRED_BLOCKED
    assert "NO_OBSERVATION_OPPORTUNITY" in reobs.unresolved_reasons


def test_evidence_conflict_is_preserved_and_blocks_entry() -> None:
    plan = _controlled_plan()
    conflict = "cell_clear_vs_obstacle:OLD_CLEAR_VS_NEW_OBSTACLE_CONFLICT"
    before = _plan_metadata_digest(plan)
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(evidence_conflicts=(conflict,)),
        registry=_registry(),
    )

    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert entry.status == RequirementStatus.REQUIRED_BLOCKED
    assert entry.blocking_state == RequirementBlockingState.EVIDENCE_CONFLICT
    assert f"EVIDENCE_CONFLICT:{conflict}" in entry.unresolved_reasons
    assert (
        conflict
        in extraction.evidence["planner_evidence"]["evidence_conflicts"]
    )
    assert extraction.evidence["planner_evidence"]["evidence_conflicts"] == [
        conflict
    ]
    reobs = extraction.requirement(CAPABILITY_REOBSERVATION)
    assert reobs.status == RequirementStatus.REQUIRED_BLOCKED
    assert reobs.blocking_state == RequirementBlockingState.EVIDENCE_CONFLICT
    assert _plan_metadata_digest(plan) == before


# --------------------------------------------------------------------------- #
# 7-8. Re-observation
# --------------------------------------------------------------------------- #


def test_reobservation_is_required_from_a_real_gap() -> None:
    plan = _controlled_plan(slot_occupancy=SLOT_OCCUPANCY_UNKNOWN)
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(
            observation_opportunity=True, observation_source="live capture frame"
        ),
        registry=_registry(),
    )

    reobs = extraction.requirement(CAPABILITY_REOBSERVATION)
    assert reobs.status == RequirementStatus.REQUIRED_EXECUTABLE
    assert reobs.stage == "observation"
    assert reobs.skill_id == "vln.scene.reobserve"
    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert reobs.requirement_id in entry.dependencies
    assert extraction.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.REQUIRED_BLOCKED
    )


def test_no_observation_opportunity_never_fakes_success() -> None:
    plan = _controlled_plan(slot_occupancy=SLOT_OCCUPANCY_UNKNOWN)
    extraction = extract_skill_requirements(plan, registry=_registry())

    reobs = extraction.requirement(CAPABILITY_REOBSERVATION)
    assert reobs.status == RequirementStatus.REQUIRED_BLOCKED
    assert reobs.status != RequirementStatus.REQUIRED_EXECUTABLE
    assert "NO_OBSERVATION_OPPORTUNITY" in reobs.unresolved_reasons


# --------------------------------------------------------------------------- #
# 9-10. Recovery
# --------------------------------------------------------------------------- #


def test_recovery_without_a_legal_path_stays_blocked() -> None:
    plan = _real_plan()
    extraction = extract_skill_requirements(plan, registry=_registry())

    recovery = extraction.requirement(CAPABILITY_RECOVERY)
    assert recovery.status == RequirementStatus.REQUIRED_BLOCKED
    assert recovery.blocking_state == RequirementBlockingState.SAFE_STOP
    assert "NO_LEGAL_RECOVERY_PATH" in recovery.unresolved_reasons


def test_recovery_with_a_registered_skill_is_executable() -> None:
    plan = _real_plan()
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(
            recovery_path_available=True,
            recovery_skill_id="vln.scene.reobserve",
            recovery_action="reobserve",
            recovery_source="session recovery branch",
        ),
        registry=_registry(),
    )

    recovery = extraction.requirement(CAPABILITY_RECOVERY)
    assert recovery.status == RequirementStatus.REQUIRED_EXECUTABLE
    assert recovery.skill_id == "vln.scene.reobserve"
    assert extraction.status == RequirementExtractionStatus.RECOVERY_REQUIRED


# --------------------------------------------------------------------------- #
# 11-12. Dependencies and missing capability
# --------------------------------------------------------------------------- #


def test_dependencies_are_between_required_requirements_only() -> None:
    plan = _controlled_plan()
    staging = plan.joint_plan.selected.staging_pose
    start = plan.planning_input.start
    # The measured start pose is the pose the joint route evidence was built
    # for, so Approach is required and its complete route is proven.
    pose = VehicleStartPose(
        x=start.x,
        y=start.y,
        z=0.0,
        yaw_rad=start.yaw_rad,
        speed_mps=0.0,
        source="test: measured joint start pose",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )
    extraction = extract_skill_requirements(
        plan,
        current_pose=pose,
        evidence=PlannerRequirementEvidence(require_refinement=True),
        registry=_registry(),
    )

    known = {item.requirement_id for item in extraction.requirements}
    for before, after in extraction.dependencies:
        assert before in known and after in known and before != after
    approach = extraction.requirement(CAPABILITY_APPROACH)
    alignment = extraction.requirement(CAPABILITY_ALIGNMENT)
    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert approach.status == RequirementStatus.REQUIRED_EXECUTABLE
    assert alignment.status == RequirementStatus.REQUIRED_EXECUTABLE
    assert alignment.dependencies == (approach.requirement_id,)
    assert entry.dependencies == (
        approach.requirement_id,
        alignment.requirement_id,
    )
    assert extraction.requirement(CAPABILITY_POSE_REFINEMENT).dependencies == (
        entry.requirement_id,
    )

    # The same plan with the vehicle exactly at the staging pose drops the
    # Approach requirement and the corresponding dependency edge.
    at_staging = VehicleStartPose(
        x=staging["x"],
        y=staging["y"],
        z=0.0,
        yaw_rad=staging["yaw_rad"],
        speed_mps=0.0,
        source="test: staging",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )
    skipped = extract_skill_requirements(
        plan,
        current_pose=at_staging,
        evidence=PlannerRequirementEvidence(require_refinement=True),
        registry=_registry(),
    )
    assert skipped.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert skipped.requirement(CAPABILITY_ALIGNMENT).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert skipped.requirement(CAPABILITY_ENTRY).dependencies == ()


def test_missing_skill_capability_fails_closed() -> None:
    plan = _controlled_plan()
    extraction = extract_skill_requirements(plan, registry=SkillRegistry())

    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert entry.status == RequirementStatus.REQUIRED_BLOCKED
    assert entry.blocking_state == RequirementBlockingState.BLOCKED
    assert any(
        "NO_REGISTERED_SKILL_FOR_STAGE:entry" in reason
        for reason in entry.unresolved_reasons
    )
    assert extraction.status != RequirementExtractionStatus.READY


# --------------------------------------------------------------------------- #
# 13-16. State/target sensitivity, identity and provenance
# --------------------------------------------------------------------------- #


def test_different_start_pose_changes_the_requirements() -> None:
    plan = _controlled_plan()
    far = extract_skill_requirements(plan, registry=_registry())
    staging = plan.joint_plan.selected.staging_pose
    at_staging = VehicleStartPose(
        x=staging["x"],
        y=staging["y"],
        z=0.0,
        yaw_rad=staging["yaw_rad"],
        speed_mps=0.0,
        source="test: staging",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )
    near = extract_skill_requirements(
        plan, current_pose=at_staging, registry=_registry()
    )

    assert far.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.REQUIRED_EXECUTABLE
    )
    assert near.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.NOT_REQUIRED
    )


def test_different_target_geometry_changes_the_requirements() -> None:
    feasible = extract_skill_requirements(_controlled_plan(), registry=_registry())
    blocked = extract_skill_requirements(_real_plan(), registry=_registry())

    assert feasible.target_identity["bay_id"] == "fixture_bay"
    assert blocked.target_identity["bay_id"] == "fixture_bay"
    assert feasible.requirement(CAPABILITY_ENTRY).status == (
        RequirementStatus.REQUIRED_EXECUTABLE
    )
    assert blocked.requirement(CAPABILITY_ENTRY).status == (
        RequirementStatus.REQUIRED_BLOCKED
    )
    assert blocked.requirement(CAPABILITY_ENTRY).unresolved_reasons != (
        feasible.requirement(CAPABILITY_ENTRY).unresolved_reasons
    )
    assert blocked.status != RequirementExtractionStatus.READY


def test_candidate_identity_is_preserved_through_the_conversion() -> None:
    plan = _controlled_plan(candidate_id="candidate:identity-check")
    extraction = extract_skill_requirements(plan, registry=_registry())

    assert extraction.target_identity["planner_candidate_id"] == (
        "candidate:identity-check"
    )
    for requirement in extraction.requirements:
        assert requirement.source_planner_candidate_id == "candidate:identity-check"
        assert requirement.target_identity["bay_id"] == "fixture_bay"
        assert requirement.target_identity["slot_node_id"] == "fixture_slot"


def test_original_planner_output_and_provenance_are_not_modified() -> None:
    plan = _controlled_plan()
    before = plan.to_metadata()
    digest = _plan_metadata_digest(plan)
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(require_refinement=True),
        registry=_registry(),
    )

    assert plan.to_metadata() == before
    assert _plan_metadata_digest(plan) == digest
    assert extraction.source_plan_digest == digest
    requirement = extraction.requirement(CAPABILITY_ENTRY)
    assert requirement.evidence_provenance["planner_candidate_id"] == (
        "candidate:controlled"
    )
    assert requirement.evidence_provenance["planning_input_status"] == INPUT_READY
    assert requirement.evidence_provenance["source"] == (
        "vln.carla.scene_derived_planning:plan_scene_derived_parking"
    )


def test_real_cap15_plan_is_reported_as_blocked_not_normalized() -> None:
    plan = _real_plan()
    extraction = extract_skill_requirements(
        plan,
        evidence=PlannerRequirementEvidence(observation_opportunity=False),
        registry=_registry(),
    )

    assert extraction.status != RequirementExtractionStatus.READY
    entry = extraction.requirement(CAPABILITY_ENTRY)
    assert entry.status == RequirementStatus.REQUIRED_BLOCKED
    assert entry.blocking_state in (
        RequirementBlockingState.INFEASIBLE,
        RequirementBlockingState.UNKNOWN,
        RequirementBlockingState.BLOCKED,
    )
    assert "UPSTREAM_ENTRY_NOT_EXECUTABLE" in (
        extraction.requirement(CAPABILITY_APPROACH).unresolved_reasons
    )
    assert extraction.requirement(CAPABILITY_POSE_REFINEMENT).status != (
        RequirementStatus.REQUIRED_EXECUTABLE
    )
    assert extraction.to_metadata()["source_plan_status"] == plan.status

# --------------------------------------------------------------------------- #
# CAP-18.02-04: local Approach feasibility is not route feasibility
# --------------------------------------------------------------------------- #


def _with_selected(plan: SceneDerivedParkingPlan, selected) -> SceneDerivedParkingPlan:
    joint = replace(plan.joint_plan, selected=selected)
    return replace(plan, joint_plan=joint)


def _measured_start(plan: SceneDerivedParkingPlan) -> VehicleStartPose:
    start = plan.planning_input.start
    return VehicleStartPose(
        x=start.x,
        y=start.y,
        z=start.z,
        yaw_rad=start.yaw_rad,
        speed_mps=0.0,
        source="test: measured start",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )


def test_structurally_valid_but_unreachable_approach_is_not_executable() -> None:
    plan = _controlled_plan()
    selected = plan.joint_plan.selected
    stage = dict(selected.stage_evidence)
    # The connector route is not continuous even though the local endpoint
    # and Entry audit are structurally present.
    stage["alignment_continuity_ok"] = False
    plan = _with_selected(
        plan, replace(selected, stage_evidence=stage)
    )

    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    approach = extraction.requirement(CAPABILITY_APPROACH)
    assert approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert approach.blocking_state == RequirementBlockingState.INFEASIBLE
    assert "ROUTE_ALIGNMENT_CONTINUITY_NOT_OK" in approach.unresolved_reasons
    assert extraction.status != RequirementExtractionStatus.READY


def test_local_geometric_candidate_without_complete_route_evidence_is_blocked() -> None:
    plan = _controlled_plan()
    selected = plan.joint_plan.selected
    stage = dict(selected.stage_evidence)
    stage["evidence_sufficient"] = False
    plan = _with_selected(plan, replace(selected, stage_evidence=stage))

    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    approach = extraction.requirement(CAPABILITY_APPROACH)
    assert approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert "ROUTE_EVIDENCE_INSUFFICIENT" in approach.unresolved_reasons
    assert extraction.status != RequirementExtractionStatus.READY


def test_complete_route_evidence_still_advances_the_requirement_chain() -> None:
    plan = _controlled_plan()
    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    assert extraction.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.REQUIRED_EXECUTABLE
    )
    assert extraction.status == RequirementExtractionStatus.READY


def test_stale_ego_pose_or_missing_swept_path_fails_closed() -> None:
    plan = _controlled_plan()
    start = plan.planning_input.start
    stale = VehicleStartPose(
        x=start.x + 0.20,
        y=start.y,
        z=start.z,
        yaw_rad=start.yaw_rad,
        speed_mps=0.0,
        source="test: stale ego pose",
        captured_at_utc=datetime.now(timezone.utc).isoformat(),
    )
    stale_extraction = extract_skill_requirements(
        plan, current_pose=stale, registry=_registry()
    )
    stale_approach = stale_extraction.requirement(CAPABILITY_APPROACH)
    assert stale_approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert any(
        "ROUTE_EVIDENCE_STALE_FOR_CURRENT_POSE" in reason
        for reason in stale_approach.unresolved_reasons
    )

    selected = plan.joint_plan.selected
    plan = _with_selected(plan, replace(selected, connector={}))
    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    approach = extraction.requirement(CAPABILITY_APPROACH)
    assert approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert "ROUTE_SWEPT_PATH_UNAVAILABLE" in approach.unresolved_reasons


def test_unknown_route_clearance_is_never_read_as_clear() -> None:
    plan = _controlled_plan()
    selected = plan.joint_plan.selected
    stage = dict(selected.stage_evidence)
    # The Entry audit is not told about this count; only the route gate sees
    # it and must keep the coverage UNKNOWN instead of claiming CLEAR.
    stage["connector_unknown_occupancy"] = False
    stage["connector_unknown_pose_count"] = 3
    plan = _with_selected(plan, replace(selected, stage_evidence=stage))

    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    approach = extraction.requirement(CAPABILITY_APPROACH)
    assert approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert approach.blocking_state == RequirementBlockingState.UNKNOWN
    assert any(
        reason.startswith("ROUTE_CLEARANCE_UNKNOWN")
        for reason in approach.unresolved_reasons
    )


def test_route_evidence_from_another_target_is_refused() -> None:
    plan = _controlled_plan()
    plan = replace(plan, joint_plan=replace(plan.joint_plan, target_id="other_bay"))
    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    approach = extraction.requirement(CAPABILITY_APPROACH)
    assert approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert "ROUTE_EVIDENCE_TARGET_MISMATCH" in approach.unresolved_reasons


def test_pending_entry_or_boundary_route_evidence_fails_closed() -> None:
    plan = _controlled_plan()
    selected = plan.joint_plan.selected
    stage = dict(selected.stage_evidence)
    stage["entry_ok"] = None
    stage["entry_evidence_pending"] = True
    stage["connector_geometry_ok"] = None
    plan = _with_selected(plan, replace(selected, stage_evidence=stage))

    extraction = extract_skill_requirements(
        plan, current_pose=_measured_start(plan), registry=_registry()
    )
    approach = extraction.requirement(CAPABILITY_APPROACH)
    assert approach.status == RequirementStatus.REQUIRED_BLOCKED
    assert any(
        reason in ("ENTRY_EVIDENCE_PENDING", "CONNECTOR_GEOMETRY_NOT_OK")
        or reason.startswith("ROUTE_")
        for reason in approach.unresolved_reasons
    )
    assert extraction.status != RequirementExtractionStatus.READY


def test_public_route_assessment_reflects_the_joint_route_gate() -> None:
    plan = _controlled_plan()
    assessment = assess_complete_route_feasibility(
        plan, current_pose=_measured_start(plan)
    )
    assert assessment["ok"] is True
    assert assessment["selected_candidate_id"] == "candidate:controlled"
    assert assessment["start_pose_matches_planned"] is True

    selected = plan.joint_plan.selected
    stage = dict(selected.stage_evidence)
    stage["alignment_continuity_ok"] = False
    plan = _with_selected(plan, replace(selected, stage_evidence=stage))
    rejected = assess_complete_route_feasibility(
        plan, current_pose=_measured_start(plan)
    )
    assert rejected["ok"] is False
    assert "ROUTE_ALIGNMENT_CONTINUITY_NOT_OK" in rejected["reasons"]


def test_public_route_assessment_rejects_stale_pose_age() -> None:
    plan = _controlled_plan()
    assessment = assess_complete_route_feasibility(
        plan,
        current_pose=_measured_start(plan),
        max_start_age_s=0.0,
    )
    assert assessment["ok"] is False
    assert any(
        reason.startswith("ROUTE_EVIDENCE_STALE_AGE")
        for reason in assessment["reasons"]
    )
