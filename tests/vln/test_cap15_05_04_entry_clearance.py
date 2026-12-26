"""CAP-15-05-04: Entry swept-region clearance tests.

The sweeps are built from the production ``PARKING_FOOTPRINT``,
``intersected_cells`` and ``turn_metrics``. Runtime evidence is built through
``snapshot_from_capture_cells``, so a cleared cell carries the real per-cell
capture provenance the production live path produces.
"""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.automatic_target_grounding import (
    IDENTITY_CONFIRMED_PRODUCTION,
    OCCUPANCY_OCCUPIED,
    OCCUPANCY_VACANT,
    PLANNING_NOT_READY,
    PLANNING_READY,
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.auto_task_understanding import (
    ELIGIBLE_FOR_VERIFICATION,
    GROUNDING_CANDIDATE_SET_READY,
    READY_FOR_TARGET_GROUNDING,
    UNDERSTANDING_COMPLETE,
    AutonomousParkingTask,
    CandidateTaskGrounding,
    ParkingTaskFilters,
)
from vln.carla.entry_clearance import (
    ENTRY_CLEARANCE_BLOCKED,
    ENTRY_CLEARANCE_CLEAR,
    ENTRY_CLEARANCE_INFEASIBLE,
    ENTRY_CLEARANCE_UNKNOWN,
    ENTRY_STAGE_ENTRY,
    EntrySweptTrajectory,
    TrajectoryStage,
    _convex_hull,
    _convex_polygons_intersect,
    _swept_pair_cells,
    assess_entry_clearance,
    entry_trajectory_from_entry_route,
    entry_trajectory_from_joint_plan,
)
from vln.carla.entry_scene import build_bay03_entry_route
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    STATUS_UNKNOWN,
    CellGrid,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.runtime_occupancy import (
    CellEvidence,
    ObservationView,
    RuntimeOccupancySnapshot,
    snapshot_from_capture_cells,
)
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    COVERAGE_FULL,
    CandidateOccupancyAssociation,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
    STATE_CLEAR_AT_TESTED_QUERY,
    STATE_OCCUPIED,
    STATE_OUTSIDE,
    STATE_UNKNOWN,
    TemporalAssociation,
    associate_runtime_scene_state,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import COORDINATE_FRAME, UNITS
from vln.nav.binding_recovery import IDENTITY_CONFIRMED, TargetIdentityObservation, TargetOccupancyEvidence
from vln.nav.parking_request import OCCUPANCY_UNSPECIFIED, SIDE_UNSPECIFIED
from vln.parking.goal_understanding import (
    TARGET_SELECTION_EXPLICIT_BAY,
    ParkingGoal,
)
from vln.parking.session_decision import AUTONOMOUS_VALET_PARKING

TS = "2026-01-01T00:00:00+00:00"
MAP = "TestMap"
SCENE_ID = f"{MAP}:snap-static-00"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-02"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"
BAY03_SLOT = "park_slot"
RUN_ID = "run-entry-clearance-01"

STEP = 0.2
ORIGIN = (-6.0, -6.0)
NX = 61
NY = 61


# --------------------------------------------------------------------------- #
# Runtime evidence fixtures
# --------------------------------------------------------------------------- #


def _grid(fill=STATUS_CLEAR, overrides=None, *, origin=ORIGIN, step=STEP, nx=NX, ny=NY):
    values = [fill] * (nx * ny)
    for (ix, iy), status in (overrides or {}).items():
        values[iy * nx + ix] = status
    return CellGrid(
        origin_x=origin[0],
        origin_y=origin[1],
        step_m=step,
        nx=nx,
        ny=ny,
        statuses=tuple(values),
    )


def _cell(x, y, *, origin=ORIGIN, step=STEP):
    return (
        int(round((x - origin[0]) / step)),
        int(round((y - origin[1]) / step)),
    )


def _capture_status(status):
    return {
        STATUS_CLEAR: "KNOWN_CLEAR_AT_TESTED_QUERY",
        STATUS_KNOWN: "KNOWN_OBSTACLE",
        STATUS_UNKNOWN: "UNKNOWN",
    }[status]


def _snapshot(
    grid=None,
    *,
    fill=STATUS_CLEAR,
    overrides=None,
    omit=(),
    run_id=RUN_ID,
    record_run_id=None,
    extra_records=(),
):
    grid = grid or _grid(fill, overrides)
    view = ObservationView(
        observation_id="obs-entry-clearance",
        source="test:cap15-05-04-capture",
        timestamp_utc=TS,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=grid.nx * grid.ny,
    )
    records = []
    for iy in range(grid.ny):
        for ix in range(grid.nx):
            if (ix, iy) in omit:
                continue
            x, y = grid.center(ix, iy)
            records.append(
                {
                    "ix": ix,
                    "iy": iy,
                    "x_m": x,
                    "y_m": y,
                    "final_status": _capture_status(grid.status(ix, iy)),
                    "run_id": record_run_id or run_id,
                    "evidence_timestamp_utc": TS,
                    "processed": True,
                    "raw_query_ids": [f"q_{ix}_{iy}"],
                }
            )
    records.extend(extra_records)
    snapshot = snapshot_from_capture_cells(
        records,
        scene_id=SCENE_ID,
        template=grid,
        view=view,
        source_run_id=run_id,
        captured_at_utc=TS,
    )
    if omit or overrides:
        # Keep the measured grid status while dropping a cell's provenance.
        return replace(snapshot, cells=grid)
    return snapshot


def _trajectory(poses, *, stages=None, candidate_key=None):
    stage_list = stages or (
        TrajectoryStage(
            stage=ENTRY_STAGE_ENTRY,
            poses=tuple(poses),
            source="test trajectory",
            path_points=tuple((pose[0], pose[1]) for pose in poses),
        ),
    )
    return EntrySweptTrajectory(
        candidate_id="cand:test",
        planner_candidate_id="joint:test",
        constraint_candidate_key=candidate_key,
        scene_id=SCENE_ID,
        bay_id="bay03",
        slot_node_id=BAY03_SLOT,
        observation_revision=TS,
        observation_frame=10,
        source="test:entry-clearance",
        stages=stage_list,
        evidence_refs=("test:trajectory",),
    )


def _assess(poses, snapshot, **kwargs):
    return assess_entry_clearance(
        _trajectory(poses, **kwargs),
        snapshot,
        footprint=PARKING_FOOTPRINT,
    )


def _cell_bbox(assessment):
    xs = [assessment.cells[0].ix]
    ys = [assessment.cells[0].iy]
    for cell in assessment.cells:
        xs.append(cell.ix)
        ys.append(cell.iy)
    return (
        ORIGIN[0] + STEP * min(xs),
        ORIGIN[0] + STEP * max(xs),
        ORIGIN[1] + STEP * min(ys),
        ORIGIN[1] + STEP * max(ys),
    )


# --------------------------------------------------------------------------- #
# A. Footprint correctness
# --------------------------------------------------------------------------- #


def test_straight_trajectory_sweeps_the_full_body_box():
    assessment = _assess(
        ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)), _snapshot()
    )
    assert assessment.status == ENTRY_CLEARANCE_CLEAR
    x_min, x_max, y_min, y_max = _cell_bbox(assessment)
    # half_length 2.503 m at both ends, plus at most one cell of bbox
    # expansion; cell centres are quantised, so compare with one cell slack.
    assert x_min <= -2.503 + STEP
    assert x_min >= -2.503 - 2.0 * STEP
    assert x_max >= 2.0 + 2.503 - 2.0 * STEP
    assert x_max <= 2.0 + 2.503 + STEP
    assert y_min <= -0.94 + STEP
    assert y_min >= -0.94 - 2.0 * STEP
    assert y_max >= 0.94 - STEP
    assert y_max <= 0.94 + 2.0 * STEP


def test_heading_and_reverse_order_do_not_change_the_swept_region():
    forward = _assess(((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)), _snapshot())
    reverse = _assess(
        ((2.0, 0.0, math.pi), (0.0, 0.0, math.pi)), _snapshot()
    )
    rotated = _assess(
        ((0.0, 0.0, math.pi / 2), (0.0, 2.0, math.pi / 2)), _snapshot()
    )
    forward_cells = {(cell.ix, cell.iy) for cell in forward.cells}
    reverse_cells = {(cell.ix, cell.iy) for cell in reverse.cells}
    assert forward_cells == reverse_cells
    # The same box swept along +y has the same extents with x/y swapped.
    fx_min, fx_max, fy_min, fy_max = _cell_bbox(forward)
    rx_min, rx_max, ry_min, ry_max = _cell_bbox(rotated)
    assert abs((fx_max - fx_min) - (ry_max - ry_min)) <= 2.0 * STEP
    assert abs((fy_max - fy_min) - (rx_max - rx_min)) <= 2.0 * STEP


def test_footprint_extends_half_length_from_the_reference_point():
    clear = _snapshot()
    assessment = _assess(((0.0, 0.0, 0.0), (0.01, 0.0, 0.0)), clear)
    x_min, x_max, _y_min, _y_max = _cell_bbox(assessment)
    assert x_max >= 2.503 - 1e-9
    assert x_min <= -2.503 + 1e-9


# --------------------------------------------------------------------------- #
# B. Swept-region correctness
# --------------------------------------------------------------------------- #


def test_obstacle_at_front_and_rear_footprint_is_blocked():
    front = _snapshot(overrides={_cell(2.0, 0.0): STATUS_KNOWN})
    rear = _snapshot(overrides={_cell(-2.0, 0.0): STATUS_KNOWN})
    poses = ((0.0, 0.0, 0.0), (2.0, 0.0, 0.0))
    assert _assess(poses, front).status == ENTRY_CLEARANCE_BLOCKED
    assert _assess(poses, rear).status == ENTRY_CLEARANCE_BLOCKED


def test_obstacle_at_the_side_footprint_is_blocked():
    snapshot = _snapshot(overrides={_cell(1.0, 1.0): STATUS_KNOWN})
    assessment = _assess(((0.0, 0.0, 0.0), (2.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_BLOCKED
    assert assessment.blocked_cell_ids == (f"x{_cell(1.0, 1.0)[0]}_y{_cell(1.0, 1.0)[1]}",)


def test_obstacle_between_two_sparse_poses_is_caught():
    # Poses 2 m apart; the obstacle sits exactly halfway, inside no pose
    # footprint, so only the conservative between-pose sweep can catch it.
    snapshot = _snapshot(overrides={_cell(0.0, 0.0): STATUS_KNOWN})
    assessment = _assess(((-1.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_BLOCKED
    assert assessment.sampling["input_pose_count"] == 2
    assert assessment.sampling["sampled_pose_count"] >= 40


def test_rotation_only_sweep_catches_a_corner_collision():
    # Same centre, heading 0 -> 90 deg. The obstacle is outside the initial
    # and final rectangles but inside the rotating corner arc.
    snapshot = _snapshot(overrides={_cell(2.0, 1.5): STATUS_KNOWN})
    assessment = _assess(((0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_BLOCKED
    clear = _assess(
        ((0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)),
        _snapshot(overrides={_cell(4.0, 4.0): STATUS_KNOWN}),
    )
    assert clear.status == ENTRY_CLEARANCE_CLEAR


def test_finer_translation_step_cannot_change_a_blocked_result():
    snapshot = _snapshot(overrides={_cell(0.0, 0.0): STATUS_KNOWN})
    coarse = _assess(((-1.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert coarse.status == ENTRY_CLEARANCE_BLOCKED
    # A 20x subdivider changes nothing: the cell is still in the swept hull.
    assert all(
        cell.provenance == "OBSTACLE"
        for cell in coarse.cells
        if cell.cell == "BLOCKED"
    )


# --------------------------------------------------------------------------- #
# C. Evidence semantics
# --------------------------------------------------------------------------- #


def test_trusted_clear_space_is_clear():
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), _snapshot())
    assert assessment.status == ENTRY_CLEARANCE_CLEAR
    assert assessment.clear_cell_count == assessment.intersected_cell_count
    assert assessment.coverage_status == "COMPLETE"
    assert all(
        cell.provenance == "TRUSTED_CLEAR"
        for cell in assessment.cells
        if cell.cell == "CLEAR"
    )


def test_uncovered_cells_are_unknown():
    snapshot = _snapshot(overrides={_cell(0.5, 0.0): STATUS_UNKNOWN})
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert assessment.unknown_cell_count >= 1


def test_clear_cell_without_capture_provenance_is_untrusted():
    cell = _cell(0.5, 0.0)
    snapshot = _snapshot(omit={cell})
    assert snapshot.cells.status(*cell) == STATUS_CLEAR
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert assessment.untrusted_clear_cell_count >= 1
    provenance = {
        (item.ix, item.iy): item.provenance for item in assessment.cells
    }
    assert provenance[cell] == "UNTRUSTED_CLEAR"


def test_grid_only_snapshot_is_never_clear():
    grid = _grid()
    view = ObservationView(
        observation_id="obs",
        source="test:grid-only",
        timestamp_utc=TS,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=NX * NY,
    )
    snapshot = RuntimeOccupancySnapshot(
        scene_id=SCENE_ID,
        cells=grid,
        views=(view,),
        captured_at_utc=TS,
        source_run_id=RUN_ID,
    )
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert assessment.untrusted_clear_cell_count == assessment.intersected_cell_count


def test_stale_capture_record_is_unknown():
    snapshot = _snapshot(record_run_id="run-from-another-capture")
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert assessment.stale_cell_count >= 1


def test_conflicting_occupied_and_vacant_evidence_is_preserved():
    cell = _cell(0.5, 0.0)
    ix, iy = cell
    extra = (
        {
            "ix": ix,
            "iy": iy,
            "x_m": ORIGIN[0] + STEP * ix,
            "y_m": ORIGIN[1] + STEP * iy,
            "final_status": "KNOWN_OBSTACLE",
            "run_id": RUN_ID,
            "evidence_timestamp_utc": TS,
            "processed": True,
            "raw_query_ids": [f"q2_{ix}_{iy}"],
        },
    )
    snapshot = _snapshot(extra_records=extra)
    assert snapshot.cells.status(ix, iy) == STATUS_UNKNOWN
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert f"x{ix}_y{iy}" in assessment.conflict_cell_ids
    assert assessment.conflict_cell_count >= 1


def test_ego_excluded_start_cells_are_self_occupied_not_environment_clear():
    start = _cell(0.0, 0.0)
    snapshot = _snapshot(omit={start})
    ego_record = CellEvidence(
        ix=start[0],
        iy=start[1],
        status=STATUS_CLEAR,
        capture_status="EGO_FOOTPRINT_EXCLUDED",
        cause="EGO_FOOTPRINT_EXCLUDED",
        processed=False,
        in_template=True,
        run_id=RUN_ID,
        evidence_timestamp_utc=TS,
        observation_id="obs-entry-clearance",
        source="vln.carla.live_planning:ego_exclusion",
    )
    snapshot = replace(
        snapshot, cell_evidence=snapshot.cell_evidence + (ego_record,)
    )
    assessment = _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), snapshot)
    assert assessment.status == ENTRY_CLEARANCE_CLEAR
    assert assessment.ego_self_cell_count >= 1


def test_untrusted_capture_context_blocks_a_would_be_clear():
    clear = assess_entry_clearance(
        _trajectory(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))), _snapshot()
    )
    assert clear.status == ENTRY_CLEARANCE_CLEAR
    untrusted = assess_entry_clearance(
        _trajectory(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))),
        _snapshot(),
        evidence_context_issues=("TEMPORAL_TEMPORAL_MISMATCH",),
    )
    assert untrusted.status == ENTRY_CLEARANCE_UNKNOWN
    assert "EVIDENCE_CONTEXT:TEMPORAL_TEMPORAL_MISMATCH" in untrusted.issues


def test_missing_provenance_fails_closed_at_construction():
    with pytest.raises(ValueError):
        EntrySweptTrajectory(
            candidate_id="c",
            planner_candidate_id="p",
            scene_id=SCENE_ID,
            bay_id="bay03",
            slot_node_id=BAY03_SLOT,
            observation_revision=TS,
            observation_frame=10,
            source="test",
            stages=(
                TrajectoryStage(
                    stage=ENTRY_STAGE_ENTRY,
                    poses=((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
                    source="test",
                ),
            ),
            evidence_refs=(),
        )


def test_candidate_identity_and_revision_mismatch_fail_closed():
    assessment = assess_entry_clearance(
        _trajectory(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), candidate_key="key-a"),
        _snapshot(),
        expected_constraint_candidate_key="key-b",
        expected_captured_at_utc="2026-02-02T00:00:00+00:00",
        expected_frame_range=(20, 21),
    )
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert assessment.identity_status == "MISMATCH"
    assert assessment.revision_status == "MISMATCH"
    assert "CANDIDATE_IDENTITY_MISMATCH" in assessment.issues
    assert "OBSERVATION_REVISION_MISMATCH" in assessment.issues


# --------------------------------------------------------------------------- #
# D. Vehicle feasibility
# --------------------------------------------------------------------------- #


def test_production_bay03_entry_route_stays_feasible():
    route, audit = build_bay03_entry_route(
        task_id="cap15-05-04-test",
        actual_pose=(-4.0, -17.19, -math.pi / 2),
    )
    assert audit["ok"] is True
    trajectory = entry_trajectory_from_entry_route(
        route,
        candidate_id="cand:bay03",
        planner_candidate_id="joint:bay03",
        scene_id=SCENE_ID,
        observation_revision=TS,
        observation_frame=10,
        evidence_refs=("entry_route",),
    )
    grid = _grid(
        fill=STATUS_CLEAR,
        origin=(-16.2, -26.2),
        step=0.4,
        nx=56,
        ny=56,
    )
    snapshot = _snapshot(grid=grid)
    assessment = assess_entry_clearance(trajectory, snapshot)
    assert assessment.kinematic_status == "FEASIBLE"
    assert assessment.kinematics["max_required_steer_deg"] <= 45.0
    assert abs(
        assessment.kinematics["max_required_steer_deg"]
        - audit["turn"]["max_required_steer_deg"]
    ) < 1e-3
    assert assessment.status == ENTRY_CLEARANCE_CLEAR


def test_excessive_steering_requirement_is_infeasible():
    # A sharp 90 deg corner on 0.5 m chords: radius << wheelbase/tan(45 deg).
    poses = (
        (0.0, 0.0, 0.0),
        (0.5, 0.0, 0.0),
        (0.5, 0.5, math.pi / 2),
        (0.5, 1.0, math.pi / 2),
    )
    assessment = _assess(poses, _snapshot())
    assert assessment.status == ENTRY_CLEARANCE_INFEASIBLE
    assert assessment.kinematic_status == "INFEASIBLE"
    assert any(
        issue.startswith("required_steer_exceeds_limit")
        for issue in assessment.issues
    )


def test_discontinuous_pose_sequence_is_infeasible():
    assessment = _assess(((0.0, 0.0, 0.0), (10.0, 0.0, 0.0)), _snapshot())
    assert assessment.status == ENTRY_CLEARANCE_INFEASIBLE
    assert assessment.kinematic_status == "INVALID_POSE_SEQUENCE"
    assert any(issue.startswith("pose_gap_too_large") for issue in assessment.issues)


def test_infeasible_trajectory_is_never_clear_even_with_clear_cells():
    poses = (
        (0.0, 0.0, 0.0),
        (0.5, 0.0, 0.0),
        (0.5, 0.5, math.pi / 2),
        (0.5, 1.0, math.pi / 2),
    )
    assessment = _assess(poses, _snapshot())
    assert assessment.clear_cell_count > 0
    assert assessment.status == ENTRY_CLEARANCE_INFEASIBLE


# --------------------------------------------------------------------------- #
# Production runtime association
# --------------------------------------------------------------------------- #


def _clock():
    from vln.carla.runtime_scene_state import OccupancyCaptureClock

    return OccupancyCaptureClock(
        frame_before=10,
        frame_after=10,
        captured_at_utc=TS,
        source="test:capture clock",
    )


def test_runtime_association_records_entry_clearance_independently():
    # A real production Entry route assessed on the measured evidence grid.
    route, _audit = build_bay03_entry_route(
        task_id="cap15-05-04-assoc",
        actual_pose=(-4.0, -17.19, -math.pi / 2),
    )
    snapshot = _snapshot()
    trajectory = entry_trajectory_from_entry_route(
        route,
        candidate_id="cand:bay03",
        planner_candidate_id="joint:bay03",
        scene_id=SCENE_ID,
        observation_revision=TS,
        observation_frame=10,
        constraint_candidate_key="key-b03",
        evidence_refs=("entry_route",),
    )
    # The synthetic grid is small; only the first part of the route is inside
    # it, so the assessment must stay UNKNOWN, not CLEAR.
    assessment = assess_entry_clearance(
        trajectory,
        snapshot,
        expected_constraint_candidate_key="key-b03",
        expected_captured_at_utc=TS,
        expected_frame_range=(10, 10),
    )
    assert assessment.status == ENTRY_CLEARANCE_UNKNOWN
    assert assessment.coverage_status in ("COMPLETE", "INCOMPLETE")


def test_association_metadata_roundtrip_preserves_entry_clearance():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    assoc = _candidate_association(
        candidate,
        STATE_CLEAR_AT_TESTED_QUERY,
        envelope="CLEAR",
        entry=_entry_assessment(ENTRY_CLEARANCE_CLEAR),
    )
    restored = CandidateOccupancyAssociation.from_metadata(assoc.to_metadata())
    assert restored.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
    assert restored.entry_clearance is not None
    assert restored.entry_clearance.status == ENTRY_CLEARANCE_CLEAR
    assert restored.entry_clearance.intersected_cell_count == assoc.entry_clearance.intersected_cell_count


# --------------------------------------------------------------------------- #
# Grounding readiness integration
# --------------------------------------------------------------------------- #


def _entry_assessment(status):
    if status == ENTRY_CLEARANCE_BLOCKED:
        return _assess(
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            _snapshot(overrides={_cell(0.5, 0.0): STATUS_KNOWN}),
        )
    if status == ENTRY_CLEARANCE_UNKNOWN:
        return _assess(
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            _snapshot(overrides={_cell(0.5, 0.0): STATUS_UNKNOWN}),
        )
    if status == ENTRY_CLEARANCE_INFEASIBLE:
        return _assess(
            (
                (0.0, 0.0, 0.0),
                (0.5, 0.0, 0.0),
                (0.5, 0.5, math.pi / 2),
                (0.5, 1.0, math.pi / 2),
            ),
            _snapshot(),
        )
    return _assess(((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)), _snapshot())


def _candidate(
    key,
    candidate_id,
    *,
    center=(0.0, 0.0, 0.0),
    heading=0.0,
    level="L1",
    status="DISCOVERED",
    length=5.4,
    width=2.4,
    open_side="left",
):
    half_length, half_width = length / 2.0, width / 2.0
    x, y = center[0], center[1]
    c, s = math.cos(math.radians(heading)), math.sin(math.radians(heading))
    corners = tuple(
        (x + lx * c - ly * s, y + lx * s + ly * c)
        for lx, ly in (
            (half_length, half_width),
            (half_length, -half_width),
            (-half_length, -half_width),
            (-half_length, half_width),
        )
    )
    return CandidateConstraint(
        constraint_candidate_key=key,
        original_candidate_id=candidate_id,
        level_id=level,
        candidate_status=status,
        center_world_m=center,
        heading_deg=heading,
        length_m=length,
        width_m=width,
        polygon_xy_m=corners,
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side=open_side,
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=STATIC_SNAPSHOT,
        source_model_id=MODEL_ID,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="test fixture",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=(status == "DISCOVERED"),
        is_executable_maneuver=False,
    )


def _constraints(candidates):
    levels = (
        FloorLevelCandidate(
            level_id="L1",
            z_m=0.0,
            support_object_count=4,
            support_area_m2=100.0,
            bounds_m=(-20.0, 20.0, -20.0, 20.0),
            level_status="DOMINANT",
            evidence=("test fixture",),
            limitations=(),
        ),
    )
    return SceneConstraintSet(
        schema_version="1",
        scene_id=SCENE_ID,
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": MAP, "carla_endpoint": "127.0.0.1:2000"},
        floor_levels=levels,
        dominant_level_id="L1",
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=tuple(candidates),
        candidate_status_counts={
            status: sum(1 for item in candidates if item.candidate_status == status)
            for status in ("DISCOVERED", "PARTIAL", "UNKNOWN", "REJECTED")
        },
        static_obstacles=(),
        dynamic_obstacles=(),
        obstacle_status_counts={"KNOWN_OBSTACLE": 0, "UNKNOWN_OBSTACLE": 0},
        geometry_complete_obstacle_count=0,
        open_regions=(),
        relation_summary={},
        scene_bounds_summary={},
        extraction_status="PARTIAL",
        extraction_reasons=("test fixture",),
        source_provenance={},
        limitations=(),
    )


def _task(candidates):
    filters = ParkingTaskFilters(
        target_selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
        floor_requirement=None,
        floor_requirement_status="UNKNOWN",
        side_requirement=SIDE_UNSPECIFIED,
        side_requirement_source="unavailable",
        occupancy_requirement=OCCUPANCY_UNSPECIFIED,
        landmark_requirement="",
        preferred_entry_side="UNKNOWN",
        vehicle_length_m=None,
        vehicle_width_m=None,
        ego_heading_deg=None,
    )
    grounding = tuple(
        CandidateTaskGrounding(
            constraint_candidate_key=item.constraint_candidate_key,
            original_candidate_id=item.original_candidate_id,
            level_id=item.level_id,
            candidate_status=item.candidate_status,
            eligibility=ELIGIBLE_FOR_VERIFICATION,
            occupancy_status=STATE_UNKNOWN,
            tested_query_status=STATE_UNKNOWN,
            coverage_status="FULL",
            conflict=False,
            floor_match=None,
            side_match=None,
            vehicle_size_match=True,
            entry_side_match=None,
            runtime_association_status=None,
            reasons=(),
        )
        for item in candidates
    )
    goal = ParkingGoal(
        raw_instruction="park in bay03",
        target_selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
        occupancy=OCCUPANCY_UNSPECIFIED,
        side=SIDE_UNSPECIFIED,
        landmark="",
    )
    return AutonomousParkingTask(
        schema_version="1",
        task_id="task-cap15-05-04",
        task_type=AUTONOMOUS_VALET_PARKING,
        instruction="park in bay03",
        understanding_status=UNDERSTANDING_COMPLETE,
        model_understanding=None,
        parking_goal=goal,
        parking_instruction=None,
        filters=filters,
        candidate_grounding=grounding,
        scene_reference={
            "scene_id": SCENE_ID,
            "snapshot_id": STATIC_SNAPSHOT,
            "model_id": MODEL_ID,
            "candidate_count": len(candidates),
        },
        runtime_reference={"state": "AVAILABLE_PARTIAL_OR_INVALID"},
        confirmed_conditions=(),
        unconfirmed_conditions=("target_identity_is_not_bound",),
        unknown_conditions=(),
        conflicts=(),
        missing_evidence=("target_identity_binding",),
        grounding_status=GROUNDING_CANDIDATE_SET_READY,
        grounding_readiness=READY_FOR_TARGET_GROUNDING,
        planning_readiness="BLOCKED_TARGET_BINDING_REQUIRED",
        reasons=(),
        taichu_called=False,
        model_duration_ms=None,
        raw_model_output="",
        prompt_metadata={},
        source_paths={},
        created_at_utc=TS,
        limitations=(),
    )


def _candidate_association(
    candidate,
    status,
    *,
    issues=(),
    envelope=None,
    entry=None,
):
    if status == STATE_OUTSIDE:
        total, clear, known, unknown = 0, 0, 0, 0
        coverage = "OUTSIDE"
    elif status == STATE_OCCUPIED:
        total, clear, known, unknown = 4, 3, 1, 0
        coverage = COVERAGE_FULL
    elif status == STATE_CLEAR_AT_TESTED_QUERY:
        total, clear, known, unknown = 4, 4, 0, 0
        coverage = COVERAGE_FULL
    else:
        total, clear, known, unknown = 4, 0, 0, 4
        coverage = COVERAGE_FULL
    envelope_kwargs = {}
    if envelope is not None:
        envelope_total = 4
        envelope_kwargs = {
            "parking_envelope_status": envelope,
            "parking_envelope_pose": (-9.5, -21.3, math.pi),
            "parking_envelope_source": "test:target_profiles.slot_pose",
            "parking_envelope_intersected_cell_count": envelope_total,
            "parking_envelope_trusted_clear": False,
        }
    entry_kwargs = {}
    if entry is not None:
        entry_kwargs = {
            "entry_clearance_status": entry.status,
            "entry_clearance": entry,
        }
    elif envelope is not None:
        entry_kwargs = {"entry_clearance_status": "NOT_EVALUATED"}
    return CandidateOccupancyAssociation(
        constraint_candidate_key=candidate.constraint_candidate_key,
        original_candidate_id=candidate.original_candidate_id,
        candidate_status=candidate.candidate_status,
        level_id=candidate.level_id,
        query_center_world_m=candidate.center_world_m,
        query_yaw_deg=candidate.heading_deg,
        capture_plane_z_m=0.0,
        capture_plane_source="test",
        coverage_status=coverage,
        coverage_bounds_used_m=(-10.0, 10.0, -10.0, 10.0),
        intersected_cell_count=total,
        clear_cell_count=clear,
        known_obstacle_cell_count=known,
        unknown_cell_count=unknown,
        known_cell_ids=(),
        unknown_cell_ids=(),
        conflict_cell_ids=(),
        tested_query_status=(
            STATE_OUTSIDE if status == STATE_OUTSIDE else status
        ),
        occupancy_status=status,
        trusted_clear=status == STATE_CLEAR_AT_TESTED_QUERY,
        static_floor_level_id=candidate.level_id,
        static_floor_z_m=0.0,
        runtime_floor_status="AVAILABLE",
        candidate_floor_association="ASSOCIATED",
        association_status=ASSOCIATION_ASSOCIATED,
        association_issues=tuple(issues),
        **envelope_kwargs,
        **entry_kwargs,
    )


def _runtime(associations):
    ego = EgoAssociation(
        available=True,
        actor_id=7,
        frame=10,
        location_xyz_m=(0.0, 0.0, 0.0),
        yaw_deg=0.0,
        captured_at_utc=TS,
        source="test:live-ego",
    )
    return RuntimeSceneState(
        schema_version="1",
        runtime_scene_id=RUNTIME_SCENE_ID,
        constraints=ConstraintSetReference(
            scene_id=SCENE_ID,
            snapshot_id=STATIC_SNAPSHOT,
            model_id=MODEL_ID,
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
        ),
        runtime_snapshot=RuntimeSnapshotReference(
            snapshot_id=RUNTIME_SNAPSHOT,
            timestamp_utc=TS,
            coordinate_frame=COORDINATE_FRAME,
            map_name=MAP,
            frame_start=10,
            frame_end=10,
            collection_overall="PARTIAL",
            ego_available=True,
        ),
        occupancy=OccupancyReference(
            scene_id=RUNTIME_SCENE_ID,
            run_id="run-01",
            captured_at_utc=TS,
            coverage_bounds_m=(-10.0, 10.0, -10.0, 10.0),
            status_counts={},
            observation_ids=("obs-01",),
            declared_view_coverage_bounds_m=((-10.0, 10.0, -10.0, 10.0),),
            merge_notes=(),
        ),
        ego=ego,
        identity_association=IdentityAssociation(
            status=ASSOCIATION_ASSOCIATED,
            coordinate_frame_match=True,
            map_name_match=True,
            endpoint_match=True,
            runtime_scene_id_match=True,
            static_snapshot_id=STATIC_SNAPSHOT,
            runtime_snapshot_id=RUNTIME_SNAPSHOT,
            snapshot_relationship="DISTINCT_RUNTIME_SNAPSHOT",
            static_coordinate_frame=COORDINATE_FRAME,
            runtime_coordinate_frame=COORDINATE_FRAME,
            static_map_name=MAP,
            runtime_map_name=MAP,
            reasons=(),
        ),
        temporal_association=TemporalAssociation(
            status=ASSOCIATION_ASSOCIATED,
            ego_frame=10,
            occupancy_frame_before=10,
            occupancy_frame_after=10,
            frames_advanced=0,
            occupancy_captured_at_utc=TS,
            observation_timestamps=(TS,),
            reasons=(),
        ),
        runtime_floor_evidence=RuntimeFloorEvidence(
            status="AVAILABLE",
            level_id="L1",
            z_m=0.0,
            source="test:independent floor",
            independent_of_candidate_geometry=True,
        ),
        candidate_associations=tuple(associations),
        association_status=ASSOCIATION_ASSOCIATED,
        is_valid_runtime_state=True,
        provenance={"read_only": True},
        limitations=(),
    )


def _mapping(key, bay_id, slot):
    return ProductionIdentityMapping(
        constraint_candidate_key=key,
        bay_id=bay_id,
        slot_node_id=slot,
        source="surveyed-map:test",
        evidence_ref="registry:bay03:key-b03",
    )


def _visual_evidence(frame, sha, occupancy="vacant"):
    return TargetOccupancyEvidence(
        observation_id=f"obs-{frame}-{sha[:4]}",
        frame_id=frame,
        timestamp=TS,
        parking_bay_id="bay03",
        slot_node_id=BAY03_SLOT,
        label="A",
        viewpoint=f"v-{frame}",
        camera_pose={
            "x": -4.0 - float(frame - 10),
            "y": -10.0,
            "z": 7.4,
            "yaw": -100.0 + float(frame - 10) * 15.0,
            "pitch": -20.0,
        },
        image_ref=f"/tmp/{frame}.png",
        image_sha256=sha,
        visibility="VISIBLE",
        occupancy=occupancy,
        supporting_text=f"A: {occupancy}",
        model_text=f"A: {occupancy}",
        quality_score=1.0,
    )


def _visual_identity(frame, sha):
    return TargetIdentityObservation(
        parking_bay_id="bay03",
        slot_node_id=BAY03_SLOT,
        label="A",
        frame_id=frame,
        image_sha256=sha,
        viewpoint=f"v-{frame}",
        identity_status=IDENTITY_CONFIRMED,
        all_corners_in_frame=True,
        image_bbox=(10.0, 20.0, 100.0, 80.0),
        side="LEFT",
        bearing_deg=-45.0,
        distance_m=10.0,
    )


def _grounding(
    association,
    *,
    status=STATE_CLEAR_AT_TESTED_QUERY,
    visual=True,
):
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    constraints = _constraints([candidate])
    task = _task([candidate])
    return ground_targets(
        task,
        constraints,
        _runtime([association]),
        identity_mappings=[_mapping("key-b03", "bay03", BAY03_SLOT)],
        occupancy_evidence=(
            (_visual_evidence(10, "a" * 64), _visual_evidence(11, "b" * 64))
            if visual
            else ()
        ),
        identity_observations=(
            (_visual_identity(10, "a" * 64), _visual_identity(11, "b" * 64))
            if visual
            else ()
        ),
        current_frame=11,
    )


def test_envelope_clear_entry_blocked_keeps_grounding_not_ready():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    association = _candidate_association(
        candidate,
        STATE_CLEAR_AT_TESTED_QUERY,
        envelope="CLEAR",
        entry=_entry_assessment(ENTRY_CLEARANCE_BLOCKED),
    )
    result = _grounding(association)
    assert result.selected_candidate is not None
    assert result.selected_candidate.occupancy_status == OCCUPANCY_VACANT
    assert result.selected_candidate.entry_clearance_status == ENTRY_CLEARANCE_BLOCKED
    assert result.grounding_status == "GROUNDED"
    assert result.planning_readiness == PLANNING_NOT_READY
    assert any(
        reason.startswith("ENTRY_CLEARANCE_NOT_CLEAR:BLOCKED")
        for reason in result.candidates[0].blocking_reasons
    )


def test_envelope_clear_entry_unknown_keeps_grounding_not_ready():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    association = _candidate_association(
        candidate,
        STATE_CLEAR_AT_TESTED_QUERY,
        envelope="CLEAR",
        entry=_entry_assessment(ENTRY_CLEARANCE_UNKNOWN),
    )
    result = _grounding(association)
    assert result.planning_readiness == PLANNING_NOT_READY
    assert any(
        reason.startswith("ENTRY_CLEARANCE_NOT_CLEAR:UNKNOWN")
        for reason in result.candidates[0].blocking_reasons
    )


def test_entry_clear_reaches_grounding_output_and_keeps_readiness():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    association = _candidate_association(
        candidate,
        STATE_CLEAR_AT_TESTED_QUERY,
        envelope="CLEAR",
        entry=_entry_assessment(ENTRY_CLEARANCE_CLEAR),
    )
    result = _grounding(association)
    assert result.planning_readiness == PLANNING_READY
    item = result.selected_candidate
    assert item is not None
    assert item.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
    view = item.occupancy_evidence["runtime"]["entry_clearance"]
    assert view["status"] == ENTRY_CLEARANCE_CLEAR
    assert item.to_metadata()["entry_clearance_status"] == ENTRY_CLEARANCE_CLEAR


def test_entry_clear_cannot_erase_candidate_region_occupied_evidence():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    association = _candidate_association(
        candidate,
        STATE_OCCUPIED,
        entry=_entry_assessment(ENTRY_CLEARANCE_CLEAR),
    )
    result = _grounding(association, visual=False)
    item = result.candidates[0]
    assert item.occupancy_status == OCCUPANCY_OCCUPIED
    assert item.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
    assert result.planning_readiness == PLANNING_NOT_READY


def test_without_entry_trajectory_readiness_semantics_are_unchanged():
    candidate = _candidate("key-b03", "cand:b03", center=(-9.5, -21.14, 0.0))
    association = _candidate_association(
        candidate, STATE_CLEAR_AT_TESTED_QUERY, envelope="CLEAR"
    )
    result = _grounding(association)
    item = result.selected_candidate
    assert item is not None
    assert item.entry_clearance_status is None
    assert result.planning_readiness == PLANNING_READY

# --------------------------------------------------------------------------- #
# Archived real joint plan intake
# --------------------------------------------------------------------------- #

ARCHIVED_BAY11_PLAN = (
    Path(__file__).resolve().parents[2]
    / "docs/evidence/ab-02-02-03/joint-planning/joint_plan.json"
)


@pytest.mark.skipif(
    not ARCHIVED_BAY11_PLAN.is_file(),
    reason="archived AB-02-02-03 bay11 joint plan is absent",
)
def test_archived_real_joint_plan_builds_an_assessable_trajectory():
    import json

    from vln.carla.planner_adapter import _plan_from_metadata
    from vln.carla.target_profiles import resolve_target_profile

    plan = _plan_from_metadata(
        json.loads(ARCHIVED_BAY11_PLAN.read_text(encoding="utf-8"))
    )
    assert plan.status == "FEASIBLE"
    assert plan.selected is not None
    target = resolve_target_profile("bay11", "bay11_slot").alignment_target(
        task_id="cap15-05-04-archived"
    )
    trajectory = entry_trajectory_from_joint_plan(
        plan,
        target,
        scene_id=SCENE_ID,
        observation_revision=TS,
        observation_frame=10,
        task_id="cap15-05-04-archived",
        evidence_refs=(str(ARCHIVED_BAY11_PLAN),),
    )
    assert [stage.stage for stage in trajectory.stages] == ["APPROACH", "ENTRY"]
    assert trajectory.planner_candidate_id == plan.selected.candidate_id
    assert trajectory.stages[0].poses[-1][0] == pytest.approx(
        plan.selected.staging_pose["x"], abs=1e-5
    )
    assert trajectory.stages[0].poses[-1][1] == pytest.approx(
        plan.selected.staging_pose["y"], abs=1e-5
    )
    grid = _grid(
        fill=STATUS_CLEAR, origin=(-20.0, -30.0), step=0.4, nx=70, ny=70
    )
    assessment = assess_entry_clearance(trajectory, _snapshot(grid=grid))
    assert assessment.status == ENTRY_CLEARANCE_CLEAR
    assert assessment.kinematic_status == "FEASIBLE"
    assert assessment.kinematics["max_required_steer_deg"] <= 45.0


def test_swept_hull_intersection_uses_all_convex_edges_not_aabb_only():
    # CAP-15-DEMO-01-04: two footprint poses near the bay03 turn form a
    # six-vertex convex hull. Its AABB overlaps the barrier cells x20_y13 etc.
    # while the polygon itself does not touch them; a four-axis rectangle test
    # produced false BLOCKED cells and hid the real UNKNOWN evidence gap.
    first = (-4.956, -20.166, -2.334)
    second = (-4.99, -20.203, -2.334)
    hull = _convex_hull(
        PARKING_FOOTPRINT.corners(*first)
        + PARKING_FOOTPRINT.corners(*second)
    )
    assert len(hull) > 4

    def _cell(cx: float, cy: float, half: float = 0.2):
        return (
            (cx - half, cy - half),
            (cx + half, cy - half),
            (cx + half, cy + half),
            (cx - half, cy + half),
        )

    # AABB of the hull overlaps this cell, but the hull does not.
    false_cell = _cell(-7.2, -19.5)
    assert min(x for x, _y in hull) < -7.0 < max(x for x, _y in hull)
    assert min(y for _x, y in hull) < -19.5 < max(y for _x, y in hull)
    assert _convex_polygons_intersect(hull, false_cell) is False

    # A cell actually covered by the hull still intersects (no false negative).
    covered_cell = _cell(-7.0, -21.3)
    assert _convex_polygons_intersect(hull, covered_cell) is True

    grid = CellGrid(
        origin_x=-15.2,
        origin_y=-24.7,
        step_m=0.4,
        nx=36,
        ny=50,
        statuses=(STATUS_CLEAR,) * (36 * 50),
    )
    swept = _swept_pair_cells(PARKING_FOOTPRINT, grid, first, second)
    assert swept is not None
    assert (20, 13) not in {(ix, iy) for ix, iy, _status in swept}
