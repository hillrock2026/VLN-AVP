"""CAP-15-05-05-01: candidate-first two-stage live grounding tests.

The scene fixtures are the real CAP-15-04-03 live snapshot and the constraints
derived from it (real bay03/bay11 measured geometry, real ego pose). The
occupancy capture is a synthetic ray-cast result over that real scene: every
cell carries the same per-cell capture provenance the production live capture
writes, and the floor measurement uses the real static level height. The joint
plan is produced by the unchanged production planner from the real ego start.
No CARLA, Taichu or Kernel call is involved.
"""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest

from vln.carla.auto_task_understanding import (
    ELIGIBLE_FOR_VERIFICATION,
    GROUNDING_CANDIDATE_SET_READY,
    READY_FOR_TARGET_GROUNDING,
    UNDERSTANDING_COMPLETE,
    AutonomousParkingTask,
    CandidateTaskGrounding,
    ParkingTaskFilters,
)
from vln.carla.automatic_target_grounding import (
    OCCUPANCY_CONFLICT,
    PLANNING_NOT_READY,
    PLANNING_READY,
)
from vln.carla.entry_clearance import (
    ENTRY_CLEARANCE_BLOCKED,
    ENTRY_CLEARANCE_CLEAR,
    ENTRY_CLEARANCE_UNKNOWN,
    _swept_pair_cells,
    entry_trajectory_from_joint_candidate,
)
from vln.carla.joint_parking import VehicleStartPose, plan_joint_parking
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.carla.live_candidate_grounding import (
    EVALUATION_EVALUATED,
    EVALUATION_REJECTED_BY_PLANNER,
    EVALUATION_TRAJECTORY_UNAVAILABLE,
    LiveCandidateGrounding,
    compose_adapter_result_for_candidate,
    evaluate_live_candidate_grounding,
)
from vln.carla.live_planning import (
    LiveOccupancyCapture,
    derive_live_bay_identities,
    qualified_identity_mappings,
)
from vln.carla.north_w6_connector_search import (
    STATUS_CLEAR,
    STATUS_KNOWN,
    CellGrid,
)
from vln.carla.planner_adapter import replay_adapter_result_from_joint_plan
from vln.carla.runtime_occupancy import (
    ObservationView,
    snapshot_from_capture_cells,
)
from vln.carla.runtime_floor_evidence import (
    FloorCellSample,
    RuntimeFloorMeasurement,
)
from vln.carla.scene_constraints import extract_scene_constraints
from vln.carla.scene_geometry import DiscoveryConfig, reconstruct_scene_geometry
from vln.carla.scene_snapshot import load_scene_snapshot
from vln.nav.binding_recovery import (
    IDENTITY_CONFIRMED,
    TargetIdentityObservation,
    TargetOccupancyEvidence,
)
from vln.nav.parking_request import OCCUPANCY_UNSPECIFIED, SIDE_UNSPECIFIED
from vln.parking.goal_understanding import (
    TARGET_SELECTION_EXPLICIT_BAY,
    ParkingGoal,
)
from vln.parking.session_decision import AUTONOMOUS_VALET_PARKING
from vln.skills.production_stages import resolve_measured_alignment_target

REPO_ROOT = Path(__file__).resolve().parents[2]
EVIDENCE = (
    REPO_ROOT / "docs/evidence/cap-15-04-03/carla/run-01/phase1-screening"
)
SNAPSHOT = EVIDENCE / "live_scene_snapshot.json"

GRID_ORIGIN = (-16.0, -26.0)
GRID_STEP = 0.4
GRID_NX = 48
GRID_NY = 56
GROUND_Z = 5.785045525714286
RUN_ID = "cap-15-05-05-01-capture"
BAY03_LEVEL = "L5.785"

pytestmark = pytest.mark.skipif(
    not SNAPSHOT.is_file(),
    reason="CAP-15-04-03 live scene snapshot is absent",
)


def _cell(x: float, y: float) -> tuple[int, int]:
    return (
        int(round((x - GRID_ORIGIN[0]) / GRID_STEP)),
        int(round((y - GRID_ORIGIN[1]) / GRID_STEP)),
    )


def _capture(
    *,
    known_cells=(),
    omit_cells=(),
    frame_before: int,
    frame_after: int,
    captured_at_utc: str,
    scene_id: str,
):
    statuses = [STATUS_CLEAR] * (GRID_NX * GRID_NY)
    for ix, iy in known_cells:
        statuses[iy * GRID_NX + ix] = STATUS_KNOWN
    grid = CellGrid(
        origin_x=GRID_ORIGIN[0],
        origin_y=GRID_ORIGIN[1],
        step_m=GRID_STEP,
        nx=GRID_NX,
        ny=GRID_NY,
        statuses=tuple(statuses),
    )
    view = ObservationView(
        observation_id="obs-cap-15-05-05-01",
        source="test:cap15-05-05-01-capture",
        timestamp_utc=captured_at_utc,
        coverage_bounds_m=grid.coverage_bounds,
        cell_count=GRID_NX * GRID_NY,
    )
    omitted = set(omit_cells)
    records = []
    for iy in range(GRID_NY):
        for ix in range(GRID_NX):
            if (ix, iy) in omitted:
                continue
            x, y = grid.center(ix, iy)
            records.append(
                {
                    "ix": ix,
                    "iy": iy,
                    "x_m": x,
                    "y_m": y,
                    "final_status": {
                        STATUS_CLEAR: "KNOWN_CLEAR_AT_TESTED_QUERY",
                        STATUS_KNOWN: "KNOWN_OBSTACLE",
                    }[grid.status(ix, iy)],
                    "run_id": RUN_ID,
                    "evidence_timestamp_utc": captured_at_utc,
                    "processed": True,
                    "raw_query_ids": [f"q_{ix}_{iy}"],
                }
            )
    occupancy = snapshot_from_capture_cells(
        records,
        scene_id=scene_id,
        template=grid,
        view=view,
        source_run_id=RUN_ID,
        captured_at_utc=captured_at_utc,
    )
    if omitted:
        # The grid status projection stays CLEAR while that cell's capture
        # provenance is gone: the clearance trust gate must catch it.
        occupancy = replace(occupancy, cells=grid)
    samples = tuple(
        FloorCellSample(
            ix=ix,
            iy=iy,
            x_m=grid.center(ix, iy)[0],
            y_m=grid.center(ix, iy)[1],
            status="VALID",
            cause=None,
            ground_z_m=GROUND_Z,
            query_id=f"g_{ix}_{iy}",
            timestamp_utc=captured_at_utc,
            hit_count=1,
            attributed_hit_count=1,
        )
        for iy in range(GRID_NY)
        for ix in range(GRID_NX)
    )
    floor = RuntimeFloorMeasurement(
        scene_id=scene_id,
        run_id=RUN_ID,
        captured_at_utc=captured_at_utc,
        frame_before=frame_before,
        frame_after=frame_after,
        expected_ground_top_m=5.82,
        method="test:world.cast_ray downward ground_probe",
        samples=samples,
    )
    return LiveOccupancyCapture(
        occupancy=occupancy,
        grid=grid,
        frame_before=frame_before,
        frame_after=frame_after,
        captured_at_utc=captured_at_utc,
        ego_excluded_cell_count=0,
        original_status_counts={"CLEAR": GRID_NX * GRID_NY},
        spec_metadata={},
        floor_measurement=floor,
    )


def _visual_evidence(frame: int, sha: str, occupancy: str, ts: str):
    return TargetOccupancyEvidence(
        observation_id=f"obs-{frame}-{sha[:4]}",
        frame_id=frame,
        timestamp=ts,
        parking_bay_id="bay03",
        slot_node_id="park_slot",
        label="A",
        viewpoint=f"v-{frame}",
        camera_pose={
            "x": -4.0 - float(frame % 1000),
            "y": -10.0,
            "z": 7.4,
            "yaw": -100.0 + float(frame % 1000) * 15.0,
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


def _identity_observation(frame: int, sha: str):
    return TargetIdentityObservation(
        parking_bay_id="bay03",
        slot_node_id="park_slot",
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


@pytest.fixture(scope="module")
def scene(tmp_path_factory):
    snapshot = load_scene_snapshot(SNAPSHOT)
    scene_id = (
        f"{snapshot.world_identity['map_name']}:{snapshot.snapshot_id}"
    )
    model = reconstruct_scene_geometry(
        snapshot,
        config=DiscoveryConfig(grid_resolution_m=0.5),
        discover_candidates=True,
        source_snapshot_path=str(SNAPSHOT),
    )
    constraints = extract_scene_constraints(
        model, scene_id=scene_id, source_model_path=str(SNAPSHOT)
    )
    target = resolve_measured_alignment_target(
        "bay03", "park_slot", task_id="cap-15-05-05-01"
    )
    identities = derive_live_bay_identities(constraints)
    mappings = qualified_identity_mappings(identities)
    key = next(
        item.candidate_key
        for item in identities
        if item.bay_id == "bay03" and item.qualified
    )
    ego = snapshot.ego_state
    capture = _capture(
        frame_before=ego.frame,
        frame_after=ego.frame,
        captured_at_utc=snapshot.timestamp_utc,
        scene_id=scene_id,
    )
    start = VehicleStartPose(
        x=float(ego.world_location.x),
        y=float(ego.world_location.y),
        z=float(ego.world_location.z),
        yaw_rad=math.radians(float(ego.world_rotation.yaw_deg)),
        speed_mps=0.0,
        source="real CAP-15-04-03 snapshot ego",
        captured_at_utc=snapshot.timestamp_utc,
        frame=ego.frame,
    )
    plan = plan_joint_parking(
        target,
        start,
        capture.grid,
        evidence_dir=tmp_path_factory.mktemp("cap-15-05-05-01-planning"),
        scene_id=scene_id,
        max_endpoints=5,
        max_candidates=40,
    )
    candidates = list(constraints.candidates)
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
            occupancy_status="UNKNOWN",
            tested_query_status="UNKNOWN",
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
    task = AutonomousParkingTask(
        schema_version="1",
        task_id="cap-15-05-05-01",
        task_type=AUTONOMOUS_VALET_PARKING,
        instruction="park in bay03",
        understanding_status=UNDERSTANDING_COMPLETE,
        model_understanding=None,
        parking_goal=goal,
        parking_instruction=None,
        filters=filters,
        candidate_grounding=grounding,
        scene_reference={
            "scene_id": scene_id,
            "snapshot_id": snapshot.snapshot_id,
            "model_id": model.model_id,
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
        created_at_utc=snapshot.timestamp_utc,
        limitations=(),
    )
    return {
        "snapshot": snapshot,
        "scene_id": scene_id,
        "constraints": constraints,
        "target": target,
        "mappings": mappings,
        "key": key,
        "capture": capture,
        "frame": ego.frame,
        "ts": snapshot.timestamp_utc,
        "plan": plan,
        "task": task,
    }


def _evaluate(scene, capture, *, occupancy="vacant", plan=None, max_candidates=8):
    frame = scene["frame"]
    ts = scene["ts"]
    occupied = occupancy == "occupied"
    evidence = (
        _visual_evidence(frame, "a" * 64, "occupied" if occupied else "vacant", ts),
        _visual_evidence(
            frame + 1,
            "b" * 64,
            "vacant" if occupancy != "conflict" else "vacant",
            ts,
        ),
    )
    if occupancy == "conflict":
        evidence = (
            _visual_evidence(frame, "a" * 64, "occupied", ts),
            _visual_evidence(frame + 1, "b" * 64, "vacant", ts),
        )
    return evaluate_live_candidate_grounding(
        task=scene["task"],
        constraints=scene["constraints"],
        snapshot=scene["snapshot"],
        capture=capture,
        target=scene["target"],
        candidate_key=scene["key"],
        runtime_scene_id=scene["scene_id"],
        source_paths={
            "constraints": "live_scene_constraints.json",
            "snapshot": "live_scene_snapshot.json",
            "occupancy": "live_occupancy.json",
        },
        identity_mappings=scene["mappings"],
        occupancy_evidence=evidence,
        identity_observations=(
            _identity_observation(frame, "a" * 64),
            _identity_observation(frame + 1, "b" * 64),
        ),
        current_frame=frame + 1,
        min_views=2,
        joint_plan=scene["plan"] if plan is None else plan,
        max_candidates=max_candidates,
    )


# --------------------------------------------------------------------------- #
# Outcomes 1, 2, 5: live candidate -> Entry sweep -> READY
# --------------------------------------------------------------------------- #


def test_live_generated_candidate_gets_entry_clearance_and_final_readiness(scene):
    result = _evaluate(scene, scene["capture"])
    assert isinstance(result, LiveCandidateGrounding)
    # Stage A produced readiness before any candidate existed.
    assert result.preliminary_planning_readiness == PLANNING_READY
    assert result.plan_grid_consistent is True
    # Stage B: the plan came from the unchanged production planner.
    assert scene["plan"].status == "FEASIBLE"
    assert scene["plan"].selected is not None
    # Stage C/D: the planner-selected candidate is the one that passed.
    assert result.planning_readiness == PLANNING_READY
    assert result.selected_candidate_id == scene["plan"].selected.candidate_id
    evaluation = next(
        item
        for item in result.evaluations
        if item.candidate_id == result.selected_candidate_id
    )
    assert evaluation.final_ready is True
    assert evaluation.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
    assert evaluation.entry_clearance is not None
    assert evaluation.entry_clearance.status == ENTRY_CLEARANCE_CLEAR
    assert evaluation.entry_clearance.intersected_cell_count > 0
    assert evaluation.entry_clearance.coverage_status == "COMPLETE"
    assert evaluation.entry_trajectory is not None
    assert [stage.stage for stage in evaluation.entry_trajectory.stages][0] in (
        "APPROACH",
        "ALIGNMENT",
    )
    # Final Parking Envelope and Entry Clearance are independent records.
    association = evaluation.runtime_state.candidate_associations[0]
    assert association.parking_envelope_status == "CLEAR"
    assert association.parking_envelope_trusted_clear is True
    assert association.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
    assert association.entry_clearance is evaluation.entry_clearance


def test_result_metadata_and_save_keep_the_candidate_evidence(scene, tmp_path):
    result = _evaluate(scene, scene["capture"])
    metadata = result.to_metadata()
    assert metadata["schema"] == "vln.carla.live_candidate_grounding.v1"
    assert metadata["planning_readiness"] == PLANNING_READY
    assert metadata["selected_candidate_id"] == result.selected_candidate_id
    assert metadata["evaluations"]
    first = metadata["evaluations"][0]
    assert first["schema"] == "vln.carla.candidate_grounding_record.v1"
    assert first["entry_clearance"] is not None
    # CAP-15-ENTRY-CLEARANCE-EVIDENCE-FIX-01: per-cell evidence and causes are
    # retained in the summary instead of being dropped for diagnostics.
    cells = first["entry_clearance"]["cells"]
    assert cells
    assert all("capture_causes" in cell for cell in cells)
    assert all("ego_attribution" in cell for cell in cells)
    assert all("cell_reason" in cell for cell in cells)
    path = result.save(tmp_path / "candidate_grounding.json")
    assert path.is_file()


# --------------------------------------------------------------------------- #
# Outcomes 2, 3: candidate-specific BLOCKED / UNKNOWN reaches final Grounding
# --------------------------------------------------------------------------- #


def test_entry_blocked_candidate_reaches_final_grounding_with_envelope_clear(scene):
    # An obstacle on the shared Entry route. The final parking envelope stays
    # CLEAR and the candidate region is VACANT, so only Entry Clearance can
    # reject the candidate.
    capture = _capture(
        known_cells=(_cell(-6.0, -20.0),),
        frame_before=scene["frame"],
        frame_after=scene["frame"],
        captured_at_utc=scene["ts"],
        scene_id=scene["scene_id"],
    )
    result = _evaluate(scene, capture)
    assert result.planning_readiness == PLANNING_NOT_READY
    assert result.selected_candidate_id is None
    assert "ENTRY_CLEARANCE_NOT_CLEAR:BLOCKED" in result.blocking_reasons
    evaluation = next(
        item for item in result.evaluations if item.grounding is not None
    )
    assert evaluation.entry_clearance_status == ENTRY_CLEARANCE_BLOCKED
    assert evaluation.final_ready is False
    candidate = next(
        item
        for item in evaluation.grounding.candidates
        if item.constraint_candidate_key == scene["key"]
    )
    view = candidate.occupancy_evidence["runtime"]
    assert candidate.occupancy_status == "VACANT"
    assert view["parking_envelope"]["status"] == "CLEAR"
    assert view["parking_envelope"]["trusted_clear"] is True


def test_entry_unknown_candidate_reaches_final_grounding(scene):
    # Grid says CLEAR but those connector cells lost their capture provenance.
    capture = _capture(
        omit_cells=(
            _cell(-4.2, -13.0),
            _cell(-4.2, -13.4),
            _cell(-4.2, -13.8),
        ),
        frame_before=scene["frame"],
        frame_after=scene["frame"],
        captured_at_utc=scene["ts"],
        scene_id=scene["scene_id"],
    )
    result = _evaluate(scene, capture)
    assert result.planning_readiness == PLANNING_NOT_READY
    assert result.selected_candidate_id is None
    assert "ENTRY_CLEARANCE_NOT_CLEAR:UNKNOWN" in result.blocking_reasons
    evaluation = result.evaluations[0]
    assert evaluation.entry_clearance_status == ENTRY_CLEARANCE_UNKNOWN
    assert evaluation.entry_clearance.untrusted_clear_cell_count >= 1


# --------------------------------------------------------------------------- #
# Outcome 4: visual conflicts stay unresolved; reselection stays in-plan
# --------------------------------------------------------------------------- #


def test_visual_occupancy_conflict_blocks_final_readiness(scene):
    result = _evaluate(scene, scene["capture"], occupancy="conflict")
    assert result.preliminary_grounding.grounding_status == "NOT_GROUNDED"
    assert "OCCUPANCY_CONFLICT" in result.preliminary_grounding.blocking_reasons
    assert result.planning_readiness == PLANNING_NOT_READY
    assert result.selected_candidate_id is None
    assert any(
        reason.startswith("OCCUPANCY") for reason in result.blocking_reasons
    )
    assert OCCUPANCY_CONFLICT == "CONFLICT"


def _candidate_swept_cells(scene, candidate) -> set[tuple[int, int]]:
    trajectory = entry_trajectory_from_joint_candidate(
        candidate,
        scene["target"],
        plan_target_id=scene["plan"].target_id,
        plan_status=scene["plan"].status,
        scene_id=scene["scene_id"],
        observation_revision=scene["ts"],
        observation_frame=scene["frame"],
        task_id="cap15-05-05-01-sweep",
        evidence_refs=("test",),
        constraint_candidate_key=scene["key"],
    )
    cells: set[tuple[int, int]] = set()
    for stage in trajectory.stages:
        for first, second in zip(stage.poses, stage.poses[1:]):
            swept = _swept_pair_cells(
                PARKING_FOOTPRINT, scene["capture"].grid, first, second
            )
            if swept is None:
                continue
            cells.update((ix, iy) for ix, iy, _status in swept)
    return cells


def test_blocked_selected_candidate_allows_another_generated_candidate(scene):
    # Pick a cell that the planner-selected candidate really sweeps and no other
    # feasible candidate does. This replaces the old hard-coded cell, which the
    # convex-hull SAT fix proved was only an AABB false positive.
    planner_selected = scene["plan"].selected
    feasible = [item for item in scene["plan"].candidates if item.feasible]
    selected_cells = _candidate_swept_cells(scene, planner_selected)
    other_cells: set[tuple[int, int]] = set()
    for candidate in feasible:
        if candidate.candidate_id != planner_selected.candidate_id:
            other_cells |= _candidate_swept_cells(scene, candidate)
    candidates = {
        cell
        for cell in selected_cells - other_cells
        if scene["capture"].grid.status(*cell) == STATUS_CLEAR
    }
    assert candidates, "no candidate-specific swept cell to block"
    blocked_cell = next(iter(candidates))
    capture = _capture(
        known_cells=(blocked_cell,),
        frame_before=scene["frame"],
        frame_after=scene["frame"],
        captured_at_utc=scene["ts"],
        scene_id=scene["scene_id"],
    )
    result = _evaluate(scene, capture)
    selected_id = planner_selected.candidate_id
    assert result.planning_readiness == PLANNING_READY
    assert result.selected_candidate_id is not None
    assert result.selected_candidate_id != selected_id
    blocked = next(
        item
        for item in result.evaluations
        if item.candidate_id == selected_id
    )
    assert blocked.entry_clearance_status == ENTRY_CLEARANCE_BLOCKED
    assert blocked.final_ready is False
    chosen = next(
        item
        for item in result.evaluations
        if item.candidate_id == result.selected_candidate_id
    )
    assert chosen.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
    assert chosen.final_ready is True

    adapter = replay_adapter_result_from_joint_plan(
        scene["plan"].to_metadata(),
        task_id="cap-15-05-05-01",
        scene_id=scene["scene_id"],
        bay_id="bay03",
        slot_node_id="park_slot",
        target_geometry=scene["target"],
        source_path="test:planner-result",
    )
    assert adapter.planner_call_count == 1
    composed = compose_adapter_result_for_candidate(
        adapter, result.selected_candidate_id
    )
    assert composed.plan.selected.candidate_id == result.selected_candidate_id
    assert composed.selected_plan_candidate_id == result.selected_candidate_id
    assert composed.planner_call_count == 1
    assert composed.plan.status == "FEASIBLE"
    # Same candidate id is a no-op, a planner-infeasible id is refused.
    assert compose_adapter_result_for_candidate(
        composed, result.selected_candidate_id
    ) is composed
    infeasible = next(
        item for item in scene["plan"].candidates if not item.feasible
    )
    with pytest.raises(ValueError):
        compose_adapter_result_for_candidate(adapter, infeasible.candidate_id)


# --------------------------------------------------------------------------- #
# Outcomes 5/6: stale evidence and a missing trajectory can never be CLEAR
# --------------------------------------------------------------------------- #


def test_stale_plan_grid_fails_closed(scene):
    stale = replace(
        scene["plan"],
        inputs_metadata={
            **dict(scene["plan"].inputs_metadata),
            "cells": {
                **dict(scene["plan"].inputs_metadata["cells"]),
                "origin_xy_m": [-15.0, -25.0],
            },
        },
    )
    result = _evaluate(scene, scene["capture"], plan=stale)
    assert result.plan_grid_consistent is False
    assert result.planning_readiness == PLANNING_NOT_READY
    assert result.selected_candidate_id is None
    assert any(
        reason.startswith("CANDIDATE_EVIDENCE_GRID_MISMATCH")
        for reason in result.blocking_reasons
    )
    assert result.evaluations == ()


def test_missing_candidate_trajectory_cannot_become_entry_clear(scene):
    selected = scene["plan"].selected
    stripped = replace(
        selected,
        connector={**dict(selected.connector), "path": []},
        feasible=True,
    )
    plan = replace(
        scene["plan"],
        selected=stripped,
        candidates=(stripped,),
    )
    result = _evaluate(scene, scene["capture"], plan=plan, max_candidates=1)
    assert result.planning_readiness == PLANNING_NOT_READY
    assert result.selected_candidate_id is None
    evaluation = result.evaluations[0]
    assert evaluation.evaluation_status == EVALUATION_TRAJECTORY_UNAVAILABLE
    assert evaluation.entry_clearance is None
    assert evaluation.final_ready is False
    assert any(
        reason.startswith("ENTRY_TRAJECTORY_UNAVAILABLE")
        for reason in evaluation.blocking_reasons
    )


def test_evaluation_records_are_real_and_deduplicated(scene):
    result = _evaluate(scene, scene["capture"], max_candidates=4)
    ids = [item.candidate_id for item in result.evaluations]
    assert len(ids) == len(set(ids))
    evaluated = [item for item in result.evaluations if item.evaluation_status == EVALUATION_EVALUATED]
    assert evaluated
    for item in evaluated:
        assert item.entry_clearance is not None
        assert item.entry_trajectory is not None
        assert item.grounding is not None
        assert item.entry_trajectory.constraint_candidate_key == scene["key"]


def test_all_planner_feasible_candidates_are_evaluated_despite_candidate_cap(scene):
    # CAP-15-DEMO-01-04: a second feasible connector family at the same staging
    # pose must not be skipped just because it appears after the cap in the
    # planner enumeration (the run-01 omission).
    base = scene["plan"].selected
    extras = tuple(
        replace(base, candidate_id=f"feasible-extra-{index}")
        for index in range(3)
    )
    plan = replace(scene["plan"], candidates=(base, *extras))
    feasible_ids = {item.candidate_id for item in (base, *extras)}

    result = _evaluate(scene, scene["capture"], plan=plan, max_candidates=1)

    evaluated = {
        item.candidate_id
        for item in result.evaluations
        if item.evaluation_status == EVALUATION_EVALUATED
    }
    assert evaluated == feasible_ids
    # The cap still bounds rejected evidence records; it does not drop a
    # feasible candidate.
    assert len(result.evaluations) == len(feasible_ids)
    assert all(
        item.entry_clearance is not None
        for item in result.evaluations
        if item.evaluation_status == EVALUATION_EVALUATED
    )


def test_candidate_cap_bounds_only_rejected_evidence_records(scene):
    feasible = scene["plan"].selected
    rejected = [item for item in scene["plan"].candidates if not item.feasible]
    assert len(rejected) >= 2
    plan = replace(scene["plan"], candidates=(feasible, *rejected[:3]))

    result = _evaluate(scene, scene["capture"], plan=plan, max_candidates=2)

    statuses = [item.evaluation_status for item in result.evaluations]
    assert statuses.count(EVALUATION_EVALUATED) == 1
    assert statuses.count(EVALUATION_REJECTED_BY_PLANNER) == 1


def test_run01_barrier_cells_do_not_false_block_the_entry_sweep(scene):
    # CAP-15-DEMO-01-03 run-01 barrier: StaticMeshActor_989 is a real static
    # obstacle at the bay03 mouth, but it is north of the production Entry
    # sweep. The old convex-hull SAT treated its AABB overlap as a swept
    # intersection and falsely blocked 7 cells. Every feasible candidate must
    # now receive its own independent assessment and remain selectable when
    # the measured barrier is not actually swept.
    barrier_world_xy = (
        (-7.6, -19.5),
        (-7.6, -19.1),
        (-7.6, -18.7),
        (-7.2, -19.5),
        (-7.2, -19.1),
        (-7.2, -18.7),
        (-6.8, -19.1),
    )
    barrier_cells = tuple(_cell(x, y) for x, y in barrier_world_xy)
    capture = _capture(
        known_cells=barrier_cells,
        frame_before=scene["frame"],
        frame_after=scene["frame"],
        captured_at_utc=scene["ts"],
        scene_id=scene["scene_id"],
    )
    # The cells really carry the measured obstacle status.
    for cell in barrier_cells:
        assert capture.grid.status(*cell) == STATUS_KNOWN

    result = _evaluate(scene, capture)

    feasible = [item for item in scene["plan"].candidates if item.feasible]
    evaluated = {
        item.candidate_id: item
        for item in result.evaluations
        if item.evaluation_status == EVALUATION_EVALUATED
    }
    assert {item.candidate_id for item in feasible} == set(evaluated)
    assert result.planning_readiness == PLANNING_READY
    assert result.selected_candidate_id is not None
    for evaluation in evaluated.values():
        assert evaluation.entry_clearance_status == ENTRY_CLEARANCE_CLEAR
        assert not any(
            reason.startswith("ENTRY_CLEARANCE_NOT_CLEAR:BLOCKED")
            for reason in evaluation.blocking_reasons
        )
        barrier_ids = {f"x{ix}_y{iy}" for ix, iy in barrier_cells}
        assert not barrier_ids & set(evaluation.entry_clearance.blocked_cell_ids)

# --------------------------------------------------------------------------- #
# Read-only live validation entry point
# --------------------------------------------------------------------------- #

CARLA_PYTHON = Path("/home/gaosong/workspace/.venv-carla010/bin/python")
SCRIPT = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"


@pytest.mark.skipif(
    not (CARLA_PYTHON.is_file() and SCRIPT.is_file()),
    reason="CARLA venv or production script absent",
)
def test_live_grounding_only_requires_live_planning(tmp_path):
    import os
    import subprocess

    env = os.environ.copy()
    env["PYTHONPATH"] = f"{REPO_ROOT / 'src'}:{REPO_ROOT / 'scripts'}"
    result = subprocess.run(
        [
            str(CARLA_PYTHON),
            str(SCRIPT),
            "--live-grounding-only",
            "--scenario-config",
            str(REPO_ROOT / "configs" / "cap12_w7_yaw90_scenario.json"),
            "--output-dir",
            str(tmp_path / "run"),
            "--runtime-observation",
            "off",
        ],
        cwd=REPO_ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert result.returncode != 0
    assert "--live-grounding-only requires --live-planning" in (
        result.stderr + result.stdout
    )
