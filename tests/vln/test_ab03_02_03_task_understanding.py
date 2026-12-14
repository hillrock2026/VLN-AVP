"""Tests for AB-03-02-03 autonomous parking task understanding/grounding.

All model calls are deterministic injected outputs; the real Taichu service is
exercised by the accompanying script, not by unit tests.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from vln.carla.auto_task_understanding import (
    BLOCKED_TARGET_GROUNDING,
    ELIGIBLE_FOR_VERIFICATION,
    EXCLUDED_ENTRY_SIDE_MISMATCH,
    EXCLUDED_OCCUPIED,
    EXCLUDED_SIDE_MISMATCH,
    EXCLUDED_VEHICLE_TOO_LARGE,
    GROUNDING_CANDIDATE_SET_READY,
    GROUNDING_INTERPRETATION_CONFLICT,
    GROUNDING_NO_GEOMETRIC_CANDIDATE,
    GROUNDING_PENDING_OCCUPANCY_EVIDENCE,
    GROUNDING_PENDING_RUNTIME_STATE,
    GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE,
    PENDING_CANDIDATE_GEOMETRY,
    PENDING_CONFLICT_RESOLUTION,
    PENDING_RUNTIME_EVIDENCE,
    PLANNING_BLOCKED_NO_CANDIDATE,
    PLANNING_BLOCKED_RUNTIME_STATE,
    PLANNING_BLOCKED_TARGET_BINDING_REQUIRED,
    READY_FOR_TARGET_GROUNDING,
    UNDERSTANDING_COMPLETE,
    UNDERSTANDING_INTERPRETATION_CONFLICT,
    UNDERSTANDING_MODEL_CALL_FAILED,
    UNDERSTANDING_MODEL_OUTPUT_INVALID,
    AutonomousParkingTask,
    build_task_understanding_prompt,
    understand_parking_task,
)
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ASSOCIATION_EGO_UNAVAILABLE,
    ASSOCIATION_UNKNOWN,
    COVERAGE_FULL,
    COVERAGE_OUTSIDE,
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
    ConstraintSetReference,
    CandidateOccupancyAssociation,
    TemporalAssociation,
)
from vln.carla.scene_constraints import (
    ENTRY_FEASIBILITY_NOT_EVALUATED,
    TARGET_BINDING_NOT_BOUND,
    CandidateConstraint,
    SceneConstraintSet,
)
from vln.carla.scene_geometry import FloorLevelCandidate
from vln.carla.scene_snapshot import COORDINATE_FRAME, UNITS
from vln.nav.parking_request import (
    ENTRY_BACK,
    ENTRY_LEFT,
    ENTRY_UNSPECIFIED,
    SIDE_LEFT,
)
from vln.parking.session_decision import AUTONOMOUS_VALET_PARKING

TS = "2026-01-01T00:00:00+00:00"
MAP = "TestMap"
ENDPOINT = "127.0.0.1:2000"
STATIC_SNAPSHOT = "snap-static-00"
RUNTIME_SNAPSHOT = "snap-runtime-02"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-snap-static-00"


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


def _constraints(candidates, *, floors=("L1",)):
    levels = tuple(
        FloorLevelCandidate(
            level_id=level_id,
            z_m=0.0 if level_id == "L1" else 3.0,
            support_object_count=4,
            support_area_m2=100.0,
            bounds_m=(-20.0, 20.0, -20.0, 20.0),
            level_status="DOMINANT" if index == 0 else "SECONDARY",
            evidence=("test fixture",),
            limitations=(),
        )
        for index, level_id in enumerate(floors)
    )
    return SceneConstraintSet(
        schema_version="1",
        scene_id=f"{MAP}:{STATIC_SNAPSHOT}",
        snapshot_id=STATIC_SNAPSHOT,
        model_id=MODEL_ID,
        model_status="PARTIAL",
        timestamp_utc=TS,
        coordinate_frame=COORDINATE_FRAME,
        units=dict(UNITS),
        world_identity={"map_name": MAP, "carla_endpoint": ENDPOINT},
        floor_levels=levels,
        dominant_level_id=floors[0] if floors else None,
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


def _candidate_association(
    candidate,
    occupancy_status,
    *,
    trusted_clear=False,
    issues=(),
    floor_association="ASSOCIATED",
):
    if occupancy_status == STATE_OUTSIDE:
        counts = (0, 0, 0, 0)
        coverage = COVERAGE_OUTSIDE
    elif occupancy_status == STATE_OCCUPIED:
        counts = (4, 3, 1, 0)
        coverage = COVERAGE_FULL
    elif occupancy_status == STATE_UNKNOWN:
        counts = (4, 0, 0, 4)
        coverage = COVERAGE_FULL
    else:
        counts = (4, 4, 0, 0)
        coverage = COVERAGE_FULL
    total, clear, known, unknown = counts
    tested = STATE_OUTSIDE if occupancy_status == STATE_OUTSIDE else occupancy_status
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
        tested_query_status=tested,
        occupancy_status=occupancy_status,
        trusted_clear=trusted_clear,
        static_floor_level_id=candidate.level_id,
        static_floor_z_m=0.0,
        runtime_floor_status="AVAILABLE",
        candidate_floor_association=floor_association,
        association_status=(
            ASSOCIATION_ASSOCIATED if not issues else ASSOCIATION_UNKNOWN
        ),
        association_issues=tuple(issues),
    )


def _runtime(
    associations=(),
    *,
    ego_available=True,
    ego_xy=(0.0, 0.0),
    ego_yaw=0.0,
    floor_available=True,
):
    ego = EgoAssociation(
        available=ego_available,
        actor_id=7 if ego_available else None,
        frame=10,
        location_xyz_m=(ego_xy[0], ego_xy[1], 0.0) if ego_available else None,
        yaw_deg=ego_yaw if ego_available else None,
        captured_at_utc=TS,
        source="test:live-ego" if ego_available else "test:no-ego",
    )
    identity = IdentityAssociation(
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
    )
    temporal = TemporalAssociation(
        status=(
            ASSOCIATION_ASSOCIATED if ego_available else ASSOCIATION_EGO_UNAVAILABLE
        ),
        ego_frame=10,
        occupancy_frame_before=10,
        occupancy_frame_after=10,
        frames_advanced=0,
        occupancy_captured_at_utc=TS,
        observation_timestamps=(TS,),
        reasons=(),
    )
    floor = (
        RuntimeFloorEvidence(
            status="AVAILABLE",
            level_id="L1",
            z_m=0.0,
            source="test:independent floor",
            independent_of_candidate_geometry=True,
        )
        if floor_available
        else RuntimeFloorEvidence(
            status="UNKNOWN",
            level_id=None,
            z_m=None,
            source="test:no-floor-evidence",
            independent_of_candidate_geometry=False,
        )
    )
    return RuntimeSceneState(
        schema_version="1",
        runtime_scene_id=RUNTIME_SCENE_ID,
        constraints=ConstraintSetReference(
            scene_id=f"{MAP}:{STATIC_SNAPSHOT}",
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
            ego_available=ego_available,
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
        identity_association=identity,
        temporal_association=temporal,
        runtime_floor_evidence=floor,
        candidate_associations=tuple(associations),
        association_status=(
            ASSOCIATION_ASSOCIATED if ego_available else ASSOCIATION_EGO_UNAVAILABLE
        ),
        is_valid_runtime_state=ego_available,
        provenance={"read_only": True},
        limitations=(),
    )


def _model_output(
    *,
    selection="any_available",
    floor="UNKNOWN",
    bay="NONE",
    entry="UNKNOWN",
    decision="START_TASK",
    constraints="无",
    confirmed="用户意图明确",
    unconfirmed="车位占用状态",
):
    return (
        f"Task: {AUTONOMOUS_VALET_PARKING}\n"
        f"TargetSelection: {selection}\n"
        f"TargetBayId: {bay}\n"
        f"FloorRequirement: {floor}\n"
        f"PreferredEntrySide: {entry}\n"
        "AreaIntent: 用户要求寻找停车位\n"
        f"Constraints: {constraints}\n"
        "RequiredEvidence: 真实占用证据；Ego 位置\n"
        f"Confirmed: {confirmed}\n"
        f"Unconfirmed: {unconfirmed}\n"
        f"Decision: {decision}\n"
        "Evidence: 依据用户指令和场景候选\n"
    )


def _understand(instruction, constraints, runtime=None, *, output=None, **kwargs):
    prompt_box = {}

    def generate(prompt):
        prompt_box["prompt"] = prompt
        if isinstance(output, Exception):
            raise output
        return _model_output() if output is None else output

    task = understand_parking_task(
        instruction,
        constraints,
        runtime,
        generate=generate,
        **kwargs,
    )
    return task, prompt_box.get("prompt", "")


# --------------------------------------------------------------------------- #
# Core understanding and candidate grounding
# --------------------------------------------------------------------------- #


def test_unspecified_task_grounds_candidates_and_preserves_semantics():
    clear = _candidate("key-clear", "cand:clear")
    occupied = _candidate("key-occupied", "cand:occupied")
    constraints = _constraints([clear, occupied])
    runtime = _runtime(
        [
            _candidate_association(clear, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True),
            _candidate_association(occupied, STATE_OCCUPIED),
        ]
    )
    task, prompt = _understand(
        "请把车停到空闲车位。", constraints, runtime
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.parking_goal is not None
    assert task.parking_goal.target_selection == "any_available"
    assert task.grounding_status == GROUNDING_CANDIDATE_SET_READY
    assert task.grounding_readiness == READY_FOR_TARGET_GROUNDING
    assert task.planning_readiness == PLANNING_BLOCKED_TARGET_BINDING_REQUIRED
    assert task.candidate_by_key("key-clear").eligibility == ELIGIBLE_FOR_VERIFICATION
    assert task.candidate_by_key("key-occupied").eligibility == EXCLUDED_OCCUPIED
    assert "whole_bay_vacancy_evidence" in task.missing_evidence
    assert "target_identity_binding" in task.missing_evidence
    assert "runtime" in prompt.lower() and "key-clear" in prompt
    assert "CLEAR_AT_TESTED_QUERY 不等于 VACANT" in prompt


def test_explicit_bay_is_echoed_but_never_bound():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)])
    task, _ = _understand(
        "请把车停到 B03 车位。",
        constraints,
        runtime,
        output=_model_output(selection="explicit_bay", bay="B03"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.filters.target_bay_id == "bay03"
    assert task.filters.target_selection == "explicit_bay"
    assert task.planning_readiness == PLANNING_BLOCKED_TARGET_BINDING_REQUIRED
    assert "target_identity_binding" in task.missing_evidence
    assert "target_identity_is_not_bound" in task.unconfirmed_conditions


def test_multiple_candidates_keep_identity_and_independent_results():
    clear = _candidate("key-clear", "cand:clear")
    occupied = _candidate("key-occupied", "cand:occupied")
    partial = _candidate("key-partial", "cand:partial", status="PARTIAL")
    constraints = _constraints([clear, occupied, partial])
    runtime = _runtime(
        [
            _candidate_association(clear, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True),
            _candidate_association(occupied, STATE_OCCUPIED),
            _candidate_association(partial, STATE_UNKNOWN),
        ]
    )
    task, _ = _understand("请把车停在左侧空闲车位。", constraints, runtime,
                          output=_model_output(selection="constraints", constraints="左侧"))
    # In this fixture both candidates are ahead/behind rather than left/right;
    # identity and per-candidate semantics must still be independent.
    assert [item.constraint_candidate_key for item in task.candidate_grounding] == [
        "key-clear",
        "key-occupied",
        "key-partial",
    ]
    assert task.candidate_by_key("key-occupied").eligibility == EXCLUDED_OCCUPIED
    assert task.candidate_by_key("key-partial").eligibility == PENDING_CANDIDATE_GEOMETRY
    assert task.candidate_by_key("key-clear").original_candidate_id == "cand:clear"


def test_vehicle_dimensions_exclude_small_candidates():
    candidate = _candidate("key-a", "cand:a", length=4.2, width=1.8)
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)])
    task, _ = _understand(
        "请把车停在空闲车位。",
        constraints,
        runtime,
        vehicle_dimensions_m=(5.0, 2.0),
    )
    assert task.candidate_by_key("key-a").eligibility == EXCLUDED_VEHICLE_TOO_LARGE
    assert task.grounding_status == GROUNDING_NO_GEOMETRIC_CANDIDATE
    assert task.planning_readiness == PLANNING_BLOCKED_NO_CANDIDATE


def test_ego_relative_side_filter_excludes_wrong_side():
    left = _candidate("key-left", "cand:left", center=(0.0, -4.0, 0.0))
    right = _candidate("key-right", "cand:right", center=(0.0, 4.0, 0.0))
    constraints = _constraints([left, right])
    runtime = _runtime(
        [
            _candidate_association(left, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True),
            _candidate_association(right, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True),
        ],
        ego_xy=(0.0, 0.0),
        ego_yaw=0.0,
    )
    task, _ = _understand(
        "请把车停在左侧空闲车位。",
        constraints,
        runtime,
        output=_model_output(selection="constraints", constraints="左侧"),
    )
    assert task.candidate_by_key("key-left").side_match is True
    assert task.candidate_by_key("key-left").eligibility == ELIGIBLE_FOR_VERIFICATION
    assert task.candidate_by_key("key-right").side_match is False
    assert task.candidate_by_key("key-right").eligibility == EXCLUDED_SIDE_MISMATCH


# --------------------------------------------------------------------------- #
# Runtime partial/invalid and evidence semantics
# --------------------------------------------------------------------------- #


def test_ego_unavailable_still_understands_but_blocks_planning():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_UNKNOWN)],
        ego_available=False,
    )
    task, _ = _understand(
        "请把车停在空闲车位。",
        constraints,
        runtime,
        output=_model_output(decision="REQUEST_OBSERVATION"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.grounding_status == GROUNDING_PENDING_RUNTIME_STATE
    assert task.planning_readiness == PLANNING_BLOCKED_RUNTIME_STATE
    assert "ego_pose:UNAVAILABLE" in task.unknown_conditions
    assert "live_ego_pose" in task.missing_evidence


def test_missing_runtime_state_does_not_block_task_understanding():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task, _ = _understand("请把车停在空闲车位。", constraints, None)
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.grounding_status == GROUNDING_PENDING_RUNTIME_STATE
    assert task.planning_readiness == PLANNING_BLOCKED_RUNTIME_STATE
    assert task.candidate_by_key("key-a").eligibility == PENDING_RUNTIME_EVIDENCE


def test_unknown_occupancy_remains_pending():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    task, _ = _understand("请把车停在空闲车位。", constraints, runtime)
    assert task.candidate_by_key("key-a").occupancy_status == STATE_UNKNOWN
    assert task.candidate_by_key("key-a").eligibility == "PENDING_OCCUPANCY_EVIDENCE"
    assert task.grounding_status == GROUNDING_PENDING_OCCUPANCY_EVIDENCE
    assert task.planning_readiness == "BLOCKED_OCCUPANCY_EVIDENCE"


def test_conflict_is_pending_and_never_cleared():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [
            _candidate_association(
                candidate,
                STATE_UNKNOWN,
                issues=("CONFLICT_CELL_INTERSECTED",),
            )
        ]
    )
    task, _ = _understand("请把车停在空闲车位。", constraints, runtime)
    result = task.candidate_by_key("key-a")
    assert result.conflict is True
    assert result.eligibility == PENDING_CONFLICT_RESOLUTION
    assert f"candidate_conflict:{candidate.constraint_candidate_key}" in task.conflicts


def test_floor_requirement_must_exist_in_scene():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate], floors=("L1",))
    task, _ = _understand(
        "请把车停在 L9 层空闲车位。",
        constraints,
        _runtime([_candidate_association(candidate, STATE_UNKNOWN)]),
        output=_model_output(floor="L9"),
    )
    assert task.grounding_status == GROUNDING_TASK_INCOMPATIBLE_WITH_SCENE
    assert task.planning_readiness == "BLOCKED_TASK_UNDERSTANDING"
    assert task.conflicts and "floor_requirement_not_in_scene:L9" in task.conflicts[0]


# --------------------------------------------------------------------------- #
# Model boundary and output safety
# --------------------------------------------------------------------------- #


def test_unprompted_model_selection_is_a_suggestion_not_a_hard_filter():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    task, _ = _understand(
        "请把车停在空闲车位。",
        constraints,
        runtime,
        output=_model_output(selection="nearest_available"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.grounding_status != GROUNDING_INTERPRETATION_CONFLICT
    assert task.filters.target_selection == "any_available"
    assert any(
        item.startswith("MODEL_UNPROMPTED_NEAREST_SELECTION")
        for item in task.conflicts
    )
    assert task.candidate_grounding


def test_model_invented_target_identity_fails_closed():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task, _ = _understand(
        "请把车停到 3 号车位。",
        constraints,
        _runtime([_candidate_association(candidate, STATE_UNKNOWN)]),
        output=_model_output(selection="explicit_bay", bay="3"),
    )
    assert task.understanding_status == UNDERSTANDING_INTERPRETATION_CONFLICT
    assert task.parking_goal is None
    assert any("model_named_target_without_deterministic_identity" in item for item in task.conflicts)


def test_invalid_model_output_is_not_repaired():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task, _ = _understand(
        "请把车停在空闲车位。",
        constraints,
        _runtime([_candidate_association(candidate, STATE_UNKNOWN)]),
        output="Task: AUTONOMOUS_VALET_PARKING\nDecision: START_TASK\n",
    )
    assert task.understanding_status == UNDERSTANDING_MODEL_OUTPUT_INVALID
    assert task.planning_readiness == "BLOCKED_TASK_UNDERSTANDING"
    assert task.candidate_grounding == ()


def test_model_call_failure_is_typed_and_not_fabricated():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    task, _ = _understand(
        "请把车停在空闲车位。",
        constraints,
        _runtime([_candidate_association(candidate, STATE_UNKNOWN)]),
        output=RuntimeError("service down"),
    )
    assert task.understanding_status == UNDERSTANDING_MODEL_CALL_FAILED
    assert task.raw_model_output == ""
    assert task.parking_goal is None


def test_model_safe_stop_is_not_task_understanding_failure():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_UNKNOWN)],
        ego_available=False,
    )
    task, _ = _understand(
        "请找一个最近的空车位。",
        constraints,
        runtime,
        output=_model_output(selection="nearest_available", decision="SAFE_STOP"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.grounding_status == "MODEL_SAFE_STOP"
    assert task.planning_readiness == "BLOCKED_TASK_UNDERSTANDING"
    assert len(task.candidate_grounding) == 1


def test_model_entry_side_without_instruction_evidence_is_a_suggestion():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    task, _ = _understand(
        "请把车停在空闲车位。",
        constraints,
        runtime,
        output=_model_output(selection="any_available", entry="LEFT"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.filters.preferred_entry_side in ("", "UNKNOWN")
    assert any(
        item.startswith("MODEL_UNPROMPTED_ENTRY_SIDE")
        for item in task.conflicts
    )
    model_entry = [
        item
        for item in (task.constraint_provenance or {}).get("constraints", ())
        if item.get("constraint_type") == "model_entry_side"
    ]
    assert model_entry and model_entry[0]["validation_status"] == (
        "MODEL_SUGGESTION_ONLY"
    )


def test_model_confirmed_claims_are_not_promoted():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    task, _ = _understand(
        "请把车停在左侧空闲车位。",
        constraints,
        runtime,
        output=_model_output(
            selection="constraints",
            constraints="左侧",
            confirmed="左侧空闲车位",
        ),
    )
    assert task.model_understanding is not None
    assert "左侧空闲车位" in task.model_understanding.confirmed
    assert "左侧空闲车位" not in task.confirmed_conditions
    assert "model_claims_require_deterministic_verification" in (
        task.unconfirmed_conditions
    )


def test_prompt_contains_both_scene_constraints_and_runtime_state():
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate], floors=("L1", "L2"))
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    prompt, metadata = build_task_understanding_prompt(
        "请把车停在空闲车位。", constraints, runtime
    )
    assert candidate.constraint_candidate_key in prompt
    assert "AVAILABLE_VALID" in prompt
    assert "L1" in prompt and "L2" in prompt
    assert "candidate_sample_count" in metadata
    assert metadata["candidate_sample_count"] == 1


def test_output_never_claims_vacancy_or_execution(tmp_path):
    candidate = _candidate("key-a", "cand:a")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    task, _ = _understand("请把车停在空闲车位。", constraints, runtime)
    payload = json.dumps(task.to_metadata(), ensure_ascii=False)
    assert '"VACANT"' not in payload
    assert "vacant_supported" not in payload
    assert task.planning_readiness.startswith("BLOCKED_")
    saved = task.save(tmp_path / "task.json")
    assert json.loads(saved.read_text(encoding="utf-8"))["task_id"] == task.task_id


# ---------------------------------------------------------------------------
# Target relative position vs explicit entry direction
# ---------------------------------------------------------------------------


def _left_clear_candidate(open_side="back"):
    return _candidate(
        "key-left", "cand:left", center=(0.0, -4.0, 0.0), open_side=open_side
    )


def test_target_side_is_not_copied_into_the_entry_constraint():
    candidate = _left_clear_candidate(open_side="back")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)],
        ego_xy=(0.0, 0.0),
        ego_yaw=0.0,
    )
    task, _ = _understand(
        "请把车停在左侧空闲车位。",
        constraints,
        runtime,
        output=_model_output(selection="constraints", constraints="左侧", entry="LEFT"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.filters.side_requirement == SIDE_LEFT
    assert task.filters.preferred_entry_side == ENTRY_UNSPECIFIED
    assert task.candidate_by_key("key-left").entry_side_match is None
    assert (
        task.candidate_by_key("key-left").eligibility == ELIGIBLE_FOR_VERIFICATION
    )
    assert task.grounding_status == GROUNDING_CANDIDATE_SET_READY
    assert (
        "model_entry_side_not_instruction_evidence:LEFT"
        in task.unconfirmed_conditions
    )


def test_near_exit_position_phrase_is_not_an_entry_constraint():
    candidate = _left_clear_candidate(open_side="back")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)],
        ego_xy=(0.0, 0.0),
        ego_yaw=0.0,
    )
    task, _ = _understand(
        "请把车停在左侧靠近出口的空闲车位。",
        constraints,
        runtime,
        output=_model_output(selection="constraints", constraints="左侧", entry="LEFT"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.filters.side_requirement == SIDE_LEFT
    assert task.filters.landmark_requirement == "near_exit"
    assert task.filters.preferred_entry_side == ENTRY_UNSPECIFIED


def test_explicit_back_entry_is_kept_when_geometry_supports_it():
    candidate = _left_clear_candidate(open_side="back")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)],
        ego_xy=(0.0, 0.0),
        ego_yaw=0.0,
    )
    task, _ = _understand(
        "请把车停在左侧空闲车位，从车位后方进入。",
        constraints,
        runtime,
        output=_model_output(selection="constraints", constraints="左侧，从后方进入", entry="BACK"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.filters.side_requirement == SIDE_LEFT
    assert task.filters.preferred_entry_side == ENTRY_BACK
    assert task.candidate_by_key("key-left").entry_side_match is True
    assert (
        task.candidate_by_key("key-left").eligibility == ELIGIBLE_FOR_VERIFICATION
    )
    # The explicit constraint survives task serialisation for downstream stages.
    assert task.to_metadata()["filters"]["preferred_entry_side"] == ENTRY_BACK


def test_explicit_left_entry_is_kept_independently_of_target_side():
    candidate = _candidate("key-a", "cand:a", open_side="left")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)]
    )
    task, _ = _understand(
        "请把车停在空闲车位，从车位左侧进入。",
        constraints,
        runtime,
        output=_model_output(selection="any_available", entry="LEFT"),
    )
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert task.filters.side_requirement != SIDE_LEFT
    assert task.filters.preferred_entry_side == ENTRY_LEFT
    assert task.candidate_by_key("key-a").entry_side_match is True


def test_explicit_entry_conflicting_with_scene_geometry_fails_closed():
    candidate = _candidate("key-a", "cand:a", open_side="left")
    constraints = _constraints([candidate])
    runtime = _runtime(
        [_candidate_association(candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True)]
    )
    task, _ = _understand(
        "请把车停在空闲车位，从车位后方进入。",
        constraints,
        runtime,
        output=_model_output(selection="any_available", entry="BACK"),
    )
    assert task.filters.preferred_entry_side == ENTRY_BACK
    assert task.candidate_by_key("key-a").entry_side_match is False
    assert (
        task.candidate_by_key("key-a").eligibility
        == EXCLUDED_ENTRY_SIDE_MISMATCH
    )
    assert task.grounding_status == GROUNDING_NO_GEOMETRIC_CANDIDATE
    assert task.planning_readiness == PLANNING_BLOCKED_NO_CANDIDATE


def test_model_entry_direction_must_match_the_explicit_instruction():
    candidate = _candidate("key-a", "cand:a", open_side="back")
    constraints = _constraints([candidate])
    runtime = _runtime([_candidate_association(candidate, STATE_UNKNOWN)])
    task, _ = _understand(
        "请把车停在空闲车位，从车位后方进入。",
        constraints,
        runtime,
        output=_model_output(selection="any_available", entry="LEFT"),
    )
    assert task.understanding_status == UNDERSTANDING_INTERPRETATION_CONFLICT
    assert any(
        "model_entry_side_conflicts_with_instruction" in item
        for item in task.conflicts
    )



def test_guard_runs_before_floor_filter_and_keeps_model_floor_as_suggestion():
    candidate = _candidate("key-clear", "cand:clear")
    constraints = _constraints([candidate], floors=("L1",))
    runtime = _runtime(
        [
            _candidate_association(
                candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True
            )
        ]
    )
    raw = _model_output(
        selection="any_available",
        floor="L1",
        entry="UNKNOWN",
        decision="REQUEST_OBSERVATION",
    )
    task, _ = _understand(
        "请把车停在空闲车位",
        constraints,
        runtime,
        output=raw,
    )
    # The invented floor never reaches the production floor filter.
    assert task.filters.floor_requirement is None
    assert task.model_understanding.floor_requirement == "UNKNOWN"
    assert any(
        "MODEL_UNPROMPTED_FLOOR_SELECTION" in item for item in task.conflicts
    )
    assert task.raw_model_output == raw
    # The model suggestion does not block an otherwise legal task.
    assert task.understanding_status == UNDERSTANDING_COMPLETE
    assert "key-clear" in task.eligible_candidate_keys
    model_floor = [
        item
        for item in (task.constraint_provenance or {}).get("constraints", ())
        if item.get("constraint_type") == "model_floor"
    ]
    assert model_floor and model_floor[0]["validation_status"] == (
        "MODEL_SUGGESTION_ONLY"
    )


def test_explicit_floor_is_verified_not_sanitized():
    candidate = _candidate("key-clear", "cand:clear")
    constraints = _constraints([candidate], floors=("L1",))
    runtime = _runtime(
        [
            _candidate_association(
                candidate, STATE_CLEAR_AT_TESTED_QUERY, trusted_clear=True
            )
        ]
    )
    raw = _model_output(
        selection="any_available",
        floor="L1",
        entry="UNKNOWN",
        decision="REQUEST_OBSERVATION",
    )
    task, _ = _understand(
        "请把车停到 L1 层的空闲车位",
        constraints,
        runtime,
        output=raw,
    )
    assert task.filters.floor_requirement == "L1"
    assert not any(
        "MODEL_UNPROMPTED_FLOOR_SELECTION" in item for item in task.conflicts
    )
    assert "key-clear" in task.eligible_candidate_keys
