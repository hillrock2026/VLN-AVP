"""CAP-15-05-06-01A: W7 target-intent consistency regression tests.

These tests exercise the production chain that produced
``SEMANTIC_INTENT_MISMATCH(side_mismatch)`` in CAP-15-05-05-02 run-02:

* :func:`vln.nav.parking_request.parse_parking_instruction` (command -> side),
* :func:`vln.carla.auto_task_understanding.understand_parking_task`
  (deterministic filters + ``_ego_relative_side`` candidate side_match), and
* :func:`vln.carla.automatic_target_grounding.ground_targets`
  (semantic intent, identity traceability, fail-closed blocking).

The fixture uses the real measured W7 ego pose and the real bay03 candidate
centre captured in the run-02 evidence. No CARLA, Taichu or Kernel call is
involved.
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

from vln.carla.auto_task_understanding import understand_parking_task
from vln.carla.automatic_target_grounding import (
    IDENTITY_CONFIRMED_PRODUCTION,
    IDENTITY_NOT_MAPPED,
    ProductionIdentityMapping,
    ground_targets,
)
from vln.carla.runtime_scene_state import (
    ASSOCIATION_ASSOCIATED,
    ConstraintSetReference,
    EgoAssociation,
    IdentityAssociation,
    OccupancyReference,
    RuntimeFloorEvidence,
    RuntimeSceneState,
    RuntimeSnapshotReference,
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
    SIDE_AHEAD,
    SIDE_LEFT,
    SIDE_RIGHT,
    parse_parking_instruction,
)
from vln.parking.goal_understanding import TARGET_SELECTION_EXPLICIT_BAY

REPO_ROOT = Path(__file__).resolve().parents[2]
CORRECTED_CONFIG = (
    REPO_ROOT / "configs" / "cap15_05_06_01a_w7_bay03_intent_consistent.json"
)

TS = "2026-11-26T12:38:14+00:00"
MAP = "UndergroundCarPark"
SCENE_ID = f"{MAP}:cap15-05-06-01a"
STATIC_SNAPSHOT = "snap-w7-static-01"
RUNTIME_SNAPSHOT = "snap-w7-runtime-01"
RUNTIME_SCENE_ID = f"{MAP}:{RUNTIME_SNAPSHOT}"
MODEL_ID = "scene-geometry-w7-01"
LEVEL = "L5.785"

# Real configured W7 pose and the measured bay03 candidate centre from the
# CAP-15-05-05-02 run-02 evidence. Relative to this pose the centre is
# ~8.80 m forward and ~6.78 m to the left, so the production rule
# ``_ego_relative_side`` classifies it AHEAD (|lateral| <= |forward|).
EGO_XY = (-4.2, -11.7013)
EGO_YAW_DEG = -90.00011444091797
BAY03_CENTRE = (-10.979828, -20.5, 5.785046)

# Additional synthetic centres used only to prove the side classifier still
# separates LEFT / RIGHT / BEHIND. They carry no production identity.
LEFT_CENTRE = (-10.2, -13.7, 5.785046)   # forward +2.0, lateral -6.0
RIGHT_CENTRE = (1.8, -13.7, 5.785046)    # forward +2.0, lateral +6.0
BEHIND_CENTRE = (-3.2, -6.7, 5.785046)   # forward -5.0, lateral +1.0

BAY03_KEY = "cand-w7-bay03"
LEFT_KEY = "cand-w7-left"
RIGHT_KEY = "cand-w7-right"
BEHIND_KEY = "cand-w7-behind"

LEGACY_COMMAND = "请将车辆停入左侧靠近出口的空闲车位"
CORRECTED_COMMAND = "请将车辆停入前方靠近出口的空闲车位"

MODEL_OUTPUT = (
    "Task: AUTONOMOUS_VALET_PARKING\n"
    "Constraints: vacant bay, target above the ego-relative constraints\n"
    "Decision: REQUEST_OBSERVATION\n"
    "Evidence: occupancy must be confirmed before planning\n"
    "TargetSelection: constraints\n"
    "TargetBayId: NONE\n"
    "FloorRequirement: NONE\n"
    "PreferredEntrySide: NONE\n"
    "AreaIntent: underground car park\n"
)


def _candidate(key: str, candidate_id: str, centre) -> CandidateConstraint:
    x, y, z = centre
    half_length, half_width = 6.006 / 2.0, 2.68 / 2.0
    corners = tuple(
        (x + lx, y + ly)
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
        level_id=LEVEL,
        candidate_status="DISCOVERED",
        center_world_m=(x, y, z),
        heading_deg=90.0,
        length_m=6.006,
        width_m=2.68,
        polygon_xy_m=corners,
        supported_sides=(),
        supported_side_count=0,
        physical_support_count=0,
        open_side="left",
        boundary_object_ids=(),
        source_object_ids=(),
        source_snapshot_id=STATIC_SNAPSHOT,
        source_model_id=MODEL_ID,
        approach=None,
        geometry_evidence=(),
        uncertainty=(),
        not_occupancy_note="test fixture; occupancy is not encoded here",
        occupancy_status="UNKNOWN",
        target_binding_status=TARGET_BINDING_NOT_BOUND,
        entry_feasibility_status=ENTRY_FEASIBILITY_NOT_EVALUATED,
        is_effective_constraint_candidate=True,
        is_executable_maneuver=False,
    )


def _constraints() -> SceneConstraintSet:
    candidates = (
        _candidate(BAY03_KEY, "cand:L5.785:-1098:-2050:h90:l601x268", BAY03_CENTRE),
        _candidate(LEFT_KEY, "cand:synthetic-left", LEFT_CENTRE),
        _candidate(RIGHT_KEY, "cand:synthetic-right", RIGHT_CENTRE),
        _candidate(BEHIND_KEY, "cand:synthetic-behind", BEHIND_CENTRE),
    )
    levels = (
        FloorLevelCandidate(
            level_id=LEVEL,
            z_m=5.785,
            support_object_count=4,
            support_area_m2=100.0,
            bounds_m=(-20.0, 20.0, -25.0, -5.0),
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
        dominant_level_id=LEVEL,
        ego_level_association="UNKNOWN",
        ego_level_id=None,
        candidates=candidates,
        candidate_status_counts={
            "DISCOVERED": len(candidates),
            "PARTIAL": 0,
            "UNKNOWN": 0,
            "REJECTED": 0,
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


def _runtime() -> RuntimeSceneState:
    ego = EgoAssociation(
        available=True,
        actor_id=7,
        frame=10,
        location_xyz_m=(EGO_XY[0], EGO_XY[1], EGO_XY[2] if len(EGO_XY) > 2 else 5.7848),
        yaw_deg=EGO_YAW_DEG,
        captured_at_utc=TS,
        source="test:measured-w7-ego",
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
            run_id="run-test",
            captured_at_utc=TS,
            coverage_bounds_m=(-20.0, 20.0, -25.0, -5.0),
            status_counts={},
            observation_ids=("obs-01",),
            declared_view_coverage_bounds_m=((-20.0, 20.0, -25.0, -5.0),),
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
            level_id=LEVEL,
            z_m=5.785,
            source="test:independent floor",
            independent_of_candidate_geometry=True,
        ),
        candidate_associations=(),
        association_status=ASSOCIATION_ASSOCIATED,
        is_valid_runtime_state=True,
        provenance={"read_only": True},
        limitations=(),
    )


def _task(
    instruction: str,
    *,
    output: str = MODEL_OUTPUT,
    target_candidate_key: str | None = None,
):
    return understand_parking_task(
        instruction,
        _constraints(),
        _runtime(),
        generate=lambda _prompt: output,
        task_id="task-cap15-05-06-01a",
        target_candidate_key=target_candidate_key,
    )


def _grounding_for(task, key: str):
    for item in task.candidate_grounding:
        if item.constraint_candidate_key == key:
            return item
    raise AssertionError(f"candidate {key} missing from task grounding")


def _record_for(grounding, key: str):
    for item in grounding.candidates:
        if item.constraint_candidate_key == key:
            return item
    raise AssertionError(f"candidate {key} missing from target grounding")


BAY03_IDENTITY = (
    ProductionIdentityMapping(
        constraint_candidate_key=BAY03_KEY,
        bay_id="bay03",
        slot_node_id="park_slot",
        source="test:registered-bay03",
        evidence_ref="configs/cap15_05_06_01a_w7_bay03_intent_consistent.json",
    ),
)


def test_corrected_config_phrases_ahead_and_keeps_target_identity() -> None:
    config = json.loads(CORRECTED_CONFIG.read_text(encoding="utf-8"))
    assert config["instruction"] == CORRECTED_COMMAND
    assert config["target_bay"] == "bay03"
    assert config["target_slot_node"] == "park_slot"
    assert config["spawn"] == {"x": -4.2, "y": -11.7, "z": 6.7, "yaw_deg": -90.0}
    parsed = parse_parking_instruction(config["instruction"])
    assert parsed.side == SIDE_AHEAD
    assert "左" not in config["instruction"]


def test_ahead_command_matches_bay03_geometry() -> None:
    task = _task(CORRECTED_COMMAND)
    assert task.filters.side_requirement == SIDE_AHEAD

    bay03 = _grounding_for(task, BAY03_KEY)
    assert bay03.side_match is True
    assert _grounding_for(task, LEFT_KEY).side_match is False
    assert _grounding_for(task, RIGHT_KEY).side_match is False
    assert _grounding_for(task, BEHIND_KEY).side_match is False

    grounding = ground_targets(
        task, _constraints(), _runtime(), identity_mappings=BAY03_IDENTITY
    )
    record = _record_for(grounding, BAY03_KEY)
    assert record.semantic_intent_match is True
    assert record.production_identity_status == IDENTITY_CONFIRMED_PRODUCTION
    assert record.production_bay_id == "bay03"
    assert record.slot_node_id == "park_slot"


def test_legacy_left_command_mismatches_bay03_geometry() -> None:
    task = _task(LEGACY_COMMAND)
    assert task.filters.side_requirement == SIDE_LEFT
    assert _grounding_for(task, BAY03_KEY).side_match is False

    grounding = ground_targets(
        task, _constraints(), _runtime(), identity_mappings=BAY03_IDENTITY
    )
    record = _record_for(grounding, BAY03_KEY)
    assert record.semantic_intent_match is False
    assert "side_mismatch" in record.semantic_reasons
    assert "SEMANTIC_INTENT_MISMATCH" in record.blocking_reasons
    assert record.target_qualified is False


def test_left_command_matches_a_genuinely_left_target() -> None:
    task = _task(LEGACY_COMMAND)
    left = _grounding_for(task, LEFT_KEY)
    assert left.side_match is True

    grounding = ground_targets(task, _constraints(), _runtime())
    record = _record_for(grounding, LEFT_KEY)
    assert record.semantic_intent_match is True
    assert "SEMANTIC_INTENT_MISMATCH" not in record.blocking_reasons


def test_explicit_target_identity_stays_fail_closed() -> None:
    task = _task(CORRECTED_COMMAND)
    filters = replace(
        task.filters,
        target_selection=TARGET_SELECTION_EXPLICIT_BAY,
        target_bay_id="bay03",
    )
    explicit = replace(task, filters=filters)

    without_identity = ground_targets(explicit, _constraints(), _runtime())
    record = _record_for(without_identity, BAY03_KEY)
    assert record.production_identity_status == IDENTITY_NOT_MAPPED
    assert record.semantic_intent_match is None
    assert "explicit_target_identity_unconfirmed" in record.semantic_reasons
    assert "SEMANTIC_INTENT_UNKNOWN" in record.blocking_reasons
    assert "PRODUCTION_IDENTITY_NOT_MAPPED" in record.blocking_reasons
    assert (
        "REQUESTED_TARGET_IDENTITY_NOT_FOUND:bay03"
        in without_identity.blocking_reasons
    )

    with_identity = ground_targets(
        explicit, _constraints(), _runtime(), identity_mappings=BAY03_IDENTITY
    )
    confirmed = _record_for(with_identity, BAY03_KEY)
    assert confirmed.production_identity_status == IDENTITY_CONFIRMED_PRODUCTION
    assert confirmed.production_bay_id == "bay03"
    assert confirmed.semantic_intent_match is True


def test_command_correction_does_not_change_direction_semantics() -> None:
    # The deterministic parser still maps each explicit token to its own side.
    assert parse_parking_instruction(LEGACY_COMMAND).side == SIDE_LEFT
    assert parse_parking_instruction(CORRECTED_COMMAND).side == SIDE_AHEAD
    assert (
        parse_parking_instruction("请将车辆停入右侧的空闲车位").side == SIDE_RIGHT
    )
    assert (
        parse_parking_instruction("请将车辆停入正前方的空闲车位").side == SIDE_AHEAD
    )
    assert parse_parking_instruction("请将车辆停入左侧的空闲车位").side == SIDE_LEFT

    # bay03's geometry classification is unchanged by the command: it only
    # matches when the command asks for AHEAD.
    assert _grounding_for(_task(LEGACY_COMMAND), BAY03_KEY).side_match is False
    assert _grounding_for(_task(CORRECTED_COMMAND), BAY03_KEY).side_match is True
    assert (
        _grounding_for(
            _task("请将车辆停入右侧靠近出口的空闲车位"), BAY03_KEY
        ).side_match
        is False
    )

    # The measured geometry itself is AHEAD under the production rule.
    dx = BAY03_CENTRE[0] - EGO_XY[0]
    dy = BAY03_CENTRE[1] - EGO_XY[1]
    yaw = math.radians(EGO_YAW_DEG)
    forward = math.cos(yaw) * dx + math.sin(yaw) * dy
    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy
    assert forward > 0.0 and abs(lateral) <= abs(forward)

# ---------------------------------------------------------------------------
# CAP-18.03-08-02: explicit constraint provenance before candidate filtering
# ---------------------------------------------------------------------------

MODEL_OUTPUT_FLOOR_L5 = MODEL_OUTPUT.replace(
    "FloorRequirement: NONE", "FloorRequirement: L5.785"
)
MODEL_OUTPUT_FLOOR_L8 = MODEL_OUTPUT.replace(
    "FloorRequirement: NONE", "FloorRequirement: L8.970"
)
MODEL_OUTPUT_ANY = MODEL_OUTPUT.replace(
    "TargetSelection: constraints", "TargetSelection: any_available"
)


def _provenance_item(task, constraint_type: str, provenance: str):
    for item in (task.constraint_provenance or {}).get("constraints", ()):
        if (
            item.get("constraint_type") == constraint_type
            and item.get("provenance") == provenance
        ):
            return item
    raise AssertionError(
        f"missing {constraint_type}/{provenance} in constraint provenance"
    )


def test_explicit_left_conflicts_with_bay03_scene_ahead_before_candidates():
    task = _task(LEGACY_COMMAND, target_candidate_key=BAY03_KEY)

    assert task.filters.side_requirement == SIDE_LEFT
    assert task.understanding_status == "INTERPRETATION_CONFLICT"
    assert task.grounding_status == "INTERPRETATION_CONFLICT"
    assert task.candidate_grounding == ()

    user = _provenance_item(task, "side", "USER_EXPLICIT")
    scene = _provenance_item(task, "side", "SCENE_OBSERVED")
    assert user["value"] == "LEFT"
    assert user["validation_status"] == "CONSTRAINT_CONFLICT"
    assert scene["value"] == "AHEAD"
    assert scene["evidence_identity"] == BAY03_KEY
    assert any(
        item.startswith("semantic_intent_conflict:")
        and "user_side=LEFT" in item
        and "scene_side=AHEAD" in item
        for item in task.conflicts
    )


def test_explicit_right_conflicts_with_a_left_scene_candidate():
    task = _task(
        "请将车辆停入右侧靠近出口的空闲车位",
        target_candidate_key=LEFT_KEY,
    )

    assert task.filters.side_requirement == SIDE_RIGHT
    assert task.understanding_status == "INTERPRETATION_CONFLICT"
    assert task.candidate_grounding == ()
    user = _provenance_item(task, "side", "USER_EXPLICIT")
    scene = _provenance_item(task, "side", "SCENE_OBSERVED")
    assert user["value"] == "RIGHT"
    assert scene["value"] == "LEFT"


def test_direction_reference_frames_stay_separate():
    # Target-relative "左侧" and an explicit entry phrase "从右侧进入" are two
    # constraints, not one ambiguous token.
    task = _task(
        "请将车辆停入左侧车位，并从右侧进入",
        target_candidate_key=LEFT_KEY,
    )
    assert task.filters.side_requirement == SIDE_LEFT
    assert task.filters.preferred_entry_side == "RIGHT"
    user_side = _provenance_item(task, "side", "USER_EXPLICIT")
    user_entry = _provenance_item(task, "entry_side", "USER_EXPLICIT")
    assert user_side["value"] == "LEFT"
    assert user_entry["value"] == "RIGHT"
    assert task.understanding_status == "COMPLETE"


def test_unprompted_model_floor_is_only_a_suggestion():
    task = _task(CORRECTED_COMMAND, output=MODEL_OUTPUT_FLOOR_L5)

    assert task.understanding_status == "COMPLETE"
    assert task.filters.floor_requirement is None
    assert task.filters.floor_requirement_status == "UNKNOWN"
    assert task.candidate_grounding
    assert task.grounding_status != "INTERPRETATION_CONFLICT"

    user_floor = _provenance_item(task, "floor", "UNSPECIFIED")
    model_floor = _provenance_item(task, "model_floor", "MODEL_INFERRED")
    scene_floor = _provenance_item(task, "scene_floor", "SCENE_OBSERVED")
    assert user_floor["value"] is None
    assert model_floor["value"] == "L5.785"
    assert model_floor["validation_status"] == "MODEL_SUGGESTION_ONLY"
    assert scene_floor["value"] == LEVEL
    assert any(
        item.startswith("MODEL_UNPROMPTED_FLOOR_SELECTION")
        for item in task.conflicts
    )


def test_explicit_user_floor_wins_over_model_floor():
    task = _task(
        "请将车辆停入 L5.785 层前方靠近出口的空闲车位",
        output=MODEL_OUTPUT_FLOOR_L8,
    )

    assert task.filters.floor_requirement == LEVEL
    assert task.filters.floor_requirement_status == "CONFIRMED"
    assert task.understanding_status == "COMPLETE"
    user_floor = _provenance_item(task, "floor", "USER_EXPLICIT")
    model_floor = _provenance_item(task, "model_floor", "MODEL_INFERRED")
    assert user_floor["value"] == LEVEL
    assert user_floor["validation_status"] == "VALID"
    assert model_floor["value"] == "L8.970"
    assert model_floor["validation_status"] == "MODEL_SUGGESTION_ONLY"
    assert any(
        item.startswith("MODEL_FLOOR_IGNORED_USER_EXPLICIT")
        for item in task.conflicts
    )


def test_scene_floor_is_observed_but_not_a_user_requirement():
    task = _task(CORRECTED_COMMAND)

    assert task.filters.floor_requirement is None
    user_floor = _provenance_item(task, "floor", "UNSPECIFIED")
    scene_floor = _provenance_item(task, "scene_floor", "SCENE_OBSERVED")
    assert user_floor["value"] is None
    assert scene_floor["value"] == LEVEL


def test_unspecified_constraints_allow_legal_candidate_grounding():
    task = _task(
        "请将车辆停入空闲车位",
        output=MODEL_OUTPUT_ANY,
        target_candidate_key=BAY03_KEY,
    )

    assert task.understanding_status == "COMPLETE"
    assert task.filters.side_requirement == "unspecified"
    assert task.filters.floor_requirement is None
    assert task.candidate_grounding
    assert _provenance_item(task, "side", "UNSPECIFIED")["value"] is None
    assert _provenance_item(task, "floor", "UNSPECIFIED")["value"] is None


def test_missing_runtime_keeps_scene_side_unknown_without_fabrication():
    task = understand_parking_task(
        CORRECTED_COMMAND,
        _constraints(),
        None,
        generate=lambda _prompt: MODEL_OUTPUT,
        task_id="task-cap18-03-08-02-missing-runtime",
        target_candidate_key=BAY03_KEY,
    )

    assert task.grounding_status == "PENDING_RUNTIME_STATE"
    scene_side = _provenance_item(task, "scene_side", "SCENE_OBSERVED")
    assert scene_side["value"] is None
    assert scene_side["validation_status"] == "EVIDENCE_INSUFFICIENT"
    assert task.constraint_provenance["blocking"] is False


def test_explicit_floor_not_in_scene_remains_a_hard_scene_conflict():
    task = _task(
        "请将车辆停入 L9 层前方靠近出口的空闲车位",
        output=MODEL_OUTPUT_FLOOR_L8,
    )

    assert task.filters.floor_requirement is None
    assert task.filters.floor_requirement_status == "INVALID"
    assert task.grounding_status == "TASK_INCOMPATIBLE_WITH_SCENE"
    assert any(
        item.startswith("floor_requirement_not_in_scene:L9")
        for item in task.conflicts
    )
