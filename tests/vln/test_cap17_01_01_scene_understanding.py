"""CAP-17.01-01 offline tests: evidence, Taichu parsing, production integration.

No CARLA, network or Kernel call is made. The real model text used below is the
verbatim answer captured from the running ZDTaichu service during the task.
"""

from __future__ import annotations

import json

import pytest

from vln.carla.approach_feasibility import plan_approach_endpoint
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.scene_understanding import (
    EGO_UNAVAILABLE,
    INTEGRATION_EVIDENCE_PENDING,
    INTEGRATION_TARGET_CONFLICT,
    OCCUPANCY_UNKNOWN,
    ImageEvidence,
    SceneEvidenceBundle,
    SceneUnderstandingError,
    TaichuPlannerAdvisor,
    build_scene_skill_requirements,
    explicit_target_bay_from_instruction,
    integrate_scene_understanding,
    parse_scene_understanding,
    run_scene_understanding,
)
from vln.skills.production_stages import build_production_registry
from vln.skills.requirement_extraction import (
    CAPABILITY_APPROACH,
    CAPABILITY_ENTRY,
    CAPABILITY_RECOVERY,
    CAPABILITY_REOBSERVATION,
    RequirementBlockingState,
    RequirementStatus,
)

REAL_ANSWER = """SceneSummary: The ego vehicle is in an underground parking lot approaching a lane marked with an arrow, with pillars and yellow barriers visible.
EgoGrounding: UNAVAILABLE
TargetBayId: bay03
TargetGrounding: GROUNDED
Occupancy: UNKNOWN
NavigableSpace: CLEAR
ParkingTask: START_TASK
Requirements: APPROACH; ALIGNMENT; ENTRY; POSE_REFINEMENT
Confidence: 0.8
Uncertainties: Ego position unavailable; Occupancy unknown
MissingEvidence: Ego position; Occupancy status
Conflicts: NONE
Replan: Proceed with approach and alignment once ego position is determined."""


def _image(image_id: str, frame: int, path: str) -> ImageEvidence:
    return ImageEvidence(
        image_id=image_id,
        path=path,
        sha256="a" * 64,
        width=960,
        height=540,
        frame_id=frame,
        sim_frame=frame,
        timestamp_s=float(frame),
        camera_transform={"world": {"location_m": {"x": -4.0, "y": -16.8, "z": 6.6}}},
        role="test_view",
    )


def _bundle(*, ego_status: str = EGO_UNAVAILABLE, occupancy: str = OCCUPANCY_UNKNOWN):
    return SceneEvidenceBundle(
        scene_id="cap17-test-scene",
        captured_at_utc="2026-12-05T00:00:00+00:00",
        map_name="Carla/Maps/UndergroundCarPark",
        carla_endpoint="127.0.0.1:2000",
        snapshot_id="snapshot-test",
        snapshot_frame=102,
        snapshot_frame_end=110,
        snapshot_status="INCOMPLETE",
        images=(
            _image("v1", 100, "/fake/v1.png"),
            _image("v2", 101, "/fake/v2.png"),
        ),
        ego=(
            {"status": ego_status, "reason": "no live ego"}
            if ego_status != "AVAILABLE"
            else {"status": "AVAILABLE", "pose": {"x": 0, "y": 0, "yaw_deg": 0}}
        ),
        scene_geometry={
            "model_id": "geom-test",
            "candidate_count": 175,
            "dominant_level_id": "L5.785",
        },
        target={
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "approach_node_id": "park_entry",
            "identity_source": "explicit_instruction+registered_BayEntity",
            "occupancy_status": occupancy,
        },
        obstacles={"static_count": 3387},
        occupancy={
            "status": occupancy,
            "grid_available": False,
            "unknown_cell_count": 0,
        },
        provenance={"test": True},
        limitations=("ego unavailable", "occupancy unknown"),
    )


class _FakeBackend:
    def __init__(self, answers: dict[str, str]) -> None:
        self.answers = answers
        self.calls: list[str] = []

    def generate_image_with_metadata(self, path: str, prompt: str):
        self.calls.append(path)
        return self.answers[path], {"usage": {"completion_tokens": 10}}


# ---------------------------------------------------------------------------
# Evidence bundle
# ---------------------------------------------------------------------------


def test_bundle_roundtrip_preserves_provenance_and_frames() -> None:
    bundle = _bundle()
    payload = bundle.to_metadata()
    assert payload["schema"] == "vln.carla.scene_evidence_bundle.v1"
    assert payload["ego"]["status"] == EGO_UNAVAILABLE
    assert payload["images"][0]["frame_delta"] == 0
    assert payload["target"]["bay_id"] == "bay03"
    restored = SceneEvidenceBundle.from_metadata(payload)
    assert restored.to_metadata() == payload
    assert restored.limitations == bundle.limitations


def test_bundle_rejects_missing_images_and_stale_frames() -> None:
    with pytest.raises(ValueError, match="at least one real image"):
        SceneEvidenceBundle(
            **{
                **_bundle().__dict__,
                "images": (),
            }
        )
    with pytest.raises(ValueError, match="too old"):
        SceneEvidenceBundle(
            **{
                **_bundle().__dict__,
                "snapshot_frame": 400,
                "snapshot_frame_end": 410,
                "images": (_image("old", 1, "/fake/old.png"),),
            }
        )


def test_bundle_never_promotes_unknown_occupancy() -> None:
    bundle = _bundle()
    assert bundle.occupancy["status"] == OCCUPANCY_UNKNOWN
    with pytest.raises(ValueError):
        SceneEvidenceBundle(
            **{
                **_bundle().__dict__,
                "occupancy": {"status": "CLEAR", "grid_available": False},
            }
        )


# ---------------------------------------------------------------------------
# Strict parser
# ---------------------------------------------------------------------------


def test_real_taichu_answer_parses_into_typed_requirements() -> None:
    understanding = parse_scene_understanding(REAL_ANSWER)
    assert understanding.ego_grounding == "UNAVAILABLE"
    assert understanding.target_bay_id == "bay03"
    assert understanding.requirements == (
        "APPROACH",
        "ALIGNMENT",
        "ENTRY",
        "POSE_REFINEMENT",
    )
    assert understanding.confidence == pytest.approx(0.8)
    assert understanding.conflicts == ()


@pytest.mark.parametrize(
    "answer, match",
    [
        (REAL_ANSWER.replace("TargetBayId: bay03\n", ""), "missing required field"),
        (
            REAL_ANSWER.replace("Confidence: 0.8", "Confidence: high"),
            "not a number",
        ),
        (
            REAL_ANSWER.replace("Occupancy: UNKNOWN", "Occupancy: FREE"),
            "unknown Occupancy",
        ),
        (
            REAL_ANSWER.replace(
                "Requirements: APPROACH; ALIGNMENT; ENTRY; POSE_REFINEMENT",
                "Requirements: TELEPORT",
            ),
            "unknown requirement",
        ),
        (
            REAL_ANSWER.replace("TargetBayId: bay03", "TargetBayId: bay99"),
            "not a registered bay",
        ),
        (
            REAL_ANSWER + "\nUnexpected: value",
            "unknown field",
        ),
    ],
)
def test_malformed_model_answers_fail_closed(answer: str, match: str) -> None:
    with pytest.raises(SceneUnderstandingError, match=match):
        parse_scene_understanding(answer)


# ---------------------------------------------------------------------------
# Two-view fusion
# ---------------------------------------------------------------------------


def test_two_views_fuse_and_preserve_unknown_occupancy() -> None:
    backend = _FakeBackend(
        {
            "/fake/v1.png": REAL_ANSWER,
            "/fake/v2.png": REAL_ANSWER.replace(
                "Confidence: 0.8", "Confidence: 0.6"
            ),
        }
    )
    understanding = run_scene_understanding(backend, _bundle(), "instruction")
    assert understanding.target_bay_id == "bay03"
    assert understanding.occupancy == OCCUPANCY_UNKNOWN
    assert understanding.confidence == pytest.approx(0.6)
    assert backend.calls == ["/fake/v1.png", "/fake/v2.png"]
    assert len(understanding.view_outputs) == 2


def test_view_target_disagreement_is_explicit_conflict() -> None:
    backend = _FakeBackend(
        {
            "/fake/v1.png": REAL_ANSWER,
            "/fake/v2.png": REAL_ANSWER.replace(
                "TargetBayId: bay03", "TargetBayId: bay11"
            ),
        }
    )
    understanding = run_scene_understanding(backend, _bundle(), "instruction")
    assert understanding.target_grounding == "CONFLICT"
    assert understanding.target_bay_id == "UNKNOWN"
    assert any(
        item.startswith("MODEL_TARGET_DISAGREEMENT")
        for item in understanding.conflicts
    )


def test_model_cannot_claim_ego_or_clear_without_bundle_evidence() -> None:
    backend = _FakeBackend(
        {
            "/fake/v1.png": REAL_ANSWER.replace(
                "EgoGrounding: UNAVAILABLE", "EgoGrounding: AVAILABLE"
            ).replace("Occupancy: UNKNOWN", "Occupancy: CLEAR_AT_TESTED_QUERY"),
            "/fake/v2.png": REAL_ANSWER,
        }
    )
    understanding = run_scene_understanding(backend, _bundle(), "instruction")
    assert understanding.ego_grounding == EGO_UNAVAILABLE
    assert understanding.occupancy == OCCUPANCY_UNKNOWN
    assert "MODEL_EGO_AVAILABLE_BUT_BUNDLE_UNAVAILABLE" in understanding.conflicts
    assert "MODEL_CLEAR_NOT_SUPPORTED_BY_BUNDLE_OCCUPANCY" in understanding.conflicts


def test_one_bad_view_fails_the_whole_call() -> None:
    backend = _FakeBackend(
        {
            "/fake/v1.png": REAL_ANSWER,
            "/fake/v2.png": "not a field block",
        }
    )
    with pytest.raises(SceneUnderstandingError, match="not acceptable"):
        run_scene_understanding(backend, _bundle(), "instruction")


# ---------------------------------------------------------------------------
# Target, requirements and production integration
# ---------------------------------------------------------------------------


def test_explicit_target_requires_one_registered_bay() -> None:
    assert explicit_target_bay_from_instruction("请把车停到 B03 车位") == "bay03"
    assert explicit_target_bay_from_instruction("请把车停到 3 号车位") == "bay03"
    assert explicit_target_bay_from_instruction("请找一个空车位") is None
    # A specific registered id wins over the colloquial numeric alias: the
    # east11 descriptor instruction also contains "11 号".
    assert explicit_target_bay_from_instruction(
        "请将车停到东侧 11 号车位（目标标识 east11，入口朝西）。",
        registered_bay_ids=("bay03", "bay11", "east11"),
    ) == "east11"
    with pytest.raises(SceneUnderstandingError, match="more than one"):
        explicit_target_bay_from_instruction("请停到 B03 或 B11 车位")


def test_requirements_use_production_vocabulary_and_fail_closed() -> None:
    understanding = parse_scene_understanding(REAL_ANSWER)
    target = bay03_alignment_target(task_id="cap17-test")
    approach = plan_approach_endpoint(task_id="cap17-test", target=target)
    registry = build_production_registry()
    extraction = build_scene_skill_requirements(
        _bundle(),
        understanding,
        task_id="cap17-test",
        target_identity={
            "bay_id": "bay03",
            "slot_node_id": "park_slot",
            "approach_node_id": "park_entry",
        },
        approach_plan=approach,
        registry=registry,
        source_plan_status="test",
        source_plan_digest="0" * 64,
    )
    assert extraction.requirement(CAPABILITY_APPROACH).status == (
        RequirementStatus.REQUIRED_BLOCKED
    )
    assert extraction.requirement(CAPABILITY_APPROACH).blocking_state == (
        RequirementBlockingState.UNKNOWN
    )
    assert extraction.requirement(CAPABILITY_ENTRY).status == (
        RequirementStatus.REQUIRED_BLOCKED
    )
    assert extraction.requirement(CAPABILITY_REOBSERVATION).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert extraction.requirement(CAPABILITY_RECOVERY).status == (
        RequirementStatus.NOT_REQUIRED
    )
    assert extraction.status == "EVIDENCE_PENDING"
    assert len(extraction.dependencies) == 4


def test_advisor_emits_existing_plan_advice_schema() -> None:
    understanding = parse_scene_understanding(REAL_ANSWER)
    advice = TaichuPlannerAdvisor(understanding).suggest(
        None, build_production_registry()
    )
    assert advice is not None
    assert advice["schema"] == "vln.skill.plan_advice.v1"
    assert advice["skill_sequence"]
    assert advice["requirements"] == list(understanding.requirements)


def test_integration_reaches_candidates_graph_and_validator() -> None:
    understanding = parse_scene_understanding(REAL_ANSWER)
    result = integrate_scene_understanding(
        _bundle(),
        understanding,
        instruction="请把车停到 B03 车位，注意柱子和其他车辆。",
        task_id="cap17-test",
    )
    assert result.status == INTEGRATION_EVIDENCE_PENDING
    assert result.target_identity["bay_id"] == "bay03"
    assert result.approach_plan.status == "selected"
    assert len(result.approach_plan.evaluations) == 15
    assert sum(1 for item in result.approach_plan.evaluations if item.ok) == 5
    assert result.requirement_extraction.status == "EVIDENCE_PENDING"
    assert result.entry_reachability["status"] == "EVALUATED"
    assert result.entry_reachability["execution_ready"] is False
    assert result.entry_reachability["overall_reachability"] == "INFEASIBLE"
    assert result.entry_reachability["entry_clearance"]["status"] == "UNKNOWN"
    assert any(
        reason.startswith("ENTRY_NOT_EXECUTION_READY")
        for reason in result.reasons
    )
    assert result.requirement_composition.graph is None
    assert not any(
        reason.startswith("APPROACH_VERDICT_NOT_SELECTED_BY_SCENE_COMPOSER")
        for reason in result.reasons
    )
    assert result.scene_graph_result is not None
    assert result.scene_graph_result.composition.graph is not None
    assert (
        result.scene_graph_result.composition.selected_skills.get(
            "plan_approach"
        )
        == "vln.approach.endpoint_feasibility"
    )
    assert result.graph_validation is not None
    assert result.graph_validation.ok is False
    assert "INPUT_MISSING" in result.graph_validation.error_codes()
    assert result.advisor_applied is True


def test_integration_refuses_conflicting_model_target() -> None:
    backend = _FakeBackend(
        {
            "/fake/v1.png": REAL_ANSWER,
            "/fake/v2.png": REAL_ANSWER.replace(
                "TargetBayId: bay03", "TargetBayId: bay11"
            ),
        }
    )
    understanding = run_scene_understanding(backend, _bundle(), "instruction")
    result = integrate_scene_understanding(
        _bundle(),
        understanding,
        instruction="请把车停到 B03 车位",
        task_id="cap17-test",
    )
    assert result.status == INTEGRATION_TARGET_CONFLICT
    assert result.target_identity == {}
    assert any("TARGET" in reason for reason in result.reasons)


def test_model_target_without_explicit_instruction_is_not_bound() -> None:
    understanding = parse_scene_understanding(REAL_ANSWER)
    result = integrate_scene_understanding(
        _bundle(),
        understanding,
        instruction="请找一个空闲车位",
        task_id="cap17-test",
    )
    assert result.status in ("TARGET_NOT_BOUND", "TARGET_CONFLICT")
    assert result.target_identity == {}

# ---------------------------------------------------------------------------
# Archived real run (offline read of the task's own evidence)
# ---------------------------------------------------------------------------

REAL_RUN = (
    __import__("pathlib").Path(__file__).resolve().parents[2]
    / "docs/evidence/cap-17-01-01/run-06"
)


def test_archived_real_bundle_and_taichu_outputs() -> None:
    bundle_path = REAL_RUN / "scene_evidence_bundle.json"
    understanding_path = REAL_RUN / "scene_understanding.json"
    if not bundle_path.is_file() or not understanding_path.is_file():
        pytest.skip("CAP-17.01-01 real run-04 evidence is absent")
    bundle = SceneEvidenceBundle.load(bundle_path)
    assert bundle.ego_status == EGO_UNAVAILABLE
    assert bundle.target_bay_id == "bay03"
    assert bundle.occupancy["status"] == OCCUPANCY_UNKNOWN
    assert len(bundle.images) == 2
    for image in bundle.images:
        source = __import__("pathlib").Path(image.path)
        assert source.is_file(), image.path
        import hashlib

        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        if image.file_sha256 is not None:
            assert digest == image.file_sha256
        else:
            # Legacy evidence bundles recorded the raw RGB hash only.
            assert len(image.sha256) == 64

    payload = json.loads(understanding_path.read_text(encoding="utf-8"))
    view_outputs = payload.get("view_outputs") or []
    assert len(view_outputs) == 2
    for view in view_outputs:
        parsed = parse_scene_understanding(view["raw_output"])
        assert parsed.target_bay_id == "bay03"
        assert "APPROACH" in parsed.requirements
        assert "ENTRY" in parsed.requirements
        assert parsed.ego_grounding == EGO_UNAVAILABLE
