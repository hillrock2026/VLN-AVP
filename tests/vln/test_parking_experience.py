"""CAP-09A-01 ParkingExperience domain tests.

The positive fixture is a field-for-field copy of the accepted CAP-08C-02
result. Negative cases mutate that copy in memory; no field is invented.
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from vln.memory import (
    EXPERIENCE_SCHEMA_VERSION,
    ExperienceEvidenceError,
    ExperienceSchemaError,
    ExperienceStatus,
    ParkingExperience,
    VerificationStatus,
    build_parking_experience,
    invalidate_experience,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _result() -> dict:
    return copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))


def _build(result: dict | None = None) -> ParkingExperience:
    return build_parking_experience(
        result if result is not None else _result(),
        result_path=str(FIXTURE),
    )


def test_real_run_builds_a_verified_experience() -> None:
    experience = _build()

    assert experience.experience_status == ExperienceStatus.VERIFIED
    assert experience.validity_status == "valid"
    assert experience.invalidation_reason is None
    assert experience.verification.verification_status == VerificationStatus.VERIFIED
    assert experience.confidence == pytest.approx(0.9)
    assert experience.schema_version == EXPERIENCE_SCHEMA_VERSION
    assert experience.experience_id.startswith("pexp-")
    assert experience.source_session_id == "cap08c-02-s1"
    assert experience.source_workflow_id == "2010"
    assert experience.source_skill_id == "vln.parking.session"
    assert experience.execution.execution_result["verification_failures"] == []

    # Skill, workflow and task outcomes stay distinct.
    assert experience.execution.skill_name == "vln.parking.final_verification"
    assert experience.execution.skill_outcome == "FINAL_PARKING_VERIFIED"
    assert experience.execution.workflow_outcome == "PASS"
    assert experience.execution.task_outcome == "PARKING_COMPLETED"

    assert experience.verification.collision_count == 0
    assert experience.execution.execution_result["recovery"] == {
        "used": False,
        "attempts": 1,
        "max_attempts": 2,
        "outcome": "not_used",
    }

    assert experience.scene.map_name == "Carla/Maps/UndergroundCarPark"
    assert experience.scene.parking_type is None
    assert experience.scene.target_type == "parking_bay"
    assert experience.scene.environment_features["bay_id"] == "bay03"
    assert experience.scene.obstacle_condition["parked_obstacle_actor_id"] == 805
    assert experience.scene.obstacle_condition["static_obstacle_point_count"] == 29
    assert experience.scene.obstacle_condition["collision_event_count"] == 0


def test_evidence_and_provenance_refs_are_preserved() -> None:
    experience = _build()
    source_kinds = {ref["kind"] for ref in experience.source_evidence_refs}
    verification_kinds = {
        ref["kind"] for ref in experience.verification.verification_evidence_refs
    }
    assert {"session", "session_close_state", "final_parking_verifier",
            "completion_gate", "kernel_host", "git_head", "evidence_file"} <= source_kinds
    assert "session_context_revision" in source_kinds
    assert {"final_parking_verifier", "completion_gate",
            "collision_event_count", "verification_evidence_file"} <= verification_kinds

    verifier_sha = experience.verification.verifier_result["result_sha256"]
    gate_id = experience.verification.completion_gate_result["decision_id"]
    refs = {(ref["kind"], ref["ref"]) for ref in experience.source_evidence_refs}
    assert ("final_parking_verifier", verifier_sha) in refs
    assert ("completion_gate", gate_id) in refs


def test_serialization_round_trip_is_exact() -> None:
    experience = _build()
    restored = ParkingExperience.from_dict(experience.to_dict())
    assert restored.to_dict() == experience.to_dict()
    assert restored.canonical_json() == experience.canonical_json()
    assert json.loads(experience.canonical_json()) == experience.to_dict()


def test_memory_metadata_is_stable_and_complete() -> None:
    experience = _build()
    metadata = experience.to_memory_metadata()
    assert metadata["core"]["name"] == "vln.parking.experience"
    assert metadata["core"]["label"] == experience.experience_id
    assert metadata["core"]["creation_time_us"] > 0
    assert metadata["version"] == EXPERIENCE_SCHEMA_VERSION
    assert metadata["classification"] == "vln.parking.experience"
    assert "bay:bay03" in metadata["core"]["tags"]
    assert "session:cap08c-02-s1" in metadata["annotations"]


def test_schema_version_mismatch_is_rejected() -> None:
    payload = _build().to_dict()
    payload["schema_version"] = 2
    with pytest.raises(ExperienceSchemaError):
        ParkingExperience.from_dict(payload)


def test_unknown_serialized_field_is_rejected() -> None:
    payload = _build().to_dict()
    payload["unexpected"] = True
    with pytest.raises(ExperienceSchemaError):
        ParkingExperience.from_dict(payload)


def test_missing_verifier_is_only_a_candidate() -> None:
    result = _result()
    result["final"].pop("verifier")
    experience = _build(result)

    assert experience.experience_status == ExperienceStatus.CANDIDATE
    assert experience.verification.verification_status == VerificationStatus.NOT_VERIFIED
    assert experience.verification.verifier_result is None
    assert experience.confidence < 0.6
    assert "final_parking_verifier_missing" in (
        experience.execution.execution_result["verification_failures"]
    )


def test_completion_gate_not_completed_is_not_verified() -> None:
    result = _result()
    gate = result["final"]["gate"]
    gate["decision"] = "NOT_COMPLETED"
    gate["parking_completed"] = False
    gate["failed_checks"] = ["stopped"]
    gate["reasons"] = ["verifier_checks_failed"]
    experience = _build(result)

    assert experience.experience_status == ExperienceStatus.CANDIDATE
    assert experience.verification.verification_status == VerificationStatus.FAILED
    assert experience.execution.task_outcome == "NOT_COMPLETED"


def test_tampered_verifier_payload_is_not_verified() -> None:
    result = _result()
    result["final"]["verifier"]["measurement"]["distance_to_center_m"] = 9.9
    experience = _build(result)

    assert experience.experience_status == ExperienceStatus.CANDIDATE
    failures = experience.execution.execution_result["verification_failures"]
    assert "final_parking_verifier_integrity_failed" in failures
    assert "final_position_out_of_tolerance" in failures


def test_gate_must_reference_the_exact_verifier_hash() -> None:
    result = _result()
    result["final"]["gate"]["verifier_result_sha256"] = "0" * 64
    experience = _build(result)

    assert experience.experience_status == ExperienceStatus.CANDIDATE
    failures = experience.execution.execution_result["verification_failures"]
    assert "completion_gate_verifier_hash_mismatch" in failures


def test_model_self_report_never_promotes_a_verified_experience() -> None:
    result = _result()
    # Keep the model narrative and the run's own PASS claim, remove all
    # FinalParkingVerifier / Gate / CARLA evidence.
    result.pop("final", None)
    result["goal_understanding"]["understanding"]["decision"] = "START_TASK"
    result["goal_understanding"]["understanding"]["evidence"] = (
        "model says the vehicle is successfully parked"
    )
    result["status"] = "PASS"
    result["parking_completed"] = True
    experience = _build(result)

    assert experience.experience_status == ExperienceStatus.CANDIDATE
    assert experience.verification.verification_status == VerificationStatus.MISSING
    assert experience.verification.verifier_result is None
    assert experience.verification.completion_gate_result is None
    assert experience.execution.task_outcome is None


def test_skill_success_is_not_task_success() -> None:
    result = _result()
    result["final"].pop("gate")
    experience = _build(result)

    # The final-verification skill still reports success.
    assert experience.execution.skill_outcome == "FINAL_PARKING_VERIFIED"
    # But no completion gate issued the parking task outcome.
    assert experience.execution.task_outcome is None
    assert experience.experience_status == ExperienceStatus.CANDIDATE


def test_untriggered_recovery_is_not_recorded_as_success() -> None:
    result = _result()
    result["parking_state"]["recovery_state"]["used"] = True
    result["parking_state"]["recovery_state"]["attempts"] = 0
    result.pop("final", None)
    experience = _build(result)

    recovery = experience.execution.execution_result["recovery"]
    assert recovery["used"] is True
    assert recovery["outcome"] == "used_unverified"
    assert recovery["outcome"] != "success"
    assert "recovery_succeeded" not in experience.execution.execution_result


def test_invalidation_preserves_evidence() -> None:
    experience = _build()
    invalid = invalidate_experience(experience, "bay repainted; clearance model changed")
    assert invalid.experience_status == ExperienceStatus.INVALIDATED
    assert invalid.validity_status == "invalidated"
    assert invalid.invalidation_reason
    assert invalid.confidence == 0.0
    assert invalid.verification.verifier_result == experience.verification.verifier_result
    assert invalid.source_evidence_refs == experience.source_evidence_refs


def test_experience_without_source_session_is_refused() -> None:
    result = _result()
    result.pop("session_id")
    with pytest.raises(ExperienceEvidenceError):
        _build(result)
