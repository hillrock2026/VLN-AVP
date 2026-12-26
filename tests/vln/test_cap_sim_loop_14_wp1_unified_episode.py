"""CAP-SIM-LOOP-14-MVP-WP1 tests: unified parking episode record.

Behavior tests over the real historical CARLA artifacts (docs/evidence)
and the verified-experience fixture. No CARLA, Kernel session, permit or
vehicle motion is created; the memory-host round-trip tests are skipped
unless a compiled ``memory_host`` is configured (same rule as the
existing CAP-09A-01 integration module — a skip is not a PASS).
"""

from __future__ import annotations

import copy
import hashlib
import json
import os
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

# vln.parking.completion and vln.carla have an import-order cycle; the
# memory package must be imported after vln.carla when this module runs
# standalone (the full suite imports carla-importing modules first).
import vln.carla  # noqa: F401,E402

from vln.memory import (  # noqa: E402
    AgentKernelMemoryClient,
    EpisodeOutcome,
    EpisodeSchemaError,
    ParkingExperience,
    ROOT_CAUSE_UNKNOWN,
    UnifiedEpisode,
    build_parking_experience,
    build_unified_episode,
    compute_episode_id,
    ingest_run_directories,
    ingest_run_result,
    load_unified_episode,
    save_unified_episode,
)
from vln.memory.agent_kernel_memory import (  # noqa: E402
    episode_memory_ids,
    experience_memory_ids,
)

EVIDENCE = REPO_ROOT / "docs" / "evidence"
SUCCESS_RUN = EVIDENCE / "cap-08c-01"
FAILURE_RUN = EVIDENCE / "cap-08c-01-attempt2-session-mismatch"
INCOMPLETE_RUN = EVIDENCE / "vln-avp-cap-08c-02"
FIXTURE = REPO_ROOT / "tests" / "fixtures" / "vln-avp-cap-08c-02-experience.json"

HOST = os.environ.get("VLN_MEMORY_HOST_EXE")


def _result(path: Path) -> dict:
    path = Path(path)
    if path.is_dir():
        path = path / "result.json"
    return json.loads(path.read_text(encoding="utf-8"))


# ---------------------------------------------------------------------------
# 1. Successful Episode: strict verification
# ---------------------------------------------------------------------------


def test_success_episode_requires_the_full_verification_chain():
    episode = ingest_run_result(SUCCESS_RUN)
    assert episode.outcome == EpisodeOutcome.SUCCESS
    assert episode.verification_status == "verified"
    assert episode.parking_experience_id and episode.parking_experience_id.startswith("pexp-")
    # The linked legacy experience is itself verified: same strict chain.
    experience = build_parking_experience(
        _result(SUCCESS_RUN / "result.json"),
        result_path=str(SUCCESS_RUN / "result.json"),
    )
    assert experience.experience_id == episode.parking_experience_id
    assert experience.experience_status == "verified"
    assert episode.stage_results, "the success episode carries its stage chain"
    assert episode.selected_target["available"] is True
    assert episode.selected_target["bay_id"] == "bay03"


def test_tampered_verifier_is_not_success():
    result = _result(FIXTURE)
    verifier = result["final"]["verifier"]
    # Real failure signature: the verifier refused the final pose.
    verifier["decision"] = "NOT_COMPLETED"
    verifier["reasons"] = ["final_position_out_of_tolerance"]
    episode = build_unified_episode(result, result_path=str(FIXTURE))
    assert episode.outcome == EpisodeOutcome.FAILURE
    assert episode.verification_status != "verified"
    assert episode.failed_stage == "FINAL_VERIFICATION"


def test_forged_pass_status_cannot_create_success():
    result = _result(INCOMPLETE_RUN)
    # Forge the two status fields a naive recorder would trust.
    result["status"] = "PASS"
    result["parking_completed"] = True
    episode = build_unified_episode(
        result, result_path=str(INCOMPLETE_RUN / "result.json")
    )
    assert episode.outcome != EpisodeOutcome.SUCCESS
    assert episode.verification_status != "verified"


# ---------------------------------------------------------------------------
# 2/3. Failure and incomplete episodes are saved
# ---------------------------------------------------------------------------


def test_failure_episode_is_saved_with_reason(tmp_path):
    episode = ingest_run_result(FAILURE_RUN)
    assert episode.outcome == EpisodeOutcome.FAILURE
    assert episode.failed_stage == "ENTRY"
    assert episode.failure_reason and "kernel_execution_failed" in episode.failure_reason
    assert episode.verification_status != "verified"
    # Entry genuinely failed in the recorded stage chain.
    entry_record = [s for s in episode.stage_results if s["stage"] == "ENTRY"]
    assert entry_record and entry_record[0].get("status") in ("FAILED", "PARTIAL")
    # Persisted and recoverable.
    saved = save_unified_episode(episode, tmp_path)
    assert saved.is_file()
    assert load_unified_episode(saved) == episode


def test_incomplete_episode_is_saved(tmp_path):
    episode = ingest_run_result(INCOMPLETE_RUN)
    assert episode.outcome == EpisodeOutcome.INCOMPLETE
    assert episode.failed_stage == "GOAL_UNDERSTANDING"
    assert episode.failure_reason
    assert episode.verification_status != "verified"
    saved = save_unified_episode(episode, tmp_path)
    assert load_unified_episode(saved) == episode


def test_run_without_stage_or_final_evidence_is_incomplete():
    result = _result(FAILURE_RUN)
    # Strip both evidence sections the legacy builder requires.
    result.pop("entry_result", None)
    result.pop("entry", None)
    result.pop("stages", None)
    result["traceback"] = "RuntimeError: orchestrator crashed mid-stage"
    episode = build_unified_episode(result)
    assert episode.outcome == EpisodeOutcome.INCOMPLETE
    assert episode.parking_experience_id is None
    assert episode.verification_status == "missing"


# ---------------------------------------------------------------------------
# 4. UNKNOWN root cause is never promoted
# ---------------------------------------------------------------------------


def test_unknown_root_cause_stays_unknown():
    for run in (SUCCESS_RUN, FAILURE_RUN, INCOMPLETE_RUN):
        episode = ingest_run_result(run)
        assert episode.root_cause == ROOT_CAUSE_UNKNOWN
        assert episode.root_cause_confidence == 0.0
        assert episode.root_cause_source == "none"


def test_classified_root_cause_keeps_its_provenance():
    result = _result(FAILURE_RUN)
    result["task_deferred"] = True
    result["task_continuation"] = {
        "task_state": "LOCAL_STOP",
        "failure_class": "LOCAL_MOTION",
        "reason": "endpoint_not_reached: above_tolerance",
    }
    episode = build_unified_episode(result)
    assert episode.outcome == EpisodeOutcome.INCOMPLETE  # deferral, not terminal
    assert episode.root_cause == "LOCAL_MOTION"
    assert 0.0 < episode.root_cause_confidence < 1.0
    assert episode.root_cause_source == "task_continuation"


def test_schema_refuses_promoting_unknown_root_cause():
    base = ingest_run_result(FAILURE_RUN)
    payload = base.to_dict()
    payload["root_cause_confidence"] = 0.9
    with pytest.raises(EpisodeSchemaError):
        UnifiedEpisode.from_dict(payload)
    payload = base.to_dict()
    payload["root_cause_source"] = "task_continuation"
    with pytest.raises(EpisodeSchemaError):
        UnifiedEpisode.from_dict(payload)


def test_schema_refuses_failure_with_verified_evidence():
    base = ingest_run_result(FAILURE_RUN)
    payload = base.to_dict()
    payload["verification_status"] = "verified"
    with pytest.raises(EpisodeSchemaError):
        UnifiedEpisode.from_dict(payload)
    payload = base.to_dict()
    payload["outcome"] = "SUCCESS"
    with pytest.raises(EpisodeSchemaError):
        UnifiedEpisode.from_dict(payload)


# ---------------------------------------------------------------------------
# 5/6. Serialization, identity, evidence integrity
# ---------------------------------------------------------------------------


def test_episode_serializes_reads_back_and_is_idempotent(tmp_path):
    first = ingest_run_result(FAILURE_RUN)
    again = ingest_run_result(FAILURE_RUN)
    assert first == again  # deterministic identity, idempotent re-ingest
    assert first.episode_id == compute_episode_id(
        source_session_id=first.source_session_id,
        result_sha256=hashlib.sha256(
            (FAILURE_RUN / "result.json").read_bytes()
        ).hexdigest(),
        finished_utc=first.created_at,
        result_status=first.result_status,
    )
    saved = save_unified_episode(first, tmp_path / "nested")
    payload = json.loads(saved.read_text(encoding="utf-8"))
    assert payload["schema"] == "vln.parking.episode"
    assert load_unified_episode(saved).canonical_json() == first.canonical_json()


def test_historical_evidence_refs_stay_complete():
    episode = ingest_run_result(SUCCESS_RUN)
    refs = {ref.get("file_kind"): ref for ref in episode.evidence_refs}
    result_ref = next(
        ref
        for ref in episode.evidence_refs
        if ref["kind"] == "parking_result"
    )
    assert result_ref["ref"].endswith("result.json")
    # The recorded hash still matches the untouched original file.
    assert result_ref["sha256"] == hashlib.sha256(
        (SUCCESS_RUN / "result.json").read_bytes()
    ).hexdigest()
    # Real verification artifacts are referenced by path + hash, not copied;
    # every accepted reference carries a VERIFIED association.
    for file_kind in (
        "final_verification_result",
        "completion_gate_decision",
    ):
        ref = refs.get(file_kind)
        assert ref, f"missing accepted ref for {file_kind}"
        assert ref["association"] == "VERIFIED"
        path = Path(ref["ref"])
        assert path.is_file(), f"referenced evidence missing: {path}"
        assert ref["sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
    # Files the run never declared identity for stay out of the effective
    # refs (their decision trail lives in evidence_association).
    accepted_kinds = {ref.get("file_kind") for ref in episode.evidence_refs}
    assert "collision_evidence" not in accepted_kinds
    statuses = {
        item["kind"]: item["status"] for item in episode.evidence_association
    }
    assert statuses.get("collision_evidence") == "UNVERIFIABLE"


def test_trajectory_refs_reference_without_copying(tmp_path):
    episode = ingest_run_result(SUCCESS_RUN)
    for ref in episode.trajectory_refs:
        path = Path(ref["ref"])
        assert path.is_file()
        assert path.suffix in (".jsonl", ".json")
        assert ref["bytes"] == path.stat().st_size
    # Large telemetry is never duplicated into the episode record.
    saved = save_unified_episode(episode, tmp_path)
    assert saved.stat().st_size < 200_000


# ---------------------------------------------------------------------------
# 7. Legacy ParkingExperience compatibility
# ---------------------------------------------------------------------------


def test_legacy_parking_experience_untouched():
    result = _result(FIXTURE)
    frozen = copy.deepcopy(result)
    experience = build_parking_experience(result, result_path=str(FIXTURE))
    assert experience.experience_status == "verified"
    assert ParkingExperience.from_dict(
        json.loads(experience.canonical_json())
    ) == experience
    # Building the unified episode does not mutate the input result.
    build_unified_episode(result, result_path=str(FIXTURE))
    assert result == frozen


def test_episode_and_experience_memory_identities_do_not_collide():
    episode = ingest_run_result(SUCCESS_RUN)
    experience = build_parking_experience(
        _result(SUCCESS_RUN / "result.json"),
        result_path=str(SUCCESS_RUN / "result.json"),
    )
    episode_ids = episode_memory_ids(episode.episode_id)
    experience_ids = experience_memory_ids(experience.experience_id)
    assert len(
        {
            episode_ids.domain_id,
            episode_ids.entry_id,
            episode_ids.object_id,
            experience_ids.domain_id,
            experience_ids.entry_id,
            experience_ids.object_id,
        }
    ) == 6


# ---------------------------------------------------------------------------
# 8. Batch ingestion over real historical artifacts
# ---------------------------------------------------------------------------


def test_batch_ingestion_reports_skips():
    episodes, skipped = ingest_run_directories(
        [SUCCESS_RUN, FAILURE_RUN, INCOMPLETE_RUN, EVIDENCE / "cap-08c-01-run.log"]
    )
    assert len(episodes) == 3
    assert {e.outcome for e in episodes} == {
        EpisodeOutcome.SUCCESS,
        EpisodeOutcome.FAILURE,
        EpisodeOutcome.INCOMPLETE,
    }
    assert len(skipped) == 1
    assert "reason" in skipped[0]


# ---------------------------------------------------------------------------
# 9. Agent-Kernel Memory host round-trip (skipped without a compiled host)
# ---------------------------------------------------------------------------

pytestmark_host = pytest.mark.skipif(
    not HOST or not Path(HOST).is_file(),
    reason="VLN_MEMORY_HOST_EXE is not set to a compiled memory_host",
)


@pytest.mark.parametrize(
    "run", [SUCCESS_RUN, FAILURE_RUN, INCOMPLETE_RUN]
)
@pytestmark_host
def test_episode_survives_memory_host_process_restart(tmp_path, run):
    database = tmp_path / "memory.sqlite3"
    episode = ingest_run_result(run)
    ids = episode_memory_ids(episode.episode_id)

    write = AgentKernelMemoryClient(database).retain_unified_episode(episode)
    assert write.status == "retained"
    assert write.already_present is False

    # A separate client process (fresh retrieve) recovers the same episode.
    recovered = AgentKernelMemoryClient(database).retrieve_unified_episode(
        ids, expected_episode_id=episode.episode_id
    )
    assert recovered.episode == episode
    # Idempotent re-ingest maps onto the same object identity.
    rewrite = AgentKernelMemoryClient(database).retain_unified_episode(
        episode, if_exists="idempotent"
    )
    assert rewrite.already_present is True
    assert rewrite.object_id == ids.object_id


@pytestmark_host
def test_legacy_experience_and_episode_share_the_host_without_colliding(tmp_path):
    database = tmp_path / "memory.sqlite3"
    result = _result(FIXTURE)
    experience = build_parking_experience(result, result_path=str(FIXTURE))
    episode = build_unified_episode(result, result_path=str(FIXTURE))

    client = AgentKernelMemoryClient(database)
    assert client.retain_experience(experience).status == "retained"
    assert client.retain_unified_episode(episode).status == "retained"

    # The legacy experience listing ignores episode objects and vice versa.
    stored_experience = AgentKernelMemoryClient(database).retrieve_experience(
        experience_memory_ids(experience.experience_id)
    )
    assert stored_experience.experience == experience
    stored_episode = AgentKernelMemoryClient(database).retrieve_unified_episode(
        episode_memory_ids(episode.episode_id)
    )
    assert stored_episode.episode == episode
