"""CAP-09A-01 end-to-end Agent-Kernel Memory integration.

Each operation runs in a separate memory_host process. These tests
are skipped when the compiled host is not available; the host is
built outside the repository (see memory_host/README or the CAP-09A-01
report). A skip is not a PASS.
"""

from __future__ import annotations

import copy
import json
import os
from dataclasses import replace
from pathlib import Path

import pytest

from vln.memory import (
    AgentKernelMemoryClient,
    ExperienceStatus,
    MemoryHostError,
    MemoryObjectNotFound,
    VerificationStatus,
    build_parking_experience,
    experience_memory_ids,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"
HOST = os.environ.get("VLN_MEMORY_HOST_EXE")

pytestmark = pytest.mark.skipif(
    not HOST or not Path(HOST).is_file(),
    reason="VLN_MEMORY_HOST_EXE is not set to a compiled memory_host",
)


def _result() -> dict:
    return copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))


def _verified_experience():
    return build_parking_experience(_result(), result_path=str(FIXTURE))


def _candidate_experience():
    result = _result()
    result.pop("final", None)
    return build_parking_experience(result, result_path=str(FIXTURE))


def test_verified_experience_survives_process_restart(tmp_path) -> None:
    database = tmp_path / "memory.sqlite3"
    experience = _verified_experience()

    first = AgentKernelMemoryClient(database).retain_experience(experience)
    assert first.status == "retained"
    assert first.already_present is False
    assert first.pid > 0
    assert database.is_file() and database.stat().st_size > 0

    ids = experience_memory_ids(experience.experience_id)
    second = AgentKernelMemoryClient(database).retrieve_experience(
        ids, expected_experience_id=experience.experience_id
    )

    assert second.pid != first.pid
    assert second.content == experience.canonical_json()
    assert second.metadata == experience.to_memory_metadata()
    assert second.entry_metadata == experience.to_memory_metadata()
    assert second.experience.to_dict() == experience.to_dict()
    assert second.experience.experience_status == ExperienceStatus.VERIFIED
    assert (
        second.experience.verification.verification_status
        == VerificationStatus.VERIFIED
    )
    assert second.raw["provider_object_count"] == 1


def test_candidate_experience_round_trip(tmp_path) -> None:
    database = tmp_path / "memory.sqlite3"
    experience = _candidate_experience()
    assert experience.experience_status == ExperienceStatus.CANDIDATE

    AgentKernelMemoryClient(database).retain_experience(experience)
    stored = AgentKernelMemoryClient(database).retrieve_experience(
        experience_memory_ids(experience.experience_id)
    )
    assert stored.experience.experience_status == ExperienceStatus.CANDIDATE
    assert (
        stored.experience.verification.verification_status
        == VerificationStatus.MISSING
    )
    assert stored.experience.to_dict() == experience.to_dict()


def test_identical_re_ingestion_is_idempotent(tmp_path) -> None:
    database = tmp_path / "memory.sqlite3"
    experience = _verified_experience()
    client = AgentKernelMemoryClient(database)
    first = client.retain_experience(experience)
    second = client.retain_experience(experience, if_exists="idempotent")
    assert first.status == "retained"
    assert second.status == "already_present"
    assert second.already_present is True

    stored = AgentKernelMemoryClient(database).retrieve_experience(
        experience_memory_ids(experience.experience_id)
    )
    assert stored.experience.to_dict() == experience.to_dict()


def test_conflicting_write_never_overwrites(tmp_path) -> None:
    database = tmp_path / "memory.sqlite3"
    experience = _verified_experience()
    AgentKernelMemoryClient(database).retain_experience(experience)

    different = replace(experience, created_at="2026-10-31T23:59:59Z")
    with pytest.raises(MemoryHostError):
        AgentKernelMemoryClient(database).retain_experience(different)

    stored = AgentKernelMemoryClient(database).retrieve_experience(
        experience_memory_ids(experience.experience_id)
    )
    assert stored.experience.to_dict() == experience.to_dict()


def test_missing_object_is_reported_as_not_found(tmp_path) -> None:
    database = tmp_path / "memory.sqlite3"
    guessed = experience_memory_ids("pexp-does-not-exist")
    with pytest.raises(MemoryObjectNotFound):
        AgentKernelMemoryClient(database).retrieve_experience(guessed)


def test_unavailable_database_does_not_fake_success(tmp_path) -> None:
    # A directory cannot serve as a SQLite database file.
    client = AgentKernelMemoryClient(tmp_path)
    with pytest.raises(MemoryHostError):
        client.retain_experience(_verified_experience())
    with pytest.raises(MemoryHostError):
        client.check()


def test_remove_object_then_retrieve_is_not_found(tmp_path) -> None:
    database = tmp_path / "memory.sqlite3"
    experience = _verified_experience()
    ids = experience_memory_ids(experience.experience_id)
    client = AgentKernelMemoryClient(database)
    client.retain_experience(experience)
    removed = client.remove_object(ids.object_id)
    assert removed["status"] == "removed"
    with pytest.raises(MemoryObjectNotFound):
        client.retrieve_experience(ids)
