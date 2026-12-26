"""Client-level tests that do not require the compiled memory host."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from vln.memory import (
    AgentKernelMemoryClient,
    MemoryHostError,
    MemoryHostUnavailable,
    build_parking_experience,
    default_memory_db_path,
    experience_memory_ids,
    experience_memory_metadata,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _experience():
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    return build_parking_experience(result, result_path=str(FIXTURE))


def test_memory_ids_are_deterministic_and_distinct() -> None:
    first = experience_memory_ids("pexp-abc")
    second = experience_memory_ids("pexp-abc")
    other = experience_memory_ids("pexp-def")

    assert first == second
    assert first != other
    assert first.domain_id != first.entry_id != first.object_id
    for value in (first.domain_id, first.entry_id, first.object_id):
        assert 0 < value < (1 << 63)


def test_memory_ids_reject_blank_experience_id() -> None:
    with pytest.raises(ValueError):
        experience_memory_ids("")


def test_metadata_mapping_matches_experience() -> None:
    experience = _experience()
    assert experience_memory_metadata(experience) == experience.to_memory_metadata()


def test_default_db_path_respects_environment(monkeypatch, tmp_path) -> None:
    configured = tmp_path / "custom.sqlite3"
    monkeypatch.setenv("VLN_MEMORY_DB", str(configured))
    assert default_memory_db_path() == configured


def test_default_db_path_is_project_data_dir(monkeypatch, tmp_path) -> None:
    monkeypatch.delenv("VLN_MEMORY_DB", raising=False)
    monkeypatch.chdir(tmp_path)
    expected = tmp_path / "data" / "memory" / "vln_avp_memory.sqlite3"
    assert default_memory_db_path() == expected
    assert not expected.exists()


def test_missing_host_is_an_error_not_a_fake_success(tmp_path) -> None:
    client = AgentKernelMemoryClient(
        tmp_path / "memory.sqlite3", executable=tmp_path / "absent-host"
    )
    experience = _experience()
    assert client.available is False
    with pytest.raises(MemoryHostUnavailable):
        client.retain_experience(experience)
    with pytest.raises(MemoryHostUnavailable):
        client.retrieve_experience(
            experience_memory_ids(experience.experience_id)
        )


def test_blank_executable_is_rejected(tmp_path) -> None:
    client = AgentKernelMemoryClient(tmp_path / "memory.sqlite3", executable="")
    assert client.available is False
    with pytest.raises(MemoryHostUnavailable):
        client.check()


def test_client_requires_experience_type(tmp_path) -> None:
    client = AgentKernelMemoryClient(tmp_path / "memory.sqlite3")
    with pytest.raises(TypeError):
        client.retain_experience({"experience_id": "pexp-x"})  # type: ignore[arg-type]


def test_memory_host_error_is_distinct_from_unavailable() -> None:
    assert issubclass(MemoryHostUnavailable, MemoryHostError)
