"""CAP-09A-02 Context block construction and failure semantics."""

from __future__ import annotations

import copy
import json
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

from vln.memory import (
    ExperienceRetrieval,
    ParkingExperienceMatch,
    ParkingSceneQuery,
    build_historical_experience_context,
    build_parking_experience,
    inject_historical_experience,
    match_parking_scene,
    retrieve_and_inject_experience,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _experience():
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    return build_parking_experience(result, result_path=str(FIXTURE))


def _retrieval(experiences=None, *, status="matched") -> ExperienceRetrieval:
    base = _experience()
    selected = experiences if experiences is not None else [base]
    query = ParkingSceneQuery.from_scene_context(base.scene)
    matches = tuple(
        ParkingExperienceMatch(
            experience=experience,
            match=match_parking_scene(query, experience.scene),
        )
        for experience in selected
    )
    return ExperienceRetrieval(
        status=status,
        scene_query=query,
        matches=matches,
        retrieved_at="2026-10-31T12:00:00Z",
        diagnostics={"limit": 3},
    )


class _FakeHost:
    def __init__(self, *, fail_update: bool = False) -> None:
        self.fail_update = fail_update
        self.requests = []

    def send(self, request):
        self.requests.append(request)
        if request.capability_id == "session.get":
            return SimpleNamespace(
                accepted=True,
                context_revision=0,
                context_after={
                    "session_id": "s1",
                    "turn": 0,
                    "context_revision": 0,
                    "phase": "created",
                    "status": "created",
                    "history": [],
                },
                error=None,
            )
        if request.capability_id == "session.context.update":
            if self.fail_update:
                return SimpleNamespace(
                    accepted=True,
                    observation_status="failure",
                    context_updated=False,
                    context_revision=0,
                    context_after=None,
                    error={
                        "code": "context-update-failed",
                        "message": "persist failed",
                    },
                )
            payload = json.loads(request.payload)
            parking = dict(payload["parking"])
            parking["historical_experience"] = payload["historical_experience"]
            return SimpleNamespace(
                accepted=True,
                observation_status="success",
                context_updated=True,
                context_revision=1,
                context_after={
                    "session_id": "s1",
                    "turn": 1,
                    "context_revision": 1,
                    "phase": "domain",
                    "status": "historical_experience_injected",
                    "domain": {"parking": parking},
                    "history": [],
                },
                error=None,
            )
        raise AssertionError(f"unexpected capability {request.capability_id}")


def test_context_block_caps_experiences_and_keeps_provenance() -> None:
    base = _experience()
    experiences = [
        replace(base, experience_id=f"pexp-test-cap-{index}")
        for index in range(4)
    ]
    block = build_historical_experience_context(_retrieval(experiences))

    assert block["schema_version"] == 1
    assert block["source"] == "agent_kernel_memory"
    assert block["applicability"] == "historical_reference_only"
    assert len(block["experiences"]) == 3
    for experience in block["experiences"]:
        assert experience["experience_id"].startswith("pexp-")
        assert experience["applicability"] == "historical_reference_only"
        assert experience["verification"]["verifier_hash"]
        assert experience["verification"]["gate_decision_id"]
        assert len(experience["strategy_summary"]) <= 320
        assert len(experience["execution_result"]) <= 320


def test_no_decision_match_does_not_touch_the_session() -> None:
    base = _experience()
    incompatible = replace(
        base,
        experience_id="pexp-test-incompatible",
        scene=replace(base.scene, map_name="Carla/Maps/OtherMap"),
    )
    retrieval = _retrieval([incompatible], status="no_match")
    assert retrieval.decision_matches == ()

    host = _FakeHost()
    result = inject_historical_experience(host, "s1", retrieval)
    assert result.injected is False
    assert result.retrieval_status == "no_match"
    assert host.requests == []


def test_context_update_failure_is_not_reported_as_success() -> None:
    retrieval = _retrieval()
    host = _FakeHost(fail_update=True)
    result = inject_historical_experience(host, "s1", retrieval)

    assert result.injected is False
    assert result.context_revision_before == 0
    assert result.context_revision_after == 0
    assert result.error
    assert all(
        request.capability_id != "session.create" for request in host.requests
    )


def test_successful_injection_reports_new_revision_and_block() -> None:
    retrieval = _retrieval()
    host = _FakeHost()
    result = inject_historical_experience(host, "s1", retrieval)

    assert result.injected is True
    assert result.context_revision_before == 0
    assert result.context_revision_after == 1
    assert result.historical_experience is not None
    assert result.experience_ids == (_experience().experience_id,)


def test_orchestrator_retrieves_then_injects() -> None:
    retrieval = _retrieval()
    host = _FakeHost()

    class _Memory:
        available = False
        db_path = Path("/tmp/nonexistent-memory.sqlite3")

    returned_retrieval, injection = retrieve_and_inject_experience(
        host, "s1", retrieval.scene_query, memory_client=_Memory()
    )
    assert returned_retrieval.status == "memory_unavailable"
    assert injection.injected is False
    assert injection.retrieval_status == "memory_unavailable"
