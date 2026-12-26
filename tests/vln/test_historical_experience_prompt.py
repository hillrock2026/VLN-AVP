"""CAP-09A-02 historical experience -> bounded Taichu prompt block."""

from __future__ import annotations

import copy
import json
from pathlib import Path

import pytest

from vln.memory import (
    ExperienceRetrieval,
    ParkingExperienceMatch,
    ParkingSceneQuery,
    build_historical_experience_context,
    build_parking_experience,
    match_parking_scene,
)
from vln.vlm.context_prompt import (
    ContextPromptError,
    compose_prompt,
    select_context,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _retrieval() -> ExperienceRetrieval:
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    experience = build_parking_experience(result, result_path=str(FIXTURE))
    query = ParkingSceneQuery.from_scene_context(experience.scene)
    match = ParkingExperienceMatch(
        experience=experience,
        match=match_parking_scene(query, experience.scene),
    )
    return ExperienceRetrieval(
        status="matched",
        scene_query=query,
        matches=(match,),
        retrieved_at="2026-10-31T10:00:00Z",
        diagnostics={"limit": 3},
    )


def _block() -> dict:
    return build_historical_experience_context(_retrieval())


def _context(block: dict | None = None, *, history: list | None = None) -> dict:
    domain = {"parking": {"current_stage": "GOAL_UNDERSTANDING"}}
    if block is not None:
        domain["parking"]["historical_experience"] = block
    return {
        "session_id": "cap09a02-prompt-s1",
        "turn": 1,
        "context_revision": 1,
        "phase": "domain",
        "status": "historical_experience_injected",
        "domain": domain,
        "history": history or [],
    }


def test_prompt_contains_bounded_historical_experience_and_rules() -> None:
    block = _block()
    selection = select_context(_context(block))
    prompt = compose_prompt("CURRENT VISUAL INSTRUCTION", selection)

    experience = block["experiences"][0]
    assert experience["experience_id"] in prompt
    assert experience["source_session_id"] in prompt
    assert experience["verification"]["verifier_hash"] in prompt
    assert experience["verification"]["gate_decision_id"] in prompt
    assert "CURRENT VISUAL INSTRUCTION" in prompt
    for rule in (
        "Historical verified experience is reference information only",
        "当前相机观察和当前车辆状态优先于历史经验",
        "不得假设历史障碍物、路线几何、车位身份或车辆位姿仍然存在",
        "历史经验与当前观察冲突时，忽略历史经验",
        "历史经验从不授权车辆运动",
        "Kernel Authorization",
    ):
        assert rule in prompt
    assert len(prompt) <= 2600 + 1800 + len("CURRENT VISUAL INSTRUCTION") + 8

    metadata = selection.to_metadata()["historical_experience"]
    assert metadata["source"] == "agent_kernel_memory"
    assert metadata["retrieval_status"] == "matched"
    assert metadata["experiences"][0]["experience_id"] == (
        experience["experience_id"]
    )


def test_prompt_without_historical_experience_is_unchanged() -> None:
    plain = compose_prompt("CURRENT", select_context(_context()))
    assert "【历史已验证泊车经验" not in plain
    assert "Historical verified experience" not in plain


def test_no_match_or_unavailable_block_does_not_change_prompt() -> None:
    for status in ("no_match", "memory_unavailable", "no_experience"):
        block = _block()
        block["retrieval_status"] = status
        block["experiences"] = []
        prompt = compose_prompt("CURRENT", select_context(_context(block)))
        assert "【历史已验证泊车经验" not in prompt
        assert "Historical verified experience" not in prompt


def test_experience_retrieval_history_entry_is_rendered() -> None:
    block = _block()
    entry = {
        "kind": "experience_retrieval",
        "turn": 1,
        "revision": 1,
        "request_id": "cap09a02-context-update",
        "status": "historical_experience_injected",
        "domain": {"parking": {"historical_experience": block}},
    }
    selection = select_context(_context(block, history=[entry]))
    prompt = compose_prompt("CURRENT", selection)
    assert "experience/历史经验检索记录" in prompt
    assert "injected_count=1" in prompt


def test_partial_match_cannot_be_rendered_as_decision_context() -> None:
    block = _block()
    block["experiences"][0]["match_level"] = "partial"
    with pytest.raises(ContextPromptError):
        select_context(_context(block))


def test_missing_verification_source_fails_closed() -> None:
    block = _block()
    block["experiences"][0]["verification"]["verifier_hash"] = ""
    with pytest.raises(ContextPromptError):
        select_context(_context(block))

    block = _block()
    block["experiences"][0]["verification"]["gate_decision_id"] = ""
    with pytest.raises(ContextPromptError):
        select_context(_context(block))


def test_unsupported_historical_schema_fails_closed() -> None:
    block = _block()
    block["schema_version"] = 2
    with pytest.raises(ContextPromptError):
        select_context(_context(block))


def test_historical_block_cannot_claim_current_applicability() -> None:
    block = _block()
    block["applicability"] = "current_fact"
    with pytest.raises(ContextPromptError):
        select_context(_context(block))
