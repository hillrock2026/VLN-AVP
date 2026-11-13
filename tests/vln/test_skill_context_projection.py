"""CAP-11B-01 skill-aware Context projection and target evidence projection."""

from __future__ import annotations

import copy
import json
from pathlib import Path

from vln.memory import (
    ExperienceRetrieval,
    ParkingExperienceMatch,
    ParkingSceneQuery,
    build_historical_experience_context,
    build_parking_experience,
    match_parking_scene,
)
from vln.parking.session_decision import (
    build_session_decision_prompt,
    summarize_prior_views,
)
from vln.vlm.context_prompt import (
    PROFILE_APPROACH,
    PROFILE_GENERIC,
    PROFILE_TARGET_VERIFICATION,
    SKILL_APPROACH,
    compose_prompt,
    resolve_projection_profile,
    select_context,
)

FIXTURE = Path(__file__).parents[1] / "fixtures" / "vln-avp-cap-08c-02-experience.json"


def _planning(
    turn: int,
    revision: int,
    *,
    status: str = "planned",
    error: dict | None = None,
) -> dict:
    entry = {
        "kind": "planning",
        "turn": turn,
        "revision": revision,
        "request_id": f"plan-{turn}",
        "status": status,
        "raw_output_preview": "Target: blue car",
        "domain": {"target": "bay03", "route_goal_node_id": "w8"},
    }
    if error is not None:
        entry["error"] = error
    return entry


def _execution(
    turn: int,
    revision: int,
    *,
    status: str = "completed",
    error: dict | None = None,
) -> dict:
    entry = {
        "kind": "execution",
        "turn": turn,
        "revision": revision,
        "request_id": f"exec-{turn}",
        "status": status,
        "moved_m": 2.5,
        "stop_reason": "goal",
        "post_state": {"x": 1.0, "y": 2.0, "yaw": 3.0, "speed": 0.0},
        "domain": {"target_node_id": "w7", "route_goal_node_id": "w8"},
    }
    if error is not None:
        entry["error"] = error
    return entry


def _stage(turn: int, revision: int, stage: str = "ENTRY") -> dict:
    return {
        "kind": "stage_transition",
        "turn": turn,
        "revision": revision,
        "request_id": f"stage-{turn}",
        "status": "completed",
        "domain": {
            "parking": {
                "current_stage": stage,
                "completed_stages": ["TARGET_BINDING", "APPROACH"],
                "target": {"bay_id": "bay03", "slot_node_id": "park_slot"},
            }
        },
    }


def _retrieval(turn: int, revision: int) -> dict:
    return {
        "kind": "experience_retrieval",
        "turn": turn,
        "revision": revision,
        "request_id": f"retrieval-{turn}",
        "status": "completed",
        "domain": {"parking": {"historical_experience": {"retrieval_status": "matched"}}},
    }


def _context(history: list, *, turn: int, revision: int, domain=None) -> dict:
    return {
        "session_id": "S1",
        "turn": turn,
        "revision": revision,
        "context_revision": revision,
        "phase": "domain",
        "status": "planned",
        "history": history,
        "domain": domain or {"parking": {"current_stage": "APPROACH"}},
    }


def _full_history() -> list:
    return [
        _planning(1, 1, status="failed", error={"type": "HostPlannerError", "message": "no route"}),
        _planning(2, 2),
        _execution(3, 3),
        _stage(4, 4),
        _retrieval(5, 5),
    ]


def _domain_approach() -> dict:
    return {
        "target": "bay03",
        "target_kind": "车位",
        "route_goal_node_id": "park_entry",
        "round": 3,
        "frame_id": 42,
        "image_sha256": "abc123",
        "sim_time": 12.5,
        "pose": {"x": 1.5, "y": -9.0, "yaw": -75.0},
    }


# --- profile resolution -----------------------------------------------------


def test_profile_resolution_prefers_stage_for_shared_skill() -> None:
    assert resolve_projection_profile(SKILL_APPROACH, None) == PROFILE_APPROACH
    assert resolve_projection_profile(None, "APPROACH") == PROFILE_APPROACH
    assert (
        resolve_projection_profile("vln.parking.autonomous", "TARGET_VERIFICATION")
        == PROFILE_TARGET_VERIFICATION
    )
    assert resolve_projection_profile("vln.parking.entry", "ENTRY") == PROFILE_GENERIC


# --- APPROACH projection ----------------------------------------------------


def test_approach_keeps_navigation_state_and_drops_superseded_history() -> None:
    context = _context(_full_history(), turn=5, revision=5)
    selection = select_context(
        context,
        request_revision=5,
        request_session_id="S1",
        current_domain=_domain_approach(),
        skill=SKILL_APPROACH,
    )

    kinds = [entry.kind for entry in selection.entries]
    assert "execution" in kinds
    assert "stage_transition" in kinds
    # The failed planning entry is recovery information and must survive.
    assert any(entry.kind == "planning" and entry.status == "failed" for entry in selection.entries)
    # A successful planning candidate was replaced by real execution feedback.
    assert not any(entry.kind == "planning" and entry.status == "planned" for entry in selection.entries)
    assert selection.excluded_by_kind == (("experience_retrieval", 1), ("planning", 1))

    metadata = selection.to_metadata()
    assert metadata["projection"]["profile"] == PROFILE_APPROACH
    assert metadata["projection"]["skill"] == SKILL_APPROACH
    assert metadata["projection"]["excluded_by_kind"] == {
        "experience_retrieval": 1,
        "planning": 1,
    }
    # Progress still reflects the whole validated history, not the filtered view.
    assert metadata["progress"]["completed_executions"] == 1
    assert metadata["progress"]["total_moved_m"] == 2.5


def test_approach_render_contains_current_pose_target_and_exclusions() -> None:
    selection = select_context(
        _context(_full_history(), turn=5, revision=5),
        request_revision=5,
        current_domain=_domain_approach(),
        skill=SKILL_APPROACH,
    )
    block = selection.render()

    assert "Skill 上下文投影：APPROACH" in block
    assert "目标 bay03（车位）" in block
    assert "路线目标节点 park_entry" in block
    assert "当前位姿" in block
    assert "x=1.5" in block and "y=-9.0" in block
    assert "frame_id=42" in block
    assert "sim_time=12.5" in block
    assert "已排除条目：" in block
    assert "未经验证的模型候选" in block


def test_approach_projection_does_not_mutate_the_kernel_context() -> None:
    context = _context(_full_history(), turn=5, revision=5)
    before = copy.deepcopy(context)
    selection = select_context(
        context,
        request_revision=5,
        current_domain=_domain_approach(),
        skill=SKILL_APPROACH,
    )
    compose_prompt("CURRENT INSTRUCTION", selection)
    assert context == before


# --- TARGET_VERIFICATION context projection ---------------------------------


def test_target_verification_keeps_stage_state_and_excludes_motion_history() -> None:
    selection = select_context(
        _context(_full_history(), turn=5, revision=5),
        request_revision=5,
        current_domain={
            "target": "bay03",
            "target_kind": "车位",
            "route_goal_node_id": "park_slot",
            "stage": "TARGET_VERIFICATION",
        },
        skill="vln.parking.autonomous",
        stage="TARGET_VERIFICATION",
    )

    kinds = [entry.kind for entry in selection.entries]
    assert "stage_transition" in kinds
    assert "execution" not in kinds
    assert selection.excluded_by_kind == (
        ("execution", 1),
        ("experience_retrieval", 1),
        ("planning", 1),
    )
    block = selection.render()
    assert "Skill 上下文投影：TARGET_VERIFICATION" in block
    assert "历史条目不得替代当前视角的独立判断" in block


def test_generic_profile_keeps_previous_behaviour() -> None:
    selection = select_context(
        _context(_full_history(), turn=5, revision=5),
        request_revision=5,
        current_domain={"target": "bay03"},
    )
    assert selection.profile == PROFILE_GENERIC
    assert len(selection.entries) == 5
    assert selection.excluded_by_kind == ()
    assert "Skill 上下文投影" not in selection.render()


# --- memory boundary --------------------------------------------------------


def _historical_block() -> dict:
    result = copy.deepcopy(json.loads(FIXTURE.read_text(encoding="utf-8")))
    experience = build_parking_experience(result, result_path=str(FIXTURE))
    query = ParkingSceneQuery.from_scene_context(experience.scene)
    retrieval = ExperienceRetrieval(
        status="matched",
        scene_query=query,
        matches=(
            ParkingExperienceMatch(
                experience=experience,
                match=match_parking_scene(query, experience.scene),
            ),
        ),
        retrieved_at="2026-10-31T10:00:00Z",
        diagnostics={"limit": 3},
    )
    return build_historical_experience_context(retrieval)


def test_historical_memory_stays_reference_only_under_skill_projection() -> None:
    context = _context(_full_history(), turn=5, revision=5)
    context["domain"]["parking"]["historical_experience"] = _historical_block()
    selection = select_context(
        context,
        request_revision=5,
        current_domain=_domain_approach(),
        skill=SKILL_APPROACH,
    )
    prompt = compose_prompt("CURRENT INSTRUCTION", selection)

    assert "历史已验证泊车经验" in prompt
    assert "仅作参考，不是当前事实" in prompt
    assert "当前位姿" in prompt
    # The retrieval bookkeeping entry is not shown twice.
    assert all(entry.kind != "experience_retrieval" for entry in selection.entries)


# --- TARGET_VERIFICATION multi-view evidence prompt -------------------------


def _prior_view(**overrides) -> dict:
    view = {
        "view": "front",
        "observation_id": "attempt01_01_front",
        "frame_id": 100,
        "captured_at": "2026-11-05T01:00:00Z",
        "image_sha256": "sha-front",
        "visible": True,
        "pose": {"x": 1.5, "y": -9.0, "yaw": -75.0},
        "camera": {"x": 1.5, "y": -9.0, "z": 2.2, "yaw": -75.0, "pitch": -20.0},
        "view_signature": "front:offset0",
        "occupancy": "occupied",
        "boundary_clear": True,
        "occluded": False,
        "evidence_sufficient": True,
        "identity_verified": True,
        "identity_mismatch": False,
        "model_request_id": "cap08c-verify-a1-o1",
        "server_response_id": "resp-1",
        "context_revision": 11,
        "status": "accepted",
        "reasons": [],
        "raw_output_preview": "A: 占用\nSelected: A",
    }
    view.update(overrides)
    return view


def _verification_prompt(prior_views) -> str:
    return build_session_decision_prompt(
        instruction="请将车辆停入左侧靠近出口的空闲车位",
        target_bay="bay03",
        target_slot="park_slot",
        stage="TARGET_VERIFICATION",
        completed_stages=("TARGET_BINDING", "APPROACH"),
        recent_feedback="goal understanding passed",
        label="A",
        prior_views=prior_views,
        prior_context_revision=11,
    )


def test_verification_prompt_preserves_each_view_with_provenance() -> None:
    front = _prior_view()
    rear = _prior_view(
        view="rear",
        observation_id="attempt01_02_rear",
        frame_id=101,
        image_sha256="sha-rear",
        occupancy="vacant",
        model_request_id="cap08c-verify-a1-o2",
        server_response_id="resp-2",
    )
    prompt = _verification_prompt([front, rear])

    assert "observation_id=attempt01_01_front" in prompt
    assert "observation_id=attempt01_02_rear" in prompt
    assert "captured_at=2026-11-05T01:00:00Z" in prompt
    assert "image_sha256=sha-front" in prompt and "image_sha256=sha-rear" in prompt
    assert "view=front" in prompt and "view=rear" in prompt
    assert "camera_pose=(x=1.5, y=-9.0, z=2.2)" in prompt
    assert "view_signature=front:offset0" in prompt
    assert "context_revision=11" in prompt
    assert "证据上下文 revision=11" in prompt


def test_occupied_and_vacant_views_are_reported_as_a_conflict_not_merged() -> None:
    front = _prior_view()
    rear = _prior_view(
        view="rear",
        observation_id="attempt01_02_rear",
        occupancy="vacant",
    )
    summary = summarize_prior_views([front, rear])
    assert summary["conflict"] is True
    assert summary["conflicts"][0]["field"] == "occupancy"
    assert set(summary["conflicts"][0]["observation_ids"]) == {
        "attempt01_01_front",
        "attempt01_02_rear",
    }

    prompt = _verification_prompt([front, rear])
    assert "occupancy=占用(occupied)" in prompt
    assert "occupancy=空闲(vacant)" in prompt
    assert "证据冲突：存在" in prompt


def test_unknown_and_low_quality_views_are_not_promoted_to_vacant() -> None:
    unknown = _prior_view(
        observation_id="attempt01_02_top",
        occupancy="unknown",
    )
    excluded = _prior_view(
        observation_id="attempt01_03_side",
        occupancy="vacant",
        status="excluded",
        reasons=["target_not_fully_visible"],
    )
    summary = summarize_prior_views([unknown, excluded])
    assert summary["conflict"] is False
    assert summary["excluded"] == 1
    assert summary["excluded_reasons"] == [
        {
            "observation_id": "attempt01_03_side",
            "reasons": ["target_not_fully_visible"],
        }
    ]

    prompt = _verification_prompt([unknown, excluded])
    assert "occupancy=无法确定(unknown)" in prompt
    assert "status=excluded" in prompt
    assert "excluded_reason=target_not_fully_visible" in prompt
    # The excluded vacant view does not create a false conflict.
    assert "证据冲突：不存在" in prompt


def test_verification_prompt_keeps_output_block_last_with_evidence() -> None:
    prompt = _verification_prompt([_prior_view()])
    assert prompt.rstrip().endswith("Selected: A 或 无法确定")
    assert "本轮已采集的多视角证据" in prompt
