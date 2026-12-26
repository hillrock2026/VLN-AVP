"""Unit tests for the one-shot intersection re-decision.

No CARLA and no real model: the map graph, the real pose and a Mock model are
enough to prove the decision logic. A passing test here does not prove vehicle
motion; that requires the real CARLA run.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.observation import (
    CarlaVisualObservation,
    CameraFrame,
    DecisionOutcome,
)
from vln.carla.route_arbitration import (
    RouteArbitrationResult,
    RouteArbitrationStatus,
    arbitrate_route,
)
from vln.carla.route_redecision import (
    RouteRedecisionStatus,
    build_route_facts,
    build_route_facts_from_candidates,
    format_route_facts,
    run_route_redecision,
)
from vln.carla.waypoints import underground_carpark_graph
from vln.intent import AgentIntent
from vln.nav.adapter import VehiclePose, to_agent_intent
from vln.nav.visual_decision import NavigationDirective, VisualNavigationDecision
from vln.vlm.model_client import MockModelClient
from vln.vlm.nav_prompt import Variant, build_nav_prompt

GRAPH = underground_carpark_graph()
POSE = VehiclePose(x=-4.166, y=-13.501, heading=math.radians(-72.348))
TARGET = "B1"
FRAME_ID = 283
IMAGE_SHA = "a" * 64


def _decision_response(position: str, direction: str) -> str:
    return (
        "Target: B1\n"
        "Identified as: B1\n"
        "Visible: 是\n"
        f"Relative position: {position}\n"
        f"Next direction: {direction}\n"
        "Evidence: 画面右侧立柱上可见清晰的 B1 标识。"
    )


def _directive(position: str, direction: str) -> tuple[NavigationDirective, VisualNavigationDecision]:
    decision = VisualNavigationDecision(
        target_field=TARGET,
        identified_as=TARGET,
        visible="是",
        position=position,
        direction=direction,
        evidence="画面中的 B1 标识。",
    )
    directive = NavigationDirective(
        direction=direction,
        position=position,
        identified_as=TARGET,
        evidence=decision.evidence,
    )
    return directive, decision


def _original(direction: str = "STRAIGHT", position: str = "AHEAD"):
    directive, decision = _directive(position, direction)
    intent = to_agent_intent(directive, pose=POSE, intent_id="orig-intent")
    outcome = DecisionOutcome(
        status="success",
        raw_model_output=_decision_response(position, direction),
        decision=decision,
        directive=directive,
        intent=intent,
        error_type=None,
        error_message=None,
        model_duration_seconds=0.0,
        total_duration_seconds=0.0,
    )
    arbitration = arbitrate_route(
        GRAPH,
        POSE,
        directive,
        intent=intent,
        goal_node_id="goal",
        expected_node_id="w8",
        max_node_distance_m=2.0,
        straight_tolerance_deg=10.0,
        turn_limit_deg=150.0,
        edge_ambiguity_tolerance_deg=5.0,
    )
    return outcome, arbitration


def _observation() -> CarlaVisualObservation:
    frame = CameraFrame(
        frame_id=FRAME_ID,
        timestamp=13.789,
        width=1,
        height=1,
        rgb=b"\x00\x00\x00",
    )
    return CarlaVisualObservation(
        frame=frame,
        image_path="round_03_frame_000283.png",
        image_sha256=IMAGE_SHA,
        image_size_bytes=1,
        pose=POSE,
        instruction="导航",
        prompt="original prompt",
    )


def _state(**overrides) -> dict:
    state = {
        "x": POSE.x,
        "y": POSE.y,
        "yaw": math.degrees(POSE.heading),
        "speed": 0.0,
        "snapshot_frame": 291,
    }
    state.update(overrides)
    return state


def _run(model, *, arbitration=None, current_state=None, intent_id="orig-intent-redecision"):
    outcome, refused = _original()
    arbitration = refused if arbitration is None else arbitration
    return run_route_redecision(
        graph=GRAPH,
        arbitration=arbitration,
        original_outcome=outcome,
        observation=_observation(),
        goal_node_id="goal",
        expected_identity=TARGET,
        intent_id=intent_id,
        model=model,
        instruction="导航",
        target_kind="区域标识",
        target_note="若出现多个 B1，以最近、最清晰者为准。",
        history_note="上一轮执行成功。",
        current_state=_state() if current_state is None else current_state,
        max_node_distance_m=2.0,
        straight_tolerance_deg=10.0,
        turn_limit_deg=150.0,
        edge_ambiguity_tolerance_deg=5.0,
    )


# -- route facts ------------------------------------------------------------


def test_route_facts_describe_real_candidates_without_recommending_a_choice() -> None:
    _, arbitration = _original()
    facts = build_route_facts(arbitration=arbitration, graph=GRAPH, goal_node_id="goal")

    assert facts["matched_node_id"] == "w8"
    assert facts["forward_candidate_count"] == 1
    assert facts["forward_candidates"][0]["to_node_id"] == "w9"
    assert facts["forward_candidates"][0]["turn_class"] == "RIGHT"
    behind = next(c for c in facts["candidates"] if c["to_node_id"] == "w7")
    assert behind["turn_class"] == "BEHIND"
    assert behind["forward_candidate"] is False

    text = format_route_facts(facts, target=TARGET)
    assert "路线事实" in text
    assert "不是从图像中看到的视觉证据" in text
    assert "w8->w9" in text and "w8->w7" in text
    assert "RIGHT" in text and "BEHIND" not in text  # Chinese label for BEHIND
    assert "应选择" not in text
    assert "推荐" not in text
    assert "唯一正确" not in text


def test_prompt_adds_route_context_and_keeps_the_historical_prompt_when_empty() -> None:
    history = build_nav_prompt(
        Variant.TARGET_DIRECTION,
        target=TARGET,
        intent_id="i",
        require_identity=True,
        require_evidence=True,
    )
    with_route = build_nav_prompt(
        Variant.TARGET_DIRECTION,
        target=TARGET,
        intent_id="i",
        require_identity=True,
        require_evidence=True,
        route_context="【路线事实】w8->w9 右转。",
        context_note="这是同帧重新判断。",
    )
    assert "路线事实" not in history
    assert "同帧" not in history
    assert "【路线事实】w8->w9 右转。" in with_route
    assert "这是同帧重新判断。" in with_route
    assert "不是从图像中看到的证据" in with_route
    assert "Next direction 必须来自图像证据和路线事实" in with_route
    assert "只能是路线事实中可到达目标的候选方向" in with_route
    assert "Relative position 与 Next direction 可以不同" in with_route
    assert "多个同名目标标识" in with_route
    assert "选择与当前可到达目标分支一致" in with_route
    with pytest.raises(ValueError):
        build_nav_prompt(
            Variant.TARGET_DIRECTION,
            target=TARGET,
            intent_id="i",
            context_note="no route context",
        )


# -- one extra decision ----------------------------------------------------


def test_valid_right_answer_is_selected_and_no_retry_is_made() -> None:
    model = MockModelClient(_decision_response("RIGHT", "RIGHT"))
    result = _run(model, intent_id="orig-intent-redecision")

    assert result.status == RouteRedecisionStatus.SELECTED
    assert result.selected is True
    assert result.attempted is True
    assert model.call_count == 1
    assert result.outcome is not None and result.outcome.intent is not None
    assert result.outcome.intent.intent_id == "orig-intent-redecision"
    assert isinstance(result.intent, AgentIntent)
    assert result.arbitration is not None
    assert result.arbitration.status == RouteArbitrationStatus.SELECTED
    assert result.arbitration.selected_edge == ("w8", "w9")
    assert result.route_facts["forward_candidate_count"] == 1
    assert result.same_frame is True
    assert result.vehicle_stationary is True
    assert result.frame_id == FRAME_ID
    assert result.prompt is not None and "路线事实" in result.prompt
    assert result.prompt_sha256 is not None
    # The same frame is explicitly described as a re-judgement, not a new view.
    assert "不是新的视觉观察" in result.prompt
    # CAP-02B: the re-decision prompt also separates target position from the
    # next executable direction.
    assert "补充规则（字段语义）" in result.prompt
    assert "当前决策点下一段实际执行的路线动作" in result.prompt
    assert "二者允许不同" in result.prompt


def test_redecision_still_conflicting_is_refused_without_a_second_retry() -> None:
    model = MockModelClient(_decision_response("AHEAD", "STRAIGHT"))
    result = _run(model)

    assert result.status == RouteRedecisionStatus.ARBITRATION_REFUSED
    assert result.selected is False
    assert model.call_count == 1
    assert result.outcome is not None
    assert result.arbitration is not None
    assert result.arbitration.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert "still conflicts" in result.reason
    # The failed attempt still used the same frame only because the supplied
    # state proved the vehicle was stationary.
    assert result.same_frame is True
    assert result.vehicle_stationary is True


def test_unknown_direction_is_fail_closed() -> None:
    model = MockModelClient(
        "Target: B1\n"
        "Identified as: B1\n"
        "Visible: 是\n"
        "Relative position: 无法确定\n"
        "Next direction: 无法确定\n"
        "Evidence: 无法确定\n"
    )
    result = _run(model)

    assert result.status == RouteRedecisionStatus.INTENT_REJECTED
    assert result.selected is False
    assert model.call_count == 1


def test_invisible_target_is_fail_closed() -> None:
    model = MockModelClient(
        "Target: B1\n"
        "Identified as: B1\n"
        "Visible: 否\n"
        "Relative position: AHEAD\n"
        "Next direction: STRAIGHT\n"
        "Evidence: 画面中没有 B1。\n"
    )
    result = _run(model)

    assert result.status == RouteRedecisionStatus.INTENT_REJECTED
    assert result.selected is False
    assert model.call_count == 1


def test_invalid_model_output_is_fail_closed() -> None:
    result = _run(MockModelClient("这不是结论块"))

    assert result.status == RouteRedecisionStatus.MODEL_OUTPUT_INVALID
    assert result.selected is False
    assert result.arbitration is None


def test_model_exception_is_fail_closed() -> None:
    class ExplodingModel:
        def generate(self, observation, instruction):
            raise RuntimeError("model unavailable")

    result = _run(ExplodingModel())

    assert result.status == RouteRedecisionStatus.MODEL_REQUEST_FAILED
    assert result.selected is False
    assert result.outcome is not None
    assert result.outcome.error_type == "RuntimeError"


# -- trigger and same-frame preconditions ----------------------------------


def test_other_arbitration_status_is_not_applicable() -> None:
    directive, _ = _directive("RIGHT", "RIGHT")
    intent = to_agent_intent(directive, pose=POSE, intent_id="orig-intent")
    selected = arbitrate_route(
        GRAPH,
        POSE,
        directive,
        intent=intent,
        goal_node_id="goal",
        expected_node_id="w8",
        max_node_distance_m=2.0,
        straight_tolerance_deg=10.0,
        turn_limit_deg=150.0,
        edge_ambiguity_tolerance_deg=5.0,
    )
    assert selected.status == RouteArbitrationStatus.SELECTED
    model = MockModelClient(_decision_response("RIGHT", "RIGHT"))
    result = _run(model, arbitration=selected)

    assert result.status == RouteRedecisionStatus.NOT_APPLICABLE
    assert result.attempted is False
    assert model.call_count == 0


def test_missing_matched_node_is_context_unavailable() -> None:
    refused = RouteArbitrationResult(
        status=RouteArbitrationStatus.NO_COMPATIBLE_ROUTE,
        reason="no candidates",
        model_direction="STRAIGHT",
        pose=None,
        matched_node_id=None,
        matched_node_distance_m=None,
        candidates=(),
        selected=None,
        route_node_ids=(),
        route_points=(),
    )
    model = MockModelClient(_decision_response("RIGHT", "RIGHT"))
    result = _run(model, arbitration=refused)

    assert result.status == RouteRedecisionStatus.CONTEXT_UNAVAILABLE
    assert result.attempted is False
    assert model.call_count == 0


def test_moving_vehicle_is_not_treated_as_stationary() -> None:
    model = MockModelClient(_decision_response("RIGHT", "RIGHT"))
    result = _run(model, current_state=_state(speed=1.0))

    assert result.status == RouteRedecisionStatus.NOT_STOPPED
    assert result.attempted is False
    assert result.same_frame is False
    assert model.call_count == 0


def test_pose_change_requires_a_new_frame() -> None:
    model = MockModelClient(_decision_response("RIGHT", "RIGHT"))
    result = _run(model, current_state=_state(x=POSE.x + 0.5))

    assert result.status == RouteRedecisionStatus.OBSERVATION_STALE
    assert result.attempted is False
    assert result.same_frame is False
    assert model.call_count == 0


def test_facts_from_candidates_match_the_failed_arbitration_facts() -> None:
    _, arbitration = _original()
    direct = build_route_facts(
        arbitration=arbitration, graph=GRAPH, goal_node_id="goal"
    )
    rebuilt = build_route_facts_from_candidates(
        node_id=arbitration.matched_node_id,
        matched_node_distance_m=arbitration.matched_node_distance_m,
        pose=arbitration.pose,
        candidates=arbitration.candidates,
        goal_node_id="goal",
    )
    assert direct == rebuilt
