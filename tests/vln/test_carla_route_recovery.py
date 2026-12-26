"""Offline tests for the bounded safety-stop recovery policy and route change."""

from __future__ import annotations

import math

from vln.carla import RouteArbitrationStatus, arbitrate_route, execution_route
from vln.carla.route_recovery import (
    RecoveryStatus,
    evaluate_recovery_trigger,
)
from vln.carla.town10_multipoint import town10_multipoint_graph
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


def _trigger(**overrides):
    values = {
        "enabled": True,
        "attempts": 0,
        "max_attempts": 2,
        "executed": False,
        "stopped": None,
        "stop_reason": "safety_precheck",
        "matched_node_id": "j2",
        "goal_reached": False,
        "forward_candidates": 2,
        "blocked_candidates": 0,
        "eligible_candidates": 2,
    }
    values.update(overrides)
    return evaluate_recovery_trigger(**values)


def test_safety_precheck_with_alternative_is_eligible() -> None:
    decision = _trigger()
    assert decision.status == RecoveryStatus.ELIGIBLE
    assert decision.allowed is True
    assert decision.attempt == 1
    assert decision.matched_node_id == "j2"
    assert decision.trigger == "pre_execution_refusal"
    assert "new observation" in decision.reason


def test_recovery_is_refused_when_disabled_or_budget_exhausted() -> None:
    disabled = _trigger(enabled=False)
    assert disabled.status == RecoveryStatus.NOT_APPLICABLE
    exhausted = _trigger(attempts=2)
    assert exhausted.status == RecoveryStatus.REFUSED
    assert "budget" in exhausted.reason


def test_post_motion_blocked_stop_is_eligible_when_vehicle_is_stopped() -> None:
    for reason in ("obstacle", "clearance_margin"):
        decision = _trigger(
            executed=True,
            stopped=True,
            stop_reason=reason,
            matched_node_id="bypass_r1",
        )
        assert decision.status == RecoveryStatus.ELIGIBLE
        assert decision.trigger == "post_motion_blocked_stop"
        assert decision.matched_node_id == "bypass_r1"
        assert decision.attempt == 1


def test_post_motion_recovery_refuses_unstopped_or_non_blocked_stops() -> None:
    moving = _trigger(
        executed=True, stopped=False, stop_reason="obstacle"
    )
    assert moving.status == RecoveryStatus.REFUSED
    assert "stopped" in moving.reason
    collision = _trigger(
        executed=True, stopped=True, stop_reason="collision"
    )
    assert collision.status == RecoveryStatus.REFUSED
    assert "recoverable" in collision.reason
    timeout = _trigger(executed=True, stopped=True, stop_reason="timeout")
    assert timeout.status == RecoveryStatus.REFUSED
    unknown = _trigger(executed=False, stop_reason="kernel_validation_failed")
    assert unknown.status == RecoveryStatus.REFUSED
    assert "pre-execution" in unknown.reason


def test_kernel_parking_precheck_is_a_stationary_refusal() -> None:
    decision = _trigger(
        executed=True, stopped=True, stop_reason="clearance_preecheck"
    )
    assert decision.status == RecoveryStatus.ELIGIBLE
    assert decision.trigger == "pre_execution_refusal"


def test_recovery_refuses_missing_node_and_reached_goal() -> None:
    missing = _trigger(matched_node_id=None)
    assert missing.status == RecoveryStatus.REFUSED
    assert "matched graph node" in missing.reason
    reached = _trigger(goal_reached=True)
    assert reached.status == RecoveryStatus.REFUSED
    assert "goal" in reached.reason
    blocked = _trigger(
        forward_candidates=1, blocked_candidates=0, eligible_candidates=0
    )
    assert blocked.status == RecoveryStatus.REFUSED
    assert "alternative" in blocked.reason


def _route(direction: str):
    graph = town10_multipoint_graph()
    pose = VehiclePose(x=-68.066, y=24.494, heading=math.radians(0.159))
    directive = NavigationDirective(
        direction=direction,
        position="AHEAD" if direction == "STRAIGHT" else direction,
        identified_as="blue car",
        evidence="the blue car is visible",
    )
    intent = to_agent_intent(directive, pose=pose, intent_id=f"recovery-{direction}")
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="c_goal",
        expected_node_id="j2",
        invert_turn_direction=True,
    )


def test_recovery_route_is_different_and_reaches_the_goal() -> None:
    graph, failed = _route("LEFT")
    _, recovered = _route("STRAIGHT")
    assert failed.status == RouteArbitrationStatus.SELECTED
    assert recovered.status == RouteArbitrationStatus.SELECTED
    assert failed.selected_edge == ("j2", "n1")
    assert recovered.selected_edge == ("j2", "c_goal")
    assert failed.selected_edge != recovered.selected_edge
    nodes, points = execution_route(recovered, graph)
    assert nodes == ("j2", "c_goal")
    assert points == graph.points(nodes)
    assert recovered.route_node_ids[-1] == "c_goal"


def test_recovery_is_refused_when_every_forward_candidate_is_blocked() -> None:
    decision = _trigger(
        forward_candidates=2,
        blocked_candidates=2,
        eligible_candidates=0,
        blocking_evidence="fresh",
    )
    assert decision.status == RecoveryStatus.REFUSED
    assert decision.allowed is False
    assert "every forward candidate is confirmed blocked" in decision.reason
    assert decision.blocked_candidates == 2
    assert decision.eligible_candidates == 0


def test_one_unblocked_alternative_is_still_eligible() -> None:
    decision = _trigger(
        forward_candidates=2,
        blocked_candidates=1,
        eligible_candidates=1,
        blocking_evidence="fresh",
    )
    assert decision.status == RecoveryStatus.ELIGIBLE
    assert decision.attempt == 1
    assert decision.blocked_candidates == 1
    assert decision.eligible_candidates == 1
    assert "not confirmed blocked" in decision.reason


def test_unknown_blocking_evidence_does_not_claim_safety_but_keeps_policy() -> None:
    decision = _trigger(
        forward_candidates=2,
        blocked_candidates=0,
        eligible_candidates=1,
        blocking_evidence="unavailable",
    )
    assert decision.status == RecoveryStatus.ELIGIBLE
    metadata = decision.to_metadata()
    assert metadata["blocking_evidence"] == "unavailable"
    assert metadata["blocked_candidates"] == 0


def test_recovery_refuses_without_a_forward_candidate() -> None:
    decision = _trigger(
        forward_candidates=0, blocked_candidates=0, eligible_candidates=0
    )
    assert decision.status == RecoveryStatus.REFUSED
    assert "no forward goal-reachable edge" in decision.reason


def test_timeout_stuck_and_collision_are_not_recoverable() -> None:
    for reason in ("timeout", "stuck", "collision"):
        decision = _trigger(executed=True, stopped=True, stop_reason=reason)
        assert decision.status == RecoveryStatus.REFUSED
        assert "not a recoverable" in decision.reason
