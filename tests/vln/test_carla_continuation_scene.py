"""Offline tests for the 06 multi-decision continuation scene."""

from __future__ import annotations

import math

from vln.carla import RouteArbitrationStatus, arbitrate_route, execution_route
from vln.carla.town10_continuation import (
    TOWN10_CONTINUATION_GOAL_NODE,
    TOWN10_CONTINUATION_START_NODE,
    town10_continuation_graph,
)
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


def _directive(direction: str) -> NavigationDirective:
    return NavigationDirective(
        direction=direction,
        position="AHEAD" if direction == "STRAIGHT" else direction,
        identified_as="target",
        evidence="target visible",
    )


def _arbitrate(x: float, y: float, heading_deg: float, direction: str, start: str):
    graph = town10_continuation_graph()
    pose = VehiclePose(x=x, y=y, heading=math.radians(heading_deg))
    directive = _directive(direction)
    intent = to_agent_intent(
        directive,
        pose=pose,
        intent_id=f"continuation-{start}-{direction}",
    )
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=TOWN10_CONTINUATION_GOAL_NODE,
        expected_node_id=start,
        invert_turn_direction=True,
    )


def test_continuation_route_has_two_decisions_and_a_real_east_goal() -> None:
    graph = town10_continuation_graph()
    assert TOWN10_CONTINUATION_START_NODE == "j2c"
    assert TOWN10_CONTINUATION_GOAL_NODE == "e_goal"
    assert graph.astar("j2c", "e_goal") == (
        ["j2c", "c_goal2", "e_goal"],
        None,
    )
    assert graph.astar("j2c", "c_goal2") == (["j2c", "c_goal2"], None)
    assert graph.astar("c_goal2", "e_goal") == (["c_goal2", "e_goal"], None)
    assert graph.astar("c_goal2", "n1") == (["c_goal2", "n1"], None)


def test_both_j2c_branches_remain_goal_reachable() -> None:
    _, straight = _arbitrate(-61.594, 24.342, -7.698979, "STRAIGHT", "j2c")
    _, left = _arbitrate(-61.594, 24.342, -7.698979, "LEFT", "j2c")
    assert straight.status == RouteArbitrationStatus.SELECTED
    assert left.status == RouteArbitrationStatus.SELECTED
    assert straight.selected_edge == ("j2c", "c_goal2")
    assert left.selected_edge == ("j2c", "n1")
    reachable = {
        candidate.to_node_id
        for candidate in straight.candidates
        if candidate.reachable
    }
    assert reachable == {"c_goal2", "n1"}


def test_c_goal2_post_recovery_decision_selects_east_goal() -> None:
    graph, straight = _arbitrate(-46.826, 24.55, 0.16, "STRAIGHT", "c_goal2")
    assert straight.status == RouteArbitrationStatus.SELECTED
    assert straight.selected_edge == ("c_goal2", "e_goal")
    reachable = {
        candidate.to_node_id
        for candidate in straight.candidates
        if candidate.reachable
    }
    assert reachable == {"e_goal", "n1"}
    nodes, points = execution_route(straight, graph)
    assert nodes == ("c_goal2", "e_goal")
    assert points == graph.points(nodes)


def test_east_goal_edge_is_a_sampled_real_road() -> None:
    graph = town10_continuation_graph()
    path = graph.edge_path("c_goal2", "e_goal")
    assert len(path) == 12
    assert path[0] == (graph.nodes["c_goal2"].x, graph.nodes["c_goal2"].y)
    assert path[-1] == (graph.nodes["e_goal"].x, graph.nodes["e_goal"].y)
    lengths = [
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])
    ]
    assert max(lengths) <= 1.1
    assert 10.0 <= sum(lengths) <= 11.0
    assert all(-47.0 <= x <= -35.0 and 24.5 <= y <= 24.65 for x, y in path)
