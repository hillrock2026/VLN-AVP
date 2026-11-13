"""Offline tests for the 05A upstream-start north-blocked layout."""

from __future__ import annotations

import math

from vln.carla import RouteArbitrationStatus, arbitrate_route, execution_route
from vln.carla.town10_recovery_upstream import (
    TOWN10_RECOVERY_UPSTREAM_GOAL_NODE,
    TOWN10_RECOVERY_UPSTREAM_START_NODE,
    town10_recovery_upstream_graph,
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
    graph = town10_recovery_upstream_graph()
    pose = VehiclePose(x=x, y=y, heading=math.radians(heading_deg))
    directive = _directive(direction)
    intent = to_agent_intent(
        directive,
        pose=pose,
        intent_id=f"upstream-{start}-{direction}",
    )
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=TOWN10_RECOVERY_UPSTREAM_GOAL_NODE,
        expected_node_id=start,
        invert_turn_direction=True,
    )


def test_upstream_start_reaches_j2c_and_goal() -> None:
    graph = town10_recovery_upstream_graph()
    assert TOWN10_RECOVERY_UPSTREAM_START_NODE == "j2w"
    assert TOWN10_RECOVERY_UPSTREAM_GOAL_NODE == "n1"
    assert graph.astar("j2w", "n1") == (["j2w", "j2c", "n1"], None)
    assert graph.astar("j2c", "n1") == (["j2c", "n1"], None)
    assert graph.astar("j2c", "c_goal2") == (["j2c", "c_goal2"], None)
    assert graph.astar("c_goal2", "n1") == (["c_goal2", "n1"], None)


def test_upstream_forward_choice_is_the_only_edge() -> None:
    _, arbitration = _arbitrate(-71.0, 24.49, 0.16, "STRAIGHT", "j2w")
    assert arbitration.status == RouteArbitrationStatus.SELECTED
    assert arbitration.selected_edge == ("j2w", "j2c")
    assert arbitration.selected_route_node_ids == ("j2w", "j2c", "n1")


def test_north_blocked_layout_still_has_two_goal_reachable_edges_at_j2c() -> None:
    _, arbitration = _arbitrate(-61.594, 24.342, -7.698979, "STRAIGHT", "j2c")
    reachable = {
        candidate.to_node_id
        for candidate in arbitration.candidates
        if candidate.reachable
    }
    assert reachable == {"c_goal2", "n1"}
    assert arbitration.selected_edge == ("j2c", "c_goal2")

    graph, straight = _arbitrate(-61.594, 24.342, -7.698979, "STRAIGHT", "j2c")
    _, left = _arbitrate(-61.594, 24.342, -7.698979, "LEFT", "j2c")
    assert left.selected_edge == ("j2c", "n1")
    nodes, points = execution_route(straight, graph)
    assert nodes == ("j2c", "c_goal2", "n1")
    assert points == graph.points(nodes)


def test_j2w_edge_is_a_sampled_real_lane() -> None:
    graph = town10_recovery_upstream_graph()
    path = graph.edge_path("j2w", "j2c")
    assert len(path) == 10
    assert path[0] == (graph.nodes["j2w"].x, graph.nodes["j2w"].y)
    assert path[-1] == (graph.nodes["j2c"].x, graph.nodes["j2c"].y)
    lengths = [
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])
    ]
    assert max(lengths) <= 1.2
    assert 9.0 <= sum(lengths) <= 10.0
