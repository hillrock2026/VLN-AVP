"""Offline tests for the 05A east-blocked recovery layout at j2c."""

from __future__ import annotations

import math

from vln.carla import RouteArbitrationStatus, arbitrate_route, execution_route
from vln.carla.town10_recovery_east import (
    TOWN10_RECOVERY_EAST_GOAL_NODE,
    TOWN10_RECOVERY_EAST_START_NODE,
    town10_recovery_east_graph,
)
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


def _pose() -> VehiclePose:
    return VehiclePose(x=-61.594, y=24.342, heading=math.radians(-7.698979))


def _directive(direction: str) -> NavigationDirective:
    return NavigationDirective(
        direction=direction,
        position="AHEAD" if direction == "STRAIGHT" else direction,
        identified_as="target",
        evidence="target visible",
    )


def _arbitrate(direction: str):
    graph = town10_recovery_east_graph()
    pose = _pose()
    directive = _directive(direction)
    intent = to_agent_intent(directive, pose=pose, intent_id=f"east-recovery-{direction}")
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=TOWN10_RECOVERY_EAST_GOAL_NODE,
        expected_node_id=TOWN10_RECOVERY_EAST_START_NODE,
        invert_turn_direction=True,
    )


def test_east_layout_has_two_goal_reachable_branches() -> None:
    graph = town10_recovery_east_graph()
    assert TOWN10_RECOVERY_EAST_START_NODE == "j2c"
    assert TOWN10_RECOVERY_EAST_GOAL_NODE == "n1"
    assert graph.astar("j2c", "n1") == (["j2c", "n1"], None)
    assert graph.astar("j2c", "c_goal2") == (["j2c", "c_goal2"], None)
    assert graph.astar("c_goal2", "n1") == (["c_goal2", "n1"], None)

    _, arbitration = _arbitrate("STRAIGHT")
    reachable = {
        candidate.to_node_id
        for candidate in arbitration.candidates
        if candidate.reachable
    }
    assert reachable == {"c_goal2", "n1"}


def test_straight_selects_blocked_east_and_left_selects_north() -> None:
    graph, straight = _arbitrate("STRAIGHT")
    _, left = _arbitrate("LEFT")
    assert straight.status == RouteArbitrationStatus.SELECTED
    assert left.status == RouteArbitrationStatus.SELECTED
    assert straight.selected_edge == ("j2c", "c_goal2")
    assert left.selected_edge == ("j2c", "n1")

    east_nodes, east_points = execution_route(straight, graph)
    assert east_nodes == ("j2c", "c_goal2", "n1")
    assert east_points == graph.points(east_nodes)
    assert left.route_node_ids == ("j2c", "n1")
    assert left.selected_route_node_ids == ("j2c", "n1")


def test_c_goal2_to_n1_is_a_sampled_junction_connector() -> None:
    graph = town10_recovery_east_graph()
    path = graph.edge_path("c_goal2", "n1")
    assert len(path) == 21
    assert path[0] == (graph.nodes["c_goal2"].x, graph.nodes["c_goal2"].y)
    assert path[-1] == (graph.nodes["n1"].x, graph.nodes["n1"].y)
    lengths = [
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])
    ]
    assert max(lengths) <= 1.5
    assert 19.0 <= sum(lengths) <= 20.0
    assert all(-47.0 <= x <= -45.0 and 5.0 <= y <= 25.0 for x, y in path)


def test_east_layout_keeps_directed_edges() -> None:
    graph = town10_recovery_east_graph()
    assert graph.astar("c_goal2", "j2c") == (None, "no_path")
    assert graph.to_metadata()["directed"] is True
