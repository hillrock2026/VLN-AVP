"""Offline tests for the 04D recovery branch at j2b."""

from __future__ import annotations

import math

from vln.carla import RouteArbitrationStatus, arbitrate_route, execution_route
from vln.carla.town10_recovery import (
    TOWN10_RECOVERY_GOAL_NODE,
    TOWN10_RECOVERY_START_NODE,
    town10_recovery_graph,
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
    graph = town10_recovery_graph()
    pose = _pose()
    directive = _directive(direction)
    intent = to_agent_intent(directive, pose=pose, intent_id=f"recovery-{direction}")
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=TOWN10_RECOVERY_GOAL_NODE,
        expected_node_id=TOWN10_RECOVERY_START_NODE,
        invert_turn_direction=True,
    )


def test_recovery_branch_has_two_legal_goal_routes() -> None:
    graph = town10_recovery_graph()
    assert TOWN10_RECOVERY_START_NODE == "j2c"
    assert TOWN10_RECOVERY_GOAL_NODE == "c_goal2"
    assert graph.astar("j2c", "c_goal2") == (["j2c", "c_goal2"], None)
    assert graph.astar("j2c", "n1") == (["j2c", "n1"], None)
    assert graph.astar("n1", "c_goal2") == (
        ["n1", "loop_n", "j2", "c_goal2"],
        None,
    )


def test_blue_straight_and_red_left_select_different_legal_edges() -> None:
    graph, straight = _arbitrate("STRAIGHT")
    _, left = _arbitrate("LEFT")
    assert straight.status == RouteArbitrationStatus.SELECTED
    assert left.status == RouteArbitrationStatus.SELECTED
    assert straight.selected_edge == ("j2c", "c_goal2")
    assert left.selected_edge == ("j2c", "n1")
    assert straight.selected_edge != left.selected_edge
    nodes, points = execution_route(straight, graph)
    assert nodes == ("j2c", "c_goal2")
    assert points == graph.points(nodes)
    assert left.route_node_ids[-1] == "c_goal2"


def test_new_edges_are_real_polylines_and_directed() -> None:
    graph = town10_recovery_graph()
    for edge in (("j2c", "n1"), ("j2c", "c_goal2")):
        path = graph.edge_path(*edge)
        assert len(path) > 2
        assert path[0] == (
            graph.nodes[edge[0]].x,
            graph.nodes[edge[0]].y,
        )
        assert path[-1] == (
            graph.nodes[edge[1]].x,
            graph.nodes[edge[1]].y,
        )
    assert graph.astar("c_goal2", "j2c") == (None, "no_path")
    assert graph.to_metadata()["directed"] is True
