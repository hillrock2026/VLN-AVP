"""Offline regressions for the Town10HD_Opt J719 fork graph.

No CARLA or model is contacted. The coordinates are the live lane waypoints
recorded in M1-VLN-CARLA-04A-02; these tests pin the two terminal branches and
the curved branch-B execution points.
"""

from __future__ import annotations

import math

from vln.carla import RouteArbitrationStatus, arbitrate_route
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent
from vln.carla.town10_fork import (
    TOWN10_FORK_FAR_START_NODE,
    town10_fork_graph,
)


def _pose() -> VehiclePose:
    return VehiclePose(x=-107.242, y=44.649, heading=math.radians(-89.3578))


def _directive(direction: str) -> NavigationDirective:
    return NavigationDirective(
        direction=direction,
        position="AHEAD" if direction == "STRAIGHT" else direction,
        identified_as="target",
        evidence="the target is visible",
    )


def _arbitrate(goal: str, direction: str):
    graph = town10_fork_graph()
    pose = _pose()
    intent = to_agent_intent(
        _directive(direction), pose=pose, intent_id=f"town10-{direction}"
    )
    return graph, arbitrate_route(
        graph,
        pose,
        _directive(direction),
        intent=intent,
        goal_node_id=goal,
        invert_turn_direction=True,
    )


def test_town10_fork_has_two_terminal_branches() -> None:
    graph = town10_fork_graph()
    assert graph.astar("fork", "a_goal") == (["fork", "a_mid", "a_goal"], None)
    assert graph.astar("fork", "b_goal") == (["fork", "b_mid", "b_goal"], None)
    assert graph.astar("b_mid", "a_goal") == (None, "no_path")
    assert graph.astar("a_mid", "b_goal") == (None, "no_path")
    assert graph.has_node("a_goal") and graph.has_node("b_goal")
    assert ("a_goal", "b_goal") not in {
        tuple(sorted(edge))
        for node in graph.nodes
        for edge in [(node, other) for other, _ in graph.neighbours(node)]
    }


def test_blue_and_red_select_different_branches_and_paths() -> None:
    graph, blue = _arbitrate("a_goal", "STRAIGHT")
    _, red = _arbitrate("b_goal", "RIGHT")

    assert blue.status == RouteArbitrationStatus.SELECTED
    assert red.status == RouteArbitrationStatus.SELECTED
    assert blue.selected_edge == ("fork", "a_mid")
    assert red.selected_edge == ("fork", "b_mid")
    assert blue.route_node_ids == ("fork", "a_mid", "a_goal")
    assert red.route_node_ids == ("fork", "b_mid", "b_goal")
    assert blue.route_points == graph.points(blue.selected_route_node_ids)
    assert red.route_points == graph.points(red.selected_route_node_ids)
    assert blue.route_points != red.route_points

    # Branch B is a curved lane: its execution path is denser than its two
    # graph nodes and contains a point well east of the straight fork lane.
    assert len(graph.edge_path("fork", "b_mid")) > 2
    assert any(point[0] > -100.0 for point in graph.edge_path("fork", "b_mid"))
    assert not any(point[0] > -100.0 for point in graph.edge_path("fork", "a_mid"))


def test_wrong_branch_is_unreachable_for_each_goal() -> None:
    graph, blue = _arbitrate("a_goal", "STRAIGHT")
    _, red_wrong = _arbitrate("a_goal", "RIGHT")
    _, red = _arbitrate("b_goal", "RIGHT")
    _, blue_wrong = _arbitrate("b_goal", "STRAIGHT")

    assert blue.status == RouteArbitrationStatus.SELECTED
    assert red.status == RouteArbitrationStatus.SELECTED
    assert red_wrong.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert blue_wrong.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert red_wrong.selected is None and blue_wrong.selected is None


def test_far_approach_edge_is_the_real_sampled_lane() -> None:
    graph = town10_fork_graph()
    assert TOWN10_FORK_FAR_START_NODE == "approach"
    path = graph.edge_path("approach", "fork")
    assert len(path) > 2
    assert path[0] == (graph.nodes["approach"].x, graph.nodes["approach"].y)
    assert path[-1] == (graph.nodes["fork"].x, graph.nodes["fork"].y)
    length = sum(
        math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
        for i in range(1, len(path))
    )
    assert math.isclose(length, 26.0, abs_tol=0.1)
    # The sampled lane leaves the approach node along the recorded lane yaw.
    assert math.isclose(
        math.degrees(graph.edge_start_bearing("approach", "fork")),
        -89.358,
        abs_tol=0.05,
    )


def test_far_approach_routes_to_both_goals_without_reverse_edges() -> None:
    graph = town10_fork_graph()
    assert graph.astar("approach", "a_goal") == (
        ["approach", "fork", "a_mid", "a_goal"],
        None,
    )
    assert graph.astar("approach", "b_goal") == (
        ["approach", "fork", "b_mid", "b_goal"],
        None,
    )
    assert graph.predecessors("approach") == ()
    assert graph.astar("a_goal", "approach") == (None, "no_path")
    assert graph.astar("b_goal", "approach") == (None, "no_path")


def test_far_approach_straight_selects_the_only_forward_edge() -> None:
    graph = town10_fork_graph()
    pose = VehiclePose(
        x=graph.nodes["approach"].x,
        y=graph.nodes["approach"].y,
        heading=math.radians(-89.358),
    )
    directive = _directive("STRAIGHT")
    intent = to_agent_intent(directive, pose=pose, intent_id="approach-straight")
    result = arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="b_goal",
        expected_node_id="approach",
        invert_turn_direction=True,
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.selected_edge == ("approach", "fork")
    assert result.route_node_ids == ("approach", "fork", "b_mid", "b_goal")
    assert result.route_points == graph.points(result.selected_route_node_ids)
