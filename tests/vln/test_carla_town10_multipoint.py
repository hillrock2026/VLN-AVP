"""Offline regressions for the 04C multi-decision Town10 graph."""

from __future__ import annotations

import math

import pytest

from vln.carla import RouteArbitrationStatus, arbitrate_route
from vln.carla.town10_multipoint import (
    TOWN10_MULTIPOINT_GOAL_NODE,
    TOWN10_MULTIPOINT_J2_NODE,
    TOWN10_MULTIPOINT_LOOP_NODE,
    TOWN10_MULTIPOINT_START_NODE,
    town10_multipoint_graph,
)
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


def _pose(x: float = -66.826, y: float = 24.498, yaw_deg: float = 0.159) -> VehiclePose:
    return VehiclePose(x=x, y=y, heading=math.radians(yaw_deg))


def _directive(direction: str) -> NavigationDirective:
    return NavigationDirective(
        direction=direction,
        position="AHEAD" if direction == "STRAIGHT" else direction,
        identified_as="target",
        evidence="the target is visible",
    )


def _arbitrate(start: str, goal: str, direction: str, pose: VehiclePose | None = None):
    graph = town10_multipoint_graph()
    pose = _pose() if pose is None else pose
    intent = to_agent_intent(
        _directive(direction), pose=pose, intent_id=f"multipoint-{direction}"
    )
    return graph, arbitrate_route(
        graph,
        pose,
        _directive(direction),
        intent=intent,
        goal_node_id=goal,
        expected_node_id=start,
        invert_turn_direction=True,
    )


def test_multipoint_graph_routes_and_nodes() -> None:
    graph = town10_multipoint_graph()
    assert TOWN10_MULTIPOINT_START_NODE == "fork"
    assert TOWN10_MULTIPOINT_GOAL_NODE == "c_goal"
    assert TOWN10_MULTIPOINT_J2_NODE == "j2"
    assert TOWN10_MULTIPOINT_LOOP_NODE == "loop_n"
    assert graph.astar("fork", "c_goal") == (
        ["fork", "b_mid", "b_goal", "j2", "c_goal"],
        None,
    )
    assert graph.astar("j2", "c_goal") == (["j2", "c_goal"], None)
    assert graph.astar("n1", "c_goal") == (
        ["n1", "loop_n", "j2", "c_goal"],
        None,
    )
    assert graph.astar("j2", "n1") == (["j2", "n1"], None)
    assert graph.astar("c_goal", "j2") == (None, "no_path")


def test_j2_has_two_legal_forward_branches() -> None:
    graph, straight = _arbitrate("j2", "c_goal", "STRAIGHT")
    _, left = _arbitrate("j2", "c_goal", "LEFT")
    assert straight.status == RouteArbitrationStatus.SELECTED
    assert straight.selected_edge == ("j2", "c_goal")
    assert left.status == RouteArbitrationStatus.SELECTED
    assert left.selected_edge == ("j2", "n1")
    assert left.route_node_ids == ("j2", "n1", "loop_n", "j2", "c_goal")
    assert graph.points(left.route_node_ids) == left.route_points


def test_b_mid_corridor_selects_the_single_forward_edge() -> None:
    graph, result = _arbitrate(
        "b_mid", "c_goal", "STRAIGHT", pose=_pose(-89.674, 24.435, 0.159)
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.selected_edge == ("b_mid", "b_goal")
    assert result.route_node_ids == ("b_mid", "b_goal", "j2", "c_goal")
    assert graph.points(result.route_node_ids) == result.route_points


def test_fork_red_branch_is_the_only_goal_reachable_branch() -> None:
    graph, right = _arbitrate(
        "fork", "c_goal", "RIGHT", pose=_pose(-107.242, 44.649, -89.3578)
    )
    _, straight = _arbitrate(
        "fork", "c_goal", "STRAIGHT", pose=_pose(-107.242, 44.649, -89.3578)
    )
    assert right.status == RouteArbitrationStatus.SELECTED
    assert right.selected_edge == ("fork", "b_mid")
    assert right.route_node_ids == ("fork", "b_mid", "b_goal", "j2", "c_goal")
    assert graph.points(right.route_node_ids) == right.route_points
    assert straight.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE


def test_parking_goals_are_filtered_to_the_scenario_graph() -> None:
    """A carpark-only parking node must not be passed to a Town10 arbitration.

    The navigation runner excludes "other parking goals" so a route is not
    planned through another bay. The parking-slot node exists only in the
    carpark graph; passing it to a Town10 arbitration is rejected. Filtering
    to graph nodes (the runner's rule) keeps the same exclusion policy without
    an unknown-node failure.
    """

    graph = town10_multipoint_graph()
    pose = _pose(-107.242, 44.649, -89.3578)
    directive = _directive("RIGHT")
    intent = to_agent_intent(directive, pose=pose, intent_id="multipoint-filter")

    with pytest.raises(ValueError, match="excluded node 'park_slot'"):
        arbitrate_route(
            graph,
            pose,
            directive,
            intent=intent,
            goal_node_id="c_goal",
            expected_node_id="fork",
            invert_turn_direction=True,
            excluded_nodes={"park_slot"},
        )

    filtered = {node for node in {"park_slot"} if graph.has_node(node)}
    assert filtered == set()
    result = arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="c_goal",
        expected_node_id="fork",
        invert_turn_direction=True,
        excluded_nodes=filtered,
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.selected_edge == ("fork", "b_mid")


def test_new_edge_paths_are_real_sampled_polylines() -> None:
    graph = town10_multipoint_graph()
    for from_node, to_node in (
        ("b_goal", "j2"),
        ("j2", "c_goal"),
        ("j2", "n1"),
        ("n1", "loop_n"),
        ("loop_n", "j2"),
    ):
        path = graph.edge_path(from_node, to_node)
        assert len(path) > 2
        assert path[0] == (
            graph.nodes[from_node].x,
            graph.nodes[from_node].y,
        )
        assert path[-1] == (
            graph.nodes[to_node].x,
            graph.nodes[to_node].y,
        )
    assert graph.to_metadata()["directed"] is True
    assert graph.astar("c_goal", "fork") == (None, "no_path")
