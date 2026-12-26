"""Unit tests for start/goal sub-route selection.

The current hand-verified graph is one corridor, so these tests document the
real limitation and validate the three distinct start/goal sub-routes used by
M1-VLN-CARLA-03B. They do not claim different topologies.
"""

from __future__ import annotations

import math

import pytest

from vln.carla.route_selection import (
    GRAPH_NOTE,
    ROUTE_CATALOG,
    resolve_route,
    validate_catalog,
)
from vln.carla.waypoints import (
    RouteGraph,
    WaypointNode,
    underground_carpark_graph,
)

GRAPH = underground_carpark_graph()


def _synthetic_fork() -> RouteGraph:
    nodes = {
        "a": WaypointNode("a", 0.0, 0.0),
        "b": WaypointNode("b", 1.0, 0.0),
        "c": WaypointNode("c", 0.0, 1.0),
        "d": WaypointNode("d", 0.0, -1.0),
        "e": WaypointNode("e", 2.0, 0.0),
        "f": WaypointNode("f", 5.0, 5.0),
    }
    edges = [
        ("a", "b"),
        ("a", "c"),
        ("a", "d"),
        ("b", "e"),
        ("c", "e"),
        ("d", "e"),
    ]
    return RouteGraph(nodes, edges)


def test_w4_to_goal_is_the_existing_validated_sub_route() -> None:
    route = resolve_route(GRAPH, "w4", "goal")
    assert route.path == ("w4", "w5", "w6", "w7", "w8", "w9", "goal")
    assert route.length_m == pytest.approx(13.758, abs=0.001)
    assert math.degrees(route.start_yaw_rad) == pytest.approx(-17.526, abs=0.001)
    assert math.degrees(route.derived_start_yaw_rad) == pytest.approx(
        -17.526, abs=0.001
    )
    assert route.start_yaw_source == "derived"
    assert math.degrees(route.goal_heading_rad) == pytest.approx(-90.0, abs=0.001)
    assert route.start_previous_node_id == "w3"
    assert len(route.edge_keys) == 6


def test_w6_to_w9_is_a_different_start_and_target() -> None:
    route = resolve_route(GRAPH, "w6", "w9", start_yaw_deg=-42.956)
    assert route.path == ("w6", "w7", "w8", "w9")
    assert route.length_m == pytest.approx(8.333, abs=0.001)
    assert math.degrees(route.start_yaw_rad) == pytest.approx(-42.956, abs=0.001)
    assert math.degrees(route.derived_start_yaw_rad) == pytest.approx(
        -49.399, abs=0.001
    )
    assert route.start_yaw_source == "explicit"
    assert math.degrees(route.goal_heading_rad) == pytest.approx(-91.432, abs=0.001)
    assert route.start_previous_node_id == "w5"
    assert len(route.edge_keys) == 3


def test_w8_to_goal_exercises_the_short_conflict_route() -> None:
    route = resolve_route(GRAPH, "w8", "goal", start_yaw_deg=-72.348)
    assert route.path == ("w8", "w9", "goal")
    assert route.length_m == pytest.approx(6.001, abs=0.001)
    assert math.degrees(route.start_yaw_rad) == pytest.approx(-72.348, abs=0.001)
    assert math.degrees(route.derived_start_yaw_rad) == pytest.approx(
        -82.569, abs=0.001
    )
    assert route.start_yaw_source == "explicit"
    assert math.degrees(route.goal_heading_rad) == pytest.approx(-90.0, abs=0.001)
    assert route.start_previous_node_id == "w7"
    assert len(route.edge_keys) == 2


def test_corridor_entrance_uses_the_outgoing_bearing() -> None:
    route = resolve_route(GRAPH, "start", "goal")
    assert route.path[0] == "start" and route.path[-1] == "goal"
    assert route.start_previous_node_id is None
    assert math.degrees(route.start_yaw_rad) == pytest.approx(0.0, abs=1e-9)
    assert route.length_m == pytest.approx(26.251, abs=0.001)


def test_catalog_contains_three_distinct_start_goal_pairs_on_one_corridor() -> None:
    resolved = validate_catalog(GRAPH)
    assert len(resolved) == 3
    assert {definition.name for definition, _ in resolved} == {
        "w4-to-goal",
        "w6-to-w9",
        "w8-to-goal",
    }
    pairs = {
        (selection.start_node_id, selection.goal_node_id)
        for _, selection in resolved
    }
    assert pairs == {("w4", "goal"), ("w6", "w9"), ("w8", "goal")}
    paths = {selection.path for _, selection in resolved}
    assert len(paths) == 3
    edge_sets = {frozenset(selection.edge_keys) for _, selection in resolved}
    assert len(edge_sets) == 3
    # The limitation is explicit: no branch topology is claimed.
    assert "single corridor" in GRAPH_NOTE
    assert "not different topologies" in GRAPH_NOTE
    assert all(selection.graph_note == GRAPH_NOTE for _, selection in resolved)
    by_name = {definition.name: definition for definition, _ in resolved}
    assert by_name["w8-to-goal"].spawn_x == -4.166
    assert by_name["w8-to-goal"].spawn_y == -13.501
    assert by_name["w8-to-goal"].spawn_z == 5.85
    assert by_name["w6-to-w9"].spawn_x == -5.597


def test_invalid_nodes_same_node_and_unreachable_target_are_refused() -> None:
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "nope", "goal")
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "w4", "nope")
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "w4", "w4")
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "start", "isolated")


def test_ambiguous_start_orientation_requires_an_explicit_previous_node() -> None:
    graph = _synthetic_fork()
    with pytest.raises(ValueError, match="multiple possible previous"):
        resolve_route(graph, "a", "e")
    route = resolve_route(graph, "a", "e", start_previous_node_id="c")
    assert route.start_previous_node_id == "c"
    assert route.path == ("a", "b", "e")


def test_previous_node_must_be_adjacent_and_yaw_must_be_finite() -> None:
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "w4", "goal", start_previous_node_id="w8")
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "w4", "goal", start_yaw_deg=float("nan"))
    with pytest.raises(ValueError):
        resolve_route(GRAPH, "w4", "goal", start_yaw_deg=float("inf"))


def test_metadata_is_complete_and_json_safe() -> None:
    import json

    route = resolve_route(GRAPH, "w6", "w9", start_yaw_deg=-42.956)
    metadata = route.to_metadata()
    assert metadata["path"] == ["w6", "w7", "w8", "w9"]
    assert metadata["edge_count"] == 3
    assert metadata["start_yaw_source"] == "explicit"
    assert metadata["graph_note"] == GRAPH_NOTE
    assert json.loads(json.dumps(metadata)) == metadata


def test_catalog_definitions_are_complete() -> None:
    assert len(ROUTE_CATALOG) == 3
    for definition in ROUTE_CATALOG:
        assert definition.segment_nodes >= 1
        assert definition.round_fovs
        assert definition.start_node_id != definition.goal_node_id
