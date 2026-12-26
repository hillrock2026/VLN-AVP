"""Offline tests for the visual-direction -> graph-route arbitration layer.

No CARLA, model or host is contacted. Every test states its own small graph,
so a pass is evidence about the arbitration rule, not about the real map.
"""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from vln.carla import (
    RouteArbitrationStatus,
    RouteGraph,
    WaypointNode,
    arbitrate_route,
    classify_relative_turn,
    execution_route,
    underground_carpark_graph,
)
from vln.carla.underground_carpark_parking import (
    underground_carpark_parking_graph,
)
from vln.intent import AgentIntent, Target
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


def _pose(x: float, y: float, heading_deg: float) -> VehiclePose:
    return VehiclePose(x=x, y=y, heading=math.radians(heading_deg))


def _position(direction: str) -> str:
    return {"RIGHT": "RIGHT", "LEFT": "LEFT", "STRAIGHT": "AHEAD"}[direction]


def _directive(direction: str) -> NavigationDirective:
    return NavigationDirective(
        direction=direction,
        position=_position(direction),
        identified_as="B1",
        evidence="the B1 sign is visible",
    )


def _intent(pose: VehiclePose, direction: str, intent_id: str = "test-intent") -> AgentIntent:
    return to_agent_intent(_directive(direction), pose=pose, intent_id=intent_id)


def _graph(
    nodes: dict[str, tuple[float, float]], edges: list[tuple[str, str]]
) -> RouteGraph:
    return RouteGraph(
        {name: WaypointNode(name, x, y) for name, (x, y) in nodes.items()}, edges
    )


def _junction_graph() -> RouteGraph:
    """Four-way junction with every branch reaching the same goal."""

    return _graph(
        {
            "center": (0.0, 0.0),
            "east": (5.0, 0.0),
            "north": (0.0, 5.0),
            "south": (0.0, -5.0),
            "goal": (10.0, 0.0),
        },
        [
            ("center", "east"),
            ("east", "goal"),
            ("center", "north"),
            ("north", "goal"),
            ("center", "south"),
            ("south", "goal"),
        ],
    )


# ----------------------------------------------------------------------
# 1. Unique compatible route
# ----------------------------------------------------------------------


def test_unique_compatible_route_is_selected() -> None:
    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)  # facing east
    result = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.selected_edge == ("center", "south")
    # The selected edge and the controller route are one and the same. The
    # shortest root A* route uses the east branch, which must not leak into the
    # executable route.
    assert result.route_node_ids == ("center", "south", "goal")
    assert result.selected_route_node_ids == ("center", "south", "goal")
    assert result.route_points == graph.points(result.selected_route_node_ids)
    classes = {candidate.to_node_id: candidate.turn_class for candidate in result.candidates}
    assert classes == {"east": "STRAIGHT", "north": "LEFT", "south": "RIGHT"}


def test_two_terminal_branches_execute_different_controller_routes() -> None:
    graph = _graph(
        {
            "fork": (0.0, 0.0),
            "east": (5.0, 0.0),
            "south": (0.0, -5.0),
            "goal_east": (10.0, 0.0),
            "goal_south": (0.0, -10.0),
        },
        [
            ("fork", "east"),
            ("east", "goal_east"),
            ("fork", "south"),
            ("south", "goal_south"),
        ],
    )
    pose = _pose(0.0, 0.0, 0.0)

    east = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT", "east"),
        goal_node_id="goal_east",
    )
    south = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT", "south"),
        goal_node_id="goal_south",
    )

    assert east.status == RouteArbitrationStatus.SELECTED
    assert south.status == RouteArbitrationStatus.SELECTED
    assert east.route_node_ids == ("fork", "east", "goal_east")
    assert south.route_node_ids == ("fork", "south", "goal_south")
    assert east.route_points == graph.points(("fork", "east", "goal_east"))
    assert south.route_points == graph.points(("fork", "south", "goal_south"))
    assert east.route_points != south.route_points


# ----------------------------------------------------------------------
# 2. Same world bearing, different real heading
# ----------------------------------------------------------------------


def test_same_world_edge_is_reclassified_when_the_vehicle_turns() -> None:
    graph = _graph({"center": (0.0, 0.0), "east": (5.0, 0.0)}, [("center", "east")])
    cases = [
        (0.0, "STRAIGHT"),
        (90.0, "RIGHT"),
        (-90.0, "LEFT"),
        (180.0, "BEHIND"),
    ]
    for heading_deg, expected_class in cases:
        pose = _pose(0.0, 0.0, heading_deg)
        direction = "STRAIGHT" if expected_class == "BEHIND" else expected_class
        result = arbitrate_route(
            graph,
            pose,
            _directive(direction),
            intent=_intent(pose, direction),
            goal_node_id="east",
        )
        assert len(result.candidates) == 1
        assert result.candidates[0].turn_class == expected_class
        if expected_class == "BEHIND":
            assert result.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
        else:
            assert result.status == RouteArbitrationStatus.SELECTED
            assert result.selected_edge == ("center", "east")


@pytest.mark.parametrize(
    "angle_deg, expected",
    [
        (0.0, "STRAIGHT"),
        (14.9, "STRAIGHT"),
        (-14.9, "STRAIGHT"),
        (15.1, "LEFT"),
        (-15.1, "RIGHT"),
        (149.0, "LEFT"),
        (-149.0, "RIGHT"),
        (150.1, "BEHIND"),
        (-150.1, "BEHIND"),
        (359.0, "STRAIGHT"),
    ],
)
def test_relative_turn_thresholds(angle_deg: float, expected: str) -> None:
    assert (
        classify_relative_turn(
            math.radians(angle_deg),
            straight_tolerance_deg=15.0,
            turn_limit_deg=150.0,
        )
        == expected
    )


# ----------------------------------------------------------------------
# 3. Direction conflict
# ----------------------------------------------------------------------


def test_model_direction_conflicting_with_every_edge_is_refused() -> None:
    graph = _graph({"center": (0.0, 0.0), "east": (5.0, 0.0)}, [("center", "east")])
    pose = _pose(0.0, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("LEFT"),
        intent=_intent(pose, "LEFT"),
        goal_node_id="east",
    )
    assert result.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert result.selected is None
    assert result.candidates[0].turn_class == "STRAIGHT"
    assert result.candidates[0].rejection_reason is not None


# ----------------------------------------------------------------------
# 4. Unreachable target
# ----------------------------------------------------------------------


def test_unreachable_target_is_refused() -> None:
    graph = _graph(
        {
            "center": (0.0, 0.0),
            "east": (5.0, 0.0),
            "south": (0.0, -5.0),
            "goal": (0.0, -10.0),
        },
        [
            ("center", "east"),
            ("south", "goal"),
        ],
    )
    pose = _pose(0.0, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT"),
        goal_node_id="goal",
    )
    assert result.status == RouteArbitrationStatus.UNREACHABLE_TARGET
    assert result.selected is None


# ----------------------------------------------------------------------
# 5. Pose cannot be matched to exactly one node
# ----------------------------------------------------------------------


def test_pose_far_from_the_graph_is_refused() -> None:
    graph = _graph({"center": (0.0, 0.0), "east": (5.0, 0.0)}, [("center", "east")])
    pose = _pose(100.0, 100.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT"),
        goal_node_id="east",
    )
    assert result.status == RouteArbitrationStatus.POSE_UNCERTAIN
    assert result.matched_node_id is None


def test_pose_equally_close_to_two_nodes_is_refused() -> None:
    graph = _graph(
        {
            "a": (0.0, 0.0),
            "b": (0.4, 0.0),
            "goal": (5.0, 0.0),
        },
        [("a", "goal"), ("b", "goal")],
    )
    pose = _pose(0.2, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT"),
        goal_node_id="goal",
        ambiguity_margin_m=0.5,
    )
    assert result.status == RouteArbitrationStatus.POSE_UNCERTAIN


def test_isolated_node_does_not_create_pose_ambiguity() -> None:
    """A leftover graph node with no edge cannot be a routing decision point."""

    graph = _graph(
        {
            "a": (0.0, 0.0),
            "isolated": (0.4, 0.0),
            "goal": (5.0, 0.0),
        },
        [("a", "goal")],
    )
    pose = _pose(0.2, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT"),
        goal_node_id="goal",
        ambiguity_margin_m=0.5,
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.matched_node_id == "a"
    assert result.selected_edge == ("a", "goal")


def test_real_park_entry_pose_ignores_isolated_w9_and_selects_the_parking_arc() -> None:
    """CAP-01 B round 3: park_entry vs the removed (isolated) w9 node.

    The parking graph keeps w9 for the base map but removes both of its edges.
    The real stopped pose was 0.562 m from park_entry and 0.822 m from w9,
    which is inside the 0.5 m ambiguity margin.  w9 cannot route anywhere, so
    it must not compete with park_entry.  Once localized, the parking arc's
    end tangent is a real RIGHT turn, matching the model's RIGHT decision.
    """

    graph = underground_carpark_parking_graph()
    pose = _pose(-3.966, -17.179, -91.451)
    result = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT", "b-round-3"),
        goal_node_id="park_slot",
        expected_node_id="park_entry",
        max_node_distance_m=2.0,
        straight_tolerance_deg=10.0,
        edge_ambiguity_tolerance_deg=5.0,
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.matched_node_id == "park_entry"
    assert result.selected_edge == ("park_entry", "park_slot")
    assert result.selected_route_node_ids == ("park_entry", "park_slot")
    classes = {candidate.to_node_id: candidate.turn_class for candidate in result.candidates}
    assert classes["park_slot"] == "RIGHT"
    assert classes["w8"] == "BEHIND"
    # With segment_nodes=1 the runner stops at the selected route's next node;
    # from park_entry that next node is the parking goal, not an intermediate
    # road node.
    assert result.selected_route_node_ids == ("park_entry", "park_slot")
    assert (
        result.selected_route_node_ids[
            min(1, len(result.selected_route_node_ids) - 1)
        ]
        == "park_slot"
    )


def test_w7_ahead_position_with_right_action_selects_the_bay11_branch() -> None:
    """CAP-02C: target ahead in the image, but the executable action is right."""

    graph = underground_carpark_parking_graph()
    pose = _pose(-4.687, -11.268, -64.490)
    directive = NavigationDirective(
        direction="RIGHT",
        position="AHEAD",
        identified_as="B1",
        evidence="B1 is ahead; the only bay11-reachable branch is right",
    )
    intent = to_agent_intent(directive, pose=pose, intent_id="cap02c-w7")
    result = arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="bay11_slot",
        expected_node_id="w7",
        max_node_distance_m=2.0,
        straight_tolerance_deg=10.0,
        edge_ambiguity_tolerance_deg=5.0,
        excluded_nodes={"park_slot"},
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.matched_node_id == "w7"
    assert result.selected_edge == ("w7", "bay11_turn")
    assert result.selected_route_node_ids == ("w7", "bay11_turn", "bay11_slot")


def test_w7_straight_action_is_refused_when_only_right_reaches_bay11() -> None:
    """The action must be compatible with real reachability, not just coherent."""

    graph = underground_carpark_parking_graph()
    pose = _pose(-4.687, -11.268, -64.490)
    directive = NavigationDirective(
        direction="STRAIGHT",
        position="AHEAD",
        identified_as="B1",
        evidence="B1 is ahead",
    )
    intent = to_agent_intent(directive, pose=pose, intent_id="cap02c-w7-straight")
    result = arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="bay11_slot",
        expected_node_id="w7",
        max_node_distance_m=2.0,
        straight_tolerance_deg=10.0,
        edge_ambiguity_tolerance_deg=5.0,
        excluded_nodes={"park_slot"},
    )
    assert result.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert result.selected is None


def test_unexpected_node_after_a_segment_is_refused() -> None:
    graph = _graph(
        {"center": (0.0, 0.0), "east": (5.0, 0.0), "west": (-5.0, 0.0)},
        [("west", "center"), ("center", "east")],
    )
    pose = _pose(0.0, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT"),
        goal_node_id="east",
        expected_node_id="west",
    )
    assert result.status == RouteArbitrationStatus.POSE_UNCERTAIN
    assert "expected node" in result.reason


# ----------------------------------------------------------------------
# 6. Ambiguous candidates
# ----------------------------------------------------------------------


def _two_right_edges(second_bearing_deg: float) -> RouteGraph:
    b = math.radians(second_bearing_deg)
    return _graph(
        {
            "center": (0.0, 0.0),
            "a": (10.0 * math.cos(math.radians(-16.2)), 10.0 * math.sin(math.radians(-16.2))),
            "b": (10.0 * math.cos(b), 10.0 * math.sin(b)),
            "goal": (20.0, -10.0),
        },
        [("center", "a"), ("a", "goal"), ("center", "b"), ("b", "goal")],
    )


def test_near_tie_between_two_right_edges_is_refused() -> None:
    graph = _two_right_edges(-20.3)
    pose = _pose(0.0, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
        edge_ambiguity_tolerance_deg=5.0,
    )
    assert result.status == RouteArbitrationStatus.AMBIGUOUS
    assert result.selected is None
    assert len([c for c in result.candidates if c.matches_direction]) == 2


def test_clear_turn_difference_is_disambiguated_deterministically() -> None:
    graph = _two_right_edges(-45.0)
    pose = _pose(0.0, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
        edge_ambiguity_tolerance_deg=5.0,
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.selected_edge == ("center", "a")
    # Re-running gives the same edge: the tie-break is not iteration-order luck.
    again = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
        edge_ambiguity_tolerance_deg=5.0,
    )
    assert again.selected_edge == result.selected_edge


# ----------------------------------------------------------------------
# Invalid intent / safety precondition
# ----------------------------------------------------------------------


def test_missing_or_inconsistent_intent_is_refused() -> None:
    graph = _graph({"center": (0.0, 0.0), "east": (5.0, 0.0)}, [("center", "east")])
    pose = _pose(0.0, 0.0, 0.0)
    missing = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=None,
        goal_node_id="east",
    )
    assert missing.status == RouteArbitrationStatus.INVALID_INTENT

    stale = _intent(pose, "LEFT")
    inconsistent = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=stale,
        goal_node_id="east",
    )
    assert inconsistent.status == RouteArbitrationStatus.INVALID_INTENT
    assert "target.heading" in inconsistent.reason


def test_intent_target_heading_cannot_override_the_directive() -> None:
    graph = _graph({"center": (0.0, 0.0), "east": (5.0, 0.0)}, [("center", "east")])
    pose = _pose(0.0, 0.0, 0.0)
    forged = AgentIntent(
        intent_id="forged",
        target=Target(x=pose.x, y=pose.y, heading=pose.heading),  # no RIGHT delta
    )
    result = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=forged,
        goal_node_id="east",
    )
    assert result.status == RouteArbitrationStatus.INVALID_INTENT


def test_unverified_directive_and_safety_failure_are_refused() -> None:
    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)
    not_a_directive = arbitrate_route(
        graph,
        pose,
        "RIGHT",
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
    )
    assert not_a_directive.status == RouteArbitrationStatus.INVALID_INTENT

    unsafe = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
        safety_ok=False,
    )
    assert unsafe.status == RouteArbitrationStatus.SAFETY_UNSATISFIED


# ----------------------------------------------------------------------
# The real graph's first two deliberate right turns
# ----------------------------------------------------------------------


def test_real_graph_selects_each_short_right_turn() -> None:
    graph = underground_carpark_graph()
    w3 = _pose(-9.5, -7.0, 0.0)
    first = arbitrate_route(
        graph,
        w3,
        _directive("RIGHT"),
        intent=_intent(w3, "RIGHT", "r1"),
        goal_node_id="goal",
    )
    assert first.status == RouteArbitrationStatus.SELECTED
    assert first.selected_edge == ("w3", "w4")
    assert first.selected_route_node_ids == (
        "w3",
        "w4",
        "w5",
        "w6",
        "w7",
        "w8",
        "w9",
        "goal",
    )

    w4 = _pose(-7.6, -7.6, -17.5)
    second = arbitrate_route(
        graph,
        w4,
        _directive("RIGHT"),
        intent=_intent(w4, "RIGHT", "r2"),
        goal_node_id="goal",
    )
    assert second.status == RouteArbitrationStatus.SELECTED
    assert second.selected_edge == ("w4", "w5")


def test_real_graph_refuses_right_where_only_straight_continues() -> None:
    graph = underground_carpark_graph()
    w5 = _pose(-6.3, -8.5, -34.7)
    result = arbitrate_route(
        graph,
        w5,
        _directive("RIGHT"),
        intent=_intent(w5, "RIGHT"),
        goal_node_id="goal",
        straight_tolerance_deg=15.0,
    )
    assert result.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert result.selected is None


def test_ten_degree_deadband_treats_the_validated_arc_as_a_right_turn() -> None:
    """The 01D runner uses a 10-degree deadband for this continuous arc."""

    graph = underground_carpark_graph()
    for round_id, (x, y, yaw_deg, expected_edge) in enumerate(
        [
            (-7.6, -7.6, -17.5, ("w4", "w5")),
            (-6.3, -8.5, -34.7, ("w5", "w6")),
            (-5.1, -9.9, -49.4, ("w6", "w7")),
        ],
        start=1,
    ):
        pose = _pose(x, y, yaw_deg)
        result = arbitrate_route(
            graph,
            pose,
            _directive("RIGHT"),
            intent=_intent(pose, "RIGHT", f"arc-{round_id}"),
            goal_node_id="goal",
            straight_tolerance_deg=10.0,
        )
        assert result.status == RouteArbitrationStatus.SELECTED
        assert result.selected_edge == expected_edge


def test_curved_branch_uses_end_tangent_and_polyline() -> None:
    nodes = {
        "fork": WaypointNode("fork", 0.0, 0.0),
        "straight_end": WaypointNode("straight_end", 10.0, 0.0),
        "curved_end": WaypointNode("curved_end", 10.0, 2.0),
        "goal_straight": WaypointNode("goal_straight", 20.0, 0.0),
        "goal_curved": WaypointNode("goal_curved", 12.0, 4.0),
    }
    graph = RouteGraph(
        nodes,
        [
            ("fork", "straight_end"),
            ("straight_end", "goal_straight"),
            ("fork", "curved_end"),
            ("curved_end", "goal_curved"),
        ],
        edge_paths={
            ("fork", "curved_end"): [
                (0.0, 0.0),
                (5.0, 0.1),
                (9.0, 1.0),
                (10.0, 2.0),
            ]
        },
    )
    pose = _pose(0.0, 0.0, 0.0)  # facing east

    # The chord is only 11.3 degrees off east (STRAIGHT), but the branch's
    # final tangent is about 63 degrees (LEFT).  The end tangent must drive the
    # branch choice, and the execution route must contain the sampled curve.
    assert math.degrees(graph.bearing("fork", "curved_end")) < 15.0
    assert math.degrees(graph.edge_end_bearing("fork", "curved_end")) > 40.0

    result = arbitrate_route(
        graph,
        pose,
        _directive("LEFT"),
        intent=_intent(pose, "LEFT", "curved"),
        goal_node_id="goal_curved",
    )
    assert result.status == RouteArbitrationStatus.SELECTED
    assert result.selected_edge == ("fork", "curved_end")
    assert (5.0, 0.1) in result.route_points
    assert result.route_points == graph.points(result.selected_route_node_ids)
    # The chord would have produced only (0,0),(10,2),(12,4); the sampled lane
    # point proves the controller is not driving the chord.
    assert len(result.route_points) > 3

    straight = arbitrate_route(
        graph,
        pose,
        _directive("STRAIGHT"),
        intent=_intent(pose, "STRAIGHT", "straight"),
        goal_node_id="goal_straight",
    )
    assert straight.status == RouteArbitrationStatus.SELECTED
    assert straight.selected_edge == ("fork", "straight_end")
    assert straight.route_points != result.route_points


def test_image_side_turn_convention_can_be_selected_explicitly() -> None:
    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)  # facing east
    default = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT", "default"),
        goal_node_id="goal",
    )
    image_side = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT", "image"),
        goal_node_id="goal",
        invert_turn_direction=True,
    )
    assert default.status == RouteArbitrationStatus.SELECTED
    assert default.selected_edge == ("center", "south")
    assert image_side.status == RouteArbitrationStatus.SELECTED
    assert image_side.selected_edge == ("center", "north")
    assert image_side.selected.turn_class == "RIGHT"
    assert image_side.route_points == graph.points(("center", "north", "goal"))


def test_execution_route_rejects_a_diagnostic_root_route() -> None:
    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)
    result = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
    )
    nodes, points = execution_route(result, graph)
    assert nodes == ("center", "south", "goal")
    assert points == graph.points(nodes)

    wrong_points = replace(result, route_points=graph.points(("center", "east", "goal")))
    with pytest.raises(ValueError, match="route_points"):
        execution_route(wrong_points, graph)

    wrong_nodes = replace(result, route_node_ids=("center", "east", "goal"))
    with pytest.raises(ValueError, match="route_node_ids"):
        execution_route(wrong_nodes, graph)

    refused = arbitrate_route(
        graph,
        pose,
        _directive("RIGHT"),
        intent=_intent(pose, "RIGHT"),
        goal_node_id="goal",
        safety_ok=False,
    )
    with pytest.raises(ValueError, match="refused"):
        execution_route(refused, graph)


# ----------------------------------------------------------------------
# Direction-free candidate listing (prompt context)
# ----------------------------------------------------------------------


def test_route_candidates_lists_real_branches_without_selecting() -> None:
    from vln.carla.route_arbitration import (
        RouteCandidatesStatus,
        route_candidates,
    )

    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)
    listed = route_candidates(graph, pose, "goal")

    assert listed.status == RouteCandidatesStatus.OK
    assert listed.ok is True
    assert listed.matched_node_id == "center"
    classes = {
        candidate.to_node_id: candidate.turn_class
        for candidate in listed.candidates
    }
    assert classes == {"east": "STRAIGHT", "north": "LEFT", "south": "RIGHT"}
    assert all(candidate.reachable for candidate in listed.candidates)
    # No direction was supplied, so nothing may look executable.
    assert not any(candidate.matches_direction for candidate in listed.candidates)
    assert "selected" not in listed.to_metadata()


def test_route_candidates_agree_with_arbitration_classification() -> None:
    from vln.carla.route_arbitration import route_candidates

    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)
    listed = route_candidates(graph, pose, "goal")
    expected_edges = {
        "STRAIGHT": ("center", "east"),
        "LEFT": ("center", "north"),
        "RIGHT": ("center", "south"),
    }
    for direction, edge in expected_edges.items():
        arbitration = arbitrate_route(
            graph,
            pose,
            _directive(direction),
            intent=_intent(pose, direction),
            goal_node_id="goal",
        )
        listed_triples = [
            (c.to_node_id, c.turn_class, c.reachable) for c in listed.candidates
        ]
        arbitrated_triples = [
            (c.to_node_id, c.turn_class, c.reachable)
            for c in arbitration.candidates
        ]
        assert listed_triples == arbitrated_triples
        assert arbitration.selected_edge == edge


def test_route_candidates_refuse_pose_and_unreachable_cases() -> None:
    from vln.carla.route_arbitration import (
        RouteCandidatesStatus,
        route_candidates,
    )

    graph = _junction_graph()
    pose = _pose(0.0, 0.0, 0.0)
    uncertain = route_candidates(graph, pose, "goal", expected_node_id="east")
    assert uncertain.status == RouteCandidatesStatus.POSE_UNCERTAIN
    assert uncertain.matched_node_id is None
    assert uncertain.candidates == ()

    stranded = _graph(
        {"a": (0.0, 0.0), "b": (1.0, 0.0), "goal": (5.0, 5.0)},
        [("a", "b")],
    )
    unreachable = route_candidates(stranded, pose, "goal")
    assert unreachable.status == RouteCandidatesStatus.UNREACHABLE_TARGET
    assert unreachable.matched_node_id == "a"
    assert unreachable.candidates == ()


def test_forward_reachable_candidates_match_what_the_model_can_choose() -> None:
    from vln.carla.route_arbitration import forward_reachable_candidates

    graph = _junction_graph()
    facing_east = forward_reachable_candidates(graph, "center", 0.0, "goal")
    assert {c.to_node_id for c in facing_east} == {"east", "north", "south"}
    # Facing west the east branch is BEHIND: it is not expressible and must
    # not be counted as an alternative.
    facing_west = forward_reachable_candidates(
        graph, "center", math.radians(180.0), "goal"
    )
    assert {c.to_node_id for c in facing_west} == {"north", "south"}


def test_forward_reachable_candidates_exclude_u_turn_and_other_target_loops() -> None:
    from vln.carla.route_arbitration import forward_reachable_candidates

    # Facing away from the only edge that reaches the goal makes it BEHIND;
    # the direction vocabulary cannot express it, so it is not an alternative
    # even though plain A* finds a route.
    dead_end = _graph(
        {"a": (0.0, 0.0), "b": (5.0, 0.0)},
        [("a", "b")],
    )
    assert forward_reachable_candidates(
        dead_end, "a", math.radians(180.0), "b"
    ) == ()
    assert forward_reachable_candidates(
        dead_end, "a", 0.0, "b"
    )[0].to_node_id == "b"

    # A branch that only reaches the goal through an excluded parking target is
    # not an alternative, matching the arbitration's excluded_nodes rule.
    loop = _graph(
        {
            "j": (0.0, 0.0),
            "direct": (5.0, 0.0),
            "park": (0.0, 5.0),
            "goal": (10.0, 0.0),
        },
        [("j", "direct"), ("direct", "goal"), ("j", "park"), ("park", "goal")],
    )
    both = forward_reachable_candidates(loop, "j", 0.0, "goal")
    assert {c.to_node_id for c in both} == {"direct", "park"}
    without_park = forward_reachable_candidates(
        loop, "j", 0.0, "goal", excluded_nodes={"park"}
    )
    assert {c.to_node_id for c in without_park} == {"direct"}


def test_forward_candidates_carry_fresh_blocked_evidence_per_call() -> None:
    from vln.carla.route_arbitration import forward_reachable_candidates

    graph = _junction_graph()
    clear = forward_reachable_candidates(graph, "center", 0.0, "goal")
    assert {c.to_node_id for c in clear} == {"east", "north", "south"}
    assert not any(c.blocked for c in clear)

    blocked = forward_reachable_candidates(
        graph,
        "center",
        0.0,
        "goal",
        blocked_edges={("center", "south")},
    )
    flags = {c.to_node_id: c.blocked for c in blocked}
    assert flags == {"east": False, "north": False, "south": True}

    # Nothing is cached: the next observation re-evaluates against its own
    # evidence, so a previously blocked edge is not locked out forever.
    again = forward_reachable_candidates(graph, "center", 0.0, "goal")
    assert not any(c.blocked for c in again)
