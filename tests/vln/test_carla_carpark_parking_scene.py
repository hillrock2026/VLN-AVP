"""Offline tests for the DEMO-02 B1 forward-parking edge."""

from __future__ import annotations

import math

import pytest

from vln.carla import (
    Footprint,
    RouteArbitrationStatus,
    arbitrate_route,
    cumulative_lengths,
    execution_route,
    path_clearance,
    point_at_s,
    turn_metrics,
)
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_RADIUS_M,
    BAY11_SLOT_NODE_ID,
    BAY11_SLOT_XY,
    BAY11_TURN_NODE_ID,
    BAY11_TURN_XY,
    BYPASS_NODE_IDS,
    PARK_JOIN2_S_M,
    PARK_JOIN_NODE_ID,
    PARKING_ARC_RADIUS_M,
    PARKING_ENTRY_XY,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_XY,
    RECOVERY_ENTRY_NODE_IDS,
    SECOND_BYPASS_ENTRY_NODE_ID,
    SECOND_BYPASS_JOIN_NODE_ID,
    SECOND_BYPASS_LEFT_NODE_ID,
    UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
    UNDERGROUND_CARPARK_PARKING_GOAL_NODE,
    UNDERGROUND_CARPARK_PARKING_START_NODE,
    underground_carpark_parking_graph,
)
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


def _directive(direction: str) -> NavigationDirective:
    return NavigationDirective(
        direction=direction,
        position="RIGHT" if direction == "RIGHT" else direction,
        identified_as="B1",
        evidence="B1 sign visible on the right pillar",
    )


def _arbitrate(direction: str):
    graph = underground_carpark_parking_graph()
    # Real DEMO-01 round-3 observation pose: the w7->w8 segment has just
    # stopped short of w8 and the car is still angled south-east.
    pose = VehiclePose(x=-4.166, y=-13.501, heading=math.radians(-72.348))
    directive = _directive(direction)
    intent = to_agent_intent(
        directive, pose=pose, intent_id=f"demo-parking-{direction}"
    )
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=UNDERGROUND_CARPARK_PARKING_GOAL_NODE,
        expected_node_id="w8",
        invert_turn_direction=False,
    )


def test_parking_route_extends_the_verified_corridor_through_the_entry() -> None:
    graph = underground_carpark_parking_graph()
    assert UNDERGROUND_CARPARK_PARKING_START_NODE == "w4"
    assert UNDERGROUND_CARPARK_PARKING_GOAL_NODE == "park_slot"
    assert graph.astar("w4", "park_slot") == (
        ["w4", "w5", "w6", "w7", "w8", "park_entry", "park_slot"],
        None,
    )
    # The infeasible DEMO-01 goal->park_slot chord is gone; goal is a dead end
    # on the base corridor and cannot reach the bay.
    assert graph.astar("goal", "park_slot") == (None, "no_path")
    assert set(name for name, _ in graph.neighbours("w8")) == {"w7", "park_entry"}


def test_b1_right_sign_selects_the_parking_entry_edge() -> None:
    graph, arbitration = _arbitrate("RIGHT")
    assert arbitration.status == RouteArbitrationStatus.SELECTED
    assert arbitration.selected_edge == ("w8", UNDERGROUND_CARPARK_PARKING_ENTRY_NODE)
    nodes, points = execution_route(arbitration, graph)
    assert nodes == ("w8", "park_entry", "park_slot")
    assert points == graph.points(nodes)
    assert arbitration.route_node_ids[-1] == "park_slot"


def test_parking_edge_is_a_low_speed_feasible_arc_into_the_bay() -> None:
    graph = underground_carpark_parking_graph()
    path = graph.edge_path(
        UNDERGROUND_CARPARK_PARKING_ENTRY_NODE,
        UNDERGROUND_CARPARK_PARKING_GOAL_NODE,
    )
    assert path[0] == PARKING_ENTRY_XY
    assert path[-1] == pytest.approx(PARKING_SLOT_XY)
    assert PARKING_ARC_RADIUS_M == 3.56
    assert PARKING_SLOT_HEADING_RAD == math.pi
    lengths = [
        math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])
    ]
    arc_length = math.pi * PARKING_ARC_RADIUS_M / 2.0
    assert sum(lengths) == pytest.approx(arc_length + 1.94, abs=0.05)
    assert max(lengths[:-1]) <= 0.4
    assert lengths[-1] == pytest.approx(1.94, abs=0.02)
    # 07A measured pillar and the final straight: the whole swept footprint
    # keeps at least 0.5 m from the only nearby static point.
    footprint = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
    clearance = path_clearance(
        path, footprint, [(-7.0, -19.41)], sample_step_m=0.1
    )
    assert clearance["min_clearance_m"] >= 0.5


def test_demo03_east_bypass_geometry_and_clearance() -> None:
    graph = underground_carpark_parking_graph()
    obstacle = (-4.0, -15.6)
    normal = graph.points(
        ["w6", "w7", "w8", "park_entry", "park_slot"]
    )
    bypass = graph.points(
        [
            "w6",
            BYPASS_NODE_IDS[0],
            BYPASS_NODE_IDS[1],
            PARK_JOIN_NODE_ID,
            "park_slot",
        ]
    )
    footprint = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
    normal_clearance = path_clearance(
        normal, footprint, [obstacle], sample_step_m=0.1
    )["min_clearance_m"]
    bypass_clearance = path_clearance(
        bypass, footprint, [obstacle], sample_step_m=0.1
    )["min_clearance_m"]
    assert normal_clearance < 0.2
    assert bypass_clearance >= 1.0
    metrics = turn_metrics(bypass)
    assert metrics["min_radius_m"] >= 3.0 - 1e-6
    assert metrics["kinematically_feasible"] is True
    # The baseline A* route remains the normal corridor.
    assert graph.astar("w4", "park_slot")[0] == [
        "w4", "w5", "w6", "w7", "w8", "park_entry", "park_slot"
    ]
    # The bypass first edge is not within the 5 deg ambiguity window of the
    # normal edge, so the baseline RIGHT decision stays deterministic.
    normal_bearing = graph.edge_end_bearing("w6", "w7")
    bypass_bearing = graph.edge_end_bearing("w6", BYPASS_NODE_IDS[0])
    assert abs(math.degrees(bypass_bearing - normal_bearing)) > 5.0


def _demo03_arbitrate(blocked_edges):
    graph = underground_carpark_parking_graph()
    pose = VehiclePose(x=-5.597, y=-9.639, heading=math.radians(-42.956))
    directive = _directive("RIGHT")
    intent = to_agent_intent(
        directive, pose=pose, intent_id="demo03-blocked"
    )
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="park_slot",
        expected_node_id="w6",
        blocked_edges=blocked_edges,
        invert_turn_direction=False,
    )


def test_blocked_normal_edge_selects_the_real_bypass() -> None:
    graph, baseline = _demo03_arbitrate(None)
    assert baseline.status == RouteArbitrationStatus.SELECTED
    assert baseline.selected_edge == ("w6", "w7")

    _graph, recovered = _demo03_arbitrate({("w6", "w7")})
    assert recovered.status == RouteArbitrationStatus.SELECTED
    assert recovered.selected_edge == ("w6", BYPASS_NODE_IDS[0])
    assert recovered.route_node_ids[-1] == "park_slot"
    blocked_candidates = [
        candidate for candidate in recovered.candidates if candidate.blocked
    ]
    assert blocked_candidates
    assert blocked_candidates[0].to_node_id == "w7"


def test_blocking_normal_and_bypass_refuses_without_a_safe_route() -> None:
    _graph, refused = _demo03_arbitrate(
        {("w6", "w7"), ("w6", BYPASS_NODE_IDS[0])}
    )
    assert refused.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    assert refused.selected is None


def _demo04_second_cone(graph):
    old_edge = graph.points([BYPASS_NODE_IDS[0], BYPASS_NODE_IDS[1]])
    cumulative = cumulative_lengths(old_edge)
    return point_at_s(old_edge, cumulative, 3.8)


def _demo04_arbitrate(direction, blocked_edges):
    graph = underground_carpark_parking_graph()
    # Real post-stop pose of the DEMO-04 first bypass segment: the car stopped
    # at bypass_r1 while still unwinding the corner (yaw -57.1 deg), which is
    # why the model sees B1 on the right and the safe east loop is classified
    # RIGHT as well.
    pose = VehiclePose(x=-2.307, y=-13.442, heading=math.radians(-57.142))
    directive = NavigationDirective(
        direction=direction,
        position=direction,
        identified_as="B1",
        evidence="B1 is visible on the pillar beside the blocked lane",
    )
    intent = to_agent_intent(
        directive, pose=pose, intent_id=f"demo04-{direction}"
    )
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id="park_slot",
        expected_node_id=BYPASS_NODE_IDS[0],
        blocked_edges=blocked_edges,
        invert_turn_direction=False,
    )


def test_demo04_second_bypass_geometry_and_clearance() -> None:
    graph = underground_carpark_parking_graph()
    assert SECOND_BYPASS_ENTRY_NODE_ID in RECOVERY_ENTRY_NODE_IDS
    assert SECOND_BYPASS_LEFT_NODE_ID in RECOVERY_ENTRY_NODE_IDS
    neighbours = {node_id for node_id, _ in graph.neighbours(BYPASS_NODE_IDS[0])}
    assert {
        BYPASS_NODE_IDS[1],
        "w6",
        SECOND_BYPASS_ENTRY_NODE_ID,
        SECOND_BYPASS_LEFT_NODE_ID,
    } <= neighbours
    second_cone = _demo04_second_cone(graph)
    primary_cone = (-4.0, -15.6)
    measured = [
        (-7.5, -19.41),
        (-6.81, -19.0),
        (0.67, -19.0),
        (1.0, -26.57),
        (1.25, -19.0),
        (8.6, -19.0),
        (1.4, -26.9),
        (8.6, -26.9),
        (-14.6, -21.0),
    ]
    footprint = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
    for entry in (SECOND_BYPASS_ENTRY_NODE_ID, SECOND_BYPASS_LEFT_NODE_ID):
        loop = graph.points(
            [BYPASS_NODE_IDS[0], entry, SECOND_BYPASS_JOIN_NODE_ID, "park_slot"]
        )
        clearance = path_clearance(
            loop,
            footprint,
            [primary_cone, second_cone, *measured],
            sample_step_m=0.1,
        )["min_clearance_m"]
        # The conservative point model's worst point is the 07A west edge of
        # the column at (1.4,-26.9); the real box face is farther away.
        assert clearance >= 0.3
        metrics = turn_metrics(loop)
        assert metrics["min_radius_m"] >= 3.0 - 1e-6
        assert metrics["kinematically_feasible"] is True
    # The loop rejoins the validated DEMO-02 arc well after park_join.
    assert PARK_JOIN2_S_M > 4.5
    join = graph.nodes[SECOND_BYPASS_JOIN_NODE_ID]
    assert math.hypot(join.x - (-7.968), join.y - (-21.3)) <= 0.01


def test_second_cone_blocks_the_first_bypass_but_not_the_east_loop() -> None:
    graph = underground_carpark_parking_graph()
    second_cone = _demo04_second_cone(graph)
    first_bypass = graph.points(
        [BYPASS_NODE_IDS[0], BYPASS_NODE_IDS[1], PARK_JOIN_NODE_ID, "park_slot"]
    )
    east_loop = graph.points(
        [
            BYPASS_NODE_IDS[0],
            SECOND_BYPASS_ENTRY_NODE_ID,
            SECOND_BYPASS_JOIN_NODE_ID,
            "park_slot",
        ]
    )
    footprint = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
    blocked = path_clearance(
        first_bypass, footprint, [second_cone], sample_step_m=0.1
    )["min_clearance_m"]
    open_loop = path_clearance(
        east_loop, footprint, [second_cone], sample_step_m=0.1
    )["min_clearance_m"]
    assert blocked < 0.2
    assert open_loop >= 0.5


def test_post_motion_direction_selects_the_matching_second_bypass() -> None:
    # The real model's B1 side flips between LEFT and RIGHT across runs, so
    # both directions must have one unblocked edge into the same safe loop.
    for direction, entry in (
        ("RIGHT", SECOND_BYPASS_ENTRY_NODE_ID),
        ("LEFT", SECOND_BYPASS_LEFT_NODE_ID),
    ):
        _graph, recovered = _demo04_arbitrate(
            direction,
            {
                (BYPASS_NODE_IDS[0], BYPASS_NODE_IDS[1]),
                (BYPASS_NODE_IDS[0], "w6"),
            },
        )
        assert recovered.status == RouteArbitrationStatus.SELECTED
        assert recovered.selected_edge == (BYPASS_NODE_IDS[0], entry)
        # The route must follow the east loop instead of returning through the
        # node it just left and reusing the blocked old bypass.
        assert recovered.route_node_ids == (
            BYPASS_NODE_IDS[0],
            entry,
            SECOND_BYPASS_JOIN_NODE_ID,
            "park_slot",
        )
        assert all(
            candidate.blocked is False
            for candidate in recovered.candidates
            if candidate.to_node_id == entry
        )


def test_blocking_both_bypasses_refuses_without_a_safe_route() -> None:
    for direction in ("RIGHT", "LEFT"):
        _graph, refused = _demo04_arbitrate(
            direction,
            {
                (BYPASS_NODE_IDS[0], BYPASS_NODE_IDS[1]),
                (BYPASS_NODE_IDS[0], "w6"),
                (BYPASS_NODE_IDS[0], SECOND_BYPASS_ENTRY_NODE_ID),
                (BYPASS_NODE_IDS[0], SECOND_BYPASS_LEFT_NODE_ID),
            },
        )
        assert refused.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
        assert refused.selected is None


def test_astar_can_exclude_an_immediate_backtrack_edge() -> None:
    graph = underground_carpark_parking_graph()
    path, status = graph.astar(
        "w5", "park_slot", excluded_edges={("w6", "w5")}
    )
    assert status == "no_path"
    assert path is None
    plain, _ = graph.astar("w5", "park_slot")
    assert plain is not None
    forward, status = graph.astar(
        "w7", "park_slot", excluded_edges={("w6", "w7")}
    )
    assert status is None
    assert forward == ["w7", "w8", "park_entry", "park_slot"]


def _demo05a_bay11_arbitrate(direction, excluded_nodes):
    graph = underground_carpark_parking_graph()
    pose = VehiclePose(x=-4.2, y=-11.7, heading=math.radians(-63.4))
    directive = NavigationDirective(
        direction=direction,
        position=direction,
        identified_as="B1",
        evidence="the B1 sign is visible on the right",
    )
    intent = to_agent_intent(directive, pose=pose, intent_id="demo05a-bay11")
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=BAY11_SLOT_NODE_ID,
        expected_node_id="w7",
        excluded_nodes=excluded_nodes,
        invert_turn_direction=False,
    )


def test_demo05a_bay11_target_route_geometry_and_arbitration() -> None:
    graph = underground_carpark_parking_graph()
    assert graph.astar("w4", BAY11_SLOT_NODE_ID)[0] == [
        "w4",
        "w5",
        "w6",
        "w7",
        BAY11_TURN_NODE_ID,
        BAY11_SLOT_NODE_ID,
    ]
    entry = graph.edge_path("w7", BAY11_TURN_NODE_ID)
    assert entry[0] == pytest.approx((-4.2, -11.7))
    assert entry[-1] == pytest.approx(BAY11_TURN_XY)
    assert BAY11_TURN_XY == pytest.approx((-7.607038892747932, -16.14))
    slot_edge = graph.edge_path(BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID)
    assert slot_edge[0] == pytest.approx(BAY11_TURN_XY)
    assert slot_edge[-1] == pytest.approx(BAY11_SLOT_XY)
    assert slot_edge[0][1] == pytest.approx(slot_edge[-1][1])
    assert BAY11_ARC_RADIUS_M == 3.5

    # DEMO-05B: the entry starts along the verified w7->w8 aisle instead of
    # the old -126.7 deg chord, and the R3.5 arc is the only turn. The
    # straight->arc tangent is continuous, the path is within the vehicle's
    # steering limit, and the branch's end bearing is a clear RIGHT (it is no
    # longer a near-straight corner at the junction).
    path = graph.points(["w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID])
    first_bearing = math.atan2(
        path[1][1] - path[0][1], path[1][0] - path[0][0]
    )
    aisle_bearing = graph.edge_end_bearing("w7", "w8")
    assert first_bearing == pytest.approx(aisle_bearing, abs=1e-6)
    assert math.dist(path[0], path[1]) == pytest.approx(0.491, abs=0.01)
    metrics = turn_metrics(path)
    assert metrics["min_radius_m"] == pytest.approx(3.5, abs=0.01)
    assert metrics["max_required_steer_deg"] <= 41.0
    assert metrics["kinematically_feasible"] is True
    branch_bearing = graph.edge_end_bearing("w7", BAY11_TURN_NODE_ID)
    assert abs(math.degrees(branch_bearing - aisle_bearing)) > 90.0
    footprint = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
    measured = [
        (-7.5, -19.41),
        (-6.81, -19.0),
        (-7.5, -18.57),
        (-14.5, -17.5),
        (-14.5, -18.0),
        (0.67, -19.0),
    ]
    clearance = path_clearance(
        graph.points(["w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID]),
        footprint,
        measured,
        sample_step_m=0.1,
    )["min_clearance_m"]
    assert clearance >= 0.5

    # The bay-03 goal must not be planned through the bay-11 slot and vice
    # versa; the other declared parking target is pruned from the search.
    _graph, selected = _demo05a_bay11_arbitrate("RIGHT", {"park_slot"})
    assert selected.status == RouteArbitrationStatus.SELECTED
    assert selected.selected_edge == ("w7", BAY11_TURN_NODE_ID)
    assert selected.route_node_ids[-1] == BAY11_SLOT_NODE_ID
    _graph, bay03 = _demo03_arbitrate({("w6", "w7")})
    assert bay03.selected_edge == ("w6", BYPASS_NODE_IDS[0])

    # Without the pruning the undirected graph offers a long loop through
    # bay 03 and the smaller RIGHT turn wins, sending the car toward bay 03.
    _graph, unpruned = _demo05a_bay11_arbitrate("RIGHT", None)
    assert unpruned.status == RouteArbitrationStatus.SELECTED
    assert unpruned.selected_edge == ("w7", "w8")

    # The branch node is now the arc exit inside bay 11, far from both the
    # w7 and w8 decision poses, so localization stays unambiguous.
    assert math.dist(BAY11_TURN_XY, (-4.166, -13.501)) > 2.0
    assert math.dist(BAY11_TURN_XY, (-4.285, -11.064)) > 2.0


def test_astar_prunes_a_different_parking_target_node() -> None:
    graph = underground_carpark_parking_graph()
    assert graph.astar(
        "w4", BAY11_SLOT_NODE_ID, excluded_nodes={"park_slot"}
    )[0] == ["w4", "w5", "w6", "w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID]
    assert graph.astar(
        "w4", "park_slot", excluded_nodes={BAY11_SLOT_NODE_ID}
    )[0] == ["w4", "w5", "w6", "w7", "w8", "park_entry", "park_slot"]
    assert graph.astar("w4", "park_slot", excluded_nodes={"w4"}) == (
        None,
        "excluded_node",
    )


def test_route_aware_parking_budget_covers_both_second_bypass_entries() -> None:
    from vln.carla.parking_control import parking_execution_budget

    graph = underground_carpark_parking_graph()
    for entry in (SECOND_BYPASS_LEFT_NODE_ID, SECOND_BYPASS_ENTRY_NODE_ID):
        points = graph.points(
            [BYPASS_NODE_IDS[0], entry, SECOND_BYPASS_JOIN_NODE_ID, "park_slot"]
        )
        length = cumulative_lengths(points)[-1]
        budget = parking_execution_budget(length, 0.35, 0.05, 1400, 90.0)
        assert length == pytest.approx(27.891, abs=0.01)
        assert budget["steps"] >= 1808
        assert budget["sim_seconds"] >= 90.4
