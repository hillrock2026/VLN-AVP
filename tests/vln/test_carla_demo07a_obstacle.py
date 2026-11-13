"""DEMO-07A regression: the bay-11 obstacle scenario has no safe bypass.

The calibrated graph has exactly one inbound route to bay 11:
``w7 -> bay11_turn -> bay11_slot``. The bay-03 bypasses rejoin the bay-03 arc
and cannot reach bay 11. This test pins that topology and the real cone
clearance used by the 07A safe-rejection run, so a future change cannot
silently claim a bay-11 recovery without adding and validating a new route.
"""

from __future__ import annotations

import math

import pytest

from vln.carla import Footprint, arbitrate_route, path_clearance
from vln.carla.route_arbitration import RouteArbitrationStatus
from vln.carla.underground_carpark_parking import (
    BAY11_SLOT_NODE_ID,
    BAY11_TURN_NODE_ID,
    underground_carpark_parking_graph,
)
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent

# 07A cone: static.prop.trafficcone01 at (-5.0,-14.9), z=5.9, yaw 0.
# Its measured 0.478 m half-extents give these world XY corners.
CONE_CORNERS = (
    (-5.478, -15.378),
    (-5.478, -14.422),
    (-4.522, -15.378),
    (-4.522, -14.422),
)


def _bay11_path():
    graph = underground_carpark_parking_graph()
    return graph.points(
        ["w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID]
    )


def test_demo07a_cone_blocks_the_only_bay11_entry() -> None:
    footprint = Footprint(half_length=2.503, half_width=0.94, front_margin=0.3)
    clearance = path_clearance(
        _bay11_path(),
        footprint,
        CONE_CORNERS,
        sample_step_m=0.1,
    )["min_clearance_m"]
    # The runtime guard is 0.2 m; a real cone on the centreline must be below
    # it, otherwise the stop would not be attributable to this obstacle.
    assert clearance < 0.2


def test_demo07a_blocked_entry_leaves_no_bay11_route() -> None:
    graph = underground_carpark_parking_graph()
    blocked = {("w7", BAY11_TURN_NODE_ID)}
    for start in ("w7", "w6", "bypass_r1", "bypass2_left", "park_join2"):
        path, status = graph.astar(
            start,
            BAY11_SLOT_NODE_ID,
            excluded_edges=blocked,
        )
        assert path is None, (start, path)
        assert status is not None


def test_demo07a_blocked_entry_arbitration_refuses() -> None:
    graph = underground_carpark_parking_graph()
    pose = VehiclePose(x=-4.285, y=-11.064, heading=math.radians(-66.269))
    directive = NavigationDirective(
        direction="RIGHT",
        position="RIGHT",
        identified_as="B1",
        evidence="B1 sign visible on the right",
    )
    intent = to_agent_intent(directive, pose=pose, intent_id="demo07a")
    result = arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=BAY11_SLOT_NODE_ID,
        expected_node_id="w7",
        excluded_nodes={"park_slot"},
        blocked_edges={("w7", BAY11_TURN_NODE_ID)},
        invert_turn_direction=False,
    )
    assert result.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    blocked = [
        candidate
        for candidate in result.candidates
        if candidate.to_node_id == BAY11_TURN_NODE_ID
    ]
    assert blocked
    assert blocked[0].blocked is True
    assert blocked[0].matches_direction is False
