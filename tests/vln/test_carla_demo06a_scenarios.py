"""DEMO-06A scenario-matrix regression: routes and target identities.

The real 06A runs use four feasible start/goal combinations:

* w4 -> bay 03, w6 -> bay 03
* w4 -> bay 11, w6 -> bay 11

Only the two calibrated parking targets (bay03 / bay11) are declared in the
source; a third target would need a new measured polygon and is intentionally
not invented here. These tests pin the topological routes and the independent
target identity used by the real runs.
"""

from __future__ import annotations

import math

import pytest

from vln.carla import arbitrate_route
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_ID,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_ID,
    BAY11_POLYGON,
    BAY11_SLOT_NODE_ID,
    PARKING_SLOT_HEADING_RAD,
    PARKING_SLOT_NODE_ID,
    evaluate_parking_verdict,
)
from vln.carla.route_arbitration import RouteArbitrationStatus
from vln.carla.underground_carpark_parking import (
    BAY11_TURN_NODE_ID,
    underground_carpark_parking_graph,
)
from vln.nav import NavigationDirective, VehiclePose, to_agent_intent


@pytest.mark.parametrize(
    "start,goal,expected",
    [
        (
            "w4",
            "park_slot",
            ["w4", "w5", "w6", "w7", "w8", "park_entry", "park_slot"],
        ),
        (
            "w6",
            "park_slot",
            ["w6", "w7", "w8", "park_entry", "park_slot"],
        ),
        (
            "w4",
            BAY11_SLOT_NODE_ID,
            ["w4", "w5", "w6", "w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID],
        ),
        (
            "w6",
            BAY11_SLOT_NODE_ID,
            ["w6", "w7", BAY11_TURN_NODE_ID, BAY11_SLOT_NODE_ID],
        ),
    ],
)
def test_demo06a_matrix_routes(start, goal, expected) -> None:
    graph = underground_carpark_parking_graph()
    path, status = graph.astar(start, goal)
    assert status is None
    assert path == expected
    assert path[-1] == goal


def _arbitrate(direction: str):
    graph = underground_carpark_parking_graph()
    pose = VehiclePose(x=-7.599, y=-7.6, heading=0.0)
    directive = NavigationDirective(
        direction=direction,
        position=direction,
        identified_as="B1",
        evidence="B1 sign visible",
    )
    intent = to_agent_intent(directive, pose=pose, intent_id="demo06a")
    return graph, arbitrate_route(
        graph,
        pose,
        directive,
        intent=intent,
        goal_node_id=BAY11_SLOT_NODE_ID,
        expected_node_id="w4",
        excluded_nodes={"park_slot"},
        invert_turn_direction=False,
    )


def test_demo06a_w4_yaw0_left_conflict_triggers_redecision_path() -> None:
    # The real D/D2 run's first model answer at yaw 0 was LEFT; w4 -> w5 is
    # RIGHT and w4 -> w3 cannot reach bay 11, so the correct automatic outcome
    # is no_compatible_route (the caller may then re-decide once).
    _graph, left = _arbitrate("LEFT")
    assert left.status == RouteArbitrationStatus.NO_COMPATIBLE_ROUTE
    _graph, right = _arbitrate("RIGHT")
    assert right.status == RouteArbitrationStatus.SELECTED
    assert right.selected_edge == ("w4", "w5")
    assert right.route_node_ids[-1] == BAY11_SLOT_NODE_ID


@pytest.mark.parametrize(
    "node_id,bay_id,center,polygon",
    [
        (PARKING_SLOT_NODE_ID, BAY03_ID, BAY03_CENTER, BAY03_POLYGON),
        (BAY11_SLOT_NODE_ID, BAY11_ID, BAY11_CENTER, BAY11_POLYGON),
    ],
)
def test_demo06a_each_target_identity_passes_at_its_own_center(
    node_id, bay_id, center, polygon
) -> None:
    verdict = evaluate_parking_verdict(
        target_node_id=node_id,
        target_bay_id=bay_id,
        x=center[0],
        y=center[1],
        yaw_rad=PARKING_SLOT_HEADING_RAD,
        speed_mps=0.0,
        stop_stable=True,
        stable_position_drift_m=0.0,
        collision_count=0,
        safety_stop_reason="success",
        kernel_execution_status="completed",
        slot_node_id=node_id,
        bay_id=bay_id,
        bay_polygon=polygon,
        bay_center=center,
    )
    assert verdict.ok is True
    assert verdict.checks["target_identity"] is True
    assert verdict.bay_id == bay_id
    assert verdict.bay_center == center
