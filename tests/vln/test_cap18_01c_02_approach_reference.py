"""CAP-18.01C-02: one approach-terminal reference for precheck and executor.

The bay-11 defect was a contract mismatch, not a tuning problem: the
pre-session planner measured endpoints against the Alignment entry point
(``BAY11_ARC_START_XY``) while the real executor stopped against the
``bay11_turn`` graph node 5.26 m away. These tests use the production
resolver, planner, candidate generator and execution-boundary validator; no
geometry or policy is simulated.
"""

from __future__ import annotations

import dataclasses
import json
import math

import pytest

from vln.carla.alignment_scene import bay03_alignment_target, bay11_alignment_target
from vln.carla.approach_endpoint_execution import (
    ApproachExecutionTarget,
    ApproachTerminalError,
    TerminalFailureCode,
    load_approach_endpoint_plan,
    plan_approach_terminal,
)
from vln.carla.approach_feasibility import (
    APPROACH_AREA_RADIUS_M,
    ApproachEndpoint,
    ApproachPlanStatus,
    ApproachReferenceError,
    evaluate_approach_endpoint,
    generate_approach_endpoints,
    plan_approach_endpoint,
    predict_alignment,
    resolve_approach_terminal_reference,
)
from vln.carla.underground_carpark_parking import (
    BAY11_ARC_START_XY,
    BAY11_TURN_NODE_ID,
    BAY11_TURN_XY,
    PARKING_ENTRY_XY,
    UNDERGROUND_CARPARK_NODES,
    underground_carpark_parking_graph,
)


def _bay11_target():
    return bay11_alignment_target(task_id="cap18-01c-02-bay11")


def _bay03_target():
    return bay03_alignment_target(task_id="cap18-01c-02-bay03")


def _bay11_axis():
    w7 = UNDERGROUND_CARPARK_NODES["w7"]
    dx = BAY11_TURN_XY[0] - w7.x
    dy = BAY11_TURN_XY[1] - w7.y
    length = math.hypot(dx, dy)
    unit = (dx / length, dy / length)
    return w7, unit, math.atan2(unit[1], unit[0])


def _bay11_route_and_near_endpoint(distance_before_turn_m: float = 1.0):
    w7, unit, heading = _bay11_axis()
    route = (
        (w7.x - unit[0] * 3.0, w7.y - unit[1] * 3.0),
        (w7.x, w7.y),
        BAY11_TURN_XY,
    )
    near = (
        BAY11_TURN_XY[0] - unit[0] * distance_before_turn_m,
        BAY11_TURN_XY[1] - unit[1] * distance_before_turn_m,
    )
    return route, heading, near


def _endpoint(x: float, y: float, yaw_rad: float, endpoint_id: str) -> ApproachEndpoint:
    return ApproachEndpoint(
        endpoint_id=endpoint_id,
        x=x,
        y=y,
        yaw_rad=yaw_rad,
        standoff_m=0.0,
        lateral_m=0.0,
        source="cap18-01c-02-test",
    )


def _terminal_reason(evaluation_or_prediction):
    return [
        reason
        for reason in evaluation_or_prediction.reasons
        if reason.startswith("approach_area_distance:")
    ]


def test_bay11_envelope_lives_in_the_measured_staging_terminal_area():
    """The graph node stays the identity; the terminal area is the staging pose.

    ``bay11_turn`` is the Entry arc exit 5.26 m past the measured staging line.
    Measuring the Approach area against it rejected every Alignment-receivable
    endpoint; the node is still the route identity, but the terminal area is
    the target's own measured staging reference.
    """

    target = _bay11_target()
    reference = resolve_approach_terminal_reference(target)
    assert reference.approach_node_id == BAY11_TURN_NODE_ID
    assert reference.approach_node_xy == pytest.approx(BAY11_TURN_XY)
    assert reference.terminal_xy == pytest.approx(target.reference_xy)
    assert reference.terminal_source

    endpoints = generate_approach_endpoints(target)
    assert len(endpoints) == 15
    for endpoint in endpoints:
        # The Alignment admission envelope is centred on the staging area.
        assert math.hypot(
            endpoint.x - target.reference_xy[0],
            endpoint.y - target.reference_xy[1],
        ) <= APPROACH_AREA_RADIUS_M + 1e-9
        assert endpoint.approach_node_distance_m is not None
        assert endpoint.approach_node_distance_m <= APPROACH_AREA_RADIUS_M + 1e-9
        evaluation = evaluate_approach_endpoint(
            endpoint, target=target, task_id="cap18-01c-02-bay11"
        )
        assert evaluation.ok, evaluation.reasons

    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-bay11", target=target
    )
    assert plan.status == ApproachPlanStatus.SELECTED
    assert plan.selected is not None
    assert plan.terminal_reference is not None
    assert plan.terminal_reference.approach_node_id == BAY11_TURN_NODE_ID
    # The old failure measured this 6.3 m node distance as the terminal area;
    # it is still recorded, but it no longer decides reachability.
    assert math.hypot(
        plan.selected.endpoint.x - BAY11_TURN_XY[0],
        plan.selected.endpoint.y - BAY11_TURN_XY[1],
    ) > APPROACH_AREA_RADIUS_M


def test_bay11_terminal_area_is_the_staging_reference_not_the_entry_arc():
    target = _bay11_target()
    reference = resolve_approach_terminal_reference(target)
    _, heading, _near = _bay11_route_and_near_endpoint(1.0)

    staging_prediction = predict_alignment(
        _endpoint(
            target.reference_xy[0],
            target.reference_xy[1],
            target.reference_heading_rad,
            "staging",
        ),
        target=target,
        terminal_reference=reference,
    )
    node_prediction = predict_alignment(
        _endpoint(
            BAY11_TURN_XY[0],
            BAY11_TURN_XY[1],
            target.reference_heading_rad,
            "turn_node",
        ),
        target=target,
        terminal_reference=reference,
    )

    assert not _terminal_reason(staging_prediction)
    assert _terminal_reason(node_prediction)
    assert "approach_area_distance:" in _terminal_reason(node_prediction)[0]


def test_precheck_and_executor_share_the_same_terminal_area_result():
    target = _bay11_target()
    reference = resolve_approach_terminal_reference(target)
    graph = underground_carpark_parking_graph()
    path, status = graph.astar("w4", BAY11_TURN_NODE_ID)
    assert path is not None, status
    route = tuple(graph.points(path))

    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-route", target=target, route_points=route
    )
    assert plan.status == ApproachPlanStatus.SELECTED
    selected = plan.selected
    assert selected is not None
    assert selected.metrics["endpoint_reachable"] is True
    assert not _terminal_reason(selected)

    execution_target = ApproachExecutionTarget(
        endpoint_id=selected.endpoint.endpoint_id,
        x=selected.endpoint.x,
        y=selected.endpoint.y,
        yaw_rad=selected.endpoint.yaw_rad,
        source="cap18-01c-02-test",
        approach_node_id=BAY11_TURN_NODE_ID,
        approach_node_xy=BAY11_TURN_XY,
        approach_terminal_xy=reference.terminal_xy,
    )
    terminal = plan_approach_terminal(
        route,
        approach_node_xy=BAY11_TURN_XY,
        approach_node_id=BAY11_TURN_NODE_ID,
        target=execution_target,
    )
    assert terminal.approach_area_distance_m <= APPROACH_AREA_RADIUS_M
    assert terminal.approach_terminal_xy == pytest.approx(reference.terminal_xy)

    node_prediction = predict_alignment(
        _endpoint(
            BAY11_TURN_XY[0],
            BAY11_TURN_XY[1],
            target.reference_heading_rad,
            "turn_node",
        ),
        target=target,
        terminal_reference=reference,
    )
    assert _terminal_reason(node_prediction)

    node_target = ApproachExecutionTarget(
        endpoint_id="turn_node",
        x=BAY11_TURN_XY[0],
        y=BAY11_TURN_XY[1],
        yaw_rad=target.reference_heading_rad,
        source="cap18-01c-02-test",
        approach_node_id=BAY11_TURN_NODE_ID,
        approach_node_xy=BAY11_TURN_XY,
        approach_terminal_xy=reference.terminal_xy,
    )
    with pytest.raises(ApproachTerminalError) as raised:
        plan_approach_terminal(
            route,
            approach_node_xy=BAY11_TURN_XY,
            approach_node_id=BAY11_TURN_NODE_ID,
            target=node_target,
        )
    assert raised.value.code == TerminalFailureCode.ENDPOINT_UNREACHABLE


@pytest.mark.parametrize("missing", [None, "", "   "])
def test_missing_approach_node_id_refuses_and_never_falls_back(missing):
    target = _bay11_target()
    object.__setattr__(target, "approach_node_id", missing)

    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-missing", target=target
    )

    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert plan.terminal_reference is None
    assert plan.evaluations == ()
    assert "approach_node_id_missing" in plan.reason

    with pytest.raises(ApproachReferenceError) as raised:
        generate_approach_endpoints(target)
    assert raised.value.code == "approach_node_id_missing"


def test_unknown_approach_node_id_is_rejected():
    target = dataclasses.replace(
        _bay11_target(), approach_node_id="not_a_graph_node"
    )

    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-unknown", target=target
    )

    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert plan.evaluations == ()
    assert "approach_node_unknown" in plan.reason

    with pytest.raises(ApproachReferenceError) as raised:
        resolve_approach_terminal_reference(target)
    assert raised.value.code == "approach_node_unknown"


def test_conflicting_approach_node_is_rejected_with_explicit_code():
    conflicting_slot_node = dataclasses.replace(
        _bay11_target(), approach_node_id="park_entry"
    )
    with pytest.raises(ApproachReferenceError) as raised:
        resolve_approach_terminal_reference(conflicting_slot_node)
    assert raised.value.code == "approach_node_conflict"

    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-conflict", target=conflicting_slot_node
    )
    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert plan.evaluations == ()
    assert "approach_node_conflict" in plan.reason

    conflicting_xy = dataclasses.replace(
        _bay11_target(), approach_node_xy=(0.0, 0.0)
    )
    with pytest.raises(ApproachReferenceError) as raised_xy:
        resolve_approach_terminal_reference(conflicting_xy)
    assert raised_xy.value.code == "approach_node_conflict"


def test_bay03_reference_and_alignment_behaviour_are_unchanged():
    target = _bay03_target()
    reference = resolve_approach_terminal_reference(target)

    assert reference.approach_node_id == "park_entry"
    assert reference.approach_node_xy == pytest.approx(PARKING_ENTRY_XY)
    assert reference.entry_xy == pytest.approx(PARKING_ENTRY_XY)
    assert reference.terminal_xy == pytest.approx(target.reference_xy)

    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-bay03", target=target
    )
    assert plan.status == ApproachPlanStatus.SELECTED
    assert plan.selected is not None
    assert plan.selected.endpoint.endpoint_id == "staging_s0.550_l+0.000"
    assert plan.selected.metrics["entry_required_steer_deg"] == pytest.approx(
        40.121
    )
    metadata = plan.to_metadata()
    assert metadata["approach_reference"]["approach_node_id"] == "park_entry"
    assert metadata["approach_reference"]["approach_node_xy"] == pytest.approx(
        list(PARKING_ENTRY_XY)
    )


def test_fixed_trajectory_mode_disables_only_the_terminal_area_gate():
    """Joint/fixed-trajectory scenes stop at the evaluated pose, not the area."""

    target = _bay11_target()
    reference = resolve_approach_terminal_reference(target)
    # A pose at the graph node is outside the measured staging terminal area;
    # the node gate is the only check that distinguishes the two modes.
    endpoint = _endpoint(
        BAY11_TURN_XY[0],
        BAY11_TURN_XY[1],
        target.reference_heading_rad,
        "outside_staging",
    )

    standard = evaluate_approach_endpoint(
        endpoint,
        target=target,
        task_id="cap18-01c-02-standard",
        terminal_reference=reference,
    )
    fixed_trajectory = evaluate_approach_endpoint(
        endpoint,
        target=target,
        task_id="cap18-01c-02-joint-mode",
        terminal_reference=reference,
        enforce_approach_area=False,
    )

    assert not standard.ok
    assert _terminal_reason(standard)
    assert standard.metrics["approach_area_enforced"] is True
    # Alignment/Entry constraints are unchanged in fixed-trajectory mode; only
    # the endpoint-plan executor's terminal-area gate is not applicable there.
    assert fixed_trajectory.metrics["approach_area_enforced"] is False
    assert plan_approach_endpoint(
        task_id="cap18-01c-02-standard", target=target
    ).status == ApproachPlanStatus.SELECTED


def test_execution_boundary_refuses_reference_conflict_and_legacy_plan(tmp_path):
    target = _bay03_target()
    plan = plan_approach_endpoint(
        task_id="cap18-01c-02-loader", target=target
    )
    assert plan.status == ApproachPlanStatus.SELECTED
    path = tmp_path / "approach_endpoint_plan.json"
    path.write_text(json.dumps(plan.to_metadata()), encoding="utf-8")

    loaded = load_approach_endpoint_plan(
        path,
        expected_approach_node_id="park_entry",
        expected_approach_node_xy=PARKING_ENTRY_XY,
    )
    assert loaded.approach_node_id == "park_entry"
    assert loaded.approach_node_xy == pytest.approx(PARKING_ENTRY_XY)

    with pytest.raises(ApproachTerminalError) as wrong_node:
        load_approach_endpoint_plan(
            path,
            expected_approach_node_id=BAY11_TURN_NODE_ID,
            expected_approach_node_xy=BAY11_TURN_XY,
        )
    assert wrong_node.value.code == TerminalFailureCode.APPROACH_REFERENCE_CONFLICT

    legacy = plan.to_metadata()
    legacy.pop("approach_reference")
    legacy_path = tmp_path / "legacy_plan.json"
    legacy_path.write_text(json.dumps(legacy), encoding="utf-8")
    with pytest.raises(ApproachTerminalError) as missing_reference:
        load_approach_endpoint_plan(
            legacy_path,
            expected_approach_node_id="park_entry",
            expected_approach_node_xy=PARKING_ENTRY_XY,
        )
    assert (
        missing_reference.value.code
        == TerminalFailureCode.APPROACH_REFERENCE_CONFLICT
    )