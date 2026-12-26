"""CAP-12-02-03: unforced Entry-feasible Approach endpoint closure.

These tests exercise the production selection and execution-target chain:
measured bay-03 staging geometry, the production Entry route audit, the
production endpoint plan loader and the production terminal route builder.

No CARLA, no model and no geometry mocks are used. They prove that the normal
(non-override) path selects an Entry-feasible endpoint and hands exactly that
pose to the execution contract, and that a forced validation endpoint can
never be read as a feasible plan.
"""

from __future__ import annotations

import json
import math

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import (
    ApproachEndpoint,
    ApproachPlanStatus,
    endpoint_from_pose,
    evaluate_approach_endpoint,
    forced_approach_plan_metadata,
    generate_approach_endpoints,
    plan_approach_endpoint,
)
from vln.carla.approach_endpoint_execution import (
    ApproachTerminalError,
    TerminalFailureCode,
    load_approach_endpoint_plan,
    plan_approach_terminal,
    terminal_pose_errors,
    terminal_pose_reached,
)
from vln.carla.parking_control import build_forward_right_arc
from vln.carla.underground_carpark_parking import (
    PARKING_ARC_RADIUS_M,
    PARKING_ENTRY_XY,
    PARKING_SLOT_XY,
)
from vln.carla.waypoints import UNDERGROUND_CARPARK_NODES

W7_ROUTE = (
    (UNDERGROUND_CARPARK_NODES["w7"].x, UNDERGROUND_CARPARK_NODES["w7"].y),
    (UNDERGROUND_CARPARK_NODES["w8"].x, UNDERGROUND_CARPARK_NODES["w8"].y),
    (-4.0, -17.74),
)
PARK_ENTRY = (-4.0, -17.74)
TASK_ID = "cap12-02-03-unforced"


def _target(obstacle_points=()):
    return bay03_alignment_target(
        task_id=TASK_ID, obstacle_points=obstacle_points
    )


def _staging_endpoint(lateral, standoff=0.55, endpoint_id=None):
    target = _target()
    return ApproachEndpoint(
        endpoint_id=endpoint_id or f"l{lateral:+.3f}",
        x=target.entry_xy[0] + lateral,
        y=target.entry_xy[1] + standoff,
        yaw_rad=target.reference_heading_rad,
        standoff_m=standoff,
        lateral_m=lateral,
    )


def _plan(target=None, endpoints=None, max_alignment_rounds=4):
    return plan_approach_endpoint(
        task_id=TASK_ID,
        target=target or _target(),
        endpoints=endpoints,
        max_alignment_rounds=max_alignment_rounds,
    )


def test_unforced_plan_selects_an_entry_feasible_endpoint():
    plan = _plan()

    assert plan.status == ApproachPlanStatus.SELECTED
    selected = plan.selected
    assert selected is not None and selected.ok
    assert selected.endpoint.endpoint_id == "staging_s0.550_l+0.000"
    assert selected.alignment_status == "ALREADY_ALIGNED"
    # Both the endpoint itself and the predicted Entry start pass.
    assert selected.metrics["entry_required_steer_deg"] == pytest.approx(40.121)
    assert selected.metrics["entry_steer_margin_deg"] == pytest.approx(4.879)
    assert (
        selected.metrics["endpoint_entry_required_steer_deg"]
        == pytest.approx(40.121)
    )
    assert selected.metrics["endpoint_entry_audit_ok"] is True
    assert selected.metrics["endpoint_entry_required_steer_deg"] <= 45.0


def test_unforced_plan_declares_non_forced_mode():
    metadata = _plan().to_metadata()

    assert metadata["ok"] is True
    assert metadata["forced"] is False
    assert metadata["validation_override"] is False
    assert "forced_infeasible" not in metadata
    assert metadata["selected"]["endpoint"]["endpoint_id"] != "validation_override"


def test_selected_endpoint_is_exactly_the_execution_target(tmp_path):
    plan = _plan()
    selected = plan.selected.endpoint
    path = tmp_path / "approach_endpoint_plan.json"
    path.write_text(json.dumps(plan.to_metadata()), encoding="utf-8")

    execution_target = load_approach_endpoint_plan(path)

    assert execution_target.endpoint_id == selected.endpoint_id
    assert execution_target.x == pytest.approx(selected.x)
    assert execution_target.y == pytest.approx(selected.y)
    assert execution_target.yaw_rad == pytest.approx(selected.yaw_rad)

    terminal = plan_approach_terminal(
        W7_ROUTE, approach_node_xy=PARK_ENTRY, target=execution_target
    )
    assert terminal.target_pose == pytest.approx(
        (selected.x, selected.y, selected.yaw_rad)
    )
    assert terminal.route_points[-1] == pytest.approx((selected.x, selected.y))
    final_heading = math.atan2(
        terminal.route_points[-1][1] - terminal.route_points[-2][1],
        terminal.route_points[-1][0] - terminal.route_points[-2][0],
    )
    assert final_heading == pytest.approx(selected.yaw_rad)

    errors = terminal_pose_errors(
        terminal.target_pose[0],
        terminal.target_pose[1],
        terminal.target_pose[2],
        execution_target,
    )
    assert errors["position_error_m"] == 0.0
    assert errors["heading_error_deg"] == 0.0
    assert terminal_pose_reached(
        errors, position_tolerance_m=0.10, heading_tolerance_deg=1.5
    )


def test_steering_infeasible_candidate_is_not_selected():
    endpoints = (
        _staging_endpoint(0.15, endpoint_id="east_edge"),
        _staging_endpoint(0.0, endpoint_id="reference"),
        _staging_endpoint(-0.075, endpoint_id="west_inside"),
    )

    plan = _plan(endpoints=endpoints)

    assert plan.status == ApproachPlanStatus.SELECTED
    assert plan.selected.endpoint.endpoint_id == "reference"
    by_id = {item.endpoint.endpoint_id: item for item in plan.evaluations}
    assert by_id["east_edge"].ok is False
    assert by_id["west_inside"].ok is False
    assert any(
        "required_steer_exceeds_limit" in reason
        for reason in by_id["east_edge"].reasons
    )
    assert any(
        "required_steer_exceeds_limit" in reason
        for reason in by_id["west_inside"].reasons
    )


def test_colliding_candidate_is_not_selected():
    arc = build_forward_right_arc(
        PARKING_ENTRY_XY[0],
        PARKING_ENTRY_XY[1],
        PARKING_ARC_RADIUS_M,
        final_x=PARKING_SLOT_XY[0],
    )
    target = _target(obstacle_points=(arc[20],))

    plan = _plan(target=target, endpoints=(_staging_endpoint(0.0),))

    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert all(not item.ok for item in plan.evaluations)
    assert any(
        reason.startswith("entry:obstacle_clearance_at_s=")
        for item in plan.evaluations
        for reason in item.reasons
    )


def test_multi_candidate_selection_uses_only_hard_feasible_candidates():
    target = _target()
    plan = _plan(target=target, endpoints=generate_approach_endpoints(target))

    assert plan.status == ApproachPlanStatus.SELECTED
    assert plan.selected.endpoint.endpoint_id == "staging_s0.550_l+0.000"
    assert plan.selected.ok
    assert all(
        plan.selected is not item for item in plan.evaluations if not item.ok
    )
    # The exact count is a property of the measured Acceptance envelope, not a
    # policy; the selected endpoint and the hard-filter contract are what this
    # test protects. CAP-18.02-03 measures the terminal area at the measured
    # staging reference, which admits one more on-envelope pose.
    assert sum(1 for item in plan.evaluations if item.ok) >= 4


def test_all_candidates_infeasible_refuses_before_any_execution_target(tmp_path):
    endpoints = (
        _staging_endpoint(0.15, endpoint_id="east_edge"),
        _staging_endpoint(-0.15, endpoint_id="west_edge"),
        _staging_endpoint(-0.075, endpoint_id="west_inside"),
    )

    plan = _plan(endpoints=endpoints)
    metadata = plan.to_metadata()

    assert plan.status == ApproachPlanStatus.NO_FEASIBLE_ENDPOINT
    assert plan.selected is None
    assert metadata["ok"] is False
    assert metadata["forced"] is False
    assert metadata["selected"] is None
    assert "no feasible approach endpoint" in metadata["reason"]

    # The production loader is the pre-motion boundary: a non-selected plan
    # yields no execution target, so no AgentIntent/Kernel motion can follow.
    path = tmp_path / "approach_endpoint_plan.json"
    path.write_text(json.dumps(metadata), encoding="utf-8")
    with pytest.raises(ApproachTerminalError) as error:
        load_approach_endpoint_plan(path)
    assert error.value.code == TerminalFailureCode.NO_FEASIBLE_ENDPOINT


def test_endpoint_pose_is_a_hard_gate_for_corrective_candidates():
    target = _target()
    endpoint = endpoint_from_pose(
        target=target,
        x=-3.9008,
        y=-17.1958,
        yaw_rad=math.radians(-86.5541),
    )

    evaluation = evaluate_approach_endpoint(
        endpoint, target=target, task_id=TASK_ID
    )

    assert not evaluation.ok
    assert evaluation.alignment_status == "CORRECTIVE_PHASE"
    assert evaluation.metrics["entry_required_steer_deg"] == pytest.approx(40.121)
    assert evaluation.metrics["endpoint_entry_required_steer_deg"] == pytest.approx(
        53.256, abs=0.01
    )
    assert evaluation.metrics["endpoint_entry_audit_ok"] is False
    assert any(
        reason.startswith("endpoint_entry:required_steer_exceeds_limit:")
        for reason in evaluation.reasons
    )


def test_forced_validation_endpoint_never_claims_feasibility(tmp_path):
    target = _target()
    evaluation = evaluate_approach_endpoint(
        endpoint_from_pose(
            target=target,
            x=-3.93,
            y=-17.25,
            yaw_rad=math.radians(-89.0),
            endpoint_id="validation_override",
            source="validation_only_forced_endpoint",
        ),
        target=target,
        task_id=TASK_ID,
    )
    assert not evaluation.ok

    metadata = forced_approach_plan_metadata(evaluation)

    assert metadata["status"] == ApproachPlanStatus.SELECTED
    assert metadata["ok"] is False
    assert metadata["forced"] is True
    assert metadata["forced_infeasible"] is True
    assert metadata["validation_override"] is True
    assert metadata["feasible_count"] == 0

    # The forced endpoint is still consumable by the controlled execution
    # path, but its pose round-trips unchanged and its infeasibility stays on
    # the plan record.
    path = tmp_path / "forced_plan.json"
    path.write_text(json.dumps(metadata), encoding="utf-8")
    execution_target = load_approach_endpoint_plan(path)
    assert execution_target.endpoint_id == "validation_override"
    assert execution_target.x == pytest.approx(-3.93)
    assert execution_target.y == pytest.approx(-17.25)
    assert execution_target.yaw_rad == pytest.approx(math.radians(-89.0))
