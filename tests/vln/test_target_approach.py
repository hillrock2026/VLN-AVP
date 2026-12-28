"""Offline tests for the bound-bay approach area and independent verdict.

Module under test: :mod:`vln.carla.target_approach`.
"""

from __future__ import annotations

import math
import sys

import pytest

from vln.carla.goal import GoalSpec, evaluate_goal
from vln.carla.parking_verdict import PARKING_SLOT_NODE_ID
from vln.carla.underground_carpark_parking import (
    BAY11_SLOT_NODE_ID,
    underground_carpark_parking_graph,
)
from vln.carla.target_approach import (
    APPROACH_NODE_BY_SLOT,
    approach_node_for_slot,
    evaluate_target_approach,
)
from vln.nav import VehiclePose
from vln.nav.target_binding import BindingArtifact


def _binding(status: str = "bound", bay_id: str = "bay03", slot: str = "park_slot"):
    return BindingArtifact(
        status=status,
        instruction="请将车辆停入左侧靠近出口的空闲车位",
        bay_id=bay_id,
        slot_node_id=slot,
        round_index=0,
        selected_label="B",
        reason="unique",
    )


def _goal_ok(
    node_id: str = "park_entry",
    *,
    x: float = -4.0,
    y: float = -17.74,
    pose_x: float | None = None,
    pose_y: float | None = None,
):
    spec = GoalSpec(
        node_id=node_id,
        x=x,
        y=y,
        heading_rad=-math.pi / 2.0,
        distance_tolerance_m=1.5,
        heading_tolerance_rad=math.radians(30.0),
        stop_speed_mps=0.25,
    )
    return evaluate_goal(
        spec,
        VehiclePose(
            x=x if pose_x is None else pose_x,
            y=y if pose_y is None else pose_y,
            heading=-math.pi / 2.0,
        ),
        speed_mps=0.0,
        stopped=True,
    )


def test_approach_nodes_are_real_graph_predecessors() -> None:
    graph = underground_carpark_parking_graph()
    assert approach_node_for_slot(PARKING_SLOT_NODE_ID) == "park_entry"
    assert approach_node_for_slot(BAY11_SLOT_NODE_ID) == "bay11_turn"
    for slot, approach in APPROACH_NODE_BY_SLOT.items():
        predecessors = {name for name, _ in graph.predecessors(slot)}
        assert approach in predecessors
        assert approach != slot
        assert graph.has_node(approach)
    with pytest.raises(KeyError):
        approach_node_for_slot("unknown_slot")
    with pytest.raises(ValueError):
        approach_node_for_slot("")


def test_valid_real_stop_is_accepted() -> None:
    verdict = evaluate_target_approach(
        task_id="cap07b-01",
        binding=_binding(),
        approach_node_id="park_entry",
        goal_evaluation=_goal_ok(),
        collision_count=0,
        kernel_execution_status="completed",
    )
    assert verdict.ok
    assert verdict.target_id == "bay03"
    assert verdict.bay_id == "bay03"
    assert verdict.slot_node_id == "park_slot"
    assert verdict.reasons == ()
    meta = verdict.to_metadata()
    assert meta["goal"]["ok"] is True
    assert meta["approach_node_id"] == "park_entry"


def test_target_identity_change_is_refused() -> None:
    verdict = evaluate_target_approach(
        task_id="cap07b-01",
        binding=_binding(),
        approach_node_id="park_entry",
        goal_evaluation=_goal_ok(),
        target_id="bay11",
    )
    assert not verdict.ok
    assert "target_id_changed_without_evidence" in verdict.reasons


def test_goal_failure_and_collision_are_refused() -> None:
    far_goal = evaluate_target_approach(
        task_id="cap07b-01",
        binding=_binding(),
        approach_node_id="park_entry",
        goal_evaluation=_goal_ok(pose_y=-10.0),
    )
    assert not far_goal.ok
    assert any(reason.startswith("approach_distance") for reason in far_goal.reasons)

    collision = evaluate_target_approach(
        task_id="cap07b-01",
        binding=_binding(),
        approach_node_id="park_entry",
        goal_evaluation=_goal_ok(),
        collision_count=1,
    )
    assert not collision.ok
    assert "collision_count=1" in collision.reasons


def test_kernel_status_is_checked() -> None:
    verdict = evaluate_target_approach(
        task_id="cap07b-01",
        binding=_binding(),
        approach_node_id="park_entry",
        goal_evaluation=_goal_ok(),
        kernel_execution_status="failed",
    )
    assert not verdict.ok
    assert "kernel_execution_status=failed" in verdict.reasons


def test_non_bound_binding_and_wrong_approach_are_refused() -> None:
    with pytest.raises(ValueError):
        evaluate_target_approach(
            task_id="cap07b-01",
            binding=_binding(status="invalidated"),
            approach_node_id="park_entry",
            goal_evaluation=_goal_ok(),
        )
    with pytest.raises(ValueError):
        evaluate_target_approach(
            task_id="cap07b-01",
            binding=_binding(),
            approach_node_id="bay11_turn",
            goal_evaluation=_goal_ok(node_id="bay11_turn", x=-7.61, y=-16.14),
        )


def test_dynamic_slot_resolves_registered_profile_approach_node() -> None:
    from vln.carla import parking_entities, target_profiles

    bay_id = "dyn-test-approach-bay"
    slot_node_id = "dyn-test-approach-bay_slot"
    mouth_node_id = f"{slot_node_id}_mouth"
    entity = parking_entities.BayEntity(
        bay_id,
        slot_node_id,
        polygon=((0.0, 0.0), (2.6, 0.0), (2.6, 5.6), (0.0, 5.6)),
        center=(1.3, 2.8),
    )
    profile = target_profiles.ParkingTargetProfile(
        bay_id=bay_id,
        slot_node_id=slot_node_id,
        approach_node_id=mouth_node_id,
        bay_polygon=entity.polygon,
        bay_center=entity.center,
        slot_pose=(1.3, 2.8, 0.0),
        entry_xy=(1.3, -1.2),
        arc_radius_m=3.6,
        alignment_target=lambda **_: None,
        entry_route=lambda **_: None,
    )
    previous_entities = parking_entities.BAY_ENTITIES
    previous_by_id = dict(parking_entities._BY_ID)
    previous_by_slot = dict(parking_entities._BY_SLOT)
    previous_profiles = dict(target_profiles.PARKING_TARGET_PROFILES)
    try:
        parking_entities.register_dynamic_bay_entity(entity)
        # The dyn slot has no static graph node, so before its measured
        # profile is registered the lookup must still fail closed.
        with pytest.raises(KeyError):
            approach_node_for_slot(slot_node_id)
        target_profiles.PARKING_TARGET_PROFILES[(bay_id, slot_node_id)] = profile
        assert approach_node_for_slot(slot_node_id) == mouth_node_id
        # Static slots are untouched by the dynamic fallback.
        assert approach_node_for_slot(PARKING_SLOT_NODE_ID) == "park_entry"
    finally:
        # register_dynamic_bay_entity rebinds BAY_ENTITIES in every module
        # holding the old tuple; the full snapshot/restore dance from
        # test_cap17_wp2_dynamic_target_bridge.py prevents cross-file leaks.
        parking_entities.BAY_ENTITIES = previous_entities
        parking_entities._BY_ID.clear()
        parking_entities._BY_ID.update(previous_by_id)
        parking_entities._BY_SLOT.clear()
        parking_entities._BY_SLOT.update(previous_by_slot)
        for module in list(sys.modules.values()):
            if module is not None and module.__dict__.get("BAY_ENTITIES") is not None:
                try:
                    module.BAY_ENTITIES = previous_entities
                except Exception:
                    pass
        target_profiles.PARKING_TARGET_PROFILES.clear()
        target_profiles.PARKING_TARGET_PROFILES.update(previous_profiles)
