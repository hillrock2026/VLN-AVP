"""CAP-SIM-LOOP-13-C1-R3 WP2: joint Alignment-Entry terminal planning."""

from __future__ import annotations

import math
from types import SimpleNamespace

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    DIRECTIONAL_EVIDENCE_SCHEMA,
    DirectionalSteeringEvidence,
    EVIDENCE_QUALITY_REAL,
)
from vln.carla.joint_terminal_planning import (
    JOINT_TERMINAL_PLAN_SCHEMA,
    JointTerminalSearchSpec,
    generate_joint_terminal_poses,
    maneuver_directional_demand,
    plan_joint_terminal,
    relocate_alignment_target,
)
from vln.carla.production_reposition import _goal_metadata


def _evidence():
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("synthetic",),
        quality=EVIDENCE_QUALITY_REAL,
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.1, 0.2),
        sample_count=290,
        high_command_sample_count=290,
        response_ratio_low=0.8463,
        response_ratio_median=0.95,
        response_ratio_high=1.05,
        max_observed_command=0.9,
        notes="",
        scope_notes="",
        captured_at="2026-12-21T02:42:28+00:00",
        source_episode_id="offline-test",
        source_telemetry_ref="synthetic",
        measurement_method="synthetic",
        support_envelope_deg=34.2757,
        directional_evidence=DirectionalSteeringEvidence(
            schema=DIRECTIONAL_EVIDENCE_SCHEMA,
            entries={},
            source_id="paired_telemetry_analysis",
        ),
    )


def _validity():
    return SimpleNamespace(
        live_eligible=True,
        valid=True,
        reasons=(),
        to_metadata=lambda: {"live_eligible": True, "valid": True, "reasons": []},
    )


class _ClearDynamic:
    def check_poses(self, poses, footprint, **kwargs):
        return {
            "status": "CLEAR",
            "trusted": True,
            "reasons": [],
            "pose_count": len(poses),
        }


class _BlockingDynamic:
    def check_poses(self, poses, footprint, **kwargs):
        return {
            "status": "CONFLICT",
            "trusted": True,
            "reasons": ["dynamic_obstacle_collision:actor:1048@0.1m"],
            "pose_count": len(poses),
        }


def _entry(ok, reasons=(), route=8.0, points=None, steer=30.0):
    return SimpleNamespace(
        ok=bool(ok),
        execution_ready=bool(ok),
        evidence_status="VALID",
        reasons=tuple(reasons),
        route_length_m=route,
        required_steer_deg=steer,
        min_obstacle_clearance_m=0.5,
        selected_route_points=points,
        selected_route_directions=("FORWARD",),
        to_metadata=lambda: {
            "ok": bool(ok),
            "reasons": list(reasons),
            "route_length_m": route,
            "required_steer_deg": steer,
            "execution_ready": bool(ok),
            "evidence_status": "VALID",
        },
    )


def _reposition(ok=True, reasons=(), length=1.0, error=0.0, heading_error=0.0):
    return SimpleNamespace(
        ok=bool(ok),
        reasons=tuple(reasons),
        plan=None,
        to_metadata=lambda: {
            "ok": bool(ok),
            "reasons": list(reasons),
            "status": "FEASIBLE" if ok else "INFEASIBLE",
            "selected": (
                {
                    "maneuver_id": "SYNTHETIC",
                    "path_length_m": length,
                    "cusp_count": 0,
                    "primitive_count": 1,
                    "terminal_error_m": {
                        "position_error_m": error,
                        "heading_deg": heading_error,
                    },
                    "swept_hull": {
                        "obstacle_clearance_m": 0.5,
                        "boundary_clearance_m": 0.2,
                        "dynamic_obstacle_check": {
                            "status": "CLEAR",
                            "trusted": True,
                        },
                    },
                }
                if ok
                else None
            ),
        },
    )


def _target():
    return bay03_alignment_target(
        task_id="joint-test",
        obstacle_points=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )


def test_bounded_pose_generation_has_explicit_search_bounds() -> None:
    spec = JointTerminalSearchSpec(
        lateral_offsets_m=(0.0, 0.3),
        longitudinal_offsets_m=(0.0, 0.5),
        heading_offsets_deg=(0.0, -5.0),
        max_poses=6,
    )
    poses = generate_joint_terminal_poses(
        reference_xy=(-4.0, -17.19),
        reference_heading_rad=-math.pi / 2.0,
        spec=spec,
        current_pose=(-3.9, -16.7, -math.pi / 2.0),
    )
    assert len(poses) == 8
    assert poses[0]["lateral_offset_m"] == 0.0
    assert poses[0]["up_route_offset_m"] == 0.0
    assert poses[0]["heading_offset_deg"] == 0.0
    meta = spec.to_metadata()
    assert meta["max_poses"] == 6
    assert "coverage_note" in meta


def test_relocated_target_preserves_identity_and_bay_geometry() -> None:
    target = _target()
    relocated = relocate_alignment_target(
        target, (-4.0, -16.19, -math.pi / 2.0)
    )
    assert relocated.reference_xy == (-4.0, -16.19)
    assert relocated.bay_id == target.bay_id
    assert relocated.slot_node_id == target.slot_node_id
    assert relocated.bay_polygon == target.bay_polygon
    assert relocated.footprint == target.footprint
    assert relocated.tolerances == target.tolerances
    assert relocated.region_contains(-4.0, -16.19)


def test_goal_metadata_supports_explicit_terminal_candidate_pose() -> None:
    target = _target()
    goal = _goal_metadata(
        target,
        "joint_alignment_terminal_pose",
        goal_pose=(-4.0, -16.19, -math.pi / 2.0),
        goal_id="joint_01",
    )
    assert goal["x"] == -4.0
    assert goal["y"] == -16.19
    assert goal["yaw_rad"] == -math.pi / 2.0
    assert goal["candidate_id"] == "joint_01"


def test_maneuver_directional_demand_uses_primitive_steer_direction() -> None:
    class _Primitive:
        def __init__(self, direction, required, gear="FORWARD"):
            self.steer_direction = direction
            self.gear = gear
            self._required = required

        def required_steer_deg(self, wheelbase_m):
            return self._required

    maneuver = SimpleNamespace(
        primitives=(
            _Primitive("LEFT", 12.0),
            _Primitive("RIGHT", 31.5),
            _Primitive("RIGHT", 15.0, gear="REVERSE"),
            _Primitive("STRAIGHT", 0.0),
        )
    )
    demand = maneuver_directional_demand(maneuver)
    assert demand["forward_left_required_steer_deg"] == 12.0
    assert demand["forward_right_required_steer_deg"] == 31.5
    assert demand["reverse_right_required_steer_deg"] == 15.0
    assert demand["reverse_arc_unmapped_for_directional_evidence"] is True


def test_joint_planner_classifies_all_rejection_categories_and_ranks() -> None:
    target = _target()
    entry_by_pose: dict[tuple[float, float], object] = {}

    def entry_eval(**kwargs):
        pose = kwargs["pose"]
        key = (round(float(pose[0]), 2), round(float(pose[1]), 2))
        if key not in entry_by_pose:
            # First candidate is feasible with the shortest total route.
            entry_by_pose[key] = None
        values = list(entry_by_pose.values())
        index = list(entry_by_pose.keys()).index(key)
        if index == 0:
            return _entry(
                True,
                route=7.0,
                points=((pose[0], pose[1]), (pose[0], pose[1] - 1.0)),
            )
        if index == 1:
            return _entry(False, reasons=("entry_geometry:no_candidate",))
        if index == 2:
            return _entry(
                False,
                reasons=("directional_evidence_insufficient:forward_right",),
            )
        if index == 3:
            return _entry(True, route=8.0, points=((pose[0], pose[1]), (pose[0], pose[1] - 1.0)))
        if index == 4:
            return _entry(True, route=8.0, points=((pose[0], pose[1]), (pose[0], pose[1] - 1.0)))
        if index == 5:
            return _entry(
                True,
                route=8.0,
                points=((pose[0], pose[1]), (pose[0], pose[1] - 1.0)),
            )
        return _entry(False, reasons=("entry_not_execution_ready",))

    def reposition_plan(**kwargs):
        candidate_id = kwargs["goal_id"]
        index = int(candidate_id.split("_")[1])
        if index == 3:
            return _reposition(ok=False, reasons=("dynamic_obstacle_collision:actor:1048",))
        if index == 4:
            return _reposition(ok=True, length=20.0, error=0.5, heading_error=3.0)
        return _reposition(ok=True, length=0.5 + 0.1 * index)

    spec = JointTerminalSearchSpec(
        lateral_offsets_m=(0.0,),
        longitudinal_offsets_m=(0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0),
        heading_offsets_deg=(0.0,),
        max_poses=7,
        stop_at_reference_if_feasible=False,
    )
    result = plan_joint_terminal(
        current_pose=(-4.0, -17.19, -math.pi / 2.0),
        current_state={
            "x": -4.0,
            "y": -17.19,
            "yaw_rad": -math.pi / 2.0,
            "speed": 0.0,
            "frame": 10,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        dynamic_obstacle_constraint=_ClearDynamic(),
        search_spec=spec,
        entry_evaluator=entry_eval,
        reposition_planner=reposition_plan,
    )
    assert result["schema"] == JOINT_TERMINAL_PLAN_SCHEMA
    assert result["ok"] is True
    assert result["selected"] is not None
    assert result["selected"]["status"] == "FEASIBLE"
    classes = [row["rejection_class"] for row in result["candidates"]]
    assert "ENTRY" in classes
    assert "DIRECTIONAL_EVIDENCE" in classes
    assert "DYNAMIC" in classes
    assert result["candidate_count"] == 7
    assert result["rejection_counts"].get("ENTRY", 0) >= 1
    assert result["rejection_counts"].get("DIRECTIONAL_EVIDENCE", 0) >= 1
    assert result["rejection_counts"].get("DYNAMIC", 0) >= 1


def test_joint_planner_entry_dynamic_block_is_classified() -> None:
    target = _target()
    spec = JointTerminalSearchSpec(
        lateral_offsets_m=(0.0,),
        longitudinal_offsets_m=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=1,
    )
    result = plan_joint_terminal(
        current_pose=(-4.0, -17.19, -math.pi / 2.0),
        current_state={
            "x": -4.0,
            "y": -17.19,
            "yaw_rad": -math.pi / 2.0,
            "speed": 0.0,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        dynamic_obstacle_constraint=_BlockingDynamic(),
        search_spec=spec,
        entry_evaluator=lambda **kwargs: _entry(
            True,
            route=8.0,
            points=((-4.0, -17.19), (-4.0, -18.0)),
        ),
        reposition_planner=lambda **kwargs: _reposition(),
    )
    assert result["ok"] is False
    assert result["status"] != "FEASIBLE"
    assert result["candidates"][0]["rejection_class"] == "DYNAMIC"


def test_joint_planner_missing_directional_entries_returns_unknown() -> None:
    target = _target()
    spec = JointTerminalSearchSpec(
        lateral_offsets_m=(0.0,),
        longitudinal_offsets_m=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=1,
    )
    result = plan_joint_terminal(
        current_pose=(-4.0, -17.19, -math.pi / 2.0),
        current_state={
            "x": -4.0,
            "y": -17.19,
            "yaw_rad": -math.pi / 2.0,
            "speed": 0.0,
        },
        start_source="fresh_carla_read_after_calibration",
        target=target,
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        dynamic_obstacle_constraint=_ClearDynamic(),
        search_spec=spec,
        entry_evaluator=lambda **kwargs: _entry(
            True,
            route=8.0,
            points=((0.0, 0.0), (0.1, -0.01), (0.2, -0.04), (0.3, -0.09)),
        ),
        reposition_planner=lambda **kwargs: _reposition(),
    )
    assert result["ok"] is False
    assert result["status"] == "UNKNOWN"
    assert result["rejection_counts"].get("DIRECTIONAL_EVIDENCE", 0) == 1
