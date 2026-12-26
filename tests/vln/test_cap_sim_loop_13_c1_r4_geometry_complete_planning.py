"""CAP-SIM-LOOP-13-C1-R4: geometry-complete joint planning + schedule checks."""

from __future__ import annotations

import math
from types import SimpleNamespace

from vln.carla import steering_calibration as sc
from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    DIRECTIONAL_EVIDENCE_SCHEMA,
    DirectionalSteeringEvidence,
    EVIDENCE_QUALITY_REAL,
    LAYER_FEASIBLE,
    LAYER_INFEASIBLE,
    LAYER_UNKNOWN,
)
from vln.carla.joint_terminal_planning import (
    JointTerminalSearchSpec,
    plan_joint_terminal,
)

DIMENSIONS = (
    "GEOMETRIC_FEASIBILITY",
    "PHYSICAL_FEASIBILITY",
    "DIRECTIONAL_CAPABILITY",
    "EVIDENCE_SUFFICIENCY",
    "EXECUTION_AUTHORIZATION",
)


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


def _validity(*, live: bool = True, valid: bool = True, reasons=()):
    return SimpleNamespace(
        live_eligible=live,
        valid=valid,
        reasons=tuple(reasons),
        to_metadata=lambda: {
            "live_eligible": live,
            "valid": valid,
            "reasons": list(reasons),
        },
    )


class _ClearDynamic:
    def check_poses(self, poses, footprint, **kwargs):
        return {
            "status": "CLEAR",
            "trusted": True,
            "reasons": [],
            "pose_count": len(poses),
        }


def _geo_entry(
    *,
    ok=True,
    points=None,
    route=8.0,
    steer=30.0,
    selection_status="SELECTED",
    execution_ready=True,
    evidence_status="VALID",
    reasons=(),
):
    metadata = {
        "ok": bool(ok),
        "reasons": list(reasons),
        "route_length_m": route,
        "required_steer_deg": steer,
        "execution_ready": bool(execution_ready),
        "evidence_status": evidence_status,
        "selection_status": selection_status,
        "feasibility_state": (
            "PRODUCTION_FEASIBLE" if ok else "PLANNING_ONLY"
        ),
    }
    return SimpleNamespace(
        ok=bool(ok),
        execution_ready=bool(execution_ready),
        evidence_status=evidence_status,
        reasons=tuple(reasons),
        route_length_m=route,
        required_steer_deg=steer,
        max_steer_deg=45.0,
        min_obstacle_clearance_m=0.5,
        selected_candidate_id="ENTRY_CANDIDATE" if selection_status == "SELECTED" else None,
        selection_status=selection_status,
        feasibility_state=metadata["feasibility_state"],
        selected_route_points=points,
        selected_route_directions=("FORWARD",),
        reachability={
            "physical_steering_status": "FEASIBLE",
            "command_mapping_status": "FEASIBLE",
            "reasons": [],
        },
        to_metadata=lambda: dict(metadata),
    )


def _reposition(*, ok=True, reasons=(), length=1.0, error=0.0, heading_error=0.0):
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
        task_id="c1-r4-test",
        obstacle_points=((100.0, 100.0), (101.0, 100.0), (100.0, 101.0)),
    )


def _spec(**overrides):
    payload = dict(
        lateral_offsets_m=(0.0,),
        longitudinal_offsets_m=(0.0,),
        heading_offsets_deg=(0.0,),
        max_poses=1,
        adaptive_refinement=False,
        stop_at_reference_if_feasible=False,
    )
    payload.update(overrides)
    return JointTerminalSearchSpec(**payload)


def _plan(*, entry_evaluator, reposition_planner, validity=None, spec=None):
    return plan_joint_terminal(
        current_pose=(-4.0, -17.19, -math.pi / 2.0),
        current_state={
            "x": -4.0,
            "y": -17.19,
            "yaw_rad": -math.pi / 2.0,
            "speed": 0.0,
        },
        start_source="fresh_carla_read_after_calibration",
        target=_target(),
        steering_evidence=_evidence(),
        evidence_validity=validity or _validity(),
        dynamic_obstacle_constraint=_ClearDynamic(),
        search_spec=spec or _spec(),
        entry_evaluator=entry_evaluator,
        reposition_planner=reposition_planner,
    )


def test_short_circuit_removed_geometry_physical_evaluated_without_live_evidence() -> None:
    entry_calls = []
    reposition_calls = []
    straight = ((-4.0, -17.19), (-4.0, -18.19))

    def entry_eval(**kwargs):
        entry_calls.append(kwargs)
        return _geo_entry(
            ok=False,
            points=straight,
            execution_ready=False,
            evidence_status="INVALID",
            reasons=("closed_loop_evidence_expired",),
        )

    def reposition_plan(**kwargs):
        reposition_calls.append(kwargs)
        return _reposition()

    result = _plan(
        entry_evaluator=entry_eval,
        reposition_planner=reposition_plan,
        validity=_validity(
            live=False, valid=False, reasons=("evidence_expired",)
        ),
    )
    assert len(entry_calls) == 1
    assert len(reposition_calls) == 1
    assert entry_calls[0].get("geometry_evaluation_regardless_of_evidence") is True
    assert reposition_calls[0].get("geometry_evaluation_only") is True
    assert "forward_only" not in reposition_calls[0]
    assert result["ok"] is False
    assert result["planning_ok"] is True
    assert result["planning_feasible_count"] == 1
    assert result["geometric_feasible_count"] == 1
    assert result["physical_feasible_count"] == 1
    assert result["execution_authorized_count"] == 0
    assert result["selected"] is None
    assert result["selected_planning"] is not None
    assert result["status"] == "UNKNOWN"
    candidate = result["candidates"][0]
    dims = candidate["dimensions"]
    assert set(dims) == set(DIMENSIONS)
    assert dims["GEOMETRIC_FEASIBILITY"]["status"] == LAYER_FEASIBLE
    assert dims["PHYSICAL_FEASIBILITY"]["status"] == LAYER_FEASIBLE
    assert dims["EVIDENCE_SUFFICIENCY"]["status"] == LAYER_UNKNOWN
    assert dims["EXECUTION_AUTHORIZATION"]["status"] == LAYER_UNKNOWN
    assert dims["EXECUTION_AUTHORIZATION"]["authorized"] is False
    assert candidate["status"] == "UNKNOWN"
    assert candidate["rejection_class"] == "DIRECTIONAL_EVIDENCE"


def test_five_dimensions_are_independent_for_insufficient_directional_evidence() -> None:
    curved = (
        (-4.0, -17.19),
        (-4.02, -18.0),
        (-4.12, -18.8),
        (-4.40, -19.5),
    )

    result = _plan(
        entry_evaluator=lambda **kwargs: _geo_entry(
            ok=True, points=curved
        ),
        reposition_planner=lambda **kwargs: _reposition(),
    )
    assert result["ok"] is False
    assert result["planning_ok"] is True
    assert result["status"] == "UNKNOWN"
    candidate = result["candidates"][0]
    dims = candidate["dimensions"]
    assert dims["GEOMETRIC_FEASIBILITY"]["status"] == LAYER_FEASIBLE
    assert dims["PHYSICAL_FEASIBILITY"]["status"] == LAYER_FEASIBLE
    assert dims["DIRECTIONAL_CAPABILITY"]["status"] == LAYER_UNKNOWN
    assert dims["EVIDENCE_SUFFICIENCY"]["status"] == LAYER_UNKNOWN
    assert dims["EXECUTION_AUTHORIZATION"]["status"] == LAYER_UNKNOWN
    assert candidate["rejection_class"] == "DIRECTIONAL_EVIDENCE"
    assert result["candidate_count"] == 1
    assert result["rejection_counts"].get("DIRECTIONAL_EVIDENCE") == 1


def test_empty_route_points_do_not_produce_zero_demand_or_feasible() -> None:
    for missing_points in (None, (), ((-4.0, -17.19),)):
        result = _plan(
            entry_evaluator=lambda **kwargs: _geo_entry(
                ok=True, points=missing_points
            ),
            reposition_planner=lambda **kwargs: _reposition(),
        )
        assert result["ok"] is False
        assert result["status"] == "UNKNOWN"
        candidate = result["candidates"][0]
        demand = candidate["entry"]["directional_demand"]
        assert demand["route_geometry_available"] is False
        assert demand["forward_left_required_steer_deg"] is None
        assert demand["forward_right_required_steer_deg"] is None
        check = candidate["directional_evidence"]["entry"]
        assert check["status"] == LAYER_UNKNOWN
        assert check["route_geometry_available"] is False
        dims = candidate["dimensions"]
        assert dims["GEOMETRIC_FEASIBILITY"]["status"] in (
            LAYER_UNKNOWN,
            LAYER_INFEASIBLE,
        )
        assert dims["DIRECTIONAL_CAPABILITY"]["status"] == LAYER_UNKNOWN
        assert dims["EVIDENCE_SUFFICIENCY"]["status"] == LAYER_UNKNOWN
        assert dims["EXECUTION_AUTHORIZATION"]["status"] == LAYER_UNKNOWN
        assert candidate["status"] != "FEASIBLE"
        assert candidate["rejection_class"] == "DIRECTIONAL_EVIDENCE"


def test_adaptive_refinement_reaches_interior_pose_with_bounded_budget() -> None:
    entry_calls = []

    def entry_eval(**kwargs):
        pose = kwargs["pose"]
        entry_calls.append(pose)
        if abs(float(pose[0]) - (-3.70)) <= 0.06:
            return _geo_entry(
                ok=True,
                points=((float(pose[0]), float(pose[1])), (float(pose[0]) + 1.0, float(pose[1]))),
            )
        return _geo_entry(
            ok=False,
            selection_status="INFEASIBLE",
            points=None,
            reasons=("entry_geometry:no_candidate",),
        )

    def reposition_plan(**kwargs):
        goal = kwargs.get("goal_pose") or (0.0, 0.0, 0.0)
        if abs(float(goal[0]) - (-3.70)) <= 0.06:
            return _reposition(ok=True)
        return _reposition(ok=False, reasons=("no_geometry_fits_the_budget",))

    spec = _spec(
        lateral_offsets_m=(0.0, 0.6),
        max_poses=3,
        adaptive_refinement=True,
        coarse_fraction=0.67,
    )
    result = plan_joint_terminal(
        current_pose=(0.0, 0.0, 0.0),
        current_state={"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0},
        start_source="fresh_carla_read_after_calibration",
        target=_target(),
        steering_evidence=_evidence(),
        evidence_validity=_validity(),
        dynamic_obstacle_constraint=_ClearDynamic(),
        search_spec=spec,
        entry_evaluator=entry_eval,
        reposition_planner=reposition_plan,
    )
    assert result["candidate_count"] <= 3
    assert result["adaptive_refinement_added_pose_count"] >= 1
    assert result["ok"] is True
    assert result["selected"] is not None
    assert abs(float(result["selected_pose"]["x"]) - (-3.70)) <= 0.06
    poses = [
        (float(row["pose"]["x"]), float(row["pose"]["y"]))
        for row in result["candidates"]
    ]
    assert any(abs(x - (-3.70)) <= 0.06 for x, _y in poses)
    assert len(entry_calls) == result["candidate_count"]


def test_forward_calibration_schedule_expands_both_directions_with_right_09() -> None:
    state = {"x": 0.0, "y": 0.0, "yaw_rad": 0.0, "speed": 0.0, "frame": 100}
    candidates = sc.build_calibration_candidates(current_state=state)
    assert candidates
    balanced = next(
        item for item in candidates if item.candidate_id == "balanced_left_right"
    )
    steps = balanced.spec.steps
    assert len(steps) == sc.CALIBRATION_STEP_COUNT == 8
    steer_values = [float(step.steer) for step in steps]
    left = [value for value in steer_values if value > 0.0]
    right = [value for value in steer_values if value < 0.0]
    assert len(left) >= 4
    assert len(right) >= 4
    assert any(abs(value + 0.9) <= 1e-9 for value in right)
    assert max(abs(value) for value in steer_values) <= sc.CALIBRATION_MAX_ABS_STEER
    assert all(
        float(step.speed_cap_mps) <= 0.12 + 1e-9 for step in steps
    )
    assert sum(float(step.max_distance_m) for step in steps) == 1.8
    assert sum(float(step.max_sim_seconds) for step in steps) <= 20.0 + 1e-9
    assert balanced.predicted_travel_m <= sc.CALIBRATION_MAX_TOTAL_DISTANCE_M
    assert balanced.theoretical_max_samples == 300
    assert balanced.expected_samples_at_speed_cap == 300
    assert balanced.direction_coverage["left_steps"] == 4
    assert balanced.direction_coverage["right_steps"] == 4
    assert balanced.direction_coverage["right_negative_0_9_covered"] is True
    assert balanced.direction_coverage["bidirectional"] is True
    assert all(
        step.step_id != other.step_id
        for index, step in enumerate(steps)
        for other in steps[index + 1 :]
    )
    assert all(
        phase in balanced.spec.stop_conditions
        for phase in (
            "collision",
            "boundary_clearance",
            "obstacle_clearance",
            "safety_stop",
            "operator_abort",
            "time_limit",
            "distance_limit",
        )
    )
