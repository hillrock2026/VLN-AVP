"""AB-02-02-10-03 trajectory-level execution-residual floor.

The recorded `full-joint-04` refinement inputs (entry final pose, real CARLA
bounding box, boundary policy with ``execution_residual_m=0.032`` and the 29
geometry-probe obstacle points) are replayed through the candidate search
without CARLA or Kernel motion. The reverse/forward return phases of every
candidate must keep the real bounding-box clearance at or above
``real_floor + execution_residual_m`` (0.097 + 0.032 = 0.129 m), reusing the
same evidence term the final-pose margin target already applies. The runtime
guard (0.097 m) itself is unchanged.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from vln.carla.parking_geometry import (
    footprint_polygon_clearance,
    point_in_polygon,
)
from vln.carla.parking_verdict import (
    BAY03_CENTER,
    BAY03_POLYGON,
    BAY11_CENTER,
    BAY11_POLYGON,
    PARKING_FOOTPRINT,
)
from vln.carla.refinement_plan import (
    BIAS_SEARCH_STEP_M,
    plan_refinement_path,
)
from vln.parking.refinement import (
    BoundaryMarginPolicy,
    CandidatePose,
    RefinementStability,
    RefinementTolerances,
    measure_refinement,
)

EPISODE = (
    Path(__file__).resolve().parents[2]
    / "docs"
    / "evidence"
    / "ab-02-02-10-02"
    / "full-joint-04"
    / "refinement"
    / "result.json"
)


def _episode_inputs():
    payload = json.loads(EPISODE.read_text(encoding="utf-8"))
    measurement = payload["initial_measurement"]
    obstacles = tuple(tuple(point) for point in payload["obstacles"])
    policy_values = payload["boundary_margin_policy"]
    return measurement, payload["initial_real_bbox"], policy_values, obstacles


MEASUREMENT, REAL_BBOX, POLICY_VALUES, OBSTACLES = _episode_inputs()
POLICY = BoundaryMarginPolicy(
    minimum_clearance_m=POLICY_VALUES["minimum_clearance_m"],
    model_delta_m=POLICY_VALUES["model_delta_m"],
    control_step_m=POLICY_VALUES["control_step_m"],
    execution_residual_m=POLICY_VALUES["execution_residual_m"],
    measurement_resolution_m=POLICY_VALUES["measurement_resolution_m"],
)
TOLERANCES = RefinementTolerances(
    target_boundary_clearance_m=max(0.10, POLICY.target_clearance_m)
)
#: real_floor = min(0.099, 0.098) - 0.001 = 0.097; the trajectory-level floor
#: is 0.097 + 0.032 = 0.129.
REAL_FLOOR = 0.097
RESIDUAL_FLOOR = REAL_FLOOR + POLICY.execution_residual_m


def _policy_with(residual: float) -> BoundaryMarginPolicy:
    return BoundaryMarginPolicy(
        minimum_clearance_m=POLICY_VALUES["minimum_clearance_m"],
        model_delta_m=POLICY_VALUES["model_delta_m"],
        control_step_m=POLICY_VALUES["control_step_m"],
        execution_residual_m=residual,
        measurement_resolution_m=POLICY_VALUES["measurement_resolution_m"],
    )


def _current():
    return measure_refinement(
        x=MEASUREMENT["x"],
        y=MEASUREMENT["y"],
        yaw_rad=MEASUREMENT["yaw_rad"],
        speed_mps=0.0,
        stopped=True,
        center=BAY11_CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY11_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=OBSTACLES,
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=0,
    )


def _target():
    x, y = BAY11_CENTER
    return CandidatePose(
        x=x,
        y=y,
        heading_rad=math.pi,
        heading_error_deg=0.0,
        distance_to_center_m=0.0,
        footprint_corners=PARKING_FOOTPRINT.corners(x, y, math.pi),
        footprint_inside_bay=True,
        boundary_clearance_m=footprint_polygon_clearance(
            x, y, math.pi, PARKING_FOOTPRINT, BAY11_POLYGON
        )["min_clearance_m"],
        obstacle_clearance_m=None,
        accepted=True,
    )


def _plan(*, policy=POLICY, obstacle_points=OBSTACLES):
    tolerances = RefinementTolerances(
        target_boundary_clearance_m=max(0.10, policy.target_clearance_m)
    )
    return plan_refinement_path(
        _current(),
        _target(),
        bay_polygon=BAY11_POLYGON,
        bay_center=BAY11_CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacle_points,
        tolerances=tolerances,
        real_bbox=REAL_BBOX,
        boundary_policy=policy,
    )


def test_zero_residual_keeps_the_legacy_selection() -> None:
    plan = _plan(policy=_policy_with(0.0))

    assert plan.ok, plan.reasons
    assert plan.bias_distance_m == pytest.approx(1.0)
    # With a zero residual the trajectory floor equals the hard real floor.
    assert plan.trajectory_residual_floor_m == pytest.approx(REAL_FLOOR)
    assert plan.real_bbox_min_clearance_m >= REAL_FLOOR - 1e-9
    selected = plan.candidates_evaluated[-1]
    assert selected["ok"] is True
    assert selected["trajectory_residual_floor_m"] == pytest.approx(REAL_FLOOR)


def test_recorded_residual_rejects_the_full_joint_04_bias_candidate() -> None:
    # The plan the real run selected (bias 1.0, reverse minimum 0.098) is
    # exactly the one whose 17 mm reverse tracking error carried the real
    # clearance to 0.096; the residual floor must refuse it.
    plan = _plan()
    by_bias = {
        candidate["bias_distance_m"]: candidate
        for candidate in plan.candidates_evaluated
    }

    assert plan.trajectory_residual_floor_m == pytest.approx(RESIDUAL_FLOOR)
    assert pytest.approx(RESIDUAL_FLOOR) == 0.129
    assert not by_bias[1.0]["ok"]
    assert any(
        reason.startswith("reverse_align_real_boundary_residual_floor")
        for reason in by_bias[1.0]["reasons"]
    )
    assert by_bias[1.0]["trajectory_residual_floor_m"] == pytest.approx(
        RESIDUAL_FLOOR
    )


def test_recorded_residual_finds_no_candidate_and_keeps_the_search_bounded() -> None:
    plan = _plan()

    assert not plan.ok
    assert "no_feasible_refinement_candidate" in plan.reasons
    biases = [candidate["bias_distance_m"] for candidate in plan.candidates_evaluated]
    # Legacy 0.0 first, the bounded grid continues to the forward budget.
    assert biases[0] == 0.0
    assert biases == sorted(biases)
    assert biases[-1] == pytest.approx(TOLERANCES.forward_max_distance_m)
    assert all(
        abs(value / BIAS_SEARCH_STEP_M - round(value / BIAS_SEARCH_STEP_M)) < 1e-9
        for value in biases
    )
    assert all(not candidate["ok"] for candidate in plan.candidates_evaluated)
    # 0.0 .. 1.2 fail on the return-phase residual floor; 1.4 .. 2.0 leave
    # the validated terminal box during the bias escape.
    assert all(
        any(
            reason.startswith("reverse_align_real_boundary_residual_floor")
            for reason in candidate["reasons"]
        )
        for candidate in plan.candidates_evaluated
        if candidate["bias_distance_m"] <= 1.2
    )
    assert all(
        any(
            reason.startswith("forward_clearance_bias_reference_outside_terminal_box")
            for reason in candidate["reasons"]
        )
        for candidate in plan.candidates_evaluated
        if candidate["bias_distance_m"] >= 1.4
    )


def test_residual_floor_threshold_selects_a_larger_bias_then_refuses() -> None:
    # The return-phase minimum rises with the bias distance; the residual
    # floor must move the selection to a larger bias until the floor exceeds
    # the best achievable minimum inside the validated terminal box.
    relaxed = _plan(policy=_policy_with(0.012))

    assert relaxed.ok, relaxed.reasons
    assert relaxed.bias_distance_m == pytest.approx(1.2)
    selected = relaxed.candidates_evaluated[-1]
    assert selected["ok"] is True
    assert (
        selected["min_margin_real_clearance_m"]
        >= relaxed.trajectory_residual_floor_m - 1e-9
    )

    # One millimetre higher floor: candidate 1.2's return minimum (~0.111 m)
    # no longer carries the margin and no later candidate can either.
    tighter = _plan(policy=_policy_with(0.015))

    assert not tighter.ok
    assert "no_feasible_refinement_candidate" in tighter.reasons
    assert all(
        not candidate["ok"] for candidate in tighter.candidates_evaluated
    )


def test_selected_candidate_keeps_every_pose_footprint_obstacle_and_terminal_gate() -> None:
    plan = _plan(policy=_policy_with(0.012))

    assert plan.ok, plan.reasons
    for x, y, yaw in plan.simulated_poses:
        corners = PARKING_FOOTPRINT.corners(x, y, yaw)
        assert all(point_in_polygon(px, py, BAY11_POLYGON) for px, py in corners)
        configured = footprint_polygon_clearance(
            x, y, yaw, PARKING_FOOTPRINT, BAY11_POLYGON
        )["min_clearance_m"]
        assert configured is not None
        assert configured >= 0.099 - 1e-9

    # The obstacle check still uses the recorded 29-point set.
    assert plan.min_obstacle_clearance_m is not None
    assert plan.min_obstacle_clearance_m >= 0.20 - 1e-9

    # The terminal gates still apply on top of the trajectory floor.
    predicted = plan.predicted_final
    assert predicted.footprint_inside_bay
    assert predicted.heading_error_deg <= TOLERANCES.target_heading_deg
    assert predicted.distance_to_center_m <= TOLERANCES.target_position_m
    assert predicted.boundary_clearance_m >= TOLERANCES.target_boundary_clearance_m
    assert (
        plan.predicted_real_bbox_clearance_m
        >= _policy_with(0.012).target_clearance_m
    )


def test_obstacle_blockage_is_still_refused_with_the_residual_floor() -> None:
    obstacles = (
        (-9.5, -16.14),
        (-10.5, -16.10),
        (-7.0, -16.10),
    )
    plan = _plan(obstacle_points=obstacles)

    assert not plan.ok
    assert "no_feasible_refinement_candidate" in plan.reasons
    assert any(
        "obstacle" in reason
        for candidate in plan.candidates_evaluated
        for reason in candidate["reasons"]
    )


def test_malformed_real_bbox_and_missing_policy_fail_closed() -> None:
    current = _current()
    target = _target()
    base = dict(
        bay_polygon=BAY11_POLYGON,
        bay_center=BAY11_CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=OBSTACLES,
        tolerances=TOLERANCES,
    )

    with pytest.raises(ValueError):
        plan_refinement_path(
            current,
            target,
            real_bbox={k: v for k, v in REAL_BBOX.items() if k != "clearance_m"},
            boundary_policy=POLICY,
            **base,
        )
    with pytest.raises(TypeError):
        plan_refinement_path(
            current,
            target,
            real_bbox=REAL_BBOX,
            boundary_policy=None,
            **base,
        )


def test_legacy_rejection_reasons_are_unchanged_with_zero_residual() -> None:
    # With a zero residual the new floor equals the hard real floor and the
    # recorded-pose search must reproduce the pre-10-03 rejections verbatim:
    # candidates 0.0 .. 0.8 still die on the configured no-regression floor
    # (which fires ahead of the real checks), and bias 1.0 is still selected.
    plan = _plan(policy=_policy_with(0.0))

    assert plan.ok, plan.reasons
    assert plan.bias_distance_m == pytest.approx(1.0)
    legacy_candidates = [
        candidate
        for candidate in plan.candidates_evaluated
        if candidate["bias_distance_m"] < 1.0
    ]
    assert legacy_candidates
    for candidate in legacy_candidates:
        assert not candidate["ok"]
        assert any(
            reason.startswith("reverse_align_boundary_clearance=")
            for reason in candidate["reasons"]
        )
        assert not any(
            "residual_floor" in reason for reason in candidate["reasons"]
        )


def test_bay03_recorded_pose_has_no_candidate_with_the_recorded_residual() -> None:
    # bay03's tight boundary lies ahead of the pose, so a forward bias only
    # reduces clearance: with the recorded 0.032 residual no bay03 candidate
    # can satisfy the 0.05 + 0.032 trajectory floor either. Legacy bay03
    # behavior is preserved by the zero-residual / no-real-bbox paths pinned
    # in test_ab02_02_09_adaptive_refinement and test_refinement.
    current = measure_refinement(
        x=-9.4857,
        y=-21.2494,
        yaw_rad=math.radians(-176.5459),
        speed_mps=0.0,
        stopped=True,
        center=BAY03_CENTER,
        bay_heading_rad=math.pi,
        bay_polygon=BAY03_POLYGON,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        stability=RefinementStability(5, 0.0, 0.0, True),
        collision_count=0,
    )
    target = CandidatePose(
        x=BAY03_CENTER[0],
        y=BAY03_CENTER[1],
        heading_rad=math.pi,
        heading_error_deg=0.0,
        distance_to_center_m=0.0,
        footprint_corners=PARKING_FOOTPRINT.corners(
            BAY03_CENTER[0], BAY03_CENTER[1], math.pi
        ),
        footprint_inside_bay=True,
        boundary_clearance_m=footprint_polygon_clearance(
            BAY03_CENTER[0], BAY03_CENTER[1], math.pi, PARKING_FOOTPRINT, BAY03_POLYGON
        )["min_clearance_m"],
        obstacle_clearance_m=None,
        accepted=True,
    )
    plan = plan_refinement_path(
        current,
        target,
        bay_polygon=BAY03_POLYGON,
        bay_center=BAY03_CENTER,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=(),
        tolerances=RefinementTolerances(target_boundary_clearance_m=0.10),
        real_bbox={**REAL_BBOX, "clearance_m": 0.051},
        boundary_policy=BoundaryMarginPolicy(
            minimum_clearance_m=0.052,
            model_delta_m=0.001,
            control_step_m=0.005,
            execution_residual_m=0.032,
            measurement_resolution_m=0.001,
        ),
    )

    assert not plan.ok
    assert "no_feasible_refinement_candidate" in plan.reasons
    assert plan.trajectory_residual_floor_m == pytest.approx(0.082)
