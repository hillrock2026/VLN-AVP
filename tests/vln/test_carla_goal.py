"""Offline tests for the explicit goal-region evaluation.

No CARLA is involved. These tests define the exact conditions under which a
real run may report ``goal_reached``; a passing test is not evidence that a
vehicle reached anything.
"""

from __future__ import annotations

import math

import pytest

from vln.carla import (
    GOAL_NOT_REACHED,
    GOAL_REACHED,
    GoalEvaluation,
    GoalSpec,
    evaluate_goal,
)
from vln.nav import VehiclePose


def _spec(**overrides) -> GoalSpec:
    values = dict(
        node_id="goal",
        x=0.0,
        y=0.0,
        heading_rad=math.radians(-90.0),
        distance_tolerance_m=1.0,
        heading_tolerance_rad=math.radians(20.0),
        stop_speed_mps=0.2,
    )
    values.update(overrides)
    return GoalSpec(**values)


def _pose(x: float = 0.0, y: float = 0.0, heading_deg: float = -90.0) -> VehiclePose:
    return VehiclePose(x=x, y=y, heading=math.radians(heading_deg))


def test_pose_inside_every_condition_is_goal_reached() -> None:
    result = evaluate_goal(_spec(), _pose(0.5, 0.0), speed_mps=0.0, stopped=True)
    assert isinstance(result, GoalEvaluation)
    assert result.status == GOAL_REACHED
    assert result.ok is True
    assert result.distance_m == pytest.approx(0.5)
    assert result.reasons == ()
    assert result.stopped is True


def test_distance_outside_tolerance_is_not_reached() -> None:
    result = evaluate_goal(_spec(), _pose(1.01, 0.0), speed_mps=0.0, stopped=True)
    assert result.status == GOAL_NOT_REACHED
    assert "distance_above_tolerance" in result.reasons


def test_heading_outside_tolerance_is_not_reached() -> None:
    result = evaluate_goal(_spec(), _pose(0.0, 0.0, heading_deg=-60.0), speed_mps=0.0, stopped=True)
    assert result.status == GOAL_NOT_REACHED
    assert "heading_outside_tolerance" in result.reasons
    assert result.heading_error_rad == pytest.approx(math.radians(30.0))


def test_moving_vehicle_is_not_reached_even_at_the_goal_point() -> None:
    result = evaluate_goal(_spec(), _pose(0.0, 0.0), speed_mps=0.5, stopped=False)
    assert result.status == GOAL_NOT_REACHED
    assert "vehicle_not_stopped" in result.reasons
    assert "stop_not_confirmed" in result.reasons


def test_zero_speed_without_stop_confirmation_is_not_reached() -> None:
    result = evaluate_goal(_spec(), _pose(0.0, 0.0), speed_mps=0.0, stopped=False)
    assert result.status == GOAL_NOT_REACHED
    assert result.reasons == ("stop_not_confirmed",)


@pytest.mark.parametrize(
    "x, y, heading_deg, expected_ok",
    [
        (1.0, 0.0, -90.0, True),   # distance at the tolerance boundary
        (0.0, 0.0, -70.0, True),   # heading at the tolerance boundary
        (1.0001, 0.0, -90.0, False),
        (0.0, 0.0, -69.9, False),
    ],
)
def test_goal_boundaries_are_inclusive(
    x: float, y: float, heading_deg: float, expected_ok: bool
) -> None:
    result = evaluate_goal(
        _spec(), _pose(x, y, heading_deg), speed_mps=0.0, stopped=True
    )
    assert result.ok is expected_ok


def test_speed_at_the_stop_threshold_is_not_stopped() -> None:
    result = evaluate_goal(_spec(), _pose(0.0, 0.0), speed_mps=0.2, stopped=True)
    assert result.status == GOAL_NOT_REACHED
    assert "vehicle_not_stopped" in result.reasons


def test_goal_spec_normalizes_heading_and_metadata_is_explicit() -> None:
    spec = _spec(heading_rad=3.0 * math.pi / 2.0)
    assert spec.heading_rad == pytest.approx(-math.pi / 2.0)
    metadata = spec.to_metadata()
    assert metadata["node_id"] == "goal"
    assert metadata["distance_tolerance_m"] == 1.0
    assert metadata["heading_tolerance_deg"] == 20.0
    assert metadata["stop_speed_mps"] == 0.2


def test_goal_evaluation_metadata_contains_the_failure_reasons() -> None:
    result = evaluate_goal(
        _spec(), _pose(2.0, 0.0, heading_deg=0.0), speed_mps=0.5, stopped=False
    )
    metadata = result.to_metadata()
    assert metadata["status"] == GOAL_NOT_REACHED
    assert metadata["ok"] is False
    assert set(metadata["reasons"]) == {
        "distance_above_tolerance",
        "heading_outside_tolerance",
        "vehicle_not_stopped",
        "stop_not_confirmed",
    }


@pytest.mark.parametrize(
    "kwargs",
    [
        {"node_id": ""},
        {"distance_tolerance_m": 0.0},
        {"distance_tolerance_m": -1.0},
        {"heading_tolerance_rad": -0.1},
        {"heading_tolerance_rad": math.pi + 0.1},
        {"stop_speed_mps": -0.1},
        {"x": float("nan")},
    ],
)
def test_invalid_goal_specs_are_refused(kwargs: dict) -> None:
    with pytest.raises(ValueError):
        _spec(**kwargs)


def test_invalid_evaluation_inputs_are_refused() -> None:
    with pytest.raises(TypeError):
        evaluate_goal(_spec(), {"x": 0.0}, speed_mps=0.0, stopped=True)  # type: ignore[arg-type]
    with pytest.raises(ValueError):
        evaluate_goal(_spec(), _pose(), speed_mps=-1.0, stopped=True)
    with pytest.raises(ValueError):
        evaluate_goal(_spec(), _pose(), speed_mps=0.0, stopped="yes")  # type: ignore[arg-type]


def test_goal_evaluation_cannot_be_constructed_with_inconsistent_status() -> None:
    with pytest.raises(ValueError):
        GoalEvaluation(
            status=GOAL_REACHED,
            node_id="goal",
            distance_m=0.0,
            heading_error_rad=0.0,
            speed_mps=0.0,
            stopped=True,
            reasons=("distance_above_tolerance",),
            distance_tolerance_m=1.0,
            heading_tolerance_rad=0.3,
            stop_speed_mps=0.2,
        )
    with pytest.raises(ValueError):
        GoalEvaluation(
            status=GOAL_NOT_REACHED,
            node_id="goal",
            distance_m=0.0,
            heading_error_rad=0.0,
            speed_mps=0.0,
            stopped=True,
            reasons=(),
            distance_tolerance_m=1.0,
            heading_tolerance_rad=0.3,
            stop_speed_mps=0.2,
        )
