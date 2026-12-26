"""CAP-18.03-08-07: continuous parking trajectory / path acquisition tests."""

from __future__ import annotations

import math
from dataclasses import replace

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.approach_feasibility import (
    ApproachEndpoint,
    evaluate_approach_endpoint,
)
from vln.carla.continuous_parking import (
    CONTINUOUS_PLAN_FEASIBLE,
    CONTINUOUS_PLAN_INFEASIBLE,
    CONTINUOUS_PLAN_UNVERIFIED_SUPPORT,
    plan_continuous_parking,
)
from vln.carla.entry_reachability import (
    EVIDENCE_QUALITY_SYNTHETIC,
    ClosedLoopEvidence,
)


def _fixture_evidence(support_deg: float = 45.0) -> ClosedLoopEvidence:
    """Labelled synthetic fixture for geometry tests (not real support)."""

    return ClosedLoopEvidence(
        source_id="test-fixture",
        provenance=("unit-test",),
        quality=EVIDENCE_QUALITY_SYNTHETIC,
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.1, 0.3),
        sample_count=300,
        high_command_sample_count=80,
        response_ratio_low=support_deg / 40.5,
        response_ratio_median=0.9,
        response_ratio_high=0.95,
        max_observed_command=0.9,
        notes="synthetic fixture for geometry tests",
        scope_notes="not real-vehicle support",
        support_envelope_deg=support_deg,
    )

FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
REFERENCE = (-3.0734, -15.1693, math.radians(-89.7109))
#: Run-27 measured start: on w7 but 30 deg off the aisle heading.
RUN27_START = (-4.2, -11.7, math.radians(-120.0))


def _target():
    base = bay03_alignment_target(
        task_id="test-continuous", obstacle_points=FAR_OBSTACLES
    )
    return replace(
        base,
        reference_xy=REFERENCE[:2],
        reference_heading_rad=REFERENCE[2],
        approach_terminal_xy=REFERENCE[:2],
        region_x_min=-4.8133,
        region_x_max=-2.3234,
        region_y_min=-18.0,
        region_y_max=-12.78,
    )


def test_run27_start_gets_a_continuous_plan_with_an_acquisition_leg():
    plan = plan_continuous_parking(
        start_pose=RUN27_START,
        target=_target(),
        longitudinal_offsets_m=(0.0,),
        lateral_offsets_m=(0.0,),
        max_acquisition_attempts=1,
    )

    # Without a measured forward envelope, non-zero forward steering must not
    # be treated as supported (CAP-18.03-08-10 Task B).
    assert plan.status == CONTINUOUS_PLAN_INFEASIBLE, plan.reasons
    assert plan.planning_feasible is False
    assert plan.acquisition is None
    assert any(
        "forward_steering_unmeasured" in reason
        for candidate in plan.candidates
        for reason in candidate.reasons
    ), plan.reasons


def test_support_envelope_rejects_the_fixed_entry_route():
    plan = plan_continuous_parking(
        start_pose=RUN27_START,
        target=_target(),
        telemetry={"evidence_valid": True, "support_envelope_deg": 31.99},
        longitudinal_offsets_m=(0.0,),
        lateral_offsets_m=(0.0,),
        max_acquisition_attempts=1,
    )

    assert plan.status == CONTINUOUS_PLAN_INFEASIBLE
    assert plan.planning_feasible is False
    assert plan.execution_ready is False
    assert any(
        "required_steer_exceeds_support" in reason
        for candidate in plan.candidates
        for reason in candidate.reasons
    )


def test_lateral_offset_reports_the_entry_geometry_reason():
    # At the default 0.55 m standoff a 0.15 m lateral staging pose makes the
    # straight-to-Entry chord meet the arc at a sharp kink; the production
    # Entry audit refuses it and the reason must name the Entry leg.
    default_target = bay03_alignment_target(
        task_id="test-continuous", obstacle_points=FAR_OBSTACLES
    )
    plan = plan_continuous_parking(
        start_pose=(-4.2, -11.7, math.radians(-90.0)),
        target=default_target,
        longitudinal_offsets_m=(0.0,),
        lateral_offsets_m=(0.15,),
        max_acquisition_attempts=1,
    )

    assert plan.status == CONTINUOUS_PLAN_INFEASIBLE
    assert plan.candidates
    candidate = plan.candidates[0]
    assert candidate.lateral_m == 0.15
    assert candidate.entry_leg.ok is False
    assert any("entry:" in reason for reason in candidate.reasons)


def test_measured_start_must_come_from_the_caller():
    plan = plan_continuous_parking(
        start_pose=RUN27_START,
        target=_target(),
        evidence=_fixture_evidence(),
        longitudinal_offsets_m=(0.0,),
        lateral_offsets_m=(0.0,),
        max_acquisition_attempts=1,
    )

    assert plan.acquisition is not None
    # The plan never silently substitutes a configuration start pose.
    assert plan.acquisition.start_pose == RUN27_START


def test_approach_endpoint_accepts_a_feasible_acquisition_plan():
    """The pre-Approach gate can select an endpoint via the acquisition leg."""

    target = _target()

    class _FakeAcquisition:
        planning_feasible = True
        execution_ready = False
        status = CONTINUOUS_PLAN_UNVERIFIED_SUPPORT

        def to_metadata(self):
            return {
                "schema": "vln.carla.continuous_parking_plan.v1",
                "status": self.status,
                "planning_feasible": True,
                "execution_ready": False,
            }

    endpoint = ApproachEndpoint(
        endpoint_id="continuous_staging",
        x=REFERENCE[0],
        y=REFERENCE[1],
        yaw_rad=REFERENCE[2],
        standoff_m=0.55,
        lateral_m=0.0,
        source="continuous_acquisition_staging",
    )
    route_points = (
        (-4.2, -11.7),
        (-3.9, -14.0),
        (-4.0, -17.74),
    )
    evaluation = evaluate_approach_endpoint(
        endpoint,
        target=target,
        task_id="test-continuous",
        route_points=route_points,
        start_pose=RUN27_START,
        footprint=target.footprint,
        obstacle_points=FAR_OBSTACLES,
        acquisition_planner=lambda item: _FakeAcquisition(),
    )

    assert evaluation.ok, evaluation.reasons
    assert evaluation.metrics["endpoint_reachable"] is True
    assert (
        evaluation.metrics["endpoint_reachability"]["code"]
        == "MULTI_SEGMENT_ACQUISITION"
    )
    assert evaluation.metrics["acquisition"]["planning_feasible"] is True


def test_approach_endpoint_without_acquisition_keeps_the_hard_gate():
    target = _target()
    endpoint = ApproachEndpoint(
        endpoint_id="continuous_staging",
        x=REFERENCE[0],
        y=REFERENCE[1],
        yaw_rad=REFERENCE[2],
        standoff_m=0.55,
        lateral_m=0.0,
        source="continuous_acquisition_staging",
    )
    route_points = (
        (-4.2, -11.7),
        (-3.9, -14.0),
        (-4.0, -17.74),
    )
    evaluation = evaluate_approach_endpoint(
        endpoint,
        target=target,
        task_id="test-continuous",
        route_points=route_points,
        start_pose=RUN27_START,
        footprint=target.footprint,
        obstacle_points=FAR_OBSTACLES,
    )

    assert evaluation.ok is False
    assert evaluation.metrics["endpoint_reachable"] is False
    assert any(
        "endpoint_unreachable" in reason for reason in evaluation.reasons
    )

def test_explicit_bootstrap_allows_the_first_acquisition_only():
    # The initial acquisition is the only lifecycle point where a forward
    # response cannot exist yet.  It is explicitly bootstrapped and remains
    # reported as support-unverified, never as measured support.
    plan = plan_continuous_parking(
        start_pose=RUN27_START,
        target=_target(),
        longitudinal_offsets_m=(0.0,),
        lateral_offsets_m=(0.0,),
        max_acquisition_attempts=1,
        bootstrap_forward_unmeasured=True,
    )

    assert plan.planning_feasible is True
    assert plan.acquisition is not None and plan.acquisition.ok
    assert plan.support_status == "UNVERIFIED"
    assert plan.execution_ready is False
