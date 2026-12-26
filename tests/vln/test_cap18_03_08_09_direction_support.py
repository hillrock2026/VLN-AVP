"""CAP-18.03-08-09: direction-resolved steering-support evidence.

The live recorder measures the forward steering response; it explicitly marks
the reverse steering sign as unmeasured.  These tests prove a reverse arc can
never inherit the forward measurement, while a reverse straight (zero steering
demand) remains selectable.
"""

from __future__ import annotations

import math

from vln.carla.north_w6_connector_search import Pose2D, line_primitive
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    DIRECTION_FORWARD,
    DIRECTION_REVERSE,
    RepositionManeuver,
    _evaluate_candidate,
    derive_reposition_maneuvers,
    plan_reposition,
)

START = (-4.0633, -17.1743, math.radians(-89.7109))
STAGING = (-3.0734, -15.1693, math.radians(-89.7109))
OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
BAY = tuple(BAY03_POLYGON)


def _evaluate(
    maneuver,
    *,
    telemetry,
    obstacles=OBSTACLES,
    bay=BAY,
    entry_route_length_m=9.0,
):
    return _evaluate_candidate(
        maneuver,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=obstacles,
        bay_polygon=bay,
        required_clearance_m=0.20,
        boundary_clearance_m=0.10,
        entry_route_length_m=entry_route_length_m,
        total_budget_m=15.0,
        alignment_budget_m=6.0,
        endpoint_position_tol_m=0.25,
        endpoint_heading_tol_deg=5.0,
        telemetry=telemetry,
    )


def _derived():
    return derive_reposition_maneuvers(
        start_pose=START,
        goal_pose=STAGING,
        wheelbase_m=3.0,
        max_steer_rad=math.radians(45.0),
        max_candidates=640,
        radius_factors=(1.25,),
    )


def _pick(predicate):
    for maneuver in _derived():
        if predicate(maneuver):
            return maneuver
    raise AssertionError("fixture derivation produced no matching topology")


def _reverse_arc_maneuver():
    return _pick(
        lambda maneuver: any(
            primitive.kind == "ARC"
            for primitive, direction in zip(
                maneuver.primitives, maneuver.directions
            )
            if direction == DIRECTION_REVERSE
        )
    )


def _forward_arc_maneuver():
    return _pick(
        lambda maneuver: all(
            direction == DIRECTION_FORWARD
            for direction in maneuver.directions
        )
        and any(
            primitive.kind == "ARC" for primitive in maneuver.primitives
        )
    )


def _mixed_arc_maneuver():
    def meaningful(maneuver) -> bool:
        demand = {
            direction: max(
                (
                    primitive.required_steer_deg(3.0)
                    for primitive, leg_direction in zip(
                        maneuver.primitives, maneuver.directions
                    )
                    if leg_direction == direction
                ),
                default=0.0,
            )
            for direction in (DIRECTION_FORWARD, DIRECTION_REVERSE)
        }
        return (
            any(
                primitive.kind == "ARC"
                for primitive in maneuver.primitives
            )
            and demand[DIRECTION_FORWARD] > 0.5
            and demand[DIRECTION_REVERSE] > 0.5
        )

    return _pick(meaningful)


def _reverse_straight_maneuver():
    return RepositionManeuver(
        maneuver_id="test-reverse-straight",
        topology="REVERSE_STRAIGHT",
        start_pose=(0.0, 0.0, 0.0),
        goal_pose=(1.0, 0.0, 0.0),
        primitives=(line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),),
        points=((0.0, 0.0), (1.0, 0.0)),
        directions=(DIRECTION_REVERSE,),
    )


def test_reverse_arc_cannot_inherit_the_forward_measurement():
    candidate = _evaluate(
        _reverse_arc_maneuver(),
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 45.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["reverse_steer_status"] == "UNMEASURED"
    assert candidate.telemetry["forward_steer_status"] in {
        "MEASURED_AND_SUPPORTED",
        "NOT_REQUIRED",
    }
    assert any(
        reason.startswith("reverse_steering_unmeasured")
        for reason in candidate.reasons
    ), candidate.reasons


def test_measured_reverse_envelope_supports_a_reverse_arc():
    candidate = _evaluate(
        _reverse_arc_maneuver(),
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 45.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )

    assert candidate.telemetry["reverse_steer_status"] == "MEASURED_AND_SUPPORTED"
    assert not any(
        "reverse" in reason for reason in candidate.reasons
    ), candidate.reasons


def test_reverse_envelope_below_demand_is_unsupported():
    candidate = _evaluate(
        _reverse_arc_maneuver(),
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 45.0,
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 10.0,
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["reverse_steer_status"] == (
        "MEASURED_BUT_UNSUPPORTED"
    )
    assert any(
        reason.startswith("reverse_telemetry_support")
        for reason in candidate.reasons
    ), candidate.reasons


def test_stale_evidence_is_reported_for_both_directions():
    candidate = _evaluate(
        _reverse_arc_maneuver(),
        telemetry={
            "evidence_valid": False,
            "evidence_reason": "evidence_expired",
            "support_envelope_deg": 45.0,
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["forward_steer_status"] == "STALE_OR_INVALID"
    assert candidate.telemetry["reverse_steer_status"] == "STALE_OR_INVALID"


def test_reverse_straight_needs_no_reverse_measurement():
    candidate = _evaluate(
        _reverse_straight_maneuver(),
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 10.0,
        },
    )

    assert candidate.telemetry["reverse_required_steer_deg"] == 0.0
    assert candidate.telemetry["reverse_steer_status"] == "NOT_REQUIRED"
    assert not any(
        reason.startswith("reverse_") for reason in candidate.reasons
    ), candidate.reasons


def test_default_plan_avoids_reverse_arcs_when_reverse_is_unmeasured():
    plan = plan_reposition(
        start_pose=START,
        goal_pose=STAGING,
        footprint=PARKING_FOOTPRINT,
        obstacle_points=OBSTACLES,
        bay_polygon=BAY,
        entry_route_length_m=9.893,
        total_budget_m=15.0,
        required_clearance_m=0.20,
        boundary_clearance_m=0.10,
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 31.9725,
        },
    )

    assert plan.ok is True, plan.reasons
    maneuver = plan.selected.maneuver
    reverse_kinds = [
        primitive.kind
        for primitive, direction in zip(
            maneuver.primitives, maneuver.directions
        )
        if direction == DIRECTION_REVERSE
    ]
    assert reverse_kinds, "the selected plan should keep a reverse leg"
    assert all(kind == "LINE" for kind in reverse_kinds)
    assert plan.selected.telemetry["reverse_steer_status"] in {
        "NOT_REQUIRED",
        "UNMEASURED",
    }
    assert plan.selected.telemetry["forward_steer_status"] == (
        "MEASURED_AND_SUPPORTED"
    )

def test_forward_arc_without_an_envelope_is_rejected():
    candidate = _evaluate(
        _forward_arc_maneuver(),
        telemetry={"evidence_valid": True},
    )

    assert candidate.feasible is False
    assert candidate.telemetry["forward_steer_status"] == "UNMEASURED"
    assert any(
        reason.startswith("forward_steering_unmeasured")
        for reason in candidate.reasons
    ), candidate.reasons


def test_forward_arc_above_its_envelope_is_rejected():
    candidate = _evaluate(
        _forward_arc_maneuver(),
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 5.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["forward_steer_status"] == (
        "MEASURED_BUT_UNSUPPORTED"
    )
    assert any(
        reason.startswith("telemetry_support")
        for reason in candidate.reasons
    ), candidate.reasons


def test_mixed_maneuver_needs_support_in_both_directions():
    maneuver = _mixed_arc_maneuver()

    forward_only = _evaluate(
        maneuver,
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 45.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
        },
    )
    assert forward_only.telemetry["forward_steer_status"] == (
        "MEASURED_AND_SUPPORTED"
    )
    assert forward_only.telemetry["reverse_steer_status"] == "UNMEASURED"
    assert any(
        reason.startswith("reverse_steering_unmeasured")
        for reason in forward_only.reasons
    )

    reverse_only = _evaluate(
        maneuver,
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 5.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )
    assert reverse_only.telemetry["forward_steer_status"] == (
        "MEASURED_BUT_UNSUPPORTED"
    )
    assert any(
        reason.startswith("telemetry_support")
        for reason in reverse_only.reasons
    )

    both = _evaluate(
        maneuver,
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 45.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )
    assert both.telemetry["forward_steer_status"] in (
        "MEASURED_AND_SUPPORTED",
        "NOT_REQUIRED",
    )
    assert both.telemetry["reverse_steer_status"] in (
        "MEASURED_AND_SUPPORTED",
        "NOT_REQUIRED",
    )
    assert not any(
        "steering_unmeasured" in reason or "telemetry_support" in reason
        for reason in both.reasons
    ), both.reasons


def test_straight_legs_need_no_steering_envelope():
    forward = _evaluate(
        RepositionManeuver(
            maneuver_id="test-forward-straight",
            topology="FORWARD_STRAIGHT",
            start_pose=(0.0, 0.0, 0.0),
            goal_pose=(1.0, 0.0, 0.0),
            primitives=(line_primitive(Pose2D(0.0, 0.0, 0.0), 1.0),),
            points=((0.0, 0.0), (1.0, 0.0)),
            directions=(DIRECTION_FORWARD,),
        ),
        telemetry={"evidence_valid": True},
    )
    assert forward.telemetry["forward_steer_status"] == "NOT_REQUIRED"
    assert not any(
        "steering_unmeasured" in reason or "telemetry_support" in reason
        for reason in forward.reasons
    )

    reverse = _evaluate(
        _reverse_straight_maneuver(),
        telemetry={"evidence_valid": True},
    )
    assert reverse.telemetry["reverse_steer_status"] == "NOT_REQUIRED"
    assert not any(
        "steering_unmeasured" in reason or "telemetry_support" in reason
        for reason in reverse.reasons
    )


def test_both_directions_stale_are_rejected():
    candidate = _evaluate(
        _mixed_arc_maneuver(),
        telemetry={
            "evidence_valid": False,
            "evidence_reason": "evidence_expired",
            "support_envelope_deg": 45.0,
            "forward_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["forward_steer_status"] == "STALE_OR_INVALID"
    assert candidate.telemetry["reverse_steer_status"] == "STALE_OR_INVALID"
    assert any(
        reason.startswith("evidence_stale") for reason in candidate.reasons
    )


def test_explicit_bootstrap_is_visible_and_never_measured_support():
    candidate = _evaluate(
        _forward_arc_maneuver(),
        telemetry={
            "evidence_valid": True,
            "bootstrap_forward_unmeasured": True,
            "bootstrap_scope": "path_acquisition",
        },
    )

    assert candidate.telemetry["forward_steer_status"] == (
        "UNMEASURED_BOOTSTRAP"
    )
    assert candidate.telemetry["forward_steer_status"] != "MEASURED_AND_SUPPORTED"
    assert not any(
        reason.startswith("forward_steering_unmeasured")
        for reason in candidate.reasons
    ), candidate.reasons


def test_bootstrap_never_covers_reverse_motion():
    candidate = _evaluate(
        _reverse_arc_maneuver(),
        telemetry={
            "evidence_valid": True,
            "bootstrap_forward_unmeasured": True,
            "bootstrap_scope": "path_acquisition",
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["reverse_steer_status"] == "UNMEASURED"
    assert any(
        reason.startswith("reverse_steering_unmeasured")
        for reason in candidate.reasons
    ), candidate.reasons


def test_bootstrap_does_not_cover_stale_evidence():
    candidate = _evaluate(
        _forward_arc_maneuver(),
        telemetry={
            "evidence_valid": False,
            "evidence_reason": "evidence_expired",
            "bootstrap_forward_unmeasured": True,
            "bootstrap_scope": "path_acquisition",
        },
    )

    assert candidate.feasible is False
    assert candidate.telemetry["forward_steer_status"] == "STALE_OR_INVALID"
