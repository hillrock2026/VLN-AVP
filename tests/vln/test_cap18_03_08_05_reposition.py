"""CAP-18.03-08-05: production reposition planning and fresh-evidence tests.

Offline only: the real run-03 poses, bay geometry, footprint and obstacle probe
are used, but no CARLA, Taichu or Kernel call is made.
"""

from __future__ import annotations

import json
import math
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from vln.carla.alignment_scene import bay03_alignment_target
from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    SteeringEvidenceExpectation,
)
from vln.carla.parking_verdict import BAY03_POLYGON, PARKING_FOOTPRINT
from vln.carla.reposition_maneuvers import (
    REASON_BUDGET,
    REASON_EVIDENCE_STALE,
    REPOSITION_STATUS_FEASIBLE,
    REPOSITION_STATUS_INFEASIBLE,
    build_reposition_phases,
    plan_reposition,
)
from vln.parking.entry_recovery import evaluate_entry_start_feasibility

REPO_ROOT = Path(__file__).resolve().parents[2]
PROBE = REPO_ROOT / "docs" / "evidence" / "carla-07a" / "geometry_probe.json"

START = (-4.0633, -17.1743, math.radians(-89.7109))
STAGING = (-3.0734, -15.1693, math.radians(-89.7109))
ENTRY_ROUTE_LENGTH_M = 9.893
EXPECTATION = SteeringEvidenceExpectation(
    vehicle_id="vehicle.dodge.charger",
    map_name="Carla/Maps/UndergroundCarPark",
)


def _obstacles():
    payload = json.loads(PROBE.read_text(encoding="utf-8"))
    return tuple(tuple(point) for point in payload["obstacle_points"])


def _evidence(*, support_deg: float = 31.9725, captured_at=None):
    return ClosedLoopEvidence(
        source_id="cap18-03-08-04/run-03",
        provenance=("run-03",),
        quality="REAL_CARLA_INFERRED_FROM_YAW",
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.10, 0.35),
        sample_count=1035,
        high_command_sample_count=132,
        response_ratio_low=support_deg / (45.0 * 0.9),
        response_ratio_median=0.8457,
        response_ratio_high=0.9193,
        max_observed_command=0.7575,
        notes="fixture from run-03 paired response distribution",
        scope_notes="offline fixture; no motion",
        captured_at=captured_at or datetime.now(timezone.utc).isoformat(),
        source_episode_id="cap18-03-08-04-r3",
        source_telemetry_ref="kernel_bridge_transactions.jsonl",
        measurement_method=(
            "delta_eff = atan(wheelbase * yaw_rate / speed); "
            "ratio = |delta_eff| / (MAX_STEER_EFF * |steer|)"
        ),
        support_envelope_deg=support_deg,
    )


def _plan(**overrides):
    arguments = {
        "start_pose": START,
        "goal_pose": STAGING,
        "footprint": PARKING_FOOTPRINT,
        "obstacle_points": _obstacles(),
        "bay_polygon": tuple(BAY03_POLYGON),
        "entry_route_length_m": ENTRY_ROUTE_LENGTH_M,
        "total_budget_m": 15.0,
        "required_clearance_m": 0.20,
        "boundary_clearance_m": 0.10,
        "telemetry": {
            "evidence_valid": True,
            "support_envelope_deg": 31.9725,
        },
    }
    arguments.update(overrides)
    return plan_reposition(**arguments)


def test_reposition_finds_a_multi_phase_scene_derived_connection():
    plan = _plan()

    assert plan.status == REPOSITION_STATUS_FEASIBLE, plan.reasons
    selected = plan.selected
    assert selected is not None
    maneuver = selected.maneuver
    # The vehicle starts at the bay line; a same-heading connection needs a
    # cusp. The selected topology must be a real multi-segment maneuver, not a
    # hidden straight.
    assert maneuver.gear_transitions >= 1
    assert len(maneuver.primitives) >= 3
    assert selected.required_steer_deg is not None
    assert selected.required_steer_deg <= 45.0
    # Production normalized command clamp.
    assert selected.required_steer_deg <= 45.0 * 0.9 + 1e-9
    assert selected.min_obstacle_clearance_m is not None
    assert selected.min_obstacle_clearance_m >= 0.20
    assert selected.min_boundary_clearance_m is not None
    assert selected.min_boundary_clearance_m >= 0.10
    # Joint envelope: Entry route still fits the 15 m Entry budget and the
    # combined staging+Entry distance fits the Entry+Alignment envelope.
    assert ENTRY_ROUTE_LENGTH_M <= 15.0
    assert selected.total_budget_m <= 21.0


def test_reposition_phases_stop_at_the_cusp_and_change_direction():
    plan = _plan()
    assert plan.ok
    phases = build_reposition_phases(plan.selected.maneuver)

    assert len(phases) >= 2
    directions = [phase.direction for phase in phases]
    assert "REVERSE" in directions and "FORWARD" in directions
    # Every phase is bounded by the existing Alignment phase distance.
    for phase in phases:
        assert phase.length_m <= 1.30 + 1e-6
        assert len(phase.points) >= 2
    # Position continuity across the cusp.
    for before, after in zip(phases, phases[1:]):
        assert math.hypot(
            before.end_pose[0] - after.start_pose[0],
            before.end_pose[1] - after.start_pose[1],
        ) <= 1e-6


def test_reposition_rejects_stale_evidence():
    plan = _plan(
        telemetry={
            "evidence_valid": False,
            "evidence_reason": "evidence_expired",
            "support_envelope_deg": 31.9725,
        }
    )
    assert plan.status == REPOSITION_STATUS_INFEASIBLE
    assert plan.selected is None
    assert plan.search_space.get("reason_code") == REASON_EVIDENCE_STALE


def test_reposition_rejects_budget_overrun():
    plan = _plan(entry_route_length_m=15.5)
    assert plan.status != REPOSITION_STATUS_FEASIBLE
    codes = set(plan.search_space.get("rejection_reason_codes") or ())
    assert REASON_BUDGET in codes


def test_entry_feasibility_requires_closed_loop_readiness_on_fresh_evidence():
    target = bay03_alignment_target(
        task_id="cap18-03-08-05", obstacle_points=_obstacles()
    )
    feasibility = evaluate_entry_start_feasibility(
        target=target,
        pose=START,
        task_id="cap18-03-08-05",
        closed_loop_evidence=_evidence(),
        evidence_expectation=EXPECTATION,
        require_fresh_evidence=True,
    )
    # The historical Alignment pose is geometrically trackable through the
    # adaptive candidate but not execution-ready inside the measured support
    # envelope; the Alignment stage must not claim Entry feasible.
    assert feasibility.execution_ready is False
    assert feasibility.ok is False
    assert feasibility.evidence_status == "VALID"


def test_entry_feasibility_fails_closed_when_evidence_is_expired():
    target = bay03_alignment_target(
        task_id="cap18-03-08-05", obstacle_points=_obstacles()
    )
    stale = _evidence(
        captured_at=(datetime.now(timezone.utc) - timedelta(hours=2)).isoformat()
    )
    feasibility = evaluate_entry_start_feasibility(
        target=target,
        pose=START,
        task_id="cap18-03-08-05",
        closed_loop_evidence=stale,
        evidence_expectation=EXPECTATION,
        require_fresh_evidence=True,
    )
    assert feasibility.ok is False
    assert feasibility.execution_ready is False
    assert feasibility.evidence_status == "INVALID"
    assert any("closed_loop" in reason for reason in feasibility.reasons)


def test_entry_feasibility_requires_evidence_when_live_policy_is_on():
    target = bay03_alignment_target(
        task_id="cap18-03-08-05", obstacle_points=_obstacles()
    )
    feasibility = evaluate_entry_start_feasibility(
        target=target,
        pose=START,
        task_id="cap18-03-08-05",
        require_fresh_evidence=True,
    )
    assert feasibility.ok is False
    assert feasibility.execution_ready is False
    assert feasibility.evidence_status == "UNAVAILABLE"


def test_r6_reposition_keeps_steering_headroom_and_control_sign():
    from vln.carla.reposition_control import reposition_phase_command
    from vln.carla.route_control import cumulative_lengths

    plan = _plan(
        radius_factors=(2.0, 2.5),
        # Controller-geometry fixture: the R6 reverse S-curve needs a declared
        # reverse steering envelope. Production runs only get this when the
        # recorder has actually measured reverse support; an unmeasured reverse
        # arc is rejected (see test_cap18_03_08_09_direction_support.py).
        telemetry={
            "evidence_valid": True,
            "support_envelope_deg": 31.9725,
            "reverse_support_status": "MEASURED_AND_SUPPORTED",
            "reverse_support_envelope_deg": 45.0,
        },
    )
    assert plan.ok, plan.reasons
    assert "r6.00" in plan.selected.maneuver.maneuver_id
    phases = build_reposition_phases(plan.selected.maneuver)
    assert len(phases) >= 2

    commands = []
    for phase in phases:
        cumulative = list(cumulative_lengths(phase.points))
        commands.append(
            reposition_phase_command(
                direction=phase.direction,
                x=phase.start_pose[0],
                y=phase.start_pose[1],
                yaw_rad=phase.start_pose[2],
                speed_mps=0.0,
                points=list(phase.points),
                cumulative=cumulative,
                s=0.0,
                phase_length_m=float(cumulative[-1]),
            )
        )
    reverse_commands = [
        command.steer
        for phase, command in zip(phases, commands)
        if phase.direction == "REVERSE"
    ]
    # The S-curve turns right then left; the low-speed controller must have
    # real headroom below the 0.9 clamp instead of saturating the command.
    assert min(reverse_commands) < 0.0 < max(reverse_commands)
    for value in reverse_commands:
        assert abs(value) <= 0.65 + 1e-6
    # The final forward straight is not a steering command.
    forward = [
        command
        for phase, command in zip(phases, commands)
        if phase.direction == "FORWARD"
    ]
    assert all(abs(command.steer) <= 0.05 for command in forward)


def test_forward_s_topology_uses_only_reliable_segments():
    from vln.carla.reposition_control import reposition_phase_command
    from vln.carla.route_control import cumulative_lengths

    plan = _plan(prefer_topologies=("FORWARD_S_CURVE",))
    assert plan.ok, plan.reasons
    maneuver = plan.selected.maneuver
    assert maneuver.topology == "FORWARD_S_CURVE"
    # Reverse legs are straight (no reverse-arc tracking residual); the
    # lateral shift is carried by forward-only arcs.
    reverse_primitives = [
        primitive
        for primitive, direction in zip(maneuver.primitives, maneuver.directions)
        if direction == "REVERSE"
    ]
    assert reverse_primitives
    assert all(primitive.kind == "LINE" for primitive in reverse_primitives)
    assert any(
        primitive.kind == "ARC"
        for primitive, direction in zip(maneuver.primitives, maneuver.directions)
        if direction == "FORWARD"
    )
    assert plan.selected.required_steer_deg is not None
    assert plan.selected.required_steer_deg <= 31.9725 + 1e-9

    phases = build_reposition_phases(maneuver)
    forward_commands = []
    for phase in phases:
        cumulative = list(cumulative_lengths(phase.points))
        command = reposition_phase_command(
            direction=phase.direction,
            x=phase.start_pose[0],
            y=phase.start_pose[1],
            yaw_rad=phase.start_pose[2],
            speed_mps=0.0,
            points=list(phase.points),
            cumulative=cumulative,
            s=0.0,
            phase_length_m=float(cumulative[-1]),
        )
        if phase.direction == "FORWARD":
            forward_commands.append(command.steer)
    assert forward_commands
    assert all(abs(value) <= 0.70 + 1e-6 for value in forward_commands)


def test_reposition_contract_is_registered_as_a_kernel_motion_skill():
    from vln.skills.contract import SkillMode
    from vln.skills.production_stages import build_production_registry

    contract = build_production_registry().get("vln.motion.reposition")
    assert contract.execution_mode == SkillMode.MOTION
    assert contract.kernel_capability == "parking.move"
    assert contract.existing_stage == "reposition"