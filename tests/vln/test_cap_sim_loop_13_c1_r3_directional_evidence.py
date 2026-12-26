"""CAP-SIM-LOOP-13-C1-R3 WP1: directional steering evidence consumption."""

from __future__ import annotations

import math
from datetime import datetime, timezone
from types import SimpleNamespace

from vln.carla.entry_reachability import (
    ClosedLoopEvidence,
    DIRECTIONAL_EVIDENCE_SCHEMA,
    DirectionalEvidenceEntry,
    DirectionalSteeringEvidence,
    EVIDENCE_QUALITY_REAL,
    LAYER_FEASIBLE,
    LAYER_INFEASIBLE,
    LAYER_UNKNOWN,
    MOTION_FORWARD,
    MOTION_REVERSE,
    STATUS_FEASIBLE_ACTUATOR,
    STATUS_FEASIBLE_CLOSED_LOOP,
    SteeringEvidenceValidityPolicy,
    TURN_LEFT,
    TURN_RIGHT,
    directional_evidence_from_samples,
    directional_required_steer_support,
    evaluate_entry_reachability,
    resolve_directional_support,
)

NOW = datetime(2026, 12, 21, 2, 43, 0, tzinfo=timezone.utc)


def _cmd_deg(support_deg: float) -> float:
    return support_deg / (math.degrees(math.radians(45.0)) * 0.9)


def _entry(
    key: str,
    *,
    status: str = "QUALIFIED",
    support_deg: float | None = 34.3,
    high_ratio: float | None = 1.05,
    usable: int = 260,
    high: int = 260,
    maneuvers: int = 3,
    reasons: tuple[str, ...] = (),
) -> DirectionalEvidenceEntry:
    motion, turn = {
        "forward_left": (MOTION_FORWARD, TURN_LEFT),
        "forward_right": (MOTION_FORWARD, TURN_RIGHT),
        "reverse_left": (MOTION_REVERSE, TURN_LEFT),
        "reverse_right": (MOTION_REVERSE, TURN_RIGHT),
        "pooled": (MOTION_FORWARD, TURN_LEFT),
    }[key]
    return DirectionalEvidenceEntry(
        direction_key=key,
        motion_mode=motion,
        turn_direction=turn,
        status=status,
        qualified=bool(status == "QUALIFIED"),
        reasons=tuple(reasons),
        total_records=usable,
        usable_records=usable,
        high_command_samples=high,
        independent_maneuvers=maneuvers,
        maneuver_ids=tuple(f"m{i}" for i in range(maneuvers)),
        response_ratio_low=(
            None if support_deg is None else _cmd_deg(support_deg)
        ),
        response_ratio_high=high_ratio,
        support_envelope_deg=support_deg,
        p10_support_deg=support_deg,
        freshness_ok=bool(status != "EXPIRED"),
        max_age_s=1800.0,
        captured_at=NOW.isoformat(),
        source_id="test_directional",
    )


def _evidence(
    *,
    left: DirectionalEvidenceEntry | None = None,
    right: DirectionalEvidenceEntry | None = None,
    pooled_support_deg: float = 34.2757,
) -> ClosedLoopEvidence:
    left = left or _entry("forward_left")
    right = right or _entry("forward_right")
    reverse_left = _entry(
        "reverse_left",
        status="UNKNOWN",
        support_deg=None,
        reasons=("reverse_steering_sign_unmeasured",),
    )
    reverse_right = _entry(
        "reverse_right",
        status="UNKNOWN",
        support_deg=None,
        reasons=("reverse_steering_sign_unmeasured",),
    )
    directional = DirectionalSteeringEvidence(
        schema=DIRECTIONAL_EVIDENCE_SCHEMA,
        entries={
            "forward_left": left,
            "forward_right": right,
            "reverse_left": reverse_left,
            "reverse_right": reverse_right,
            "pooled": _entry("pooled", support_deg=pooled_support_deg),
        },
        source_id="test_directional",
        source_episode_id="offline-test",
        source_telemetry_ref="synthetic",
        captured_at=NOW.isoformat(),
    )
    return ClosedLoopEvidence(
        source_id="paired_telemetry_analysis",
        provenance=("synthetic",),
        quality=EVIDENCE_QUALITY_REAL,
        vehicle="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        speed_range_mps=(0.1, 0.2),
        sample_count=290,
        high_command_sample_count=290,
        response_ratio_low=_cmd_deg(pooled_support_deg),
        response_ratio_median=0.95,
        response_ratio_high=1.05,
        max_observed_command=0.9,
        notes="",
        scope_notes="",
        captured_at=NOW.isoformat(),
        source_episode_id="offline-test",
        source_telemetry_ref="synthetic",
        measurement_method="synthetic test",
        support_envelope_deg=pooled_support_deg,
        directional_evidence=directional,
    )


def _arc_route(*, radius_m: float, turn: str, steps: int = 40):
    delta = math.radians(18.0)
    points = []
    for index in range(steps + 1):
        phi = delta * index / steps
        if turn == TURN_LEFT:
            x = radius_m * math.sin(phi)
            y = radius_m * (1.0 - math.cos(phi))
        else:
            x = radius_m * math.sin(phi)
            y = -radius_m * (1.0 - math.cos(phi))
        points.append((x, y))
    cumulative = [0.0]
    for index in range(1, len(points)):
        dx = points[index][0] - points[index - 1][0]
        dy = points[index][1] - points[index - 1][1]
        cumulative.append(cumulative[-1] + math.hypot(dx, dy))
    return SimpleNamespace(points=tuple(points), cumulative=tuple(cumulative))


def _right_route(demand_deg: float = 36.127):
    radius = 3.0 / math.tan(math.radians(demand_deg))
    return _arc_route(radius_m=radius, turn=TURN_RIGHT)


def _left_route(demand_deg: float = 36.127):
    radius = 3.0 / math.tan(math.radians(demand_deg))
    return _arc_route(radius_m=radius, turn=TURN_LEFT)


def test_left_sufficient_right_insufficient() -> None:
    evidence = _evidence(
        left=_entry("forward_left", status="QUALIFIED", support_deg=34.5),
        right=_entry(
            "forward_right",
            status="INSUFFICIENT",
            support_deg=None,
            reasons=("directional_usable_samples_insufficient:40<200",),
        ),
    )
    left = evaluate_entry_reachability(_left_route(33.0), closed_loop_evidence=evidence)
    right = evaluate_entry_reachability(_right_route(33.0), closed_loop_evidence=evidence)
    assert left.overall_reachability == STATUS_FEASIBLE_CLOSED_LOOP
    assert right.closed_loop_status == LAYER_UNKNOWN
    assert right.overall_reachability != STATUS_FEASIBLE_CLOSED_LOOP


def test_right_sufficient_left_insufficient() -> None:
    evidence = _evidence(
        left=_entry(
            "forward_left",
            status="INSUFFICIENT",
            support_deg=None,
            reasons=("directional_usable_samples_insufficient:40<200",),
        ),
        right=_entry("forward_right", status="QUALIFIED", support_deg=34.5),
    )
    right = evaluate_entry_reachability(_right_route(33.0), closed_loop_evidence=evidence)
    left = evaluate_entry_reachability(_left_route(33.0), closed_loop_evidence=evidence)
    assert right.overall_reachability == STATUS_FEASIBLE_CLOSED_LOOP
    assert left.overall_reachability != STATUS_FEASIBLE_CLOSED_LOOP


def test_pooled_sufficient_but_right_insufficient_cannot_use_pooled() -> None:
    evidence = _evidence(
        left=_entry("forward_left", status="QUALIFIED", support_deg=34.5),
        right=_entry(
            "forward_right",
            status="INSUFFICIENT",
            support_deg=None,
            reasons=("directional_evidence_insufficient",),
        ),
        pooled_support_deg=40.0,
    )
    result = evaluate_entry_reachability(_right_route(33.0), closed_loop_evidence=evidence)
    assert result.closed_loop_status == LAYER_UNKNOWN
    assert result.overall_reachability == STATUS_FEASIBLE_ACTUATOR
    assert any("directional" in reason for reason in result.reasons)


def test_forward_right_demand_exceeds_right_support() -> None:
    evidence = _evidence(
        right=_entry("forward_right", status="QUALIFIED", support_deg=31.0, high_ratio=1.2),
    )
    result = evaluate_entry_reachability(_right_route(36.127), closed_loop_evidence=evidence)
    assert result.closed_loop_status == LAYER_UNKNOWN
    assert any(
        "directional_required_steer_inside_evidence_gap" in reason
        for reason in result.reasons
    )


def test_forward_left_demand_exceeds_left_support() -> None:
    evidence = _evidence(
        left=_entry("forward_left", status="QUALIFIED", support_deg=31.0, high_ratio=1.2),
    )
    result = evaluate_entry_reachability(_left_route(36.127), closed_loop_evidence=evidence)
    assert result.closed_loop_status == LAYER_UNKNOWN
    assert any(
        "directional_required_steer_inside_evidence_gap" in reason
        for reason in result.reasons
    )


def test_reverse_left_cannot_use_forward_left_evidence() -> None:
    evidence = _evidence(left=_entry("forward_left", status="QUALIFIED", support_deg=40.0))
    demand = directional_required_steer_support(
        evidence,
        motion_mode=MOTION_REVERSE,
        turn_direction=TURN_LEFT,
        required_steer_deg=20.0,
    )
    assert demand["status"] == LAYER_UNKNOWN
    assert "reverse" in " ".join(demand["reasons"])
    route = evaluate_entry_reachability(
        _left_route(20.0),
        closed_loop_evidence=evidence,
        motion_directions=("REVERSE",),
    )
    assert route.closed_loop_status == LAYER_UNKNOWN
    assert any("reverse" in reason for reason in route.reasons)


def test_reverse_right_cannot_use_forward_right_evidence() -> None:
    evidence = _evidence(right=_entry("forward_right", status="QUALIFIED", support_deg=40.0))
    demand = directional_required_steer_support(
        evidence,
        motion_mode=MOTION_REVERSE,
        turn_direction=TURN_RIGHT,
        required_steer_deg=20.0,
    )
    assert demand["status"] == LAYER_UNKNOWN
    route = evaluate_entry_reachability(
        _right_route(20.0),
        closed_loop_evidence=evidence,
        motion_directions=("REVERSE",),
    )
    assert route.closed_loop_status == LAYER_UNKNOWN


def test_directional_evidence_expired_is_not_usable() -> None:
    evidence = _evidence(
        right=_entry(
            "forward_right",
            status="EXPIRED",
            support_deg=34.3,
            reasons=("directional_evidence_not_fresh:age_s=3600",),
        )
    )
    result = evaluate_entry_reachability(_right_route(33.0), closed_loop_evidence=evidence)
    assert result.closed_loop_status == LAYER_UNKNOWN
    assert "directional_evidence_expired" in " ".join(result.reasons)


def _sample(
    *,
    steer: float,
    yaw_implied: float,
    yaw_direction: str,
    status: str = "VALID",
    usable: bool = True,
    flags: tuple[str, ...] = (),
    step_id: str = "cal_s0",
    motion: str = "FORWARD",
    received_utc: str = "2026-12-21T02:42:28.937573+00:00",
) -> dict:
    return {
        "status": status,
        "flags": list(flags),
        "physics": {
            "motion_direction": motion,
            "yaw_direction": yaw_direction,
            "direction_consistency": (
                "CONSISTENT"
                if yaw_direction in ("POSITIVE", "NEGATIVE")
                else "NOT_APPLICABLE"
            ),
        },
        "usable": {"steer_response": usable},
        "values": {
            "steer_reference": {"value": steer},
            "yaw_implied_steer_ratio": {"value": yaw_implied},
        },
        "experiment": {"present": True, "step_id": step_id},
        "provenance": {
            "request_id": "cal-req",
            "received_utc": received_utc,
        },
    }


def test_invalid_samples_do_not_participate_and_direction_uses_actual_yaw() -> None:
    samples = []
    for index in range(120):
        samples.append(
            _sample(steer=0.8, yaw_implied=0.7, yaw_direction="POSITIVE", step_id="s0")
        )
        samples.append(
            _sample(steer=-0.8, yaw_implied=0.7, yaw_direction="NEGATIVE", step_id="s1")
        )
    # Invalid / inconsistent / unusable samples must be ignored.
    for _ in range(30):
        samples.append(
            _sample(
                steer=0.8,
                yaw_implied=0.7,
                yaw_direction="NEGATIVE",
                flags=("DIRECTION_INCONSISTENT",),
                step_id="bad1",
            )
        )
        samples.append(
            _sample(steer=0.8, yaw_implied=0.7, yaw_direction="POSITIVE", usable=False, step_id="bad2")
        )
        samples.append(
            _sample(steer=0.8, yaw_implied=0.7, yaw_direction="POSITIVE", status="PARTIAL", step_id="bad3")
        )
        # Command sign is positive but actual yaw is negative: direction must
        # come from actual yaw, so this sample cannot count as LEFT.
        samples.append(
            _sample(
                steer=0.8,
                yaw_implied=0.7,
                yaw_direction="NEGATIVE",
                flags=("DIRECTION_INCONSISTENT",),
                step_id="cmd_left_actual_right",
            )
        )
    evidence = directional_evidence_from_samples(
        samples, now_utc=NOW, source_id="unit", source_episode_id="unit"
    )
    left = evidence.entry(MOTION_FORWARD, TURN_LEFT)
    right = evidence.entry(MOTION_FORWARD, TURN_RIGHT)
    assert left is not None and right is not None
    assert left.total_records == 120
    assert right.total_records == 120
    assert left.usable_records == 120
    assert right.usable_records == 120


def test_maneuver_independence_insufficient_is_rejected() -> None:
    samples = [
        _sample(
            steer=0.8,
            yaw_implied=0.7,
            yaw_direction="POSITIVE",
            step_id="only_step",
        )
        for _ in range(240)
    ]
    evidence = directional_evidence_from_samples(
        samples, now_utc=NOW, source_id="unit", source_episode_id="unit"
    )
    left = evidence.entry(MOTION_FORWARD, TURN_LEFT)
    assert left is not None
    assert left.independent_maneuvers == 1
    assert left.status == "INSUFFICIENT"
    assert any(
        "directional_independent_maneuvers_insufficient" in reason
        for reason in left.reasons
    )


def test_unclear_or_missing_direction_returns_unknown() -> None:
    evidence = _evidence()
    missing = directional_required_steer_support(
        evidence,
        motion_mode=MOTION_FORWARD,
        turn_direction="UNKNOWN",
        required_steer_deg=20.0,
    )
    assert missing["status"] == LAYER_UNKNOWN
    assert "direction_not_specified" in " ".join(missing["reasons"])
    neutral = directional_evidence_from_samples(
        [
            _sample(
                steer=0.9,
                yaw_implied=0.7,
                yaw_direction="NEUTRAL",
                step_id="s0",
            )
            for _ in range(240)
        ],
        now_utc=NOW,
        source_id="unit",
        source_episode_id="unit",
    )
    assert neutral.entry(MOTION_FORWARD, TURN_LEFT).total_records == 0
    assert neutral.entry(MOTION_FORWARD, TURN_RIGHT).total_records == 0
    assert (
        directional_required_steer_support(
            ClosedLoopEvidence(
                source_id="x",
                provenance=("x",),
                quality=EVIDENCE_QUALITY_REAL,
                vehicle="v",
                map_name="m",
                speed_range_mps=(0.1, 0.2),
                sample_count=200,
                high_command_sample_count=50,
                response_ratio_low=_cmd_deg(34.0),
                response_ratio_median=0.9,
                response_ratio_high=1.0,
                max_observed_command=0.9,
                notes="",
                scope_notes="",
                captured_at=NOW.isoformat(),
                support_envelope_deg=34.0,
                directional_evidence=neutral,
            ),
            motion_mode=MOTION_FORWARD,
            turn_direction=TURN_LEFT,
            required_steer_deg=20.0,
        )["status"]
        == LAYER_UNKNOWN
    )


def test_sufficient_directional_evidence_allows_closed_loop_feasibility() -> None:
    evidence = _evidence(
        left=_entry("forward_left", status="QUALIFIED", support_deg=34.5),
        right=_entry("forward_right", status="QUALIFIED", support_deg=34.5),
    )
    result = evaluate_entry_reachability(
        _right_route(33.0), closed_loop_evidence=evidence
    )
    assert result.closed_loop_status == LAYER_FEASIBLE
    assert result.overall_reachability == STATUS_FEASIBLE_CLOSED_LOOP
    assert result.execution_ready is True
    assert result.directional_evidence_scope == "DIRECTIONAL"
    assert result.directional_support is not None
    right_resolution = resolve_directional_support(
        evidence, MOTION_FORWARD, TURN_RIGHT
    )
    assert right_resolution["qualified"] is True
    assert right_resolution["support_envelope_deg"] == 34.5
