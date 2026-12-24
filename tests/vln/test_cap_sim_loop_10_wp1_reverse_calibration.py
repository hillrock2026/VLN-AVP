"""CAP-SIM-LOOP-10-WP1: offline reverse calibration infrastructure tests.

All tests are offline: no CARLA server, Kernel session/permit/HMAC token,
Taichu call or vehicle motion is created.  Telemetry records are synthesized
in the existing ``steering_telemetry`` envelope shape (plus one test built by
the real ``attach_production_step`` recorder with fake CARLA objects).
"""

from __future__ import annotations

import math
from datetime import datetime, timezone
from types import SimpleNamespace

import pytest

from vln.carla import reverse_calibration as rc
from vln.carla import reverse_calibration_protocol as protocol
from vln.carla import reverse_qualification as rq
from vln.carla import reverse_response_analysis as rra
from vln.carla import steering_telemetry
from vln.carla.operator_abort import OperatorAbortChannel

NOW = datetime(2026, 12, 18, 12, 0, 0, tzinfo=timezone.utc)
FRESH_CAPTURED = "2026-12-18T11:59:30+00:00"
STALE_CAPTURED = "2026-12-18T08:00:00+00:00"
UNSET = object()


def _record(
    *,
    request_id="req-rev-1",
    maneuver_id=None,
    transaction_maneuver_id=UNSET,
    pre_frame=10,
    pre_sim_time=1.0,
    dt=0.05,
    pre_x=0.0,
    pre_y=0.0,
    pre_yaw=0.0,
    post_x=None,
    post_y=None,
    post_yaw=None,
    speed=None,
    pre_speed=None,
    vx=None,
    vy=None,
    steer=0.6,
    readback_steer=None,
    reverse=True,
    command_reverse=UNSET,
    readback_reverse=UNSET,
    move="REVERSE",
    yaw_change=0.0,
    displacement=None,
    actor_id=101,
    captured_at=FRESH_CAPTURED,
    runtime_mode="simulation_development",
    simulation_development=True,
    production_evidence_allowed=False,
    direction=None,
    response_status="COMPLETE",
    end_frame_override=UNSET,
    response_frame_override=UNSET,
    response_sim_override=UNSET,
    extra_tx=None,
    extra_record=None,
    operator_abort=None,
    feedback_loss=None,
):
    if speed is None:
        speed = 0.0 if move == "STATIONARY" else 0.15
    if pre_speed is None:
        pre_speed = speed
    distance = (abs(displacement) if displacement is not None else speed * dt)
    sign = {"REVERSE": -1.0, "FORWARD": 1.0, "STATIONARY": 0.0}[move]
    heading_x = math.cos(math.radians(pre_yaw))
    heading_y = math.sin(math.radians(pre_yaw))
    if post_x is None:
        post_x = pre_x + sign * heading_x * distance
    if post_y is None:
        post_y = pre_y + sign * heading_y * distance
    if post_yaw is None:
        post_yaw = pre_yaw + yaw_change
    if vx is None:
        vx = sign * heading_x * speed
    if vy is None:
        vy = sign * heading_y * speed

    cmd_rev = reverse if command_reverse is UNSET else command_reverse
    rb_rev = reverse if readback_reverse is UNSET else readback_reverse
    if cmd_rev is None and rb_rev is None:
        gear = None
    else:
        gear = -1 if (cmd_rev if cmd_rev is not None else rb_rev) else 1
    if readback_steer is None:
        readback_steer = steer

    end_frame = (
        pre_frame + 1 if end_frame_override is UNSET else end_frame_override
    )
    response_frame = (
        pre_frame + 1
        if response_frame_override is UNSET
        else response_frame_override
    )
    response_sim = (
        pre_sim_time + dt if response_sim_override is UNSET else response_sim_override
    )
    context = {
        "source": "pre_tick_state_reads",
        "pre_frame": pre_frame,
        "pre_sim_time_s": pre_sim_time,
        "pre_x_m": pre_x,
        "pre_y_m": pre_y,
        "pre_z_m": 0.0,
        "pre_yaw_deg": pre_yaw,
        "pre_pitch_deg": 0.0,
        "pre_roll_deg": 0.0,
        "pre_speed_mps": pre_speed,
        "pre_speed_definition": "horizontal_xy_mps",
    }
    interval = {
        "interval_start_frame": pre_frame,
        "interval_start_sim_time_s": pre_sim_time,
        "interval_end_frame": end_frame,
        "interval_end_sim_time_s": pre_sim_time + dt,
        "interval_sim_seconds": dt,
        "command_submitted_before_tick": True,
        "command_submission_monotonic_ns": 123456789,
    }
    response = {
        "status": response_status,
        "frame": response_frame,
        "sim_time_s": response_sim,
        "ego_actor_id": actor_id,
        "transform": {
            "x_m": post_x,
            "y_m": post_y,
            "z_m": 0.0,
            "yaw_deg": post_yaw,
            "pitch_deg": 0.0,
            "roll_deg": 0.0,
        },
        "velocity_world_mps": {"x": vx, "y": vy, "z": 0.0},
        "speed_horizontal_mps": math.hypot(vx, vy),
        "speed_3d_mps": math.hypot(vx, vy),
        "errors": [],
    }
    command = {
        "steer": steer,
        "throttle": 0.4,
        "brake": 0.0,
        "reverse": cmd_rev,
        "hand_brake": False,
        "manual_gear_shift": False,
        "gear": gear,
        "steer_unit": rc.STEERING_COMMAND_UNIT,
        "steer_source": "simulation_calibration_schedule",
    }
    readback = {
        "evidence_level": "CONTROL_STATE_READBACK",
        "available": True,
        "steer": readback_steer,
        "throttle": 0.4,
        "brake": 0.0,
        "reverse": rb_rev,
        "hand_brake": False,
        "manual_gear_shift": False,
        "gear": gear,
        "error": None,
    }
    transaction = {
        "request_id": request_id,
        "intent_id": "intent-1",
        "session_id": "sess-1",
        "stage": "reverse_calibration",
        "run_id": "sim-rev-run-1",
        "vehicle_actor_id": actor_id,
        "captured_utc": captured_at,
        "runtime_mode": runtime_mode,
        "simulation_development": simulation_development,
        "production_evidence_allowed": production_evidence_allowed,
        "handler_finished": True,
        "status": "completed",
        "source": "simulation_reverse_calibration_recorder",
    }
    if transaction_maneuver_id is UNSET:
        # Explicit transaction maneuver_id keeps synthetic fixtures on the
        # verified-identity path (used by the R2 fallback tests explicitly).
        transaction["maneuver_id"] = (
            maneuver_id if maneuver_id is not None else f"maneuver:{request_id}"
        )
    elif transaction_maneuver_id is not None:
        transaction["maneuver_id"] = transaction_maneuver_id
    if maneuver_id is not None:
        transaction.setdefault("maneuver_id", maneuver_id)
    if direction is not None:
        transaction["direction"] = direction
    if operator_abort is not None:
        transaction["operator_abort"] = operator_abort
    if feedback_loss is not None:
        transaction["feedback_loss"] = feedback_loss
    if extra_tx:
        transaction.update(extra_tx)
    record = {
        "record_kind": "command_step",
        "telemetry_schema_version": "vln.carla.steering_telemetry.v1",
        "command_context": context,
        "command_interval": interval,
        "response_state": response,
        "command": command,
        "control_state_readback": readback,
        "transaction": transaction,
    }
    if extra_record:
        record.update(extra_record)
    return record


def _extract(record, **kwargs):
    return rc.extract_reverse_evidence(
        record,
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
        **kwargs,
    )


def _sets(records, **kwargs):
    return rc.extract_reverse_evidence_set(
        records,
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
        **kwargs,
    )


def _qualify(samples, policy=None):
    return rq.evaluate_reverse_qualification(
        samples,
        policy=policy or rq.ReverseQualificationPolicy(),
        now_utc=NOW,
    )


def _qualified_samples():
    specs = (
        ("req-left-06", 0.6, -0.20),
        ("req-left-08", 0.8, -0.20),
        ("req-right-06", -0.6, 0.20),
        ("req-right-08", -0.8, 0.20),
    )
    samples = []
    for request_id, steer, yaw_change in specs:
        for tick in range(4):
            record = _record(
                request_id=request_id,
                pre_frame=10 + tick,
                pre_sim_time=1.0 + 0.05 * tick,
                steer=steer,
                yaw_change=yaw_change,
            )
            samples.append(_extract(record))
    return samples


# ---------------------------------------------------------------------------
# WP1-B: evidence fields and direction verification
# ---------------------------------------------------------------------------


def test_reverse_command_with_valid_reverse_feedback_is_verified_from_feedback():
    record = _record(steer=0.6, yaw_change=-0.20)
    evidence = _extract(record)
    meta = evidence.to_metadata()

    assert evidence.direction == rc.DIRECTION_REVERSE
    assert evidence.sample_validity == rc.VALIDITY_VALID
    assert evidence.gear_state["command_direction"] == rc.DIRECTION_REVERSE
    assert evidence.normalized_steering == pytest.approx(0.6)
    assert evidence.steering_command_unit == rc.STEERING_COMMAND_UNIT
    assert evidence.actual_yaw_change == pytest.approx(-0.20)
    assert evidence.actual_curvature is not None
    assert evidence.evidence_provenance["simulation_development"] is True
    assert evidence.evidence_freshness["status"] == rc.FRESHNESS_FRESH
    assert evidence.command_feedback_pairing["status"] == rc.PAIRING_COMPLETE
    assert evidence.vehicle_actor_id == 101
    # Required schema fields are present and non-defaulted.
    for key in (
        "calibration_id",
        "simulation_run_id",
        "maneuver_id",
        "vehicle_actor_id",
        "direction",
        "gear_state",
        "steering_command",
        "steering_command_unit",
        "normalized_steering",
        "command_timestamp",
        "feedback_timestamp",
        "simulation_timestamp",
        "vehicle_position",
        "vehicle_yaw",
        "vehicle_velocity",
        "actual_displacement",
        "actual_yaw_change",
        "actual_curvature",
        "tracking_error",
        "command_feedback_pairing",
        "evidence_provenance",
        "evidence_freshness",
        "sample_validity",
        "invalidation_reason",
    ):
        assert key in meta


def test_direction_is_not_inferred_from_steering_or_reverse_command_when_stationary():
    record = _record(steer=0.6, move="STATIONARY", yaw_change=0.0, speed=0.0)
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_UNKNOWN
    assert evidence.sample_validity == rc.VALIDITY_INSUFFICIENT_EVIDENCE
    assert "vehicle_stationary" in evidence.invalidation_reason
    assert "reverse_command_without_verified_movement" in evidence.invalidation_reason
    assert evidence.actual_curvature is None
    assert evidence.gear_state["command_direction"] == rc.DIRECTION_REVERSE
    result = _qualify([evidence])
    assert result.status == rq.REVERSE_UNMEASURED
    assert result.qualified is False
    assert "reverse_command_without_verified_movement" in result.reasons


def test_missing_steering_command_and_velocity_are_not_defaulted_to_zero():
    record = _record()
    record["command"]["steer"] = None
    record["control_state_readback"]["steer"] = None
    evidence = _extract(record)
    assert evidence.steering_command is None
    assert evidence.normalized_steering is None
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "steering_command_missing" in evidence.invalidation_reason

    velocity_record = _record()
    velocity_record["response_state"]["velocity_world_mps"] = None
    velocity_evidence = _extract(velocity_record)
    assert velocity_evidence.direction == rc.DIRECTION_UNKNOWN
    assert velocity_evidence.sample_validity == rc.VALIDITY_INVALID
    assert "velocity_missing" in velocity_evidence.invalidation_reason


def test_reverse_ttl_is_not_extended_beyond_production_policy():
    from vln.carla.entry_reachability import (
        DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    )

    assert rc.PRODUCTION_EVIDENCE_TTL_S == float(
        DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s
    )
    assert (
        rc.ReverseCalibrationConfig().evidence_ttl_s
        == rc.PRODUCTION_EVIDENCE_TTL_S
    )
    assert (
        rq.ReverseQualificationPolicy().evidence_ttl_s
        == rc.PRODUCTION_EVIDENCE_TTL_S
    )


def test_reverse_command_with_forward_movement_is_rejected_conflict():
    record = _record(steer=0.6, move="FORWARD", yaw_change=0.20)
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_FORWARD
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "command_direction_conflict" in evidence.invalidation_reason
    result = _qualify([evidence])
    assert result.status == rq.REVERSE_REJECTED
    assert result.qualified is False


def test_forward_telemetry_supplied_to_reverse_qualification_is_excluded():
    record = _record(
        steer=0.6,
        reverse=False,
        move="FORWARD",
        yaw_change=0.20,
        direction=rc.DIRECTION_FORWARD,
    )
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_FORWARD
    assert evidence.sample_validity == rc.VALIDITY_VALID
    result = _qualify([evidence])
    assert result.status == rq.REVERSE_UNMEASURED
    assert result.qualified is False
    assert "forward_telemetry_excluded_not_reverse_evidence" in result.reasons
    assert result.metadata["forward_samples_excluded"] == 1


def test_missing_gear_state_fails_closed():
    record = _record(command_reverse=None, readback_reverse=None)
    evidence = _extract(record)
    assert evidence.gear_state["status"] == "MISSING"
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "gear_state_missing" in evidence.invalidation_reason
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_missing_feedback_timestamp_fails_closed():
    record = _record(response_sim_override=None)
    evidence = _extract(record)
    assert evidence.feedback_timestamp is None
    assert evidence.command_feedback_pairing["status"] == rc.PAIRING_INCOMPLETE
    assert "feedback_timestamp_missing" in evidence.invalidation_reason
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_command_feedback_frame_mismatch_fails_closed():
    record = _record(response_frame_override=12, end_frame_override=11)
    evidence = _extract(record)
    assert evidence.command_feedback_pairing["status"] == rc.PAIRING_MISMATCH
    assert "interval_end_frame_mismatch" in evidence.invalidation_reason
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_stale_reverse_evidence_is_distinct_status():
    record = _record(captured_at=STALE_CAPTURED)
    evidence = _extract(record)
    assert evidence.sample_validity == rc.VALIDITY_VALID
    assert evidence.evidence_freshness["status"] == rc.FRESHNESS_STALE
    result = _qualify([evidence])
    assert result.status == rq.REVERSE_EVIDENCE_STALE
    assert result.qualified is False


def test_yaw_wraparound_is_handled_without_false_direction():
    record = _record(pre_yaw=179.0, post_yaw=-179.0, move="REVERSE", speed=0.15)
    evidence = _extract(record)
    assert evidence.actual_yaw_change == pytest.approx(2.0, abs=1e-6)
    assert evidence.direction == rc.DIRECTION_REVERSE
    assert evidence.sample_validity == rc.VALIDITY_VALID
    assert evidence.actual_curvature is not None


def test_insufficient_displacement_produces_no_fake_curvature():
    record = _record(displacement=0.004, speed=0.15, yaw_change=-0.1)
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_REVERSE
    assert evidence.actual_curvature is None
    assert evidence.sample_validity == rc.VALIDITY_INSUFFICIENT_EVIDENCE
    assert "insufficient_motion_for_curvature" in evidence.invalidation_reason
    result = _qualify([evidence])
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False


def test_tracking_deviation_violation_fails_closed():
    record = _record(steer=0.6, readback_steer=1.0)
    evidence = _extract(record)
    assert evidence.tracking_error["violation"] is True
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "tracking_deviation_violation" in evidence.invalidation_reason
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_invalid_provenance_fails_closed():
    record = _record(
        runtime_mode="production_execution",
        simulation_development=False,
        production_evidence_allowed=True,
    )
    evidence = _extract(record)
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert any(
        reason.startswith("invalid_provenance")
        for reason in evidence.invalidation_reason
    )
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_missing_simulation_provenance_marker_fails_closed():
    record = _record(
        simulation_development=False,
        extra_tx={
            "runtime_mode": None,
            "simulation_development": False,
            "production_evidence_allowed": False,
        },
    )
    evidence = _extract(record)
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert (
        "invalid_provenance:simulation_development_marker_missing"
        in evidence.invalidation_reason
    )


# ---------------------------------------------------------------------------
# WP1-C: response analysis
# ---------------------------------------------------------------------------


def test_left_right_response_sign_is_measured_not_copied_from_forward():
    samples = _qualified_samples()
    report = rra.analyze_reverse_evidence(samples)
    by_side = report["steering_response"]["by_side"]
    assert by_side["LEFT"]["n"] == 8
    assert by_side["RIGHT"]["n"] == 8
    # Positive (left) command produces negative yaw in this synthetic reverse
    # data; right command produces positive yaw.  The analyzer reports the
    # measured sign and never assumes the forward (same-sign) convention.
    assert by_side["LEFT"]["observed_response_sign"] == "NEGATIVE"
    assert by_side["RIGHT"]["observed_response_sign"] == "POSITIVE"
    assert report["steering_response"]["assumed_from_forward_model"] is False
    assert by_side["LEFT"]["assumed_from_forward_model"] is False
    assert report["coverage"]["bidirectional"] is True
    assert report["counts"]["valid_reverse_samples"] == 16
    assert report["pairing_integrity"]["all_complete"] is True
    assert report["latency"]["status"] == "OBSERVED"


def test_reverse_qualification_qualified_is_bounded_and_not_execution_ready():
    samples = _qualified_samples()
    result = _qualify(samples)
    assert result.status == rq.REVERSE_QUALIFIED
    assert result.qualified is True
    assert result.execution_ready is False
    assert result.staging_execution_ready is False
    assert result.envelope["full_steering_envelope_claimed"] is False
    assert result.envelope["extrapolation_allowed"] is False
    assert result.envelope["observed_steer_bins"] == [
        "0.50<=|s|<0.70",
        "0.70<=|s|<=0.90",
    ]
    assert "0.00<=|s|<0.05" in result.envelope["unmeasured_steer_bins"]
    metadata = result.to_metadata()
    assert metadata["forward_qualification_isolated"] is True
    assert metadata["forward_evidence_used"] is False
    assert metadata["execution_ready"] is False


def test_single_verified_reverse_sample_does_not_qualify():
    samples = [_extract(_record())]
    assert samples[0].direction == rc.DIRECTION_REVERSE
    assert samples[0].sample_validity == rc.VALIDITY_VALID
    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False


def test_noisy_low_speed_measurements_fail_closed():
    samples = []
    specs = (
        ("req-noisy-left-06", 0.6, "left"),
        ("req-noisy-left-08", 0.8, "left"),
        ("req-noisy-right-06", -0.6, "right"),
        ("req-noisy-right-08", -0.8, "right"),
    )
    for request_id, steer, side in specs:
        for tick in range(4):
            if side == "left":
                yaw_change = -0.20 if tick % 2 == 0 else 0.20
            else:
                yaw_change = 0.20 if tick % 2 == 0 else -0.20
            samples.append(
                _extract(
                    _record(
                        request_id=request_id,
                        pre_frame=10 + tick,
                        pre_sim_time=1.0 + 0.05 * tick,
                        steer=steer,
                        yaw_change=yaw_change,
                    )
                )
            )
    report = rra.analyze_reverse_evidence(samples)
    assert report["steering_response"]["by_side"]["LEFT"][
        "response_consistency_fraction"
    ] == pytest.approx(0.5)
    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False
    assert any("response_not_discernible_from_noise" in r for r in result.reasons)


def test_incomplete_steering_coverage_degrades_and_preserves_unknown():
    samples = []
    for steer in (0.6, 0.8, 0.9):
        request_id = f"req-left-only-{steer}"
        for tick in range(4):
            samples.append(
                _extract(
                    _record(
                        request_id=request_id,
                        pre_frame=10 + tick,
                        pre_sim_time=1.0 + 0.05 * tick,
                        steer=steer,
                        yaw_change=-0.20,
                    )
                )
            )
    result = _qualify(samples)
    assert result.status == rq.REVERSE_DEGRADED
    assert result.qualified is False
    assert any("steering_side_unmeasured:RIGHT" in r for r in result.reasons)
    assert any(
        region["region"] == "steering_side=RIGHT"
        for region in result.envelope["unknown_steering_regions"]
    )
    assert result.envelope["full_steering_envelope_claimed"] is False


# ---------------------------------------------------------------------------
# Duplicate / ordering / mixed-direction integrity
# ---------------------------------------------------------------------------


def test_duplicate_sample_fails_closed():
    record = _record()
    samples, audit = _sets([record, record])
    assert audit["duplicate_samples"] == 1
    assert samples[1].sample_validity == rc.VALIDITY_INVALID
    assert "duplicate_sample" in samples[1].invalidation_reason
    assert _qualify(samples).status == rq.REVERSE_REJECTED


def test_out_of_order_timestamps_fail_closed():
    later = _record(request_id="req-order", pre_frame=11, pre_sim_time=1.05)
    earlier = _record(request_id="req-order", pre_frame=10, pre_sim_time=1.0)
    samples, audit = _sets([later, earlier])
    assert audit["out_of_order_samples"] == 1
    assert any(
        "out_of_order_timestamps" in sample.invalidation_reason
        for sample in samples
    )
    assert _qualify(samples).status == rq.REVERSE_REJECTED


def test_mixed_forward_reverse_samples_fail_closed():
    reverse_record = _record(request_id="req-mixed", pre_frame=10)
    forward_record = _record(
        request_id="req-mixed",
        pre_frame=11,
        pre_sim_time=1.05,
        steer=0.6,
        reverse=False,
        move="FORWARD",
        yaw_change=0.20,
    )
    transaction = {
        "request_id": "req-mixed",
        "intent_id": "intent-1",
        "session_id": "sess-1",
        "runtime_mode": "simulation_development",
        "simulation_development": True,
        "production_evidence_allowed": False,
        "captured_utc": FRESH_CAPTURED,
        "status": "completed",
        "handler_finished": True,
        "vehicle": {"records": [reverse_record, forward_record]},
    }
    samples, audit = rc.reverse_evidence_from_transactions(
        [transaction],
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
    )
    assert audit["mixed_direction_samples"] == 2
    assert all(
        "mixed_direction_in_maneuver" in sample.invalidation_reason
        for sample in samples
    )
    assert _qualify(samples).status == rq.REVERSE_REJECTED


# ---------------------------------------------------------------------------
# Operator abort / feedback loss
# ---------------------------------------------------------------------------


def test_operator_abort_evidence_is_rejected():
    evidence = _extract(_record(operator_abort=True))
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "operator_abort" in evidence.invalidation_reason
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_feedback_loss_evidence_is_rejected():
    evidence = _extract(_record(feedback_loss=True))
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "feedback_loss" in evidence.invalidation_reason
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_feedback_loss_by_large_interval_gap_is_rejected():
    evidence = _extract(_record(dt=0.60, end_frame_override=11))
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "feedback_loss" in evidence.invalidation_reason


# ---------------------------------------------------------------------------
# WP1-E: controlled protocol declaration and preconditions
# ---------------------------------------------------------------------------


def test_default_protocol_is_bounded_simulation_only_and_not_executed():
    spec = protocol.build_default_reverse_calibration_protocol()
    meta = spec.to_metadata()
    assert meta["totals"]["max_speed_cap_mps"] <= protocol.INITIAL_MAX_SPEED_MPS
    assert meta["totals"]["total_distance_m"] <= protocol.MAX_TOTAL_MOTION_DISTANCE_M
    assert meta["totals"]["total_sim_seconds"] <= protocol.MAX_TOTAL_SIM_SECONDS
    assert meta["limits"]["auto_expand_forbidden"] is True
    assert meta["limits"]["auto_speed_increase_forbidden"] is True
    assert meta["execution"]["auto_execute"] is False
    assert meta["execution"]["executed"] is False
    assert meta["execution"]["moves_vehicle"] is False
    assert meta["execution"]["simulation_development"] is True
    assert meta["execution"]["production_authorization"] is False
    assert all(step["direction"] == "REVERSE" for step in meta["steps"])
    assert any(step["steering_command"] > 0.01 for step in meta["steps"])
    assert any(step["steering_command"] < -0.01 for step in meta["steps"])
    assert all(step["stop_confirmation_required"] for step in meta["steps"])


def test_protocol_rejects_speed_and_distance_expansion():
    with pytest.raises(protocol.ProtocolError):
        protocol.ReverseProtocolStep(
            step_id="too-fast",
            steering_command=0.6,
            speed_cap_mps=0.20,
            max_sim_seconds=2.0,
            max_distance_m=0.10,
        ).validate(0)
    with pytest.raises(protocol.ProtocolError):
        protocol.ReverseProtocolStep(
            step_id="too-far",
            steering_command=0.6,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.40,
        ).validate(0)
    with pytest.raises(protocol.ProtocolError):
        protocol.ReverseProtocolStep(
            step_id="no-stop",
            steering_command=0.6,
            speed_cap_mps=0.15,
            max_sim_seconds=2.0,
            max_distance_m=0.10,
            stop_confirmation_required=False,
        ).validate(0)


def test_protocol_requires_left_and_right_sampling():
    spec = protocol.build_default_reverse_calibration_protocol()
    left_only = tuple(
        step for step in spec.steps if step.steering_command >= 0.0
    )
    broken = protocol.ReverseProtocolSpec(
        spec_id="left-only",
        description="invalid",
        steps=left_only,
        dt_s=spec.dt_s,
        stop_conditions=spec.stop_conditions,
        provenance=spec.provenance,
    )
    with pytest.raises(protocol.ProtocolError):
        broken.validate()


def _valid_area():
    return {
        "checked": True,
        "approved": True,
        "swept_area_clear": True,
        "boundary_clear": True,
        "obstacle_clear": True,
        "source": "operator_test_area_check",
        "observed_at_utc": FRESH_CAPTURED,
        "verified_extent_m": 1.20,
    }


def _valid_initial_state():
    return {
        "observed": True,
        "speed_mps": 0.0,
        "x_m": 0.0,
        "y_m": 0.0,
        "yaw_deg": 0.0,
        "vehicle_actor_id": 101,
        "collision_free": True,
        "observed_at_utc": FRESH_CAPTURED,
    }


def _valid_feedback():
    return {
        "available": True,
        "recording": True,
        "last_feedback_age_s": 0.05,
    }


def _preconditions(**overrides):
    spec = overrides.pop(
        "spec", protocol.build_default_reverse_calibration_protocol()
    )
    channel = overrides.pop("operator_channel", OperatorAbortChannel())
    params = {
        "spec": spec,
        "run_mode": "simulation_development",
        "explicit_user_authorization": True,
        "test_area": _valid_area(),
        "initial_state": _valid_initial_state(),
        "feedback_state": _valid_feedback(),
        "operator_channel": channel,
        "now_utc": NOW,
    }
    params.update(overrides)
    return protocol.evaluate_reverse_calibration_start_preconditions(**params)


def test_start_preconditions_allowed_only_when_all_gates_met():
    result = _preconditions()
    assert result["status"] == "ALLOWED"
    assert result["allowed"] is True
    assert result["reasons"] == []
    assert result["simulation_development"] is True
    assert result["production_authorization"] is False
    assert result["motion_executed"] is False
    assert result["auto_expand"] is False


@pytest.mark.parametrize(
    "overrides, expected_reason",
    [
        ({"explicit_user_authorization": False}, "explicit_user_authorization_required"),
        ({"run_mode": "production_execution"}, "run_mode_not_simulation_development"),
        ({"test_area": {**_valid_area(), "checked": False}}, "test_area_checked_not_confirmed"),
        ({"test_area": {**_valid_area(), "verified_extent_m": 0.5}}, "test_area_extent_insufficient"),
        (
            {"test_area": {**_valid_area(), "observed_at_utc": STALE_CAPTURED}},
            "test_area_stale",
        ),
        (
            {"initial_state": {**_valid_initial_state(), "speed_mps": 0.30}},
            "initial_state:vehicle_not_stopped",
        ),
        (
            {"initial_state": {**_valid_initial_state(), "observed": False}},
            "initial_state:vehicle_state_not_observed",
        ),
        (
            {"initial_state": {**_valid_initial_state(), "collision_free": False}},
            "initial_state_collision_free_not_confirmed",
        ),
        ({"feedback_state": {**_valid_feedback(), "available": False}}, "feedback_not_available"),
        ({"feedback_state": {**_valid_feedback(), "last_feedback_age_s": 0.5}}, "feedback_gap_out_of_bounds"),
    ],
)
def test_start_preconditions_refuse_missing_conditions(overrides, expected_reason):
    result = _preconditions(**overrides)
    assert result["status"] == "REFUSED"
    assert result["allowed"] is False
    assert any(expected_reason in reason for reason in result["reasons"])
    assert result["motion_executed"] is False


def test_start_preconditions_refuse_feedback_loss_and_abort():
    feedback_loss = _preconditions(
        feedback_state={**_valid_feedback(), "feedback_loss": True}
    )
    assert feedback_loss["status"] == "REFUSED"
    assert "feedback_loss_reported" in feedback_loss["reasons"]

    channel = OperatorAbortChannel()
    channel.request("operator_test_abort")
    aborted = _preconditions(operator_channel=channel)
    assert aborted["status"] == "REFUSED"
    assert "operator_abort_requested" in aborted["reasons"]


def test_start_preconditions_refuse_unavailable_operator_channel():
    result = _preconditions(operator_channel=None)
    assert result["status"] == "REFUSED"
    assert any(
        "operator_abort_channel_unavailable" in reason for reason in result["reasons"]
    )


def test_check_vehicle_stopped_fails_closed():
    assert protocol.check_vehicle_stopped({"observed": True, "speed_mps": 0.0})[
        "confirmed"
    ] is True
    assert protocol.check_vehicle_stopped({"observed": True, "speed_mps": 0.2})[
        "confirmed"
    ] is False
    assert protocol.check_vehicle_stopped({"speed_mps": 0.0})["confirmed"] is False
    assert protocol.check_vehicle_stopped({"observed": True})["confirmed"] is False
    assert protocol.check_vehicle_stopped(None)["confirmed"] is False


def _guard(**overrides):
    params = {
        "operator_channel": OperatorAbortChannel(),
        "elapsed_s": 0.5,
        "max_sim_seconds": 2.0,
        "distance_travelled_m": 0.05,
        "max_distance_m": 0.15,
        "speed_mps": 0.12,
        "max_speed_mps": 0.15,
        "feedback_gap_s": 0.05,
        "max_feedback_gap_s": 0.25,
        "emergency_stop_requested": False,
        "collision": False,
        "feedback_lost": False,
        "require_stop_confirmation": False,
        "stopped_confirmed": None,
    }
    params.update(overrides)
    return protocol.evaluate_reverse_calibration_runtime_guard(**params)


def test_runtime_guard_continue_only_when_clean():
    result = _guard()
    assert result["decision"] == "CONTINUE"
    assert result["continue_allowed"] is True
    assert result["reasons"] == []
    assert result["motion_executed"] is False


def test_runtime_guard_operator_abort_stops():
    channel = OperatorAbortChannel()
    channel.request("operator_input:abort")
    result = _guard(operator_channel=channel)
    assert result["decision"] == "STOP"
    assert "operator_abort" in result["reasons"]
    assert result["safe_stop_required"] is True


def test_runtime_guard_feedback_loss_stops():
    gap = _guard(feedback_gap_s=0.30)
    assert gap["decision"] == "STOP"
    assert "feedback_loss" in gap["reasons"]
    flagged = _guard(feedback_lost=True)
    assert flagged["decision"] == "STOP"
    assert "feedback_loss" in flagged["reasons"]
    missing = _guard(feedback_gap_s=None)
    assert missing["decision"] == "STOP"


def test_runtime_guard_enforces_timeout_distance_speed_and_stop_confirmation():
    assert "timeout" in _guard(elapsed_s=2.5)["reasons"]
    assert "distance_limit_exceeded" in _guard(distance_travelled_m=0.20)["reasons"]
    assert "speed_limit_exceeded" in _guard(speed_mps=0.16)["reasons"]
    assert "speed_limit_expansion_forbidden" in _guard(
        max_speed_mps=0.20
    )["reasons"]
    assert "distance_limit_expansion_forbidden" in _guard(
        max_distance_m=2.0
    )["reasons"]
    assert "emergency_stop" in _guard(emergency_stop_requested=True)["reasons"]
    assert "collision" in _guard(collision=True)["reasons"]
    assert "stop_confirmation_missing" in _guard(
        require_stop_confirmation=True, stopped_confirmed=False
    )["reasons"]
    assert any(
        reason.startswith("operator_abort_channel_unavailable")
        for reason in _guard(operator_channel=None)["reasons"]
    )


# ---------------------------------------------------------------------------
# Real recorder compatibility (fake CARLA surface, no motion)
# ---------------------------------------------------------------------------


def test_evidence_extracts_from_real_steering_telemetry_recorder():
    control = SimpleNamespace(
        steer=0.6,
        throttle=0.4,
        brake=0.0,
        reverse=True,
        hand_brake=False,
        manual_gear_shift=False,
        gear=-1,
    )
    ego = SimpleNamespace(
        id=101,
        type_id="vehicle.vln_test",
        get_control=lambda: control,
    )

    class _Vector:
        def __init__(self, x=0.0, y=0.0, z=0.0):
            self.x, self.y, self.z = x, y, z

    class _Transform:
        def __init__(self, x, y, yaw):
            self.location = SimpleNamespace(x=x, y=y, z=0.0)
            self.rotation = SimpleNamespace(yaw=yaw, pitch=0.0, roll=0.0)

    class _ActorSnapshot:
        def __init__(self):
            self._transform = _Transform(-0.0075, 0.0, -0.2)
            self._velocity = _Vector(-0.15, 0.0, 0.0)

        def get_transform(self):
            return self._transform

        def get_velocity(self):
            return self._velocity

        def get_angular_velocity(self):
            return _Vector(0.0, 0.0, 0.0)

        def get_acceleration(self):
            return _Vector(0.0, 0.0, 0.0)

    class _Snapshot:
        frame = 11
        timestamp = SimpleNamespace(elapsed_seconds=1.05)

        def find(self, actor_id):
            return _ActorSnapshot() if actor_id == 101 else None

    world = SimpleNamespace(get_snapshot=lambda: _Snapshot())
    record: dict = {}
    steering_telemetry.attach_production_step(
        record,
        carla_module=SimpleNamespace(),
        world=world,
        ego=ego,
        pre_state={
            "snapshot_frame": 10,
            "sim_timestamp": 1.0,
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "yaw": 0.0,
            "speed": 0.15,
        },
        command=control,
        transaction={
            "request_id": "req-real-recorder",
            "intent_id": "intent-1",
            "session_id": "sess-1",
            "stage": "reverse_calibration",
            "run_id": "sim-rev-run-1",
            "runtime_mode": "simulation_development",
            "simulation_development": True,
            "production_evidence_allowed": False,
        },
        stage="reverse_calibration",
        captured_utc=FRESH_CAPTURED,
    )
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_REVERSE
    assert evidence.vehicle_actor_id == 101
    assert evidence.normalized_steering == pytest.approx(0.6)
    assert evidence.command_feedback_pairing["status"] == rc.PAIRING_COMPLETE
    assert evidence.sample_validity == rc.VALIDITY_VALID


# ---------------------------------------------------------------------------
# CAP-SIM-LOOP-10-WP1-R1: independent motion-source qualification
# ---------------------------------------------------------------------------


def _sequence(
    request_id,
    steps,
    *,
    maneuver_id=None,
    frame_start=10,
    sim_start=1.0,
):
    samples = []
    tick = 0
    for steer, yaw_change, count in steps:
        for _ in range(count):
            samples.append(
                _extract(
                    _record(
                        request_id=request_id,
                        maneuver_id=maneuver_id,
                        pre_frame=frame_start + tick,
                        pre_sim_time=sim_start + 0.05 * tick,
                        steer=steer,
                        yaw_change=yaw_change,
                    )
                )
            )
            tick += 1
    return samples


def test_many_ticks_from_single_motion_cannot_qualify():
    samples = _sequence(
        "req-single-motion",
        (
            (0.6, -0.20, 10),
            (0.8, -0.20, 10),
            (-0.6, 0.20, 10),
            (-0.8, 0.20, 10),
        ),
        maneuver_id="motion-single",
    )
    assert len(samples) == 40
    assert all(s.sample_validity == rc.VALIDITY_VALID for s in samples)
    report = rra.analyze_reverse_evidence(samples)
    # Tick-level counts would look sufficient; independent motions are not.
    assert report["counts"]["valid_reverse_samples"] == 40
    assert report["coverage"]["bidirectional"] is True
    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False
    assert result.execution_ready is False
    assert result.staging_execution_ready is False
    assert any(
        "independent_motions_insufficient:LEFT:1<2" in reason
        for reason in result.reasons
    )
    assert any(
        "independent_motions_insufficient:RIGHT:1<2" in reason
        for reason in result.reasons
    )
    assert result.metadata["independent_motions"]["total"] == 1
    assert result.metadata["independent_motions"]["total_ticks"] == 40
    assert result.metadata["independent_motions"]["by_side"] == {
        "LEFT": 1,
        "RIGHT": 1,
    }


def test_left_and_right_each_only_one_motion_cannot_qualify():
    left = _sequence(
        "motion-left",
        ((0.6, -0.20, 4), (0.8, -0.20, 4)),
        maneuver_id="motion-left",
    )
    right = _sequence(
        "motion-right",
        ((-0.6, 0.20, 4), (-0.8, 0.20, 4)),
        maneuver_id="motion-right",
    )
    samples = left + right
    assert all(s.sample_validity == rc.VALIDITY_VALID for s in samples)
    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False
    assert any(
        "independent_motions_insufficient:LEFT:1<2" in reason
        for reason in result.reasons
    )
    assert any(
        "independent_motions_insufficient:RIGHT:1<2" in reason
        for reason in result.reasons
    )
    # Each steering bin is covered by only one motion; repeatability is not
    # proven by multiple ticks or by one motion crossing bins.
    cross = result.analysis["cross_motion_statistics"]
    assert cross["total_independent_motions"] == 2
    assert cross["by_side"]["LEFT"]["n_motions"] == 1
    assert cross["by_side"]["RIGHT"]["n_motions"] == 1
    for label in ("0.50<=|s|<0.70", "0.70<=|s|<=0.90"):
        assert cross["bins"][label]["LEFT"]["n_motions"] == 1
        assert cross["bins"][label]["RIGHT"]["n_motions"] == 1


def test_one_side_two_motions_other_side_one_motion_cannot_qualify():
    left_a = _sequence(
        "motion-left-a",
        ((0.6, -0.20, 4),),
        maneuver_id="motion-left-a",
    )
    left_b = _sequence(
        "motion-left-b",
        ((0.8, -0.20, 4),),
        maneuver_id="motion-left-b",
    )
    right = _sequence(
        "motion-right-only",
        ((-0.6, 0.20, 4), (-0.8, 0.20, 4)),
        maneuver_id="motion-right-only",
    )
    samples = left_a + left_b + right
    assert all(s.sample_validity == rc.VALIDITY_VALID for s in samples)
    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False
    assert any(
        "independent_motions_insufficient:RIGHT:1<2" in reason
        for reason in result.reasons
    )
    assert not any(
        "independent_motions_insufficient:LEFT" in reason
        for reason in result.reasons
    )
    assert result.metadata["independent_motions"]["by_side"] == {
        "LEFT": 2,
        "RIGHT": 1,
    }


def test_same_motion_with_different_request_metadata_cannot_fake_sources():
    left_a = _sequence(
        "req-a",
        ((0.6, -0.20, 4),),
        maneuver_id="motion-A",
    )
    left_b = _sequence(
        "req-b",
        ((0.8, -0.20, 4),),
        maneuver_id="motion-A",
        frame_start=30,
    )
    right_a = _sequence(
        "req-c",
        ((-0.6, 0.20, 4),),
        maneuver_id="motion-B",
    )
    right_b = _sequence(
        "req-d",
        ((-0.8, 0.20, 4),),
        maneuver_id="motion-B",
        frame_start=30,
    )
    result = _qualify(left_a + left_b + right_a + right_b)
    assert result.status == rq.REVERSE_REJECTED
    assert result.qualified is False
    assert any(
        "motion_source_identity_conflict:maneuver_request_metadata" in reason
        for reason in result.reasons
    )

    # Same request_id claimed by two different maneuvers is also a conflict.
    shared_a = _sequence(
        "req-shared", ((0.6, -0.20, 4),), maneuver_id="motion-X"
    )
    shared_b = _sequence(
        "req-shared",
        ((0.8, -0.20, 4),),
        maneuver_id="motion-Y",
        frame_start=30,
    )
    result_shared = _qualify(shared_a + shared_b)
    assert result_shared.status == rq.REVERSE_REJECTED
    assert any(
        "motion_source_identity_conflict:request_maneuver_metadata" in reason
        for reason in result_shared.reasons
    )


def test_missing_maneuver_or_request_identity_fails_closed():
    samples = _qualified_samples()
    metas = [s.to_metadata() for s in samples]
    metas[0]["maneuver_id"] = None
    metas[0]["evidence_provenance"]["maneuver_id"] = None
    result = _qualify(metas)
    assert result.status == rq.REVERSE_REJECTED
    assert any(
        "motion_source_identity_missing:maneuver_id" in reason
        for reason in result.reasons
    )

    metas_request = [s.to_metadata() for s in samples]
    metas_request[0]["evidence_provenance"]["request_id"] = None
    metas_request[0]["command_feedback_pairing"]["request_id"] = None
    result_request = _qualify(metas_request)
    assert result_request.status == rq.REVERSE_REJECTED
    assert any(
        "motion_source_identity_missing:request_id" in reason
        for reason in result_request.reasons
    )


def test_duplicate_samples_do_not_increase_independent_motion_count():
    left = _sequence(
        "motion-left",
        ((0.6, -0.20, 4), (0.8, -0.20, 4)),
        maneuver_id="motion-left",
    )
    right = _sequence(
        "motion-right",
        ((-0.6, 0.20, 4), (-0.8, 0.20, 4)),
        maneuver_id="motion-right",
    )
    duplicated = left + right + left + right
    assert len(duplicated) == 32
    result = _qualify(duplicated)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False
    assert result.metadata["independent_motions"]["total"] == 2
    assert result.metadata["independent_motions"]["total_ticks"] == 32
    assert result.metadata["independent_motions"]["by_side"] == {
        "LEFT": 1,
        "RIGHT": 1,
    }


def test_single_motion_spanning_multiple_bins_does_not_prove_repeatability():
    samples = _sequence(
        "motion-left-span",
        ((0.6, -0.20, 4), (0.8, -0.20, 4)),
        maneuver_id="motion-left-span",
    ) + _sequence(
        "motion-right-span",
        ((-0.6, 0.20, 4), (-0.8, 0.20, 4)),
        maneuver_id="motion-right-span",
    )
    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    cross = result.analysis["cross_motion_statistics"]
    assert cross["by_side"]["LEFT"]["n_motions"] == 1
    assert cross["by_side"]["LEFT"]["n_ticks"] == 8
    assert result.metadata["independent_motions"]["total"] == 2
    # One motion crossing two bins still yields one independent motion per bin.
    assert cross["bins"]["0.50<=|s|<0.70"]["LEFT"]["n_motions"] == 1
    assert cross["bins"]["0.70<=|s|<=0.90"]["LEFT"]["n_motions"] == 1


# ---------------------------------------------------------------------------
# CAP-SIM-LOOP-10-WP1-R1: P3 fail-closed test gaps
# ---------------------------------------------------------------------------


def test_displacement_and_velocity_sign_conflict_fails_closed():
    record = _record(move="REVERSE", vx=0.15, vy=0.0)
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_UNKNOWN
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "direction_sign_conflict" in evidence.invalidation_reason
    assert evidence.actual_curvature is None
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_feedback_timestamp_earlier_than_command_fails_closed():
    record = _record(pre_sim_time=1.0, response_sim_override=0.95)
    evidence = _extract(record)
    assert evidence.feedback_timestamp < evidence.command_timestamp
    assert "sim_time_non_monotonic" in evidence.invalidation_reason
    assert "interval_end_sim_time_mismatch" in evidence.invalidation_reason
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_nan_or_inf_steering_fails_closed(bad):
    record = _record()
    record["command"]["steer"] = bad
    record["control_state_readback"]["steer"] = bad
    evidence = _extract(record)
    assert evidence.steering_command is None
    assert evidence.normalized_steering is None
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "steering_command_missing" in evidence.invalidation_reason
    assert evidence.actual_curvature is None
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_nan_or_inf_velocity_fails_closed(bad):
    record = _record()
    record["response_state"]["velocity_world_mps"] = {"x": bad, "y": 0.0, "z": 0.0}
    evidence = _extract(record)
    assert evidence.direction == rc.DIRECTION_UNKNOWN
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "velocity_missing" in evidence.invalidation_reason
    assert evidence.actual_curvature is None
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_nan_or_inf_interval_fails_closed(bad):
    record = _record()
    record["command_interval"]["interval_sim_seconds"] = bad
    record["command_interval"]["interval_end_sim_time_s"] = bad
    evidence = _extract(record)
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert (
        "interval_sim_time_invalid" in evidence.invalidation_reason
        or "feedback_timestamp_missing" in evidence.invalidation_reason
    )
    assert evidence.actual_curvature is None
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def test_invalid_sample_curvature_is_none_and_preserves_raw_data():
    record = _record(steer=0.6, readback_steer=1.0, yaw_change=-0.20)
    evidence = _extract(record)
    assert evidence.sample_validity == rc.VALIDITY_INVALID
    assert "tracking_deviation_violation" in evidence.invalidation_reason
    assert evidence.actual_curvature is None
    assert evidence.actual_displacement["curvature_usable"] is False
    assert evidence.actual_displacement["curvature_status"] == (
        "NOT_USABLE_INVALID_SAMPLE"
    )
    # Raw measurement is preserved for audit but explicitly unusable.
    assert evidence.actual_displacement["raw_curvature_1_per_m"] is not None
    assert evidence.vehicle_position["post"]["x_m"] is not None
    report = rra.analyze_reverse_evidence([evidence])
    assert report["counts"]["valid_reverse_samples"] == 0
    assert report["sample_records"] == []
    assert report["steering_response"]["curvature_1_per_m"]["count"] == 0
    assert _qualify([evidence]).status == rq.REVERSE_REJECTED


def _uncertainty_boundary_samples(left_second_yaw: float):
    left_a = _sequence(
        "req-unc-left-a",
        ((0.6, -0.30, 4),),
        maneuver_id="req-unc-left-a",
    )
    left_b = _sequence(
        "req-unc-left-b",
        ((0.8, left_second_yaw, 4),),
        maneuver_id="req-unc-left-b",
    )
    right_a = _sequence(
        "req-unc-right-a",
        ((-0.6, 0.20, 4),),
        maneuver_id="req-unc-right-a",
    )
    right_b = _sequence(
        "req-unc-right-b",
        ((-0.8, 0.20, 4),),
        maneuver_id="req-unc-right-b",
    )
    return left_a + left_b + right_a + right_b


def test_uncertainty_threshold_near_boundary_behavior():
    # Two left motions with curvature magnitudes in ratio 3:1 give a
    # cross-motion relative 95% CI of 1.96*0.2/0.4 = 0.98, just below 1.0.
    under = _uncertainty_boundary_samples(-0.10)
    under_result = _qualify(under)
    under_cross = under_result.analysis["cross_motion_statistics"]
    under_rel = under_cross["by_side"]["LEFT"]["curvature_dispersion"][
        "relative_ci95"
    ]
    assert under_rel == pytest.approx(0.98, abs=5e-3)
    assert under_result.status == rq.REVERSE_QUALIFIED
    assert not any(
        "cross_motion_measurement_uncertainty_excessive" in reason
        for reason in under_result.reasons
    )

    # Slightly noisier second motion pushes the cross-motion relative CI just
    # above 1.0; the same data must fail closed as degraded.
    over = _uncertainty_boundary_samples(-0.095)
    over_result = _qualify(over)
    over_cross = over_result.analysis["cross_motion_statistics"]
    over_rel = over_cross["by_side"]["LEFT"]["curvature_dispersion"][
        "relative_ci95"
    ]
    assert over_rel > 1.0
    assert over_rel < 1.10
    assert over_result.status == rq.REVERSE_DEGRADED
    assert over_result.qualified is False
    assert any(
        "cross_motion_measurement_uncertainty_excessive:LEFT" in reason
        for reason in over_result.reasons
    )
    assert over_result.execution_ready is False
    assert over_result.staging_execution_ready is False


# ---------------------------------------------------------------------------
# CAP-SIM-LOOP-10-WP1-R2: INVALID curvature rebuild + maneuver provenance
# ---------------------------------------------------------------------------


def _transaction_wrapper(records, *, request_id="req-tx", maneuver_id=UNSET):
    transaction = {
        "request_id": request_id,
        "intent_id": "intent-1",
        "session_id": "sess-1",
        "runtime_mode": "simulation_development",
        "simulation_development": True,
        "production_evidence_allowed": False,
        "captured_utc": FRESH_CAPTURED,
        "status": "completed",
        "handler_finished": True,
        "vehicle": {"records": list(records)},
    }
    if maneuver_id is not UNSET and maneuver_id is not None:
        transaction["maneuver_id"] = maneuver_id
    return transaction


def test_r2_transaction_without_maneuver_id_marks_synthesized_and_preserves_marker():
    record = _record(
        request_id="req-fallback",
        transaction_maneuver_id=None,
        steer=0.6,
        yaw_change=-0.20,
    )
    assert "maneuver_id" not in record["transaction"]
    samples, audit = rc.reverse_evidence_from_transactions(
        [_transaction_wrapper([record], request_id="req-fallback")],
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
    )
    assert len(samples) == 1
    evidence = samples[0]
    assert evidence.sample_validity == rc.VALIDITY_VALID
    assert evidence.maneuver_id == "req-fallback"
    assert evidence.maneuver_id_synthesized is True
    assert evidence.maneuver_id_source == "request_id_fallback"
    assert evidence.evidence_provenance["maneuver_id_synthesized"] is True
    assert evidence.evidence_provenance["maneuver_id_source"] == "request_id_fallback"
    serialized = evidence.to_metadata()
    assert serialized["maneuver_id_synthesized"] is True
    assert serialized["maneuver_id_source"] == "request_id_fallback"
    assert serialized["evidence_provenance"]["maneuver_id_synthesized"] is True

    result = _qualify(samples)
    assert result.status == rq.REVERSE_INSUFFICIENT_EVIDENCE
    assert result.qualified is False
    assert "maneuver_identity_synthesized_not_independent_proof" in result.reasons
    summary = result.metadata["maneuver_identity_provenance"]
    assert summary["synthesized_maneuver_identity_samples"] == 1
    assert summary["verified_maneuver_identity_samples"] == 0
    assert summary["synthesized_identity_counts_as_independent_motion"] is False
    assert summary["physical_independence_proven_by_identity"] is False
    assert result.envelope["maneuver_identity_provenance"][
        "synthesized_maneuver_identity_samples"
    ] == 1
    rows = result.analysis["sample_records"]
    assert len(rows) == 1
    assert rows[0]["maneuver_id_synthesized"] is True
    assert rows[0]["maneuver_id_source"] == "request_id_fallback"
    result_meta = result.to_metadata()
    assert result_meta["metadata"]["maneuver_identity_provenance"][
        "synthesized_maneuver_identity_samples"
    ] == 1
    assert result_meta["metadata"]["maneuver_identity_boundary"][
        "physical_independence_proven_by_identity"
    ] is False


def test_r2_real_transaction_maneuver_id_is_not_synthesized_or_overwritten():
    record = _record(
        request_id="req-actual-request",
        transaction_maneuver_id="real-maneuver-001",
        steer=0.6,
        yaw_change=-0.20,
    )
    evidence = _extract(record)
    assert evidence.maneuver_id == "real-maneuver-001"
    assert evidence.maneuver_id_synthesized is False
    assert evidence.maneuver_id_source == "transaction.maneuver_id"
    assert evidence.evidence_provenance["maneuver_id_synthesized"] is False
    assert evidence.evidence_provenance["maneuver_id"] == "real-maneuver-001"
    serialized = evidence.to_metadata()
    assert serialized["maneuver_id"] == "real-maneuver-001"
    assert serialized["maneuver_id_synthesized"] is False

    samples, _ = rc.reverse_evidence_from_transactions(
        [
            _transaction_wrapper(
                [record],
                request_id="req-actual-request",
                maneuver_id="real-maneuver-001",
            )
        ],
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
    )
    assert samples[0].maneuver_id == "real-maneuver-001"
    assert samples[0].maneuver_id_synthesized is False

    qualified = _qualify(_qualified_samples())
    assert qualified.status == rq.REVERSE_QUALIFIED
    summary = qualified.metadata["maneuver_identity_provenance"]
    assert summary["verified_maneuver_identity_samples"] == 16
    assert summary["synthesized_maneuver_identity_samples"] == 0
    assert summary["physical_independence_proven_by_identity"] is False
    assert qualified.envelope["maneuver_identity_boundary"][
        "physical_independence_proven_by_identity"
    ] is False


def test_r2_missing_maneuver_identity_marker_fails_closed():
    metas = [s.to_metadata() for s in _qualified_samples()]
    metas[0].pop("maneuver_id_synthesized", None)
    metas[0].pop("maneuver_id_source", None)
    metas[0]["evidence_provenance"].pop("maneuver_id_synthesized", None)
    metas[0]["evidence_provenance"].pop("maneuver_id_source", None)
    result = _qualify(metas)
    assert result.status == rq.REVERSE_REJECTED
    assert any(
        "maneuver_identity_provenance_unknown" in reason
        for reason in result.reasons
    )


def test_r2_conflicting_maneuver_identity_marker_fails_closed():
    metas = [s.to_metadata() for s in _qualified_samples()]
    metas[0]["maneuver_id_synthesized"] = True
    assert metas[0]["evidence_provenance"]["maneuver_id_synthesized"] is False
    result = _qualify(metas)
    assert result.status == rq.REVERSE_REJECTED
    assert "maneuver_identity_provenance_conflict" in result.reasons


def test_r2_invalid_rebuild_from_duplicate_clears_curvature_but_preserves_valid():
    record = _record(request_id="req-dup-cur", steer=0.6, yaw_change=-0.20)
    samples, audit = _sets([record, record])
    first, second = samples
    assert audit["duplicate_samples"] == 1
    assert first.sample_validity == rc.VALIDITY_VALID
    assert first.actual_curvature is not None
    assert first.actual_displacement["curvature_usable"] is True
    assert first.actual_displacement["curvature_status"] == "COMPUTED"

    assert second.sample_validity == rc.VALIDITY_INVALID
    assert "duplicate_sample" in second.invalidation_reason
    assert second.actual_curvature is None
    assert second.actual_displacement["curvature_usable"] is False
    assert second.actual_displacement["curvature_status"] == (
        "NOT_USABLE_INVALID_SAMPLE"
    )
    assert second.actual_displacement["raw_curvature_1_per_m"] == pytest.approx(
        first.actual_curvature
    )
    # The original valid sample is untouched.
    assert first.actual_curvature == pytest.approx(
        samples[0].actual_curvature
    )
    assert first.to_metadata()["actual_displacement"]["curvature_usable"] is True


def test_r2_all_invalid_rebuild_paths_clear_curvature():
    # Duplicate path.
    duplicate = _record(request_id="req-cur-dup", pre_frame=10)
    dup_samples, _ = _sets([duplicate, duplicate])
    assert dup_samples[0].actual_curvature is not None
    assert dup_samples[1].sample_validity == rc.VALIDITY_INVALID
    assert dup_samples[1].actual_curvature is None
    assert dup_samples[1].actual_displacement["curvature_usable"] is False

    # Out-of-order path.
    later = _record(request_id="req-cur-order", pre_frame=11, pre_sim_time=1.05)
    earlier = _record(request_id="req-cur-order", pre_frame=10, pre_sim_time=1.0)
    order_samples, _ = _sets([later, earlier])
    assert order_samples[0].actual_curvature is not None
    assert order_samples[1].sample_validity == rc.VALIDITY_INVALID
    assert "out_of_order_timestamps" in order_samples[1].invalidation_reason
    assert order_samples[1].actual_curvature is None
    assert order_samples[1].actual_displacement["curvature_usable"] is False
    assert order_samples[1].actual_displacement["curvature_status"] == (
        "NOT_USABLE_INVALID_SAMPLE"
    )

    # Mixed-direction path invalidates every sample in the group.
    reverse_record = _record(
        request_id="req-cur-mixed", pre_frame=10, maneuver_id="motion-mixed"
    )
    forward_record = _record(
        request_id="req-cur-mixed",
        pre_frame=11,
        pre_sim_time=1.05,
        maneuver_id="motion-mixed",
        steer=0.6,
        reverse=False,
        move="FORWARD",
        yaw_change=0.20,
    )
    mixed_samples, _ = rc.reverse_evidence_from_transactions(
        [_transaction_wrapper([reverse_record, forward_record], request_id="req-cur-mixed")],
        config=rc.ReverseCalibrationConfig(),
        now_utc=NOW,
    )
    assert len(mixed_samples) == 2
    for sample in mixed_samples:
        assert sample.sample_validity == rc.VALIDITY_INVALID
        assert "mixed_direction_in_maneuver" in sample.invalidation_reason
        assert sample.actual_curvature is None
        assert sample.actual_displacement["curvature_usable"] is False
        assert sample.actual_displacement["curvature_status"] == (
            "NOT_USABLE_INVALID_SAMPLE"
        )
        assert sample.actual_displacement["raw_curvature_1_per_m"] is not None


def test_r2_invalid_sample_cannot_be_consumed_by_curvature_statistics():
    record = _record(request_id="req-cur-consume", steer=0.6, yaw_change=-0.20)
    samples, _ = _sets([record, record])
    valid_sample, invalid_sample = samples
    report = rra.analyze_reverse_evidence(samples)
    assert report["counts"]["valid_reverse_samples"] == 1
    assert len(report["sample_records"]) == 1
    assert report["sample_records"][0]["calibration_id"] == valid_sample.calibration_id
    assert report["steering_response"]["curvature_1_per_m"]["count"] == 1

    # Even a contradictory manual metadata copy (INVALID with numeric curvature)
    # is rejected from analysis and qualification.
    contradictory = valid_sample.to_metadata()
    contradictory["sample_validity"] = rc.VALIDITY_INVALID
    contradictory["invalidation_reason"] = ["manual_invalid"]
    contradictory["actual_displacement"]["curvature_usable"] = True
    report_manual = rra.analyze_reverse_evidence([contradictory])
    assert report_manual["counts"]["valid_reverse_samples"] == 0
    assert report_manual["sample_records"] == []
    assert report_manual["steering_response"]["curvature_1_per_m"]["count"] == 0

    # A valid metadata copy with curvature_usable=False cannot inject curvature.
    unusable = valid_sample.to_metadata()
    unusable["actual_displacement"]["curvature_usable"] = False
    report_unusable = rra.analyze_reverse_evidence([unusable])
    assert report_unusable["counts"]["valid_reverse_samples"] == 1
    assert report_unusable["sample_records"][0]["curvature_1_per_m"] is None
    assert report_unusable["steering_response"]["curvature_1_per_m"]["count"] == 0

    assert _qualify(samples).status == rq.REVERSE_REJECTED


def test_r2_repackaged_physical_motion_cannot_prove_independence():
    original = _sequence(
        "req-physical",
        ((0.6, -0.20, 4),),
        maneuver_id="physical-motion-1",
        frame_start=10,
    )
    repackaged = []
    for sample in original:
        meta = sample.to_metadata()
        meta["maneuver_id"] = "repackaged-motion-2"
        meta["maneuver_id_synthesized"] = False
        meta["maneuver_id_source"] = "transaction.maneuver_id"
        meta["evidence_provenance"]["maneuver_id"] = "repackaged-motion-2"
        meta["evidence_provenance"]["request_id"] = "req-repackaged"
        meta["evidence_provenance"]["maneuver_id_synthesized"] = False
        meta["evidence_provenance"]["maneuver_id_source"] = "transaction.maneuver_id"
        meta["command_feedback_pairing"]["request_id"] = "req-repackaged"
        repackaged.append(meta)
    combined = original + repackaged
    result = _qualify(combined)
    assert result.status == rq.REVERSE_REJECTED
    assert result.qualified is False
    assert any(
        "motion_source_identity_conflict:same_tick_multiple_sources" in reason
        for reason in result.reasons
    )
    assert result.metadata["maneuver_identity_boundary"][
        "physical_independence_proven_by_identity"
    ] is False
    assert result.metadata["maneuver_identity_boundary"][
        "identity_uniqueness_does_not_prove_physical_independence"
    ] is True
    policy = result.metadata["policy"]
    assert policy["min_independent_motions_per_side"] == 2
    assert policy["min_independent_motions_per_bin"] == 1
    assert result.execution_ready is False
    assert result.staging_execution_ready is False
