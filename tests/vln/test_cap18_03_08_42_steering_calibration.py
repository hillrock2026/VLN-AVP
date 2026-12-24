"""CAP-18.03-08-42: bounded production steering-evidence acquisition (offline).

No CARLA server, Agent-Kernel process/session/permit/HMAC, Taichu call or
vehicle motion is created.  The production functions are driven with the
shared fake-CARLA harness and explicit fake Kernel transport fixtures.
"""

from __future__ import annotations

import importlib.util
import json
import math
import os
import sys
import threading
import time
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

import pytest

from vln.carla import steering_calibration as sc
from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
)
from vln.carla.operator_abort import (
    OperatorAbortChannel,
    OperatorInputListener,
    read_operator_abort,
)
from vln.carla.parking_verdict import PARKING_FOOTPRINT
from vln.parking.alignment import AlignmentBudget

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN40E = REPO_ROOT / "artifacts/cap-18-03-08-40e-live-01/run-01"
TX40E = RUN40E / "approach/kernel_bridge_transactions.jsonl"
REPLAY_NOW = datetime(2026, 12, 16, 14, 25, tzinfo=timezone.utc)
FAR_OBSTACLES = ((100.0, 100.0), (101.0, 100.0), (100.0, 101.0))
FAR_BAY = ((90.0, 90.0), (95.0, 90.0), (95.0, 95.0), (90.0, 95.0))
BAY03 = ((-4.0, -19.89), (-14.4, -19.89), (-14.4, -22.39), (-4.0, -22.39))


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


CAP08 = _load_module(
    "cap42_cap08_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_08_alignment_recovery.py",
)
CAP38 = _load_module(
    "cap42_cap38_fixtures",
    REPO_ROOT / "tests" / "vln" / "test_cap18_03_08_38_cap37_closure.py",
)
CAP16 = _load_module(
    "cap42_cap16_fixtures",
    REPO_ROOT
    / "tests"
    / "vln"
    / "test_cap16_02_03_02a03b_steering_experiment_integration.py",
)
R1 = _load_module(
    "cap42_r2_r1_fixtures",
    REPO_ROOT
    / "tests"
    / "vln"
    / "test_cap18_03_08_40a_r1_authorization_boundary.py",
)
A02 = CAP08.A02

_UNIT_NAMES = iter(range(1, 100000))


@contextmanager
def _align():
    with CAP08._load_align(f"cap42_align_{next(_UNIT_NAMES)}") as align03:
        yield align03


def _target(
    *,
    bay_polygon=FAR_BAY,
    obstacle_points=FAR_OBSTACLES,
    tolerances=None,
):
    target = CAP08._RelocatableTarget(
        bay_polygon=tuple(bay_polygon),
        obstacle_points=tuple(obstacle_points),
    )
    if tolerances is not None:
        target = type(target)(
            **{**target.__dict__, "tolerances": tolerances}
        )
    return target


def _state(*, x=0.0, y=0.0, yaw_deg=0.0, speed=0.0, frame=100):
    return {
        "x": float(x),
        "y": float(y),
        "z": 5.8,
        "yaw_deg": float(yaw_deg),
        "yaw_rad": math.radians(float(yaw_deg)),
        "speed": float(speed),
        "frame": int(frame),
        "sim_time": 10.0,
    }


class _TestAbortChannel:
    """Test-only zero-argument callable channel (not production wiring)."""

    def __init__(self):
        self._event = threading.Event()

    def __call__(self) -> bool:
        return bool(self._event.is_set())

    def set(self) -> None:
        self._event.set()

    def clear(self) -> None:
        self._event.clear()

    def is_set(self) -> bool:
        return bool(self._event.is_set())


def _test_abort_channel():
    return _TestAbortChannel()


def _qualification(*, x=0.0, y=0.0, yaw_deg=0.0, deadline=100.0, target=None):
    return sc.qualify_calibration_trajectory(
        current_state=_state(x=x, y=y, yaw_deg=yaw_deg),
        target=target or _target(),
        scene_probe=lambda points: {"ok": True},
        deadline_remaining_s=deadline,
        experiment_id="cap42-cal-test",
    )


# ---------------------------------------------------------------------------
# Synthetic analyzer report samples (for accounting/provenance tests)
# ---------------------------------------------------------------------------


def _experiment_block(
    experiment_id="cap42-cal-test",
    *,
    tag_status="COMPLETE",
    missing_tags=(),
    step_id="cal_s0",
    request_id="req-cal",
    intent_id="intent-cal",
    session_id="session-cal",
    config_hash="cfg-hash",
):
    return {
        "present": True,
        "tag_status": tag_status,
        "used_in_grouping": True,
        "experiment_id": experiment_id,
        "step_id": step_id,
        "schedule_digest": "schedule-" + experiment_id,
        "experiment_spec_digest": "spec-" + experiment_id,
        "vehicle_configuration_hash": config_hash,
        "session_id": session_id,
        "intent_id": intent_id,
        "request_id": request_id,
        "binding_digest": "binding-" + experiment_id,
        "authority": "kernel.experiment.v2",
        "missing_tags": list(missing_tags),
        "configuration_hash_mismatch": False,
    }


def _absent_experiment_block():
    return {
        "present": False,
        "tag_status": "ABSENT",
        "used_in_grouping": False,
        "experiment_id": None,
        "step_id": None,
        "schedule_digest": None,
        "experiment_spec_digest": None,
        "vehicle_configuration_hash": None,
        "session_id": None,
        "intent_id": None,
        "request_id": None,
        "binding_digest": None,
        "authority": None,
    }


def _sample(
    index,
    *,
    steer,
    experiment=True,
    turn="LEFT",
    experiment_id="cap42-cal-test",
    request_id="req-cal",
    intent_id="intent-cal",
    session_id="session-cal",
    config_hash="cfg-hash",
    received_utc="2026-12-16T14:20:00+00:00",
    experiment_block=None,
    transaction_status="CONSISTENT",
):
    ratio = 0.85
    return {
        "sample_id": f"tx{index:03d}:r{index}",
        "transaction_label": f"tx{index:03d}",
        "record_index": index,
        "status": "VALID",
        "flags": [],
        "exclusion_reasons": [],
        "experiment": (
            experiment_block
            if experiment_block is not None
            else (
                _experiment_block(
                    experiment_id,
                    request_id=request_id,
                    intent_id=intent_id,
                    session_id=session_id,
                    config_hash=config_hash,
                )
                if experiment
                else _absent_experiment_block()
            )
        ),
        "transaction": {
            "present": True,
            "status": transaction_status,
            "session_id": session_id,
            "request_id": request_id,
            "intent_id": intent_id,
            "context_revision": 0,
        },
        "physics": {
            "motion_direction": "FORWARD",
            "speed_class": "MOVING",
            "turn_direction": turn,
            "yaw_direction": "POSITIVE" if turn == "LEFT" else "NEGATIVE",
            "direction_consistency": "CONSISTENT",
            "regime": "STEADY",
            "frame_gap_frames": 1,
        },
        "usable": {"steer_response": True, "primary": True},
        "values": {
            "steer_reference": {"value": float(steer)},
            "yaw_implied_steer_ratio": {"value": float(ratio)},
            "speed_horizontal_pre_mps": {"value": 0.12},
            "sample_interval_s": {"value": 0.05},
        },
        "provenance": {
            "run_id": "cap42-run",
            "configuration_hash": config_hash,
            "request_id": request_id,
            "intent_id": intent_id,
            "transaction_index": index,
            "transaction_status": "completed",
            "received_utc": received_utc,
        },
    }


def _report(samples, *, records_total=None):
    return {
        "sample_records": list(samples),
        "evidence": {
            "records_total": (
                len(samples) if records_total is None else records_total
            ),
            "paired_records": len(samples),
        },
    }


# ---------------------------------------------------------------------------
# 1/2. Dynamic schedule qualification + sufficiency-driven orchestration
# ---------------------------------------------------------------------------


def test_qualification_derives_bounded_high_command_schedule():
    q = _qualification()

    assert q.ok, q.reasons
    candidate = q.candidate
    assert candidate is not None
    spec = candidate.spec
    assert len(spec.steps) == sc.CALIBRATION_STEP_COUNT
    assert sum(step.max_distance_m for step in spec.steps) == pytest.approx(1.8)
    assert sum(step.max_sim_seconds for step in spec.steps) <= 20.0
    assert max(abs(step.steer) for step in spec.steps) >= 0.6
    assert max(abs(step.steer) for step in spec.steps) <= 0.9
    assert all(step.speed_cap_mps <= 0.35 for step in spec.steps)
    assert candidate.theoretical_max_samples == 300
    assert candidate.expected_samples_at_speed_cap == 300
    assert candidate.direction_coverage["bidirectional"] is True
    assert candidate.min_obstacle_clearance_m >= 0.20
    assert candidate.min_boundary_clearance_m >= 0.10
    assert candidate.stop_extension_m == pytest.approx(
        sc.CALIBRATION_STOP_EXTENSION_M
    )


def test_existing_fresh_evidence_skips_calibration(monkeypatch):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        evidence = SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="fixture",
            captured_at="2026-12-16T14:20:00+00:00",
            sample_count=250,
            high_command_sample_count=60,
            max_observed_command=0.9,
        )
        validity = SimpleNamespace(
            valid=True,
            live_eligible=True,
            structural_ok=True,
            freshness_ok=True,
            reasons=(),
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        )
        calibration_meta = {
            "source": "fresh_live_transactions",
            "population_scope": "calibration_only",
            "calibration_experiment_ids": ["cap42-cal-test"],
            "calibration_population_audit": {
                "population_scope": "calibration_only",
                "calibration_experiment_ids": ["cap42-cal-test"],
                "input_samples": 250,
                "included_samples": 250,
                "excluded_ordinary_samples": 0,
                "excluded_unrelated_experiment_samples": 0,
                "rejected_calibration_samples": 0,
                "rejection_reason_counts": {},
            },
            "transaction_verification_audit": {
                "verified_calibration_transactions": 1,
                "rejected_calibration_transactions": 0,
            },
            "provenance_audit": {
                "rejected_experiment_samples": 0,
                "rejected": [],
            },
            "calibration_valid_samples": 250,
            "sample_accounting": {
                "calibration_samples": {
                    "samples": 250,
                    "usable_steering_response_samples": 250,
                    "high_command_samples": 60,
                },
                "ordinary_samples": {"samples": 0},
                "experiment_samples": {"samples": 250},
            },
        }
        called = []
        monkeypatch.setattr(
            align03,
            "_execute_qualified_calibration",
            lambda **kwargs: called.append(kwargs) or {"ok": False},
        )
        monkeypatch.setattr(
            align03,
            "_calibration_target_steering_demand",
            lambda **kwargs: (30.0, 0.7, {"ok": True}),
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-skip"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            existing_evidence=evidence,
            existing_meta=calibration_meta,
            existing_validity=validity,
            evidence_was_probed=True,
        )

    assert outcome["ok"] is True
    assert outcome["skipped"] is True
    assert outcome["record"]["status"] == "SKIPPED_EVIDENCE_SUFFICIENT"
    assert called == []


def test_zero_high_command_requests_calibration_and_rechecks_contract(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        fresh_evidence = SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="fixture",
            captured_at="2026-12-16T14:20:00+00:00",
            sample_count=300,
            high_command_sample_count=300,
            max_observed_command=0.9,
        )
        fresh_validity = SimpleNamespace(
            valid=True,
            live_eligible=True,
            structural_ok=True,
            freshness_ok=True,
            reasons=(),
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        )
        accounting = {
            "ordinary_samples": {
                "samples": 0,
                "usable_steering_response_samples": 0,
                "high_command_samples": 0,
                "left_turn_samples": 0,
                "right_turn_samples": 0,
            },
            "experiment_samples": {
                "samples": 300,
                "usable_steering_response_samples": 300,
                "high_command_samples": 300,
                "left_turn_samples": 150,
                "right_turn_samples": 150,
            },
            "calibration_samples": {
                "samples": 300,
                "usable_steering_response_samples": 300,
                "high_command_samples": 300,
                "left_turn_samples": 150,
                "right_turn_samples": 150,
            },
            "by_experiment_id": {
                "cap42-cal-test": {
                    "samples": 300,
                    "usable_steering_response_samples": 300,
                    "high_command_samples": 300,
                    "left_turn_samples": 150,
                    "right_turn_samples": 150,
                }
            },
            "provenance_audit": {},
        }
        fresh_meta = {
            "source": "fresh_live_transactions",
            "population_scope": "calibration_only",
            "calibration_experiment_ids": ["cap42-cal-test"],
            "calibration_population_audit": {
                "population_scope": "calibration_only",
                "calibration_experiment_ids": ["cap42-cal-test"],
                "input_samples": 300,
                "included_samples": 300,
                "excluded_ordinary_samples": 0,
                "excluded_unrelated_experiment_samples": 0,
                "rejected_calibration_samples": 0,
                "rejection_reason_counts": {},
            },
            "transaction_verification_audit": {
                "verified_calibration_transactions": 1,
                "rejected_calibration_transactions": 0,
            },
            "calibration_valid_samples": 300,
            "sample_accounting": accounting,
            "provenance_audit": {
                "rejected_experiment_samples": 0,
                "rejected": [],
            },
        }
        execution_calls = []
        sequence = {"post_calls": 0}

        def fake_fresh(**kwargs):
            if kwargs.get("calibration_experiment_ids"):
                sequence["post_calls"] += 1
                return fresh_evidence, fresh_meta
            return None, {
                "source": "unavailable",
                "error": "ValueError: high-command samples insufficient: 0<50",
            }

        def fake_execute(**kwargs):
            execution_calls.append(kwargs)
            return {
                "ok": True,
                "status": "EXECUTED",
                "reasons": [],
                "request_id": "req-cal",
                "experiment_id": kwargs["experiment_id"],
                "stop_verified": True,
                "vehicle_stopped": True,
            }

        monkeypatch.setattr(align03, "_fresh_steering_evidence", fake_fresh)
        monkeypatch.setattr(
            align03, "_execute_qualified_calibration", fake_execute
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: fresh_validity,
        )
        monkeypatch.setattr(
            align03,
            "_calibration_target_steering_demand",
            lambda **kwargs: (30.0, 0.7, {"ok": True}),
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-cal"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            operator_abort=_test_abort_channel(),
            existing_evidence=None,
            existing_meta={
                "source": "unavailable",
                "error": "ValueError: high-command samples insufficient: 0<50",
            },
            existing_validity=None,
            evidence_was_probed=True,
        )

    assert len(execution_calls) == 1
    assert execution_calls[0]["qualification"].ok is True
    assert outcome["ok"] is True
    assert outcome["skipped"] is False
    assert sequence["post_calls"] == 1
    record = outcome["record"]
    assert record["status"] == (
        "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID"
    )
    assert record["bidirectional_calibration_claimed"] is True
    assert record["directional_coverage"]["bidirectional_claimed"] is True
    assert record["sample_adequacy"]["ok"] is True
    assert record["sample_adequacy"]["high_command_samples"] == 300


# ---------------------------------------------------------------------------
# 3/4. Scene/footprint/boundary/obstacle qualification fail-closed
# ---------------------------------------------------------------------------


def test_no_safe_space_rejects_calibration_at_tight_bay03_pose():
    target = SimpleNamespace(
        bay_id="bay03",
        target_id="bay03",
        task_id="cap42",
        footprint=PARKING_FOOTPRINT,
        bay_polygon=BAY03,
        obstacle_points=((-9.0, -19.4),),
        tolerances=SimpleNamespace(
            obstacle_clearance_m=0.20,
            boundary_clearance_m=0.10,
            stop_speed_mps=0.05,
        ),
    )
    q = sc.qualify_calibration_trajectory(
        current_state=_state(x=-4.0002, y=-17.1467, yaw_deg=-88.9437),
        target=target,
        scene_probe=lambda points: {"ok": True},
        deadline_remaining_s=100.0,
        experiment_id="cap42-tight",
    )

    assert q.ok is False
    assert q.status == "REJECTED"
    assert q.candidate is None
    assert "no_qualified_calibration_trajectory" in q.reasons
    rejections = q.metadata["rejections"]
    assert rejections
    assert any(
        any("boundary_clearance" in reason for reason in item["reasons"])
        for item in rejections
    )


def test_obstacle_or_scene_probe_conflict_rejects_calibration():
    # Obstacle directly on the predicted forward path.
    target = _target(
        obstacle_points=((0.0, 0.5), (0.0, 0.8), (0.1, 1.0))
    )
    q = sc.qualify_calibration_trajectory(
        current_state=_state(x=0.0, y=0.0, yaw_deg=90.0),
        target=target,
        scene_probe=lambda points: {"ok": True},
        deadline_remaining_s=100.0,
        experiment_id="cap42-obstacle",
    )
    assert q.ok is False
    assert any(
        any("obstacle_clearance" in reason for reason in item["reasons"])
        for item in q.metadata["rejections"]
    )

    # Live scene probe blocked -> rejected even with far static geometry.
    q2 = sc.qualify_calibration_trajectory(
        current_state=_state(x=0.0, y=0.0, yaw_deg=0.0),
        target=_target(),
        scene_probe=lambda points: {
            "ok": False,
            "blocked": True,
            "reasons": ["safety_ray_blocked"],
        },
        deadline_remaining_s=100.0,
        experiment_id="cap42-probe",
    )
    assert q2.ok is False
    assert "no_qualified_calibration_trajectory" in q2.reasons


def test_missing_scene_probe_or_moving_vehicle_fails_closed():
    q = sc.qualify_calibration_trajectory(
        current_state=_state(),
        target=_target(),
        scene_probe=None,
        deadline_remaining_s=100.0,
        experiment_id="cap42-noprobe",
    )
    assert q.ok is False
    assert "scene_probe_unavailable" in q.reasons

    q2 = sc.qualify_calibration_trajectory(
        current_state=_state(speed=0.2),
        target=_target(),
        scene_probe=lambda points: {"ok": True},
        deadline_remaining_s=100.0,
        experiment_id="cap42-moving",
    )
    assert q2.ok is False
    assert any("vehicle_not_stopped" in reason for reason in q2.reasons)


# ---------------------------------------------------------------------------
# 5/6. Sample adequacy, direction coverage and provenance accounting
# ---------------------------------------------------------------------------


def test_sample_accounting_separates_all_populations_and_directions():
    samples = (
        [
            _sample(i, steer=0.0, experiment=False, turn="STRAIGHT")
            for i in range(210)
        ]
        + [
            _sample(i, steer=0.70, experiment=True, turn="LEFT")
            for i in range(60)
        ]
        + [
            _sample(i, steer=-0.80, experiment=True, turn="RIGHT")
            for i in range(60)
        ]
    )
    filtered, audit = sc.sanitize_report_for_evidence(_report(samples))
    accounting = sc.account_evidence_report(
        filtered,
        now_utc=REPLAY_NOW,
        calibration_experiment_ids=["cap42-cal-test"],
    )
    assert audit["rejected_experiment_samples"] == 0
    assert accounting["paired_records"] == len(samples)
    assert accounting["forward_qualified_samples"] == len(samples)
    assert accounting["ordinary_samples"]["samples"] == 210
    assert accounting["experiment_samples"]["samples"] == 120
    assert accounting["experiment_samples"]["usable_steering_response_samples"] == 120
    assert accounting["experiment_samples"]["high_command_samples"] == 120
    assert accounting["experiment_samples"]["left_turn_samples"] == 60
    assert accounting["experiment_samples"]["right_turn_samples"] == 60
    assert accounting["experiment_samples"]["direction_coverage"] == "BIDIRECTIONAL"
    assert accounting["ordinary_samples"]["high_command_samples"] == 0
    assert accounting["by_experiment_id"]["cap42-cal-test"][
        "high_command_samples"
    ] == 120

    adequacy = sc.evaluate_sample_adequacy(
        accounting,
        policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
        require_calibration_high_command=True,
    )
    assert adequacy["ok"] is True
    assert adequacy["usable_samples"] == 330
    assert adequacy["bidirectional_coverage"] is True


def test_fewer_than_50_high_command_samples_is_safe_stop():
    samples = [
        _sample(i, steer=0.70, experiment=True, turn="LEFT")
        for i in range(49)
    ] + [
        _sample(i + 100, steer=0.0, experiment=False, turn="STRAIGHT")
        for i in range(300)
    ]
    filtered, _audit = sc.sanitize_report_for_evidence(_report(samples))
    accounting = sc.account_evidence_report(filtered, now_utc=REPLAY_NOW)
    adequacy = sc.evaluate_sample_adequacy(
        accounting,
        policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
        require_calibration_high_command=True,
    )
    assert adequacy["ok"] is False
    assert any(
        "high_command_samples_insufficient" in reason
        for reason in adequacy["reasons"]
    )
    assert any(
        "calibration_high_command_samples_insufficient" in reason
        for reason in adequacy["reasons"]
    )


def test_directional_coverage_one_sided_is_not_claimed_bidirectional():
    samples = [
        _sample(i, steer=0.70, experiment=True, turn="LEFT")
        for i in range(60)
    ] + [
        _sample(i + 1000, steer=0.0, experiment=False, turn="STRAIGHT")
        for i in range(200)
    ]
    filtered, _audit = sc.sanitize_report_for_evidence(_report(samples))
    accounting = sc.account_evidence_report(
        filtered,
        now_utc=REPLAY_NOW,
        calibration_experiment_ids=["cap42-cal-test"],
    )
    adequacy = sc.evaluate_sample_adequacy(
        accounting,
        policy=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
        require_calibration_high_command=True,
    )
    assert adequacy["bidirectional_coverage"] is False
    assert adequacy["bidirectional_claimed"] is False
    assert adequacy["directional_coverage"] == "LEFT_ONLY"
    assert any(
        "directional_coverage_not_bidirectional" in warning
        for warning in adequacy["warnings"]
    )


def test_missing_experiment_provenance_is_rejected_before_evidence():
    incomplete = _sample(
        1,
        steer=0.70,
        experiment=True,
        experiment_block=_experiment_block(
            tag_status="INCOMPLETE",
            missing_tags=("schedule_digest", "session_id"),
        ),
    )
    missing_tags = _sample(
        2,
        steer=0.70,
        experiment=True,
        experiment_block=_absent_experiment_block(),
    )
    wrong_session = _sample(
        3,
        steer=0.70,
        experiment=True,
        session_id="other-session",
    )
    valid = _sample(4, steer=0.70, experiment=True)
    report = _report([incomplete, missing_tags, wrong_session, valid])
    filtered, audit = sc.sanitize_report_for_evidence(
        report,
        session_id="session-cal",
        experimental_request_ids=["req-cal"],
    )
    assert len(filtered["sample_records"]) == 1
    assert filtered["sample_records"][0]["sample_id"].endswith(":r4")
    assert audit["rejected_experiment_samples"] == 3
    counts = audit["rejection_reason_counts"]
    assert counts["experiment_tag_incomplete"] >= 1
    assert counts["experiment_transaction_missing_experiment_tags"] >= 1
    assert counts["experiment_session_mismatch"] >= 1


def test_experiment_transaction_missing_provenance_is_rejected():
    if not TX40E.is_file():
        pytest.skip("CAP-40E telemetry artifact unavailable")
    transaction = json.loads(
        TX40E.read_text(encoding="utf-8").splitlines()[0]
    )
    # Claim experiment authorization without the required binding fields.
    transaction["authorization_verified"] = True
    transaction["experiment_id"] = "cap42-orphan"
    evidence, meta = sc.evidence_from_transactions(
        [transaction],
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap42-provenance",
        source_telemetry_ref=str(TX40E),
        now_utc=REPLAY_NOW,
    )
    assert evidence is None
    assert meta["source"] == "unavailable"
    audit = meta["provenance_audit"]
    assert audit["rejected_experiment_samples"] == 379
    assert (
        audit["rejection_reason_counts"][
            "experiment_transaction_invalid_provenance"
        ]
        == 379
    )


def test_ordinary_session_isolation_rejects_foreign_transaction_session():
    sample = _sample(
        1,
        steer=0.0,
        experiment=False,
        turn="STRAIGHT",
        session_id="old-session",
    )
    filtered, audit = sc.sanitize_report_for_evidence(
        _report([sample]), session_id="new-session"
    )
    assert filtered["sample_records"] == []
    assert audit["rejected_experiment_samples"] == 1
    assert (
        audit["rejection_reason_counts"]["transaction_session_mismatch"] == 1
    )


# ---------------------------------------------------------------------------
# 8/9. Freshness and deadline fail-closed
# ---------------------------------------------------------------------------


def test_expired_evidence_is_not_skipped_and_triggers_calibration(monkeypatch):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        expired_validity = SimpleNamespace(
            valid=False,
            live_eligible=False,
            reasons=("evidence_expired",),
            to_metadata=lambda: {
                "valid": False,
                "live_eligible": False,
                "reasons": ["evidence_expired"],
            },
        )
        calls = []
        monkeypatch.setattr(
            align03,
            "_execute_qualified_calibration",
            lambda **kwargs: calls.append(kwargs)
            or {"ok": False, "reasons": ["stop_after_spy"]},
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-expired"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            operator_abort=_test_abort_channel(),
            existing_evidence=SimpleNamespace(support_envelope_deg=31.0),
            existing_meta={"source": "fixture"},
            existing_validity=expired_validity,
            evidence_was_probed=True,
        )
    assert len(calls) == 1
    assert outcome["ok"] is False
    assert outcome["skipped"] is False


def test_expired_deadline_rejects_calibration_and_execution():
    q = _qualification(deadline=0.0)
    assert q.ok is False
    assert "evidence_deadline_expired:0.000" in q.reasons

    q_short = _qualification(deadline=12.0)
    assert q_short.ok is False
    assert any(
        "evidence_deadline_insufficient_for_consumption" in reason
        for reason in q_short.reasons
    )

    q_none = sc.qualify_calibration_trajectory(
        current_state=_state(),
        target=_target(),
        scene_probe=lambda points: {"ok": True},
        deadline_remaining_s=None,
        experiment_id="cap42-nodeadline",
    )
    assert q_none.ok is False
    assert "evidence_deadline_unavailable" in q_none.reasons


# ---------------------------------------------------------------------------
# 10/11. Kernel authorization lifecycle, unresolved/stop verification/abort
# ---------------------------------------------------------------------------


class _CalBridge:
    def __init__(self):
        self.handler = None
        self.permits = {}
        self.transactions = {}
        self.execution_states = {}
        self.revision = 0

    def set_handler(self, handler):
        self.handler = handler

    def register_permit(self, **kwargs):
        request_id = kwargs["request_id"]
        if request_id in self.permits:
            raise RuntimeError("duplicate permit")
        permit = SimpleNamespace(**kwargs)
        self.permits[request_id] = permit
        return permit

    def get_transaction(self, request_id):
        return self.transactions.get(request_id)

    def get_execution_state(self, request_id):
        return self.execution_states.get(request_id)

    def note_host_response(self, request_id, *, ok, error=None):
        return {"ok": ok, "error": error}


class _CalHost:
    def __init__(self, bridge, *, mode="ok"):
        self.bridge = bridge
        self.mode = mode
        self.requests = []

    def send(self, request):
        self.requests.append(request)
        payload = json.loads(request.payload)
        envelope = payload["experimental_authorization"]
        intent_id = payload["intent_id"]
        vehicle = {
            "status": "completed",
            "phase": "FORWARD_TO_STAGING",
            "stop_reason": "experiment_complete",
            "safety_stop": False,
            "phase_success": False,
            "stopped": True,
            "moved_m": 1.8,
            "travelled_m": 1.8,
            "sim_seconds": 15.0,
            "collision_count": 0,
            "pre_state": {"x": 0.0, "y": 0.0, "speed": 0.0},
            "post_state": {"x": 0.0, "y": -1.8, "speed": 0.0},
            "records": [
                {
                    "command": {
                        "steer_source": "experiment_schedule",
                        "steer": 0.7,
                    }
                }
            ],
        }
        if self.mode in (
            "operator_abort",
            "operator_abort_not_stopped",
        ):
            vehicle.update(
                stop_reason="experiment_operator_abort",
                safety_stop=True,
            )
        if self.mode in ("not_stopped", "operator_abort_not_stopped"):
            vehicle["stopped"] = False
        transaction = {
            "request_id": request.request_id,
            "intent_id": intent_id,
            "authorized": True,
            "authorization_verified": (
                self.mode != "not_authorization_verified"
            ),
            "handler_started": True,
            "handler_finished": True,
            "status": "completed",
            "stop_verified": self.mode != "stop_unverified",
            "stop_verification": {"stopped": self.mode != "stop_unverified"},
            "experiment_id": envelope["experiment_id"],
            "schedule_digest": envelope["schedule_digest"],
            "binding_digest": envelope["binding_digest"],
            "session_id": request.session_id,
            "context_revision": request.expected_context_revision,
            "authorization_key_id": "cap42-kid",
            "vehicle": vehicle,
        }
        self.bridge.revision += 1
        self.bridge.transactions[request.request_id] = transaction
        unresolved = self.mode == "unresolved"
        self.bridge.execution_states[request.request_id] = {
            "unresolved": unresolved,
            "classification": "handler_active" if unresolved else None,
            "host_failure": "timeout" if unresolved else None,
        }
        if self.mode == "transport_error":
            raise RuntimeError("handler timeout")
        return SimpleNamespace(
            request_id=request.request_id,
            ok=True,
            execution_status="completed",
            context_revision=request.expected_context_revision,
            error=None,
            output="{}",
        )


def _execution_fixture(monkeypatch, mode="ok", *, operator_abort=None):
    align03 = None
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        align03.TASK_ID = "cap42"
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda response, request, intent, transaction: (None, "{}"),
            raising=False,
        )
        session, ego = CAP08._session(align03, dx=0.0)
        bridge = _CalBridge()
        host = _CalHost(bridge, mode=mode)
        qualification = _qualification()
        assert qualification.ok, qualification.reasons
        authorization = SimpleNamespace(
            is_active=lambda **kwargs: True,
            expires_at="2099-01-01T00:00:00+00:00",
        )
        record = align03._execute_qualified_calibration(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-exec"),
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            collision_events=[],
            qualification=qualification,
            experiment_id="cap42-cal-test",
            deadline_remaining_s=100.0,
            authorization=authorization,
            operator_abort=(
                operator_abort
                if operator_abort is not None
                else _test_abort_channel()
            ),
        )
        return record, host, bridge, alignment_handler_calls(
            bridge, host
        )


def alignment_handler_calls(bridge, host):
    return {
        "requests": len(host.requests),
        "permits": len(bridge.permits),
        "transactions": len(bridge.transactions),
    }


def test_qualified_calibration_executes_through_single_use_kernel_permit(
    monkeypatch,
):
    record, host, bridge, counts = _execution_fixture(monkeypatch)

    assert record["ok"] is True, record.get("reasons")
    assert record["status"] == "EXECUTED"
    assert counts == {"requests": 1, "permits": 1, "transactions": 1}
    assert record["request_id"]
    assert record["intent_id"]
    assert record["capability_id"] == "parking.move"
    assert record["target"] is not None
    assert record["round_provenance"]["stage"] == "steering_calibration"
    assert record["round_provenance"]["capability_id"] == "parking.move"
    assert record["round_provenance"]["experiment_id"] == "cap42-cal-test"
    transaction = bridge.transactions[record["request_id"]]
    assert transaction["authorization_verified"] is True
    assert transaction["experiment_id"] == "cap42-cal-test"
    assert transaction["stop_verified"] is True
    assert bridge.permits[record["request_id"]].expected_authorization is not None
    assert record["execution"]["experiment_records"] == 1


@pytest.mark.parametrize(
    "mode, expected_reason",
    [
        ("not_authorization_verified", "calibration_transaction_not_authorization_verified"),
        ("stop_unverified", "calibration_stop_verification_failed"),
        ("unresolved", "calibration_execution_unresolved"),
        ("transport_error", "calibration_kernel_transport_failed"),
        ("not_stopped", "calibration_vehicle_not_confirmed_stopped"),
    ],
)
def test_bad_permit_unresolved_or_unverified_stop_fails_closed(
    monkeypatch, mode, expected_reason
):
    record, host, bridge, counts = _execution_fixture(monkeypatch, mode=mode)
    assert record["ok"] is False
    assert record["status"] == "SAFE_STOP"
    assert any(expected_reason in reason for reason in record["reasons"])
    assert counts["requests"] == 1
    assert counts["transactions"] == 1


def test_duplicate_permit_is_rejected_before_any_request(monkeypatch):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        align03.TASK_ID = "cap42"
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda response, request, intent, transaction: (None, "{}"),
            raising=False,
        )
        session, ego = CAP08._session(align03, dx=0.0)
        qualification = _qualification()
        authorization = SimpleNamespace(
            is_active=lambda **kwargs: True,
            expires_at="2099-01-01T00:00:00+00:00",
        )
        bridge = _CalBridge()
        host = _CalHost(bridge)
        first = align03._execute_qualified_calibration(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-dup"),
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            collision_events=[],
            qualification=qualification,
            experiment_id="cap42-cal-test",
            deadline_remaining_s=100.0,
            authorization=authorization,
            operator_abort=_test_abort_channel(),
        )
        assert first["ok"] is True
        second = align03._execute_qualified_calibration(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-dup"),
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            collision_events=[],
            qualification=qualification,
            experiment_id="cap42-cal-test",
            deadline_remaining_s=100.0,
            authorization=authorization,
            operator_abort=_test_abort_channel(),
        )
    assert second["ok"] is False
    assert any(
        "calibration_permit_registration_failed" in reason
        for reason in second["reasons"]
    )
    assert len(host.requests) == 1


def test_operator_abort_terminates_safely_and_verifies_stop(monkeypatch):
    # Abort requested before any Kernel request -> no motion request at all.
    record, _host, _bridge, counts = _execution_fixture(
        monkeypatch, operator_abort=lambda: True
    )
    assert record["ok"] is False
    assert "operator_abort_requested_before_calibration" in record["reasons"]
    assert counts["requests"] == 0

    # Abort surfaced by the execution result -> safe stop already verified.
    record2, _host2, _bridge2, counts2 = _execution_fixture(
        monkeypatch, mode="operator_abort"
    )
    assert record2["ok"] is False
    assert "calibration_operator_abort" in record2["reasons"]
    assert counts2["requests"] == 1

    # Production Alignment loop honours operator abort and brakes to stop.
    with _align() as align03:
        session, ego = CAP08._session(align03, dx=0.0)
        calls = {"n": 0}

        def abort():
            calls["n"] += 1
            return calls["n"] >= 1

        result = align03._drive_alignment_phase(
            session,
            ego,
            _target(),
            SimpleNamespace(
                phase="FORWARD_TO_STAGING",
                round_index=0,
                reverse=False,
                max_sim_seconds=1.0,
                max_distance_m=1.0,
            ),
            baseline_collisions=0,
            collision_events=[],
            operator_abort=abort,
        )
    assert result["stop_reason"] == "operator_abort"
    assert result["safety_stop"] is True
    assert result["stopped"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"


def test_post_calibration_insufficient_samples_never_continue_to_entry(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        fresh_validity = SimpleNamespace(
            valid=True,
            live_eligible=True,
            reasons=(),
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        )
        accounting = {
            "ordinary_samples": {
                "samples": 300,
                "usable_steering_response_samples": 300,
                "high_command_samples": 0,
                "left_turn_samples": 0,
                "right_turn_samples": 0,
            },
            "experiment_samples": {
                "samples": 40,
                "usable_steering_response_samples": 40,
                "high_command_samples": 40,
                "left_turn_samples": 40,
                "right_turn_samples": 0,
            },
            "calibration_samples": {
                "samples": 40,
                "usable_steering_response_samples": 40,
                "high_command_samples": 40,
                "left_turn_samples": 40,
                "right_turn_samples": 0,
            },
            "by_experiment_id": {
                "cap42-cal-test": {
                    "samples": 40,
                    "usable_steering_response_samples": 40,
                    "high_command_samples": 40,
                    "left_turn_samples": 40,
                    "right_turn_samples": 0,
                }
            },
        }
        fresh_meta = {
            "source": "fresh_live_transactions",
            "sample_accounting": accounting,
            "provenance_audit": {"rejected": []},
        }
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (
                SimpleNamespace(support_envelope_deg=31.0),
                fresh_meta,
            ),
        )
        monkeypatch.setattr(
            align03,
            "_execute_qualified_calibration",
            lambda **kwargs: {
                "ok": True,
                "status": "EXECUTED",
                "reasons": [],
                "request_id": "req-cal",
            },
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: fresh_validity,
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-insufficient"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            operator_abort=_test_abort_channel(),
            existing_evidence=None,
            existing_meta={"source": "unavailable"},
            existing_validity=None,
            evidence_was_probed=True,
        )
    assert outcome["ok"] is False
    assert outcome["skipped"] is False
    assert outcome["record"]["status"] == "SAFE_STOP"
    reasons = outcome["record"]["reasons"]
    assert any("high_command_samples_insufficient" in reason for reason in reasons)


def test_calibration_failure_is_never_retried_automatically(monkeypatch):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        execution_calls = []
        monkeypatch.setattr(
            align03,
            "_execute_qualified_calibration",
            lambda **kwargs: execution_calls.append(kwargs)
            or {
                "ok": False,
                "status": "SAFE_STOP",
                "reasons": ["calibration_safety_stop:collision"],
            },
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-noretry"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            operator_abort=_test_abort_channel(),
            existing_evidence=None,
            existing_meta={"source": "unavailable"},
            existing_validity=None,
            evidence_was_probed=True,
        )
    assert len(execution_calls) == 1
    assert outcome["ok"] is False
    assert outcome["record"]["status"] == "SAFE_STOP"


# ---------------------------------------------------------------------------
# 13. Production main-path wiring (initial Entry feasibility gate)
# ---------------------------------------------------------------------------


class _MainSession:
    def __init__(self, ego):
        self.world = SimpleNamespace(
            get_snapshot=lambda: SimpleNamespace(frame=100),
            get_map=lambda: SimpleNamespace(name="Carla/Maps/TestMap"),
            get_settings=lambda: SimpleNamespace(synchronous_mode=True),
            get_blueprint_library=lambda: SimpleNamespace(
                find=lambda name: SimpleNamespace(
                    set_attribute=lambda *a, **k: None
                )
            ),
            spawn_actor=lambda *args, **kwargs: SimpleNamespace(
                listen=lambda callback: None
            ),
        )
        self.actors = []
        self.client = SimpleNamespace(get_server_version=lambda: "0.10")

    def spawn_actor(self, *args, **kwargs):
        return SimpleNamespace(listen=lambda cb: None)

    def tick(self, n=1):
        pass

    def sim_time(self):
        return 10.0


def _run_main_initial(
    monkeypatch,
    tmp_path,
    *,
    acquisition_ok,
    verification_completed,
    probe_live_eligible,
    post_calibration_measurement=None,
    post_calibration_state=None,
    post_calibration_samples=None,
    pre_samples=None,
    post_verification_completed=None,
    post_verification_stage=None,
    post_verification_reasons=(),
    pre_verification_stage=None,
    runtime_operator_abort=None,
    on_acquisition=None,
    on_post_measure=None,
    entry_feasibility_ok=True,
    plan_calls_out=None,
    acquisition_responder=None,
    calibration_start_continuation=None,
    extra_args=(),
):
    tmp_path.mkdir(parents=True, exist_ok=True)
    with _align() as align03:
        target = SimpleNamespace(
            target_id="bay03",
            bay_id="bay03",
            slot_node_id="park_slot",
            approach_node_id="park_entry",
            footprint=PARKING_FOOTPRINT,
            tolerances=SimpleNamespace(stop_speed_mps=0.05),
            region_contains=lambda x, y: True,
            to_metadata=lambda: {"bay_id": "bay03"},
        )
        state = _state()
        measurement = CAP38._fake_alignment_measurement()
        pre_samples_list = list(pre_samples or [])

        def _ver(completed, stage, reasons=()):
            return SimpleNamespace(
                completed=completed,
                stage=stage,
                reasons=list(reasons),
                to_metadata=lambda: {
                    "completed": completed,
                    "stage": stage,
                    "reasons": list(reasons),
                },
            )

        pre_verification = _ver(
            verification_completed,
            (
                "ALIGNMENT_PENDING"
                if pre_verification_stage is None
                else pre_verification_stage
            ),
        )
        post_completed = (
            verification_completed
            if post_verification_completed is None
            else post_verification_completed
        )
        post_stage = (
            "ALIGNMENT_PENDING"
            if post_verification_stage is None
            else post_verification_stage
        )
        post_verification = _ver(
            post_completed, post_stage, post_verification_reasons
        )
        post_state_value = (
            state
            if post_calibration_state is None
            else post_calibration_state
        )
        post_measurement_value = (
            measurement
            if post_calibration_measurement is None
            else post_calibration_measurement
        )
        post_samples_list = list(
            pre_samples_list
            if post_calibration_samples is None
            else post_calibration_samples
        )
        feasibility = SimpleNamespace(
            ok=entry_feasibility_ok,
            reasons=() if entry_feasibility_ok else ("fixture_infeasible",),
            to_metadata=lambda: {
                "ok": entry_feasibility_ok,
                "reasons": [] if entry_feasibility_ok else ["fixture_infeasible"],
            },
        )
        authorization = SimpleNamespace(
            entry_authorization_id="entry-auth",
            expires_at="2099-01-01T00:00:00+00:00",
            is_active=lambda **kwargs: True,
            to_metadata=lambda: {"decision": "ALIGNMENT_AUTHORIZED"},
        )
        monkeypatch.setattr(
            align03,
            "load_binding_artifact",
            lambda path: SimpleNamespace(
                bay_id="bay03",
                slot_node_id="park_slot",
                to_metadata=lambda: {"bay_id": "bay03"},
            ),
        )
        monkeypatch.setattr(
            align03,
            "approach_state_from_result",
            lambda result: SimpleNamespace(
                matches_binding=lambda binding: True,
                pose={"x": 0.0, "y": 0.0, "z": 5.8, "yaw": 0.0},
            ),
        )
        monkeypatch.setattr(
            align03,
            "require_target_profile",
            lambda bay, slot: SimpleNamespace(
                approach_node_id="park_entry",
                alignment_target=lambda **kwargs: target,
            ),
        )
        monkeypatch.setattr(
            align03,
            "_load_entry_precondition",
            lambda *args, **kwargs: (
                authorization,
                {"observation_image_hashes": []},
            ),
        )
        monkeypatch.setattr(align03, "_load_obstacles", lambda path: ())
        monkeypatch.setattr(
            align03, "authorize_alignment", lambda *a, **k: authorization
        )
        monkeypatch.setattr(
            align03,
            "consume_alignment_authorization",
            lambda auth, **kwargs: auth,
        )
        monkeypatch.setattr(
            align03,
            "revoke_alignment_authorization",
            lambda auth, reason: auth,
        )
        measure_counter = {"n": 0}

        def fake_measure(*args, **kwargs):
            index = measure_counter["n"]
            measure_counter["n"] += 1
            if index == 0:
                return measurement, state, pre_samples_list
            if on_post_measure is not None:
                on_post_measure()
            return (
                post_measurement_value,
                post_state_value,
                post_samples_list,
            )

        verify_counter = {"n": 0}

        def fake_verify(*args, **kwargs):
            index = verify_counter["n"]
            verify_counter["n"] += 1
            return pre_verification if index == 0 else post_verification

        monkeypatch.setattr(align03, "_measure", fake_measure)
        monkeypatch.setattr(
            align03, "measure_alignment", lambda *args, **kwargs: measurement
        )
        monkeypatch.setattr(align03, "verify_alignment", fake_verify)
        monkeypatch.setattr(
            align03,
            "alignment_completion_succeeded",
            lambda **kwargs: bool(
                kwargs.get("final_verification_completed")
                and kwargs.get("entry_feasibility_ok")
            ),
        )
        route_refused = SimpleNamespace(
            status="REFUSED",
            ok=False,
            reason="cap42_r1_test_stop",
            plan=None,
            to_metadata=lambda: {"status": "REFUSED", "reason": "cap42_r1_test_stop"},
        )

        def fake_plan_alignment_round(*args, **kwargs):
            if plan_calls_out is not None:
                plan_calls_out.append({"args": args, "kwargs": kwargs})
            return route_refused

        monkeypatch.setattr(
            align03, "plan_alignment_round", fake_plan_alignment_round
        )
        monkeypatch.setattr(
            align03,
            "alignment_overall_improved",
            lambda *args, **kwargs: (True, ()),
        )
        monkeypatch.setattr(
            align03, "validate_alignment_poses", lambda *args, **kwargs: []
        )
        monkeypatch.setattr(
            align03,
            "alignment_phase_command",
            lambda *args, **kwargs: A02._fake_command(True),
        )
        monkeypatch.setattr(
            align03,
            "measure_alignment",
            lambda *args, **kwargs: measurement,
        )
        monkeypatch.setattr(
            align03.nav01b,
            "safety_check",
            lambda *args, **kwargs: (False, None, None),
        )
        probe_evidence = SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="probe",
            captured_at="2026-12-16T14:20:00+00:00",
        )
        probe_validity = SimpleNamespace(
            valid=probe_live_eligible,
            live_eligible=probe_live_eligible,
            reasons=() if probe_live_eligible else ("evidence_expired",),
            to_metadata=lambda: {
                "valid": probe_live_eligible,
                "live_eligible": probe_live_eligible,
            },
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (
                probe_evidence if probe_live_eligible else None,
                (
                    {"source": "fixture"}
                    if probe_live_eligible
                    else {
                        "source": "unavailable",
                        "error": "ValueError: high-command samples insufficient: 0<50",
                    }
                ),
            ),
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: probe_validity,
        )
        feasibility_calls = []
        monkeypatch.setattr(
            align03,
            "_evaluate_entry_feasibility_live",
            lambda **kwargs: (
                feasibility_calls.append(kwargs) or (feasibility, {"source": "fixture"})
            ),
        )
        acquisition_calls = []

        def fake_acquisition(**kwargs):
            acquisition_calls.append(kwargs)
            if on_acquisition is not None:
                on_acquisition(kwargs)
            if acquisition_responder is not None:
                return acquisition_responder(kwargs)
            if acquisition_ok:
                return {
                    "ok": True,
                    "skipped": False,
                    "evidence": probe_evidence,
                    "meta": {"source": "fresh_live_transactions"},
                    "validity": probe_validity,
                    "record": {
                        "status": "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID",
                        "ok": True,
                        "reasons": [],
                    },
                }
            return {
                "ok": False,
                "skipped": False,
                "record": {
                    "status": "SAFE_STOP",
                    "ok": False,
                    "reasons": ["no_qualified_calibration_trajectory"],
                },
            }

        monkeypatch.setattr(
            align03, "_ensure_steering_evidence_for_entry", fake_acquisition
        )
        monkeypatch.setattr(
            align03,
            "make_alignment_handler",
            lambda **kwargs: (lambda permit: {}),
        )
        ego = A02._TickEgo(None, x=0.0, y=0.0, yaw_deg=0.0, dx=0.0, dy=0.0)
        ego.world = SimpleNamespace(frame=100)
        session = _MainSession(ego)
        approach_path = tmp_path / "approach.json"
        approach_path.write_text(
            json.dumps(
                {
                    "goal_spec": {
                        "node_id": "park_entry",
                        "x": 0.0,
                        "y": 0.0,
                        "heading_rad": 0.0,
                    }
                }
            ),
            encoding="utf-8",
        )
        if calibration_start_continuation is not None:
            monkeypatch.setattr(
                align03,
                "_calibration_start_pose_request_from_sources",
                lambda *args, **kwargs: SimpleNamespace(
                    to_metadata=lambda: {"request_id": "continuous-fixture"}
                ),
            )

            def _fake_calibration_start_pose_only(**kwargs):
                continuation = kwargs.get("continuation")
                assert isinstance(continuation, dict)
                continuation.update(calibration_start_continuation)
                return 0

            monkeypatch.setattr(
                align03,
                "_run_calibration_start_pose_only",
                _fake_calibration_start_pose_only,
            )
        out_dir = tmp_path / "align-out"
        code = align03.main(
            [
                "--approach-result",
                str(approach_path),
                "--output-dir",
                str(out_dir),
                *extra_args,
            ],
            runtime={
                "session": session,
                "ego": ego,
                "bridge": CAP38._MainBridge(),
                "host_client": CAP38._MainHost(),
                "keep_runtime": True,
                "operator_abort": runtime_operator_abort,
            },
        )
        result = json.loads(
            (out_dir / "result.json").read_text(encoding="utf-8")
        )
    return code, result, acquisition_calls, feasibility_calls


def _continuous_start_pose_continuation(
    *,
    post_state,
    post_measurement,
    post_verification,
    evidence,
):
    record, _qualification = _terminal_acquisition_result(
        experiment_id="cap42-cal-continuous"
    )
    record["post_calibration"]["evidence"]["population_scope"] = (
        "calibration_only"
    )
    return {
        "ok": True,
        "calibration_executed": True,
        "acquisition": {
            "ok": True,
            "skipped": False,
            "evidence": evidence,
            "meta": record["post_calibration"]["evidence"],
            "validity": SimpleNamespace(
                valid=True,
                live_eligible=True,
                reasons=(),
                to_metadata=lambda: {"valid": True, "live_eligible": True},
            ),
            "record": record,
        },
        "post_state": post_state,
        "post_measurement": post_measurement,
        "post_samples": [
            {"x": post_state["x"], "y": post_state["y"], "speed": 0.0}
        ],
        "post_verification": post_verification,
        "post_error": None,
    }


def test_alignment_main_calibration_start_pose_continues_with_live_pose_and_evidence(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.35, y=-0.45, yaw_deg=-1.5, frame=222)
    post_measurement = _fake_measurement(
        lateral_error_m=0.01, heading_error_deg=0.1
    )
    post_verification = SimpleNamespace(
        completed=True,
        stage="ALIGNMENT_PENDING",
        reasons=(),
        to_metadata=lambda: {
            "completed": True,
            "stage": "ALIGNMENT_PENDING",
            "reasons": [],
        },
    )
    evidence = SimpleNamespace(
        support_envelope_deg=31.0,
        source_id="continuous-calibration-evidence",
        captured_at="2026-12-16T14:20:00+00:00",
    )
    continuation = _continuous_start_pose_continuation(
        post_state=post_state,
        post_measurement=post_measurement,
        post_verification=post_verification,
        evidence=evidence,
    )
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "continuous",
        acquisition_ok=True,
        verification_completed=False,
        probe_live_eligible=False,
        calibration_start_continuation=continuation,
        extra_args=(
            "--calibration-start-pose-request",
            str(tmp_path / "request.json"),
        ),
    )
    assert code == 0, result
    assert result["status"] == "PASS"
    assert acquisition_calls == []
    assert len(feasibility_calls) == 1
    assert feasibility_calls[0]["pose"] == (
        pytest.approx(post_state["x"]),
        pytest.approx(post_state["y"]),
        pytest.approx(post_state["yaw_rad"]),
    )
    assert feasibility_calls[0]["precomputed_evidence"] is evidence
    assert result["initial_state"] == post_state
    assert result["pre_calibration_initial_state"] == _state()
    assert result["entry_executed"] is False
    assert result.get("parking_completed") is not True


def test_alignment_main_continuous_skips_stale_pre_calibration_verification_gate(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.35, y=-0.45, yaw_deg=-1.5, frame=222)
    post_measurement = _fake_measurement(
        lateral_error_m=0.01, heading_error_deg=0.1
    )
    post_verification = SimpleNamespace(
        completed=True,
        stage="ALIGNMENT_PENDING",
        reasons=(),
        to_metadata=lambda: {
            "completed": True,
            "stage": "ALIGNMENT_PENDING",
            "reasons": [],
        },
    )
    continuation = _continuous_start_pose_continuation(
        post_state=post_state,
        post_measurement=post_measurement,
        post_verification=post_verification,
        evidence=SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="continuous-calibration-evidence",
            captured_at="2026-12-16T14:20:00+00:00",
        ),
    )
    code, result, _acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "continuous-stale-pre-gate",
        acquisition_ok=True,
        verification_completed=False,
        probe_live_eligible=False,
        pre_verification_stage="SAFE_STOP",
        post_verification_completed=True,
        calibration_start_continuation=continuation,
        extra_args=(
            "--calibration-start-pose-request",
            str(tmp_path / "request.json"),
        ),
    )
    assert code == 0, result
    assert result["status"] == "PASS"
    assert len(feasibility_calls) == 1
    assert feasibility_calls[0]["pose"][0] == pytest.approx(post_state["x"])
    assert result["calibration_executed"] is True


def test_alignment_main_continuous_entry_infeasible_does_not_pass(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.35, y=-0.45, yaw_deg=-1.5, frame=222)
    post_measurement = _fake_measurement(
        lateral_error_m=0.01, heading_error_deg=0.1
    )
    post_verification = SimpleNamespace(
        completed=True,
        stage="ALIGNMENT_PENDING",
        reasons=(),
        to_metadata=lambda: {
            "completed": True,
            "stage": "ALIGNMENT_PENDING",
            "reasons": [],
        },
    )
    continuation = _continuous_start_pose_continuation(
        post_state=post_state,
        post_measurement=post_measurement,
        post_verification=post_verification,
        evidence=SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="continuous-calibration-evidence",
            captured_at="2026-12-16T14:20:00+00:00",
        ),
    )
    code, result, _acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "continuous-infeasible",
        acquisition_ok=True,
        verification_completed=False,
        probe_live_eligible=False,
        entry_feasibility_ok=False,
        calibration_start_continuation=continuation,
        extra_args=(
            "--calibration-start-pose-request",
            str(tmp_path / "request.json"),
            "--entry-recovery-max-attempts",
            "0",
        ),
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert "Entry start is not feasible" in result["error"]
    assert result["entry_executed"] is False
    assert result.get("parking_completed") is not True
    assert len(feasibility_calls) == 1
    assert feasibility_calls[0]["pose"][0] == pytest.approx(post_state["x"])


def test_alignment_main_initial_gate_runs_calibration_and_then_feasibility(
    monkeypatch, tmp_path
):
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "ok",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
    )
    assert code == 0, result
    assert len(acquisition_calls) == 1
    assert len(feasibility_calls) == 1
    assert result["status"] == "PASS"
    assert result["steering_calibration"]["ok"] is True


def test_alignment_main_initial_gate_skips_calibration_when_evidence_fresh(
    monkeypatch, tmp_path
):
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "skip",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=True,
    )
    assert code == 0, result
    assert acquisition_calls == []
    assert len(feasibility_calls) == 1
    assert result["status"] == "PASS"


def test_alignment_main_initial_gate_safe_stops_on_calibration_failure(
    monkeypatch, tmp_path
):
    (tmp_path / "fail").mkdir(parents=True, exist_ok=True)
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "fail",
        acquisition_ok=False,
        verification_completed=True,
        probe_live_eligible=False,
    )
    assert code == 3
    assert len(acquisition_calls) == 1
    assert feasibility_calls == []
    assert result["status"] == "SAFE_STOP"
    assert "steering_calibration_evidence_unavailable" in result["error"]
    assert result["entry_executed"] is False


def test_reposition_recovery_gate_attempts_calibration_before_refusal(
    monkeypatch, tmp_path
):
    with _align() as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        calls = []
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (None, {"source": "unavailable"}),
        )
        monkeypatch.setattr(
            align03,
            "_ensure_steering_evidence_for_entry",
            lambda **kwargs: calls.append(kwargs)
            or {
                "ok": False,
                "skipped": False,
                "record": {
                    "status": "SAFE_STOP",
                    "reasons": ["no_qualified_calibration_trajectory"],
                },
            },
        )
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=CAP08._valid_authorization(target),
            out_dir=tmp_path,
            measurement=SimpleNamespace(x=0.0, y=0.0, yaw_rad=0.0),
            state=_state(),
            samples=[],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=CAP08._FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
        )
    assert len(calls) == 1
    assert result["ok"] is False
    assert result["reason"] == "telemetry_evidence_unavailable"
    assert result["record"]["steering_calibration"]["status"] == "SAFE_STOP"


# ---------------------------------------------------------------------------
# CAP-18.03-08-42-R1: I-1 calibration state handoff
# ---------------------------------------------------------------------------


def _fake_measurement(
    *,
    lateral_error_m=0.0,
    heading_error_deg=0.0,
    longitudinal_error_m=0.0,
    boundary_clearance_m=1.0,
    obstacle_clearance_m=1.0,
    inside_allowed_region=True,
    reference_inside_bay=False,
    stable=True,
):
    return SimpleNamespace(
        lateral_error_m=lateral_error_m,
        heading_error_deg=heading_error_deg,
        longitudinal_error_m=longitudinal_error_m,
        boundary_clearance_m=boundary_clearance_m,
        obstacle_clearance_m=obstacle_clearance_m,
        inside_allowed_region=inside_allowed_region,
        reference_inside_bay=reference_inside_bay,
        stability=SimpleNamespace(stable=stable),
        to_metadata=lambda: {
            "x": 0.0,
            "y": 0.0,
            "yaw_rad": 0.0,
            "lateral_error_m": lateral_error_m,
            "heading_error_deg": heading_error_deg,
            "longitudinal_error_m": longitudinal_error_m,
            "boundary_clearance_m": boundary_clearance_m,
            "stability": {"stable": stable},
        },
    )


def test_main_calibration_refreshes_pose_and_entry_uses_fresh_measurement(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.35, y=-0.45, yaw_deg=-1.5, frame=222)
    post_measurement = _fake_measurement(
        lateral_error_m=0.01, heading_error_deg=0.1
    )
    post_samples = [{"x": 0.35, "y": -0.45, "speed": 0.0}]
    pre_samples = [{"x": 0.0, "y": 0.0, "speed": 0.0}]
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "fresh",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=post_state,
        post_calibration_measurement=post_measurement,
        post_calibration_samples=post_samples,
        pre_samples=pre_samples,
    )

    assert code == 0, result
    refresh = result["post_calibration_state_refresh"]
    assert refresh["ok"] is True
    assert refresh["source"] == "fresh_carla_read_after_calibration"
    assert refresh["state_before"]["x"] == pytest.approx(0.0)
    assert refresh["state_after"] == post_state
    assert result["initial_state"] == post_state
    assert result["initial_stability_samples"] == post_samples
    assert result["pre_calibration_initial_state"]["x"] == pytest.approx(0.0)
    assert len(feasibility_calls) == 1
    pose = feasibility_calls[0]["pose"]
    assert pose[0] == pytest.approx(post_state["x"])
    assert pose[1] == pytest.approx(post_state["y"])
    assert pose[2] == pytest.approx(post_state["yaw_rad"])
    # The production runtime does not yet supply an abort channel.
    assert acquisition_calls[0]["operator_abort"] is None


def test_main_post_calibration_old_alignment_pass_is_not_reused(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.6, y=-0.2, yaw_deg=4.0, frame=333)
    post_measurement = _fake_measurement(
        lateral_error_m=0.4, heading_error_deg=4.0
    )
    plan_calls = []
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "stale-pass",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=post_state,
        post_calibration_measurement=post_measurement,
        post_calibration_samples=[{"x": 0.6, "y": -0.2, "speed": 0.0}],
        post_verification_completed=False,
        post_verification_stage="ALIGNMENT_PENDING",
        plan_calls_out=plan_calls,
    )

    assert code != 0
    assert result["status"] != "PASS"
    assert result["post_calibration_verification"]["completed"] is False
    # Old pre-calibration PASS did not short-circuit to zero-motion PASS.
    assert len(acquisition_calls) == 1
    # Existing realignment planner ran on the fresh post-calibration
    # measurement/state, not the pre-calibration measurement.
    assert plan_calls, result
    assert plan_calls[0]["args"][1] is post_measurement
    # Entry feasibility (if reached) used the post-calibration pose.
    if feasibility_calls:
        pose = feasibility_calls[-1]["pose"]
        assert pose[0] == pytest.approx(post_state["x"])
        assert pose[1] == pytest.approx(post_state["y"])


def test_main_post_calibration_verification_rejected_safe_stops(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.2, y=-0.1, yaw_deg=0.0, frame=444)
    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "rejected",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=post_state,
        post_calibration_measurement=_fake_measurement(),
        post_verification_completed=False,
        post_verification_stage="SAFE_STOP",
        post_verification_reasons=("post_calibration_boundary_clearance",),
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert "post-calibration verification" in result["error"]
    assert feasibility_calls == []
    assert len(acquisition_calls) == 1


def test_main_post_calibration_invalid_pose_or_unverified_stop_safe_stops(
    monkeypatch, tmp_path
):
    # Invalid pose (missing yaw_rad) -> SAFE_STOP, no Entry feasibility.
    bad_state = {"x": 0.0, "y": 0.0, "speed": 0.0}
    code, result, _acq, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "invalid-pose",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=bad_state,
        post_calibration_measurement=_fake_measurement(),
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert "post_calibration_state_invalid:yaw_rad" in result["error"]
    assert feasibility_calls == []

    # Stop could not be verified (speed still above stop threshold).
    moving_state = _state(speed=0.20, frame=555)
    code2, result2, _acq2, feasibility_calls2 = _run_main_initial(
        monkeypatch,
        tmp_path / "not-stopped",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=moving_state,
        post_calibration_measurement=_fake_measurement(),
    )
    assert code2 == 3
    assert result2["status"] == "SAFE_STOP"
    assert "vehicle_not_stopped_after_calibration" in result2["error"]
    assert feasibility_calls2 == []


# ---------------------------------------------------------------------------
# CAP-18.03-08-42-R1: recovery state handoff
# ---------------------------------------------------------------------------


def _run_recovery_calibration_case(
    monkeypatch,
    tmp_path,
    *,
    post_state,
    post_measurement=None,
    post_samples=None,
    acquisition_result=None,
    operator_abort=None,
    expiry=None,
    stop_after_calibration=False,
):
    with _align() as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        post_measurement = post_measurement or _fake_measurement(
            lateral_error_m=0.05, heading_error_deg=0.2
        )
        post_samples = list(post_samples or [{"x": 0.0, "y": 0.0, "speed": 0.0}])
        old_measurement = _fake_measurement(
            lateral_error_m=2.0, heading_error_deg=20.0
        )
        old_state = _state()
        evidence = SimpleNamespace(
            support_envelope_deg=32.0,
            source_id="fixture",
            captured_at=datetime.now(timezone.utc).isoformat(),
        )
        validity = SimpleNamespace(
            valid=True,
            live_eligible=True,
            reasons=(),
            captured_at=evidence.captured_at,
            max_age_s=1800.0,
            policy_id="cap42-r1-fixture",
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (None, {"source": "unavailable"}),
        )
        monkeypatch.setattr(
            align03,
            "evaluate_steering_evidence_validity",
            lambda *args, **kwargs: validity,
        )
        acquisition_calls = []
        if acquisition_result is None:
            acquisition_result = {
                "ok": True,
                "skipped": False,
                "evidence": evidence,
                "meta": {"source": "fresh_live_transactions"},
                "validity": validity,
                "record": {
                    "status": "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID",
                    "ok": True,
                    "skipped": False,
                    "reasons": [],
                },
            }
        monkeypatch.setattr(
            align03,
            "_ensure_steering_evidence_for_entry",
            lambda **kwargs: acquisition_calls.append(kwargs)
            or acquisition_result,
        )
        measure_calls = []

        def fake_measure(*args, **kwargs):
            measure_calls.append(True)
            try:
                ego.x = float(post_state.get("x", ego.x))
                ego.y = float(post_state.get("y", ego.y))
                if "yaw_rad" in post_state:
                    ego.yaw_deg = math.degrees(float(post_state["yaw_rad"]))
            except Exception:  # noqa: BLE001 - preserve invalid-state test input
                pass
            return post_measurement, dict(post_state), list(post_samples)

        monkeypatch.setattr(align03, "_measure", fake_measure)
        monkeypatch.setattr(
            align03,
            "verify_alignment",
            lambda *args, **kwargs: SimpleNamespace(
                completed=False,
                stage="ALIGNMENT_PENDING",
                reasons=(),
                to_metadata=lambda: {
                    "completed": False,
                    "stage": "ALIGNMENT_PENDING",
                },
            ),
        )
        builder_calls = []
        staging_calls = []
        monkeypatch.setitem(
            align03.ENTRY_ROUTE_SELECTORS,
            (target.bay_id, target.slot_node_id),
            lambda **kwargs: (
                builder_calls.append(kwargs)
                or (
                    CAP08._fake_entry_route(kwargs["actual_pose"]),
                    CAP08._fake_entry_audit(),
                )
            ),
        )

        def fake_staging(**kwargs):
            staging_calls.append(kwargs)
            return {
                "status": "NO_EXECUTABLE_STAGING",
                "poses_checked": 1,
                "executable_pose_count": 0,
                "candidates": [],
                "candidates_returned": 0,
                "candidate_capacity": None,
                "candidates_truncated": False,
                "search_bounds": {},
            }

        monkeypatch.setattr(
            align03, "find_executable_entry_staging_pose", fake_staging
        )
        authorization = CAP08._valid_authorization(target)
        if expiry is not None:
            object.__setattr__(authorization, "expires_at", expiry)
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=authorization,
            out_dir=tmp_path,
            measurement=old_measurement,
            state=old_state,
            samples=[{"x": 0.0, "y": 0.0, "speed": 0.0}],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=CAP08._FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
            operator_abort=operator_abort,
            stop_after_calibration=stop_after_calibration,
        )
    return {
        "result": result,
        "acquisition_calls": acquisition_calls,
        "builder_calls": builder_calls,
        "staging_calls": staging_calls,
        "measure_calls": measure_calls,
        "post_measurement": post_measurement,
        "post_state": post_state,
        "old_measurement": old_measurement,
    }


def test_recovery_calibration_refreshes_state_before_replanning(
    monkeypatch, tmp_path
):
    post_state = {
        "x": 1.25,
        "y": -0.35,
        "yaw_deg": 0.0,
        "yaw_rad": 0.0,
        "speed": 0.0,
        "frame": 777,
    }
    case = _run_recovery_calibration_case(
        monkeypatch,
        tmp_path / "recovery-fresh",
        post_state=post_state,
        operator_abort=_test_abort_channel(),
    )
    result = case["result"]
    record = result["record"]
    assert len(case["acquisition_calls"]) == 1
    assert case["acquisition_calls"][0]["operator_abort"] is not None
    assert len(case["measure_calls"]) == 1
    refresh = record["post_calibration_state_refresh"]
    assert refresh["ok"] is True
    assert refresh["state_before"]["x"] == pytest.approx(0.0)
    assert refresh["state_after"]["x"] == pytest.approx(1.25)
    assert record["post_calibration_alignment"]["measurement"] == (
        case["post_measurement"].to_metadata()
    )
    assert result["measurement"] is case["post_measurement"]
    # Downstream recovery planner/search received the fresh post-calibration
    # pose, not the pre-calibration state.
    assert case["builder_calls"], result["reason"]
    assert case["builder_calls"][0]["actual_pose"][0] == pytest.approx(1.25)
    assert case["builder_calls"][0]["actual_pose"][1] == pytest.approx(-0.35)
    assert case["staging_calls"]
    assert case["staging_calls"][0]["current_pose"][0] == pytest.approx(1.25)
    assert result["samples"] == [{"x": 0.0, "y": 0.0, "speed": 0.0}]


def test_recovery_post_calibration_unverified_stop_or_pose_safe_stops(
    monkeypatch, tmp_path
):
    moving = {
        "x": 1.0,
        "y": 0.0,
        "yaw_deg": 0.0,
        "yaw_rad": 0.0,
        "speed": 0.2,
        "frame": 888,
    }
    case = _run_recovery_calibration_case(
        monkeypatch,
        tmp_path / "recovery-stop",
        post_state=moving,
        operator_abort=_test_abort_channel(),
    )
    result = case["result"]
    assert result["ok"] is False
    assert str(result["reason"]).startswith(
        "post_calibration_state_invalid:"
    )
    assert "vehicle_not_stopped_after_calibration" in result["reason"]
    assert case["builder_calls"] == []
    assert case["staging_calls"] == []


def test_recovery_failed_calibration_after_motion_refreshes_or_fails_closed(
    monkeypatch, tmp_path
):
    failed_acquisition = {
        "ok": False,
        "skipped": False,
        "record": {
            "status": "SAFE_STOP",
            "ok": False,
            "reasons": ["post_calibration_evidence_not_live_eligible"],
            "execution": {
                "request_id": "cal-req",
                "intent_id": "cal-intent",
                "kernel": {
                    "called": True,
                    "transaction": {
                        "request_id": "cal-req",
                        "status": "failed",
                        "stop_verified": False,
                    },
                },
                "status": "SAFE_STOP",
            },
        },
    }
    moving = {
        "x": 0.8,
        "y": 0.1,
        "yaw_deg": 0.0,
        "yaw_rad": 0.0,
        "speed": 0.25,
        "frame": 999,
    }
    case = _run_recovery_calibration_case(
        monkeypatch,
        tmp_path / "recovery-failed-cal",
        post_state=moving,
        acquisition_result=failed_acquisition,
        operator_abort=_test_abort_channel(),
    )
    result = case["result"]
    assert result["ok"] is False
    assert result["reason"] == "telemetry_evidence_unavailable"
    assert result["record"]["post_calibration_state_fail_closed"]
    failure = result["record"]["post_calibration_failure_state"]
    assert failure["attempted"] is True
    assert failure["ok"] is False
    assert failure["stop_verified"] is False
    assert failure["state"]["speed"] == pytest.approx(0.25)
    assert failure["request_id"] == "cal-req"
    assert failure["transaction_status"] == "failed"
    assert failure["transaction_stop_verified"] is False
    assert case["builder_calls"] == []
    assert case["staging_calls"] == []


# ---------------------------------------------------------------------------
# CAP-18.03-08-42-R1: I-2 operator abort fail-closed / channel handling
# ---------------------------------------------------------------------------


def test_missing_abort_channel_refuses_calibration_before_qualification(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        execution_calls = []
        qualification_calls = []
        monkeypatch.setattr(
            align03,
            "_execute_qualified_calibration",
            lambda **kwargs: execution_calls.append(kwargs)
            or {"ok": True, "request_id": "must-not-run"},
        )
        monkeypatch.setattr(
            align03.steering_cal,
            "qualify_calibration_trajectory",
            lambda **kwargs: qualification_calls.append(kwargs)
            or _qualification(),
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-r1-nochannel"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            existing_evidence=None,
            existing_meta={"source": "unavailable"},
            existing_validity=None,
            evidence_was_probed=True,
        )
    assert outcome["ok"] is False
    assert execution_calls == []
    assert qualification_calls == []
    record = outcome["record"]
    assert record["status"] == "SAFE_STOP"
    assert "operator_abort_channel_unavailable" in record["reasons"]
    assert record["operator_abort_channel"]["available"] is False


def test_unreadable_or_non_boolean_abort_channel_refuses_calibration(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)

        def raising_channel():
            raise RuntimeError("signal source broken")

        for channel, expected in (
            (raising_channel, "operator_abort_channel_unreadable"),
            (lambda: 0, "operator_abort_channel_non_boolean"),
            (object(), "operator_abort_channel_invalid"),
        ):
            outcome = align03._ensure_steering_evidence_for_entry(
                session=session,
                ego=ego,
                target=_target(),
                out_dir=Path("/tmp/cap42-r1-badchannel"),
                host_client=SimpleNamespace(),
                bridge=SimpleNamespace(),
                alignment_handler=lambda permit: {},
                collision_events=[],
                authorization=SimpleNamespace(
                    is_active=lambda **kwargs: True,
                    expires_at="2099-01-01T00:00:00+00:00",
                ),
                operator_abort=channel,
                existing_evidence=None,
                existing_meta={"source": "unavailable"},
                existing_validity=None,
                evidence_was_probed=True,
            )
            assert outcome["ok"] is False
            assert any(
                expected in reason
                for reason in outcome["record"]["reasons"]
            )


def test_main_receives_runtime_abort_and_refuses_calibration(
    monkeypatch, tmp_path
):
    event = _test_abort_channel()
    event.set()
    seen_channels = []

    def responder(kwargs):
        channel = kwargs.get("operator_abort")
        seen_channels.append(channel)
        if channel is not None and bool(channel()):
            return {
                "ok": False,
                "skipped": False,
                "record": {
                    "status": "SAFE_STOP",
                    "ok": False,
                    "reasons": ["operator_abort_requested"],
                },
            }
        return {
            "ok": True,
            "skipped": False,
            "evidence": SimpleNamespace(support_envelope_deg=31.0),
            "meta": {"source": "fixture"},
            "validity": SimpleNamespace(live_eligible=True, valid=True),
            "record": {"status": "OK", "ok": True, "reasons": []},
        }

    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "main-abort",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        runtime_operator_abort=event,
        acquisition_responder=responder,
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert "operator_abort_requested" in result["error"]
    assert feasibility_calls == []
    assert len(seen_channels) == 1
    assert seen_channels[0] is event


def test_recovery_entry_abort_refuses_calibration(monkeypatch, tmp_path):
    event = _test_abort_channel()
    event.set()
    with _align() as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        builder_calls = []
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: (None, {"source": "unavailable"}),
        )
        monkeypatch.setattr(
            align03.steering_cal,
            "qualify_calibration_trajectory",
            lambda **kwargs: (_ for _ in ()).throw(
                AssertionError("must not qualify when aborted")
            ),
        )
        monkeypatch.setitem(
            align03.ENTRY_ROUTE_SELECTORS,
            (target.bay_id, target.slot_node_id),
            lambda **kwargs: builder_calls.append(kwargs),
        )
        result = align03._execute_wide_reposition_recovery(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            authorization=CAP08._valid_authorization(target),
            out_dir=tmp_path,
            measurement=_fake_measurement(),
            state=_state(),
            samples=[],
            collision_events=[],
            round_records=[],
            all_trace_poses=[],
            host_client=None,
            bridge=CAP08._FakeBridge(),
            alignment_handler=lambda permit: {},
            max_attempts=1,
            region_margin_m=0.0,
            max_lateral_worsening_m=None,
            operator_abort=event,
        )
    assert result["ok"] is False
    assert result["reason"] == "telemetry_evidence_unavailable"
    calibration_record = result["record"]["steering_calibration"]
    assert "operator_abort_requested" in calibration_record["reasons"]
    assert builder_calls == []


def test_calibration_step_abort_blocks_next_step_and_brakes(
    monkeypatch,
):
    with _align() as align03:
        session, ego = CAP08._session(align03, dx=0.0, dy=-0.05)
        monkeypatch.setattr(
            align03,
            "measure_alignment",
            lambda *args, **kwargs: CAP38._fake_alignment_measurement(),
        )
        monkeypatch.setattr(
            align03,
            "alignment_phase_command",
            lambda *args, **kwargs: A02._fake_command(False),
        )
        runtime, _binding, _auth = CAP16._future_runtime()
        target = SimpleNamespace(
            tolerances=SimpleNamespace(
                stop_speed_mps=0.05,
                boundary_clearance_m=0.05,
                obstacle_clearance_m=0.20,
            ),
            footprint=PARKING_FOOTPRINT,
            bay_id="bay03",
        )
        plan = SimpleNamespace(
            phase="FORWARD_TO_STAGING",
            round_index=1,
            max_sim_seconds=2.0,
            max_distance_m=2.0,
        )
        calls = {"n": 0}

        def abort():
            calls["n"] += 1
            return calls["n"] >= 3

        result = align03._drive_alignment_phase(
            session,
            ego,
            target,
            plan,
            baseline_collisions=0,
            collision_events=[],
            experiment=runtime,
            association_context={"context_revision": 3},
            operator_abort=abort,
        )
    assert result["stop_reason"] == "experiment_operator_abort"
    assert result["safety_stop"] is True
    assert result["stopped"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"
    steers = [round(float(control.steer), 3) for control in ego.controls]
    assert 0.4 in steers
    assert -0.4 not in steers  # second schedule step never started
    assert any(
        float(control.brake) == 1.0 and float(control.throttle) == 0.0
        for control in ego.controls
    )


def test_abort_after_execution_does_not_become_calibration_success(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        event = _test_abort_channel()
        execution_calls = []
        post_evidence_calls = []

        def fake_execute(**kwargs):
            execution_calls.append(kwargs)
            event.set()
            return {
                "ok": True,
                "status": "EXECUTED",
                "reasons": [],
                "request_id": "cal-req-abort",
                "kernel": {"called": True},
            }

        monkeypatch.setattr(
            align03, "_execute_qualified_calibration", fake_execute
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: post_evidence_calls.append(kwargs)
            or (SimpleNamespace(support_envelope_deg=31.0), {}),
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-r1-abort-after"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            operator_abort=event,
            existing_evidence=None,
            existing_meta={"source": "unavailable"},
            existing_validity=None,
            evidence_was_probed=True,
        )
    assert len(execution_calls) == 1
    assert post_evidence_calls == []
    assert outcome["ok"] is False
    record = outcome["record"]
    assert record["status"] == "SAFE_STOP"
    assert "calibration_operator_abort_after_execution" in record["reasons"]
    assert record["execution"]["request_id"] == "cal-req-abort"
    assert record["operator_abort_channel_after_execution"]["abort_requested"] is True


def test_abort_with_unconfirmed_stop_keeps_reason_and_fails_closed(
    monkeypatch,
):
    # Direct execution with an abort result whose vehicle stop is unconfirmed.
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        align03.TASK_ID = "cap42"
        monkeypatch.setattr(
            align03.nav01e,
            "_validate_kernel_correlation",
            lambda response, request, intent, transaction: (None, "{}"),
            raising=False,
        )
        session, ego = CAP08._session(align03, dx=0.0)
        bridge = _CalBridge()
        host = _CalHost(bridge, mode="operator_abort_not_stopped")
        qualification = _qualification()
        authorization = SimpleNamespace(
            is_active=lambda **kwargs: True,
            expires_at="2099-01-01T00:00:00+00:00",
        )
        record = align03._execute_qualified_calibration(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-r1-abort-stop"),
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            collision_events=[],
            qualification=qualification,
            experiment_id="cap42-cal-test",
            deadline_remaining_s=100.0,
            authorization=authorization,
            operator_abort=_test_abort_channel(),
        )
    assert record["ok"] is False
    assert record["status"] == "SAFE_STOP"
    assert "calibration_vehicle_not_confirmed_stopped" in record["reasons"]
    assert record["vehicle_stop_reason"] == "experiment_operator_abort"
    assert record["operator_abort_channel"]["available"] is True
    assert record["kernel"]["request_id"] == record["request_id"]


# ---------------------------------------------------------------------------
# CAP-18.03-08-42-R2: production operator abort channel & unified contract
# ---------------------------------------------------------------------------


def _wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return bool(predicate())


def test_operator_input_listener_real_pipe_triggers_abort_channel():
    read_fd, write_fd = os.pipe()
    stream = os.fdopen(read_fd, "r", encoding="utf-8", buffering=1)
    channel = OperatorAbortChannel(source="test_operator_pipe")
    listener = OperatorInputListener(channel, input_stream=stream)
    try:
        metadata = listener.start()
        assert metadata["started"] is True
        assert read_operator_abort(channel)["available"] is True
        assert channel() is False
        os.write(write_fd, b"status\n")
        time.sleep(0.05)
        assert channel() is False
        os.write(write_fd, b"abort\n")
        assert _wait_until(lambda: channel() is True)
        state = read_operator_abort(channel)
        assert state["available"] is True
        assert state["abort_requested"] is True
        assert state["channel_type"] == "zero_arg_callable"
        assert state["trigger_source"] == "operator_stdin"
        assert "operator_input:abort" in str(state["trigger_reason"])
    finally:
        listener.close()
        try:
            os.close(write_fd)
        except OSError:
            pass
        stream.close()
    closed_state = read_operator_abort(channel)
    assert closed_state["available"] is False
    assert "operator_abort_channel_unreadable" in str(
        closed_state["reason"]
    )


def test_operator_input_eof_invalidates_channel_fail_closed():
    read_fd, write_fd = os.pipe()
    stream = os.fdopen(read_fd, "r", encoding="utf-8", buffering=1)
    channel = OperatorAbortChannel(source="test_operator_pipe_eof")
    os.close(write_fd)
    listener = OperatorInputListener(channel, input_stream=stream)
    try:
        listener.start()
        assert _wait_until(
            lambda: read_operator_abort(channel)["available"] is False
        )
        state = read_operator_abort(channel)
        assert "operator_abort_channel_unreadable" in str(state["reason"])
        align_state = None
        with _align() as align03:
            align_state = align03._validate_operator_abort_channel(channel)
            assert align_state["available"] is False
            assert align03._operator_abort_requested(channel) is True
    finally:
        listener.close()
        stream.close()


def test_operator_input_listener_unexpected_exit_invalidates_channel():
    read_fd, write_fd = os.pipe()
    stream = os.fdopen(read_fd, "r", encoding="utf-8", buffering=1)
    channel = OperatorAbortChannel(source="test_operator_pipe_error")
    listener = OperatorInputListener(channel, input_stream=stream)

    def broken_request(*args, **kwargs):
        raise ValueError("simulated listener failure")

    channel.request = broken_request
    try:
        listener.start()
        os.write(write_fd, b"abort\n")
        assert _wait_until(
            lambda: read_operator_abort(channel)["available"] is False
        )
        state = read_operator_abort(channel)
        assert "operator_abort_channel_unreadable" in str(state["reason"])
    finally:
        listener.close()
        try:
            os.close(write_fd)
        except OSError:
            pass
        stream.close()


def test_abort_contract_is_unified_zero_arg_callable_and_fails_closed():
    raw_event = threading.Event()
    state = read_operator_abort(raw_event)
    assert state["available"] is False
    assert "not_zero_arg_callable" in state["reason"]

    def non_boolean():
        return 1

    def raises():
        raise RuntimeError("channel broken")

    assert (
        read_operator_abort(non_boolean)["reason"]
        == "operator_abort_channel_non_boolean"
    )
    assert "unreadable" in read_operator_abort(raises)["reason"]
    good = _TestAbortChannel()
    assert read_operator_abort(good)["available"] is True
    good.set()
    assert read_operator_abort(good)["abort_requested"] is True

    with _align() as align03:
        assert align03._operator_abort_requested(good) is True
        assert align03._operator_abort_requested(raw_event) is True
        session, ego = CAP08._session(align03, dx=0.0)
        monkeypatch_measure = CAP38._fake_alignment_measurement()
        align03.measure_alignment = lambda *a, **k: monkeypatch_measure
        align03.alignment_phase_command = lambda *a, **k: A02._fake_command(False)
        result = align03._drive_alignment_phase(
            session,
            ego,
            _target(),
            SimpleNamespace(
                phase="FORWARD_TO_STAGING",
                round_index=0,
                reverse=False,
                max_sim_seconds=1.0,
                max_distance_m=1.0,
            ),
            baseline_collisions=0,
            collision_events=[],
            operator_abort=raw_event,
        )
    assert result["stop_reason"] == "operator_abort"
    assert result["safety_stop"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"
    assert (
        result["records"][-1]["operator_abort_read"]["available"] is False
    )
    assert all(
        float(control.brake) == 1.0 and float(control.throttle) == 0.0
        for control in ego.controls
    )


def test_main_and_recovery_receive_same_operator_abort_channel(
    monkeypatch, tmp_path
):
    channel = _test_abort_channel()
    seen = []

    def responder(kwargs):
        seen.append(kwargs.get("operator_abort"))
        return {
            "ok": False,
            "skipped": False,
            "record": {
                "status": "SAFE_STOP",
                "ok": False,
                "reasons": ["operator_abort_requested"],
            },
        }

    _code, _result, acquisition_calls, _feas = _run_main_initial(
        monkeypatch,
        tmp_path / "same-channel-main",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        runtime_operator_abort=channel,
        acquisition_responder=responder,
    )
    assert acquisition_calls[0]["operator_abort"] is channel
    case = _run_recovery_calibration_case(
        monkeypatch,
        tmp_path / "same-channel-recovery",
        post_state=_state(),
        operator_abort=channel,
    )
    assert case["acquisition_calls"][0]["operator_abort"] is channel


def test_live_parking_runtime_threads_same_operator_abort_channel(
    monkeypatch, tmp_path
):
    with R1._load_live_parking() as live:
        channel = _test_abort_channel()
        captured = {}

        def fake_main(argv, runtime=None):
            captured.update(runtime or {})
            return 3

        live.entry04.CONTEXT_REVISION = 0
        live.align03 = SimpleNamespace(main=fake_main)
        live._session_get = lambda *args, **kwargs: {}
        live._run_alignment(
            session=object(),
            ego=object(),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            session_id="cap42-r2-session",
            binding_path="",
            approach_result_path="",
            entry_authorization_path="",
            verification_path="",
            out_dir=tmp_path,
            operator_abort=channel,
        )
    assert captured.get("operator_abort") is channel


def test_live_parking_entry_restaging_passes_operator_abort_to_recovery(
    monkeypatch, tmp_path
):
    with _align() as align03:
        with R1._load_live_parking() as live:
            channel = _test_abort_channel()
            target = CAP08._RelocatableTarget()
            recovery_calls = []
            monkeypatch.setattr(
                align03,
                "_measure",
                lambda *a, **k: (_fake_measurement(), _state(), []),
            )
            monkeypatch.setattr(
                align03,
                "make_alignment_handler",
                lambda **kwargs: (lambda permit: {}),
            )
            monkeypatch.setattr(
                align03,
                "_execute_wide_reposition_recovery",
                lambda **kwargs: (
                    recovery_calls.append(kwargs)
                    or {
                        "ok": False,
                        "reason": "capture_fixture",
                        "record": {},
                        "target": kwargs["target"],
                    }
                ),
            )
            live.align03 = align03
            live.carla = SimpleNamespace(Transform=lambda: object())
            live.session01 = SimpleNamespace(
                _write_json=lambda path, payload: path.write_text(
                    json.dumps(payload), encoding="utf-8"
                ),
                _context_payload=lambda state: {"state": dict(state)},
            )
            record = live._run_entry_restaging(
                session=R1._Session(),
                ego=object(),
                host_client=None,
                bridge=None,
                binding=None,
                binding_path="",
                target=target,
                entry_result=R1._eligible_entry_result(),
                entry_dir=tmp_path / "entry",
                host_session_id="cap42-r2-restaging",
                host_context_revision=1,
                collision_events=[],
                state=_state(),
                approach_live={},
                out_dir=tmp_path / "restaging",
                authorization_metadata=R1._metadata(target),
                args=SimpleNamespace(host="127.0.0.1", port=2000),
                kernel_host="kernel_host",
                after_entry=None,
                operator_abort=channel,
            )
    assert record["ok"] is False, record
    assert len(recovery_calls) == 1, record
    assert recovery_calls[0]["operator_abort"] is channel


def test_synchronous_request_operator_abort_reaches_execution_thread(
    monkeypatch,
):
    """Real operator input (pipe) aborts the execution thread mid-request."""

    read_fd, write_fd = os.pipe()
    stream = os.fdopen(read_fd, "r", encoding="utf-8", buffering=1)
    channel = OperatorAbortChannel(source="test_sync_operator_pipe")
    listener = OperatorInputListener(channel, input_stream=stream)
    listener.start()
    started = threading.Event()
    result_holder = {}

    with _align() as align03:
        session, ego = CAP08._session(align03, dx=0.0, dy=-0.05)
        measure = CAP38._fake_alignment_measurement()

        def fake_command(*args, **kwargs):
            return A02._fake_command(False)

        original_tick = session.tick
        tick_count = {"n": 0}
        release_tick = threading.Event()

        def blocking_tick(n=1):
            original_tick(n)
            tick_count["n"] += n
            if tick_count["n"] == 1:
                started.set()
                assert release_tick.wait(2.0)

        session.tick = blocking_tick
        monkeypatch.setattr(
            align03, "measure_alignment", lambda *a, **k: measure
        )
        monkeypatch.setattr(
            align03, "alignment_phase_command", fake_command
        )
        runtime, _binding, _auth = CAP16._future_runtime()
        target = SimpleNamespace(
            tolerances=SimpleNamespace(
                stop_speed_mps=0.05,
                boundary_clearance_m=0.05,
                obstacle_clearance_m=0.20,
            ),
            footprint=PARKING_FOOTPRINT,
            bay_id="bay03",
        )
        plan = SimpleNamespace(
            phase="FORWARD_TO_STAGING",
            round_index=1,
            max_sim_seconds=2.0,
            max_distance_m=2.0,
        )

        def execute():
            result_holder["result"] = align03._drive_alignment_phase(
                session,
                ego,
                target,
                plan,
                baseline_collisions=0,
                collision_events=[],
                experiment=runtime,
                association_context={"context_revision": 3},
                operator_abort=channel,
            )

        executor = threading.Thread(target=execute, name="fake-sync-executor")
        executor.start()
        try:
            assert started.wait(2.0)
            # The main thread is "blocked in the synchronous request" while
            # the independent operator input thread reads the abort command.
            os.write(write_fd, b"abort\n")
            assert _wait_until(lambda: channel() is True, timeout=2.0)
            release_tick.set()
            executor.join(timeout=5.0)
            assert not executor.is_alive()
        finally:
            listener.close()
            try:
                os.close(write_fd)
            except OSError:
                pass
            stream.close()

    result = result_holder["result"]
    assert result["stop_reason"] == "experiment_operator_abort"
    assert result["safety_stop"] is True
    assert result["stopped"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"
    steers = [round(float(control.steer), 3) for control in ego.controls]
    assert 0.4 in steers
    assert -0.4 not in steers
    assert any(
        float(control.brake) == 1.0 and float(control.throttle) == 0.0
        for control in ego.controls
    )


def test_apply_control_pre_cancel_blocks_first_command(monkeypatch):
    with _align() as align03:
        session, ego = CAP08._session(align03, dx=0.0, dy=-0.05)
        align03.measure_alignment = (
            lambda *a, **k: CAP38._fake_alignment_measurement()
        )
        align03.alignment_phase_command = (
            lambda *a, **k: A02._fake_command(False)
        )
        calls = {"n": 0}

        def abort():
            calls["n"] += 1
            return calls["n"] >= 2  # top check False, pre-apply check True

        result = align03._drive_alignment_phase(
            session,
            ego,
            _target(),
            SimpleNamespace(
                phase="FORWARD_TO_STAGING",
                round_index=0,
                reverse=False,
                max_sim_seconds=1.0,
                max_distance_m=1.0,
            ),
            baseline_collisions=0,
            collision_events=[],
            operator_abort=abort,
        )
    assert result["stop_reason"] == "operator_abort"
    assert result["safety_stop"] is True
    assert result["stopped"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"
    abort_pose = align03._execution_record_trace_pose(
        result["records"][-1]
    )
    assert all(math.isfinite(float(value)) for value in abort_pose)
    assert calls["n"] >= 2
    assert all(
        float(control.throttle) == 0.0 and float(control.brake) == 1.0
        for control in ego.controls
    )


def test_missing_channel_refuses_before_permit_or_request_creation(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        qualification = _qualification()
        bridge = _CalBridge()
        host = _CalHost(bridge)
        authorization = SimpleNamespace(
            is_active=lambda **kwargs: True,
            expires_at="2099-01-01T00:00:00+00:00",
        )
        record = align03._execute_qualified_calibration(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-r2-nochannel"),
            host_client=host,
            bridge=bridge,
            alignment_handler=lambda permit: {},
            collision_events=[],
            qualification=qualification,
            experiment_id="cap42-cal-test",
            deadline_remaining_s=100.0,
            authorization=authorization,
            operator_abort=None,
        )
    assert record["ok"] is False
    assert "operator_abort_channel_unavailable" in record["reasons"]
    assert host.requests == []
    assert bridge.permits == {}
    assert bridge.transactions == {}


def test_aborted_execution_partial_telemetry_is_not_used_as_evidence(
    monkeypatch,
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        channel = _test_abort_channel()
        fresh_calls = []

        def fake_execute(**kwargs):
            channel.set()
            return {
                "ok": False,
                "status": "SAFE_STOP",
                "reasons": ["calibration_operator_abort"],
                "request_id": "req-aborted",
                "kernel": {"called": True},
            }

        monkeypatch.setattr(
            align03, "_execute_qualified_calibration", fake_execute
        )
        monkeypatch.setattr(
            align03,
            "_fresh_steering_evidence",
            lambda **kwargs: fresh_calls.append(kwargs)
            or (SimpleNamespace(support_envelope_deg=31.0), {}),
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap42-r2-partial"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
            operator_abort=channel,
            existing_evidence=None,
            existing_meta={"source": "unavailable"},
            existing_validity=None,
            evidence_was_probed=True,
        )
    assert outcome["ok"] is False
    assert outcome["record"]["status"] == "SAFE_STOP"
    assert "calibration_operator_abort" in outcome["record"]["reasons"]
    assert fresh_calls == []
    assert outcome["record"]["execution"]["request_id"] == "req-aborted"


def test_main_partial_calibration_failure_records_actual_state_and_request(
    monkeypatch, tmp_path
):
    post_state = _state(x=0.45, y=-0.25, yaw_deg=-1.0, frame=444)
    post_measurement = _fake_measurement(lateral_error_m=0.03)

    def failed_responder(kwargs):
        return {
            "ok": False,
            "skipped": False,
            "record": {
                "status": "SAFE_STOP",
                "ok": False,
                "reasons": ["post_calibration_evidence_not_live_eligible"],
                "execution": {
                    "request_id": "req-fail-main",
                    "intent_id": "intent-fail-main",
                    "status": "SAFE_STOP",
                    "kernel": {
                        "called": True,
                        "transaction": {
                            "request_id": "req-fail-main",
                            "status": "completed",
                            "stop_verified": True,
                        },
                    },
                },
            },
        }

    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "main-failure-state",
        acquisition_ok=False,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=post_state,
        post_calibration_measurement=post_measurement,
        runtime_operator_abort=_test_abort_channel(),
        acquisition_responder=failed_responder,
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert feasibility_calls == []
    assert result["entry_executed"] is False
    failure = result["post_calibration_failure_state"]
    assert failure["attempted"] is True
    assert failure["ok"] is True
    assert failure["stop_verified"] is True
    assert failure["state"]["x"] == pytest.approx(0.45)
    assert failure["state"]["y"] == pytest.approx(-0.25)
    assert failure["state"]["speed"] == pytest.approx(0.0)
    assert failure["request_id"] == "req-fail-main"
    assert failure["intent_id"] == "intent-fail-main"
    assert failure["transaction_status"] == "completed"
    assert failure["transaction_stop_verified"] is True
    assert result["post_calibration_failure_state_pose"]["x"] == pytest.approx(
        0.45
    )


def test_main_partial_failure_unconfirmed_stop_records_safe_stop(
    monkeypatch, tmp_path
):
    moving_state = _state(x=0.7, y=-0.1, yaw_deg=0.0, frame=555, speed=0.2)

    def failed_responder(kwargs):
        return {
            "ok": False,
            "skipped": False,
            "record": {
                "status": "SAFE_STOP",
                "ok": False,
                "reasons": ["calibration_operator_abort"],
                "execution": {
                    "request_id": "req-stop-fail",
                    "status": "SAFE_STOP",
                    "kernel": {
                        "called": True,
                        "transaction": {
                            "request_id": "req-stop-fail",
                            "status": "failed",
                            "stop_verified": False,
                        },
                    },
                },
            },
        }

    code, result, _acq, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "main-failure-stop",
        acquisition_ok=False,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=moving_state,
        post_calibration_measurement=_fake_measurement(),
        runtime_operator_abort=_test_abort_channel(),
        acquisition_responder=failed_responder,
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert feasibility_calls == []
    failure = result["post_calibration_failure_state"]
    assert failure["attempted"] is True
    assert failure["ok"] is False
    assert failure["stop_verified"] is False
    assert failure["state"]["speed"] == pytest.approx(0.2)
    assert failure["transaction_status"] == "failed"
    assert failure["transaction_stop_verified"] is False
    assert "stop_verified=False" in result["error"]


def test_main_pre_execution_refusal_does_not_add_measurement(
    monkeypatch, tmp_path
):
    def refused_responder(kwargs):
        return {
            "ok": False,
            "skipped": False,
            "record": {
                "status": "SAFE_STOP",
                "ok": False,
                "reasons": ["operator_abort_channel_unavailable"],
            },
        }

    code, result, _acq, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "main-pre-refusal",
        acquisition_ok=False,
        verification_completed=True,
        probe_live_eligible=False,
        runtime_operator_abort=None,
        acquisition_responder=refused_responder,
    )
    assert code == 3
    assert result["status"] == "SAFE_STOP"
    assert feasibility_calls == []
    failure = result["post_calibration_failure_state"]
    assert failure["attempted"] is False
    assert failure["state"] is None


def test_abort_between_schedule_steps_blocks_next_step(monkeypatch):
    with _align() as align03:
        session, ego = CAP08._session(align03, dx=0.0, dy=-0.05)
        monkeypatch.setattr(
            align03,
            "measure_alignment",
            lambda *args, **kwargs: CAP38._fake_alignment_measurement(),
        )
        monkeypatch.setattr(
            align03,
            "alignment_phase_command",
            lambda *args, **kwargs: A02._fake_command(False),
        )
        runtime, _binding, _auth = CAP16._future_runtime()
        target = SimpleNamespace(
            tolerances=SimpleNamespace(
                stop_speed_mps=0.05,
                boundary_clearance_m=0.05,
                obstacle_clearance_m=0.20,
            ),
            footprint=PARKING_FOOTPRINT,
            bay_id="bay03",
        )
        plan = SimpleNamespace(
            phase="FORWARD_TO_STAGING",
            round_index=1,
            max_sim_seconds=2.0,
            max_distance_m=2.0,
        )

        def abort_between_steps():
            applied = sum(
                1
                for control in ego.controls
                if float(control.throttle) > 0.0
                and abs(float(control.steer) - 0.4) < 1e-6
            )
            return applied >= 2

        result = align03._drive_alignment_phase(
            session,
            ego,
            target,
            plan,
            baseline_collisions=0,
            collision_events=[],
            experiment=runtime,
            association_context={"context_revision": 3},
            operator_abort=abort_between_steps,
        )
    assert result["stop_reason"] == "experiment_operator_abort"
    assert result["safety_stop"] is True
    assert result["stopped"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"
    command_records = [
        record for record in result["records"] if "command" in record
    ]
    assert command_records
    assert all(
        record["experiment"]["step_index"] == 0
        for record in command_records
    )
    steers = [round(float(control.steer), 3) for control in ego.controls]
    assert -0.4 not in steers


def test_reposition_phase_operator_abort_brakes_and_stops(monkeypatch):
    from vln.carla.reposition_maneuvers import RepositionPhase

    with _align() as align03:
        session, ego = CAP08._session(align03, dx=0.0, dy=-0.05)
        phase = RepositionPhase(
            phase_index=0,
            direction="FORWARD",
            points=((0.0, 0.0), (1.0, 0.0)),
            start_station_m=0.0,
            end_station_m=1.0,
            length_m=1.0,
            start_pose=(0.0, 0.0, 0.0),
            end_pose=(1.0, 0.0, 0.0),
        )
        result = align03._drive_reposition_phase(
            session=session,
            ego=ego,
            target=_target(),
            phase=phase,
            baseline_collisions=0,
            collision_events=[],
            attempt_index=1,
            operator_abort=lambda: True,
        )
    assert result["stop_reason"] == "operator_abort"
    assert result["safety_stop"] is True
    assert result["stopped"] is True
    assert result["phase_success"] is False
    assert result["brake_attempted"] is True
    assert result["stop_verified"] is True
    assert result["records"][-1]["record_kind"] == "operator_abort"
    rep_pose = align03._execution_record_trace_pose(
        result["records"][-1]
    )
    assert all(math.isfinite(float(value)) for value in rep_pose)


def test_alignment_round_pre_request_abort_creates_no_request():
    with _align() as align03:
        class _Untouched:
            def __getattr__(self, name):
                raise AssertionError(f"must not access {name}")

        result = align03._run_round_via_kernel(
            session=SimpleNamespace(),
            ego=SimpleNamespace(),
            target=SimpleNamespace(),
            plan=None,
            host_client=_Untouched(),
            bridge=_Untouched(),
            round_index=1,
            baseline_collisions=0,
            collision_events=[],
            budget=AlignmentBudget(),
            operator_abort=lambda: True,
        )
    assert result["ok"] is False
    assert result["error"] == "operator_abort"
    assert result["kernel"]["called"] is False
    assert result["kernel"]["reason"] == "operator_abort"
    assert result["kernel"]["operator_abort_read"]["abort_requested"] is True


def test_reposition_plan_pre_request_abort_creates_no_permit_or_request(
    monkeypatch, tmp_path
):
    with _align() as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        align03.SESSION_ID = "cap42-r2-reposition"
        align03.CONTEXT_REVISION = 0
        align03.PARKING_CONTEXT = {}
        plan = CAP08._plan(CAP08._straight((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)))
        bridge = CAP08._FakeBridge()
        host = CAP08._FakeHost(bridge)
        result = align03.execute_reposition_plan(
            session=session,
            ego=ego,
            target=target,
            plan=plan,
            host_client=host,
            bridge=bridge,
            out_dir=tmp_path,
            request_prefix="cap42-r2-abort",
            session_id="cap42-r2-reposition",
            task_id="cap42-r2",
            parking_context={},
            collision_events=[],
            operator_abort=lambda: True,
        )
    assert result["ok"] is False
    assert result["reason"] == "operator_abort"
    assert result["failure_class"] == "safety_stop"
    assert host.requests == []
    assert bridge.permits == {}


def test_lateral_correction_pre_request_abort_creates_no_permit(
    monkeypatch, tmp_path
):
    from vln.carla.reposition_maneuvers import RepositionPhase

    with _align() as align03:
        target = CAP08._RelocatableTarget()
        session, ego = CAP08._session(align03, dx=0.0)
        align03.SESSION_ID = "cap42-r2-lateral"
        align03.CONTEXT_REVISION = 0
        align03.PARKING_CONTEXT = {}
        measurement = SimpleNamespace(
            x=0.0,
            y=0.0,
            yaw_rad=0.0,
            lateral_error_m=0.2,
            to_metadata=lambda: {"x": 0.0, "y": 0.0},
        )
        phase = RepositionPhase(
            phase_index=0,
            direction="FORWARD",
            points=((0.0, 0.0), (0.5, 0.0)),
            start_station_m=0.0,
            end_station_m=0.5,
            length_m=0.5,
            start_pose=(0.0, 0.0, 0.0),
            end_pose=(0.5, 0.0, 0.0),
        )
        monkeypatch.setattr(
            align03,
            "plan_lateral_correction",
            lambda **kwargs: SimpleNamespace(
                required=True,
                ok=True,
                phases=(phase,),
                reason=None,
                to_metadata=lambda: {"ok": True},
            ),
        )
        monkeypatch.setattr(
            align03,
            "_reposition_preflight",
            lambda **kwargs: {"ok": True},
        )
        monkeypatch.setattr(
            align03,
            "_measure",
            lambda *a, **k: (measurement, _state(), []),
        )
        bridge = CAP08._FakeBridge()
        result = align03._run_lateral_correction(
            session=session,
            ego=ego,
            target=target,
            binding=None,
            measurement=measurement,
            budget=AlignmentBudget(),
            collision_events=[],
            round_records=[],
            host_client=SimpleNamespace(),
            bridge=bridge,
            alignment_handler=lambda permit: {},
            out_dir=tmp_path,
            telemetry={},
            operator_abort=lambda: True,
        )
    assert result["ok"] is False
    assert result["record"]["reason"] == "operator_abort"
    assert result["record"]["operator_abort_read"]["abort_requested"] is True
    assert bridge.permits == {}


# ---------------------------------------------------------------------------
# CAP-40E replay: original failure path remains fail-closed
# ---------------------------------------------------------------------------


def test_cap40e_replay_still_rejected_with_zero_high_command_samples():
    if not TX40E.is_file():
        pytest.skip("CAP-40E telemetry artifact unavailable")
    transactions = [
        json.loads(line)
        for line in TX40E.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    evidence, meta = sc.evidence_from_transactions(
        transactions,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap40e-replay",
        source_telemetry_ref=str(TX40E),
        now_utc=REPLAY_NOW,
    )
    assert evidence is None
    assert meta["source"] == "unavailable"
    assert "high-command samples insufficient: 0<50" in meta["error"]
    accounting = meta["sample_accounting"]
    assert accounting["raw_telemetry_records"] == 379
    assert accounting["paired_records"] == 379
    assert accounting["forward_qualified_samples"] == 373
    ordinary = accounting["ordinary_samples"]
    assert ordinary["samples"] == 373
    assert ordinary["usable_steering_response_samples"] == 373
    assert ordinary["high_command_samples"] == 0
    assert ordinary["max_abs_command"] == pytest.approx(0.297285)
    adequacy = sc.evaluate_sample_adequacy(accounting)
    assert adequacy["ok"] is False
    assert any(
        "high_command_samples_insufficient:0<50" in reason
        for reason in adequacy["reasons"]
    )
    # Nothing in the replay path claims motion or a calibration result.
    assert "calibration_samples" in accounting
    assert accounting["experiment_samples"]["samples"] == 0


# ---------------------------------------------------------------------------
# CAP-18.03-08-46A2C: calibration isolation and terminal boundary
# ---------------------------------------------------------------------------


def _cal_samples(
    *,
    total=250,
    high=60,
    ratio=0.765,
    experiment_id="cap42-cal-test",
    received_utc="2026-12-16T14:20:00+00:00",
    experiment=True,
    request_id="req-cal",
):
    samples = []
    for index in range(total):
        steer = 0.7 if index < high else 0.2
        sample = _sample(
            index,
            steer=steer,
            experiment=experiment,
            turn="LEFT" if steer > 0 else "STRAIGHT",
            experiment_id=experiment_id,
            received_utc=received_utc,
            request_id=request_id,
        )
        sample["values"]["yaw_implied_steer_ratio"]["value"] = (
            float(steer) * float(ratio)
        )
        samples.append(sample)
    return samples


def _cal_transaction(
    *,
    request_id="req-cal",
    experiment_id="cap42-cal-test",
    session_id="session-cal",
    **overrides,
):
    transaction = {
        "request_id": request_id,
        "intent_id": "intent-cal",
        "session_id": session_id,
        "context_revision": 0,
        "authorization_verified": True,
        "experiment_id": experiment_id,
        "schedule_digest": "schedule-" + experiment_id,
        "binding_digest": "binding-" + experiment_id,
        "authorization_key_id": "key-id-1",
    }
    transaction.update(overrides)
    return transaction


def _cal_evidence(monkeypatch, samples, *, transactions=None, now_utc=REPLAY_NOW):
    if transactions is None:
        transactions = [_cal_transaction()]
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    return sc.evidence_from_transactions(
        transactions,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap46a2c",
        source_telemetry_ref="cap46a2c-transactions",
        session_id="session-cal",
        calibration_experiment_ids=["cap42-cal-test"],
        calibration_only=True,
        now_utc=now_utc,
    )


def _cal_expectation():
    from vln.carla.entry_reachability import SteeringEvidenceExpectation

    return SteeringEvidenceExpectation(
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
    )


def test_ordinary_samples_cannot_compensate_for_calibration_usable(
    monkeypatch,
):
    ordinary = [
        dict(sample)
        for sample in _cal_samples(
            total=300, high=0, experiment=False
        )
    ]
    calibration = _cal_samples(total=50, high=50)
    evidence, meta = _cal_evidence(
        monkeypatch, ordinary + calibration
    )
    assert evidence is None
    assert meta["source"] == "unavailable"
    assert "paired usable samples insufficient: 50<200" in meta["error"]
    assert (
        meta["calibration_population_audit"]["included_samples"] == 50
    )
    assert (
        meta["calibration_population_audit"]["excluded_ordinary_samples"]
        == 300
    )


def test_unrelated_experiment_ids_cannot_contribute(monkeypatch):
    calibration = _cal_samples(total=250, high=60)
    unrelated = _cal_samples(
        total=500, high=100, experiment_id="other-experiment"
    )
    evidence, meta = _cal_evidence(
        monkeypatch, calibration + unrelated
    )
    assert evidence is not None
    assert evidence.sample_count == 250
    assert evidence.high_command_sample_count == 60
    assert meta["population_scope"] == "calibration_only"
    audit = meta["calibration_population_audit"]
    assert audit["included_samples"] == 250
    assert audit["excluded_unrelated_experiment_samples"] == 500
    # An insufficient calibration population cannot be rescued by unrelated
    # experiment samples either.
    insufficient = _cal_samples(total=50, high=50)
    evidence2, meta2 = _cal_evidence(
        monkeypatch, insufficient + unrelated
    )
    assert evidence2 is None
    assert "paired usable samples insufficient: 50<200" in meta2["error"]


def test_missing_or_inconsistent_provenance_is_rejected(monkeypatch):
    samples = _cal_samples(total=250, high=60)
    samples[0]["experiment"] = _experiment_block(
        tag_status="INCOMPLETE", missing_tags=("schedule_digest",)
    )
    evidence, meta = _cal_evidence(monkeypatch, samples)
    assert evidence is not None
    audit = meta["calibration_population_audit"]
    assert audit["rejected_calibration_samples"] == 1
    assert any(
        "experiment_tag_incomplete" in reason
        for reason in
        audit["rejection_reason_counts"]
    )
    qualification = sc.evaluate_calibration_evidence_qualification(
        evidence,
        meta=meta,
        now_utc=REPLAY_NOW,
        expectation=_cal_expectation(),
        required_steer_deg=25.0,
        required_command=0.55,
    )
    assert qualification["ok"] is False
    assert any(
        "calibration_tagged_samples_rejected" in reason
        for reason in qualification["reasons"]
    )
    # Transaction authorization not verified: every calibration sample is
    # rejected and no evidence can be built.
    evidence2, meta2 = _cal_evidence(
        monkeypatch,
        _cal_samples(total=250, high=60),
        transactions=[_cal_transaction(authorization_verified=False)],
    )
    assert evidence2 is None
    assert (
        meta2["transaction_verification_audit"][
            "rejected_calibration_transactions"
        ]
        == 1
    )
    assert meta2["transaction_verification_audit"][
        "verified_calibration_transactions"
    ] == 0


def test_expired_calibration_evidence_is_rejected(monkeypatch):
    old = _cal_samples(
        total=250,
        high=60,
        received_utc="2026-12-15T00:00:00+00:00",
    )
    evidence, meta = _cal_evidence(monkeypatch, old)
    assert evidence is None
    assert meta["source"] == "unavailable"
    assert "no qualified FORWARD telemetry phase" in meta["error"]
    # A fresh evidence record becomes invalid once the unchanged TTL expires.
    fresh_evidence, fresh_meta = _cal_evidence(
        monkeypatch, _cal_samples(total=250, high=60)
    )
    from datetime import timedelta
    from vln.carla.entry_reachability import (
        evaluate_steering_evidence_validity,
    )

    validity = evaluate_steering_evidence_validity(
        fresh_evidence,
        mode="live",
        now_utc=REPLAY_NOW + timedelta(hours=2),
        expectation=_cal_expectation(),
    )
    qualification = sc.evaluate_calibration_evidence_qualification(
        fresh_evidence,
        meta=fresh_meta,
        now_utc=REPLAY_NOW + timedelta(hours=2),
        expectation=_cal_expectation(),
        required_steer_deg=20.0,
        required_command=0.5,
    )
    assert validity.freshness_ok is False
    assert "evidence_expired" in validity.reasons
    assert qualification["ok"] is False
    assert qualification["freshness_ok"] is False


def test_fewer_than_50_calibration_high_command_samples_rejected(
    monkeypatch,
):
    samples = _cal_samples(total=250, high=49)
    evidence, meta = _cal_evidence(monkeypatch, samples)
    assert evidence is None
    assert "high-command samples insufficient: 49<50" in meta["error"]


def test_support_envelope_below_20_degrees_is_rejected(monkeypatch):
    samples = _cal_samples(total=250, high=60, ratio=0.4)
    evidence, meta = _cal_evidence(monkeypatch, samples)
    assert evidence is not None
    assert evidence.support_envelope_deg == pytest.approx(16.2, rel=1e-3)
    qualification = sc.evaluate_calibration_evidence_qualification(
        evidence,
        meta=meta,
        now_utc=REPLAY_NOW,
        expectation=_cal_expectation(),
        required_steer_deg=10.0,
        required_command=0.25,
    )
    assert qualification["ok"] is False
    assert qualification["support_envelope_ok"] is False
    assert any(
        "support_envelope" in reason
        for reason in qualification["reasons"]
    )


def test_support_envelope_must_cover_target_demand(monkeypatch):
    evidence, meta = _cal_evidence(
        monkeypatch, _cal_samples(total=250, high=60)
    )
    assert evidence is not None
    assert evidence.support_envelope_deg == pytest.approx(30.9825, rel=1e-3)
    qualification = sc.evaluate_calibration_evidence_qualification(
        evidence,
        meta=meta,
        now_utc=REPLAY_NOW,
        expectation=_cal_expectation(),
        required_steer_deg=36.0,
        required_command=0.65,
    )
    assert qualification["ok"] is False
    assert qualification["target_demand_covered"] is False
    assert any(
        "calibration_support_envelope_below_target_demand" in reason
        for reason in qualification["reasons"]
    )
    command_qualification = (
        sc.evaluate_calibration_evidence_qualification(
            evidence,
            meta=meta,
            now_utc=REPLAY_NOW,
            expectation=_cal_expectation(),
            required_steer_deg=20.0,
            required_command=0.75,
        )
    )
    assert command_qualification["ok"] is False
    assert any(
        "calibration_target_command_exceeds_observed" in reason
        for reason in command_qualification["reasons"]
    )
    missing = sc.evaluate_calibration_evidence_qualification(
        evidence,
        meta=meta,
        now_utc=REPLAY_NOW,
        expectation=_cal_expectation(),
        required_steer_deg=None,
        required_command=None,
    )
    assert missing["ok"] is False
    assert any(
        "calibration_target_steering_demand_unavailable" in reason
        for reason in missing["reasons"]
    )


def test_ordinary_evidence_cannot_cause_calibration_skip(monkeypatch):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        evidence = SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="ordinary-fixture",
            captured_at="2026-12-16T14:20:00+00:00",
            sample_count=250,
            high_command_sample_count=60,
            max_observed_command=0.9,
        )
        validity = SimpleNamespace(
            valid=True,
            live_eligible=True,
            structural_ok=True,
            freshness_ok=True,
            reasons=(),
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        )
        calls = []
        monkeypatch.setattr(
            align03,
            "_execute_qualified_calibration",
            lambda **kwargs: calls.append(kwargs)
            or {"ok": False, "reasons": ["stop_after_spy"]},
        )
        outcome = align03._ensure_steering_evidence_for_entry(
            session=session,
            ego=ego,
            target=_target(),
            out_dir=Path("/tmp/cap46a2c-ordinary-skip"),
            host_client=SimpleNamespace(),
            bridge=SimpleNamespace(),
            alignment_handler=lambda permit: {},
            collision_events=[],
            operator_abort=_test_abort_channel(),
            existing_evidence=evidence,
            existing_meta={
                "source": "fresh_live_transactions",
                "population_scope": "pooled",
            },
            existing_validity=validity,
            evidence_was_probed=True,
            authorization=SimpleNamespace(
                is_active=lambda **kwargs: True,
                expires_at="2099-01-01T00:00:00+00:00",
            ),
        )
    assert outcome["ok"] is False
    assert outcome["skipped"] is False
    assert len(calls) == 1


def _terminal_acquisition_result(
    *,
    experiment_id="cap42-cal-main",
    stop_verified=True,
    vehicle_stopped=True,
    evidence_ok=True,
    provenance_ok=True,
    target_demand_covered=True,
    execution_ok=True,
):
    qualification = {
        "schema": "vln.carla.steering_calibration_qualification.v1",
        "ok": evidence_ok,
        "reasons": [] if evidence_ok else ["calibration_evidence_insufficient"],
        "population_scope": "calibration_only",
        "calibration_experiment_ids": [experiment_id],
        "provenance_ok": provenance_ok,
        "target_demand_covered": target_demand_covered,
        "support_envelope_deg": 31.0,
        "required_steer_deg": 25.0,
        "required_command": 0.55,
        "valid_telemetry_samples": 250,
        "closed_loop_usable_samples": 250,
        "high_command_samples": 60,
    }
    record = {
        "schema": "vln.carla.steering_evidence_acquisition.v1",
        "status": (
            "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID"
            if evidence_ok
            else "SAFE_STOP"
        ),
        "ok": bool(evidence_ok),
        "skipped": False,
        "reasons": [] if evidence_ok else ["calibration_evidence_insufficient"],
        "experiment_id": experiment_id,
        "calibration_executed": True,
        "execution_ok": bool(execution_ok),
        "evidence_qualification_ok": bool(evidence_ok),
        "provenance_ok": bool(provenance_ok),
        "target_demand_covered": bool(target_demand_covered),
        "vehicle_stop_verified": bool(stop_verified and vehicle_stopped),
        "calibration_qualification": qualification,
        "execution": {
            "ok": bool(execution_ok),
            "status": "EXECUTED" if execution_ok else "SAFE_STOP",
            "stop_verified": bool(stop_verified),
            "vehicle_stopped": bool(vehicle_stopped),
            "request_id": "req-cal-main",
        },
        "post_calibration": {
            "evidence": {
                "source": "fresh_live_transactions",
                "population_scope": "calibration_only",
                "calibration_experiment_ids": [experiment_id],
                "sample_accounting": {
                    "calibration_samples": {
                        "samples": 250,
                        "usable_steering_response_samples": 250,
                        "high_command_samples": 60,
                    }
                },
                "provenance_audit": {
                    "rejected_experiment_samples": 0,
                    "rejected": [],
                },
                "calibration_population_audit": {
                    "population_scope": "calibration_only",
                    "included_samples": 250,
                    "rejected_calibration_samples": 0,
                },
                "transaction_verification_audit": {
                    "verified_calibration_transactions": 1,
                    "rejected_calibration_transactions": 0,
                },
                "captured_at": "2026-12-16T14:20:00+00:00",
                "sample_count": 250,
                "high_command_sample_count": 60,
                "max_observed_command": 0.7,
                "support_envelope_deg": 31.0,
            },
            "validity": {
                "valid": True,
                "live_eligible": True,
                "structural_ok": True,
                "freshness_ok": True,
                "reasons": [],
            },
        },
    }
    return record, qualification


def test_calibration_success_terminal_mode_does_not_invoke_entry(
    monkeypatch, tmp_path
):
    record, qualification = _terminal_acquisition_result()

    def responder(kwargs):
        return {
            "ok": True,
            "skipped": False,
            "evidence": SimpleNamespace(
                support_envelope_deg=31.0,
                source_id="calibration-fixture",
                captured_at="2026-12-16T14:20:00+00:00",
                sample_count=250,
                high_command_sample_count=60,
                max_observed_command=0.7,
            ),
            "meta": record["post_calibration"]["evidence"],
            "validity": SimpleNamespace(
                valid=True,
                live_eligible=True,
                structural_ok=True,
                freshness_ok=True,
                reasons=(),
                to_metadata=lambda: {
                    "valid": True,
                    "live_eligible": True,
                },
            ),
            "record": record,
        }

    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "calibration-terminal",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=_state(),
        post_calibration_measurement=_fake_measurement(),
        post_calibration_samples=[{"x": 0.0, "y": 0.0, "speed": 0.0}],
        acquisition_responder=responder,
        extra_args=("--stop-after-calibration",),
    )
    assert code == 0, result
    assert len(acquisition_calls) == 1
    assert feasibility_calls == []
    assert result["status"] == "CALIBRATION_COMPLETE"
    assert result["decision"] == "CALIBRATION_COMPLETE"
    assert result["terminal_state"] == "CALIBRATION_COMPLETE"
    assert result["entry_executed"] is False
    assert result["parking_completed"] is False
    assert result["alignment_completed"] is False
    terminal = result["calibration_terminal"]
    assert terminal["terminal_state"] == "CALIBRATION_COMPLETE"
    assert terminal["conditions"]["vehicle_stop_verified"] is True
    assert terminal["conditions"]["target_demand_covered"] is True
    assert terminal["conditions"]["entry_executed"] is False
    assert terminal["artifacts"]
    out_dir = tmp_path / "calibration-terminal" / "align-out"
    assert (out_dir / "steering_calibration_evidence.json").is_file()
    assert (out_dir / "alignment_state_post_calibration.json").is_file()
    assert (out_dir / "result.json").is_file()


def test_failed_calibration_remains_safe_stop_in_terminal_mode(
    monkeypatch, tmp_path
):
    def responder(kwargs):
        return {
            "ok": False,
            "skipped": False,
            "record": {
                "status": "SAFE_STOP",
                "ok": False,
                "reasons": ["no_qualified_calibration_trajectory"],
            },
        }

    code, result, acquisition_calls, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "calibration-failed",
        acquisition_ok=False,
        verification_completed=True,
        probe_live_eligible=False,
        acquisition_responder=responder,
        extra_args=("--stop-after-calibration",),
    )
    assert code == 3
    assert len(acquisition_calls) == 1
    assert feasibility_calls == []
    assert result["status"] == "SAFE_STOP"
    assert "terminal_state" not in result
    assert "calibration_terminal" not in result


def test_unverified_stop_remains_safe_stop_in_terminal_mode(
    monkeypatch, tmp_path
):
    record, _qualification = _terminal_acquisition_result(
        stop_verified=False, vehicle_stopped=False
    )

    def responder(kwargs):
        return {
            "ok": True,
            "skipped": False,
            "evidence": SimpleNamespace(
                support_envelope_deg=31.0,
                source_id="calibration-fixture",
                captured_at="2026-12-16T14:20:00+00:00",
                sample_count=250,
                high_command_sample_count=60,
                max_observed_command=0.7,
            ),
            "meta": record["post_calibration"]["evidence"],
            "validity": SimpleNamespace(
                valid=True,
                live_eligible=True,
                structural_ok=True,
                freshness_ok=True,
                reasons=(),
                to_metadata=lambda: {"valid": True, "live_eligible": True},
            ),
            "record": record,
        }

    code, result, _acq, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "calibration-stop-unverified",
        acquisition_ok=True,
        verification_completed=True,
        probe_live_eligible=False,
        post_calibration_state=_state(),
        post_calibration_measurement=_fake_measurement(),
        post_calibration_samples=[{"x": 0.0, "y": 0.0, "speed": 0.0}],
        acquisition_responder=responder,
        extra_args=("--stop-after-calibration",),
    )
    assert code == 3
    assert feasibility_calls == []
    assert result["status"] == "SAFE_STOP"
    assert "calibration_terminal_failed" in result.get("error", "")
    assert "terminal_state" not in result


def test_operator_abort_remains_safe_stop_in_terminal_mode(
    monkeypatch, tmp_path
):
    def responder(kwargs):
        return {
            "ok": False,
            "skipped": False,
            "record": {
                "status": "SAFE_STOP",
                "ok": False,
                "reasons": ["calibration_operator_abort"],
            },
        }

    code, result, _acq, feasibility_calls = _run_main_initial(
        monkeypatch,
        tmp_path / "calibration-abort",
        acquisition_ok=False,
        verification_completed=True,
        probe_live_eligible=False,
        acquisition_responder=responder,
        extra_args=("--stop-after-calibration",),
    )
    assert code == 3
    assert feasibility_calls == []
    assert result["status"] == "SAFE_STOP"
    assert "terminal_state" not in result


def test_recovery_triggered_calibration_exits_at_terminal_boundary(
    monkeypatch, tmp_path
):
    record, _qualification = _terminal_acquisition_result(
        experiment_id="cap42-cal-recovery"
    )
    acquisition = {
        "ok": True,
        "skipped": False,
        "evidence": SimpleNamespace(
            support_envelope_deg=31.0,
            source_id="calibration-recovery",
            captured_at="2026-12-16T14:20:00+00:00",
            sample_count=250,
            high_command_sample_count=60,
            max_observed_command=0.7,
        ),
        "meta": record["post_calibration"]["evidence"],
        "validity": SimpleNamespace(
            valid=True,
            live_eligible=True,
            structural_ok=True,
            freshness_ok=True,
            reasons=(),
            captured_at=record["post_calibration"]["evidence"]["captured_at"],
            max_age_s=1800.0,
            policy_id="cap42-r1-fixture",
            to_metadata=lambda: {"valid": True, "live_eligible": True},
        ),
        "record": record,
    }
    case = _run_recovery_calibration_case(
        monkeypatch,
        tmp_path / "recovery-terminal",
        post_state=_state(),
        acquisition_result=acquisition,
        operator_abort=_test_abort_channel(),
        stop_after_calibration=True,
    )
    result = case["result"]
    assert result["ok"] is True
    assert result["terminal_state"] == "CALIBRATION_COMPLETE"
    assert result["record"]["terminal_state"] == "CALIBRATION_COMPLETE"
    assert result["record"]["calibration_terminal"]["terminal_state"] == (
        "CALIBRATION_COMPLETE"
    )
    assert case["builder_calls"] == []
    assert case["staging_calls"] == []
    assert (tmp_path / "recovery-terminal" / "steering_calibration_evidence.json").is_file()
    assert (tmp_path / "recovery-terminal" / "alignment_state_post_calibration.json").is_file()


def test_live_parking_terminal_verification_and_flag_conflict():
    with R1._load_live_parking() as live:
        tmp_path = Path("/tmp/cap46a2c-live-terminal")
        tmp_path.mkdir(parents=True, exist_ok=True)
        artifact = tmp_path / "steering_calibration_evidence.json"
        artifact.write_text("{}", encoding="utf-8")
        terminal = {
            "schema": "vln.carla.calibration_terminal.v1",
            "terminal_state": "CALIBRATION_COMPLETE",
            "entry_executed": False,
            "parking_completed": False,
            "alignment_completed": False,
            "artifacts": [str(artifact)],
            "conditions": {
                "calibration_executed": True,
                "calibration_execution_ok": True,
                "evidence_qualification_ok": True,
                "provenance_ok": True,
                "target_demand_covered": True,
                "post_calibration_state_refresh_ok": True,
                "vehicle_stop_verified": True,
                "entry_executed": False,
                "parking_completed": False,
                "alignment_completed": False,
            },
        }
        result = {
            "status": "CALIBRATION_COMPLETE",
            "decision": "CALIBRATION_COMPLETE",
            "terminal_state": "CALIBRATION_COMPLETE",
            "entry_executed": False,
            "parking_completed": False,
            "alignment_completed": False,
            "calibration_terminal": terminal,
        }
        ok, reasons = live._verify_calibration_terminal(result, tmp_path)
        assert ok is True, reasons
        bad = {
            **result,
            "calibration_terminal": {
                **terminal,
                "conditions": {
                    **terminal["conditions"],
                    "vehicle_stop_verified": False,
                },
            },
        }
        ok2, reasons2 = live._verify_calibration_terminal(bad, tmp_path)
        assert ok2 is False
        assert "calibration_terminal_condition_failed:vehicle_stop_verified" in reasons2
        with pytest.raises(SystemExit) as excinfo:
            live.main(
                [
                    "--stop-after-verification",
                    "--stop-after-calibration",
                ]
            )
        assert "mutually exclusive" in str(excinfo.value)


def test_restaging_evidence_uses_strict_calibration_only_and_fails_closed(
    monkeypatch, tmp_path
):
    with R1._load_live_parking() as live:
        merged = tmp_path / "merged.jsonl"
        merged.write_text("{}\n", encoding="utf-8")
        monkeypatch.setattr(
            live,
            "merge_transaction_files",
            lambda paths, out_path: merged,
        )
        monkeypatch.setattr(
            live.steering_response_analysis,
            "load_transactions",
            lambda paths: {
                "transactions": [{"request_id": "req-cal"}],
                "files": [str(merged)],
            },
        )
        calls = []

        def fake_strict(_transactions, **kwargs):
            calls.append(kwargs)
            return None, {
                "source": "unavailable",
                "error": "paired usable samples insufficient: 50<200",
                "population_scope": "calibration_only",
            }

        monkeypatch.setattr(
            live.steering_cal,
            "evidence_from_transactions",
            fake_strict,
        )
        session = SimpleNamespace(
            world=SimpleNamespace(
                get_map=lambda: SimpleNamespace(name="Carla/Maps/UndergroundCarPark")
            )
        )
        ego = SimpleNamespace(type_id="vehicle.dodge.charger")
        evidence, meta = live._build_restaged_entry_evidence(
            session=session,
            ego=ego,
            paths=[tmp_path / "alignment.jsonl", tmp_path / "live.jsonl"],
            out_path=tmp_path / "out.jsonl",
            source_episode_id="cap46a2c",
            calibration_experiment_id="cap42-cal-test",
            require_calibration_only=True,
            session_id="session-cal",
        )
        assert evidence is None
        assert meta["source"] == "unavailable"
        assert "insufficient" in meta["error"]
        assert len(calls) == 1
        assert calls[0]["calibration_only"] is True
        assert calls[0]["calibration_experiment_ids"] == ["cap42-cal-test"]
        assert calls[0]["session_id"] == "session-cal"


def test_file_fallback_calibration_only_excludes_ordinary_samples(
    monkeypatch, tmp_path
):
    with _align() as align03:
        align03.SESSION_ID = "session-cal"
        align03.CONTEXT_REVISION = 0
        session, ego = CAP08._session(align03, dx=0.0)
        run_dir = tmp_path / "run"
        out_dir = run_dir / "alignment"
        out_dir.mkdir(parents=True, exist_ok=True)
        tx_path = out_dir / "kernel_bridge_transactions.jsonl"
        tx_path.write_text(
            json.dumps(_cal_transaction()) + "\n", encoding="utf-8"
        )
        now_text = datetime.now(timezone.utc).isoformat()
        samples = _cal_samples(
            total=250, high=60, received_utc=now_text
        ) + _cal_samples(
            total=300,
            high=0,
            experiment=False,
            received_utc=now_text,
        )
        monkeypatch.setattr(
            align03.steering_cal,
            "analyze_transactions",
            lambda transactions, source_files=None: _report(samples),
        )
        evidence, meta = align03._fresh_steering_evidence(
            out_dir=out_dir,
            session=session,
            ego=ego,
            bridge=None,
            calibration_experiment_ids=["cap42-cal-test"],
            calibration_only=True,
        )
    assert evidence is not None
    assert evidence.sample_count == 250
    assert evidence.high_command_sample_count == 60
    assert meta["population_scope"] == "calibration_only"
    assert (
        meta["calibration_population_audit"]["excluded_ordinary_samples"]
        == 300
    )
    assert meta["calibration_population_audit"]["included_samples"] == 250


def test_entry04_calibration_requirement_and_strict_evidence_fail_closed(
    monkeypatch, tmp_path
):
    with A02._load_script(
        "cap46a2c_entry04_under_test",
        REPO_ROOT / "scripts" / "carla_cap07b04_entry.py",
    ) as entry04:
        required, experiment_id = (
            entry04._calibration_requirement_from_alignment_result(
                {
                    "steering_calibration": {
                        "experiment_id": "cal-x",
                        "calibration_executed": True,
                    }
                }
            )
        )
        assert required is True
        assert experiment_id == "cal-x"
        required2, experiment_id2 = (
            entry04._calibration_requirement_from_alignment_result(
                {"final_state": {"x": 0.0}}
            )
        )
        assert required2 is False
        assert experiment_id2 is None
        calls = []

        def fake_strict(transactions, **kwargs):
            calls.append((transactions, kwargs))
            return None, {
                "source": "unavailable",
                "error": "paired usable samples insufficient: 50<200",
                "population_scope": "calibration_only",
            }

        monkeypatch.setattr(
            entry04.steering_response_analysis,
            "load_transactions",
            lambda paths: {
                "transactions": [{"request_id": "req-cal"}],
                "files": [str(tmp_path / "tx.jsonl")],
            },
        )
        monkeypatch.setattr(
            entry04.steering_cal,
            "evidence_from_transactions",
            fake_strict,
        )
        session = SimpleNamespace(
            world=SimpleNamespace(
                get_map=lambda: SimpleNamespace(
                    name="Carla/Maps/UndergroundCarPark"
                )
            )
        )
        ego = SimpleNamespace(type_id="vehicle.dodge.charger")
        out_dir = tmp_path / "run" / "entry"
        evidence, meta, validity = (
            entry04._strict_calibration_entry_evidence(
                evidence_inputs=[tmp_path / "tx.jsonl"],
                calibration_experiment_id="cal-x",
                ego=ego,
                session=session,
                out_dir=out_dir,
                session_id="session-cal",
            )
        )
        assert evidence is None
        assert validity is None
        assert "insufficient" in meta["error"]
        assert len(calls) == 1
        assert calls[0][1]["calibration_only"] is True
        assert calls[0][1]["calibration_experiment_ids"] == ["cal-x"]
        assert calls[0][1]["session_id"] == "session-cal"


def test_simulation_development_telemetry_cannot_enter_calibration_population(
    monkeypatch,
):
    samples = _cal_samples(total=250, high=60)
    samples[0]["provenance"]["runtime_mode"] = "simulation_development"
    evidence, meta = _cal_evidence(monkeypatch, samples)
    assert evidence is not None
    audit = meta["calibration_population_audit"]
    assert audit["rejected_calibration_samples"] == 1
    assert (
        audit["rejection_reason_counts"].get("non_production_evidence", 0) == 1
    )
    qualification = sc.evaluate_calibration_evidence_qualification(
        evidence,
        meta=meta,
        now_utc=REPLAY_NOW,
        expectation=_cal_expectation(),
        required_steer_deg=20.0,
        required_command=0.5,
    )
    assert qualification["ok"] is False
    assert any(
        "calibration_tagged_samples_rejected" in reason
        for reason in qualification["reasons"]
    )

    evidence2, meta2 = _cal_evidence(
        monkeypatch,
        _cal_samples(total=250, high=60),
        transactions=[
            _cal_transaction(runtime_mode="simulation_development")
        ],
    )
    assert evidence2 is None
    assert (
        meta2["transaction_verification_audit"][
            "rejected_calibration_transactions"
        ]
        == 1
    )
    assert (
        meta2["transaction_verification_audit"][
            "verified_calibration_transactions"
        ]
        == 0
    )
