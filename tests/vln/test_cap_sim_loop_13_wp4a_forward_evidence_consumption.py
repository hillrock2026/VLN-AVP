"""CAP-SIM-LOOP-13-WP4-A: fresh forward evidence consumption tests.

Offline only: no CARLA connection, Agent-Kernel Session/Permit/HMAC or motion.
The raw run artifacts are synthetic fixtures written to tmp_path; the
production loader, calibration-only producer and validity policy are exercised
unchanged.
"""

from __future__ import annotations

import ast
import json
from datetime import datetime, timezone
from pathlib import Path

import pytest

from vln.carla import steering_calibration as sc
from vln.carla import wp2_live_integration as wli
from vln.carla.entry_reachability import SteeringEvidenceExpectation

REPO_ROOT = Path(__file__).resolve().parents[2]
GRAPH_SCRIPT = REPO_ROOT / "scripts" / "cap130102_graph_parking.py"

RECEIVED_FRESH = "2026-12-20T12:00:00+00:00"
NOW_FRESH = datetime(2026, 12, 20, 12, 10, tzinfo=timezone.utc)
NOW_EXPIRED = datetime(2026, 12, 20, 13, 0, tzinfo=timezone.utc)
EXPERIMENT_ID = "wp4a-cal-exp-1"
SESSION_ID = "wp4a-session-1"
VEHICLE_ID = "vehicle.dodge.charger"
MAP_NAME = "Carla/Maps/UndergroundCarPark"
RATIO = 0.8
SUPPORT_DEG = RATIO * 45.0 * 0.9


def _experiment_block(*, step_id="cal_s0"):
    return {
        "present": True,
        "tag_status": "COMPLETE",
        "used_in_grouping": True,
        "experiment_id": EXPERIMENT_ID,
        "step_id": step_id,
        "schedule_digest": "schedule-" + EXPERIMENT_ID,
        "experiment_spec_digest": "spec-" + EXPERIMENT_ID,
        "vehicle_configuration_hash": "cfg-hash-wp4a",
        "session_id": SESSION_ID,
        "intent_id": "wp4a-intent-cal",
        "request_id": "wp4a-req-cal",
        "binding_digest": "binding-" + EXPERIMENT_ID,
        "authority": "kernel.experiment.v2",
        "missing_tags": [],
        "configuration_hash_mismatch": False,
    }


def _sample(index, *, steer, received_utc=RECEIVED_FRESH, ratio=RATIO):
    turn = "LEFT" if steer > 0 else "RIGHT"
    yaw_dir = "POSITIVE" if steer > 0 else "NEGATIVE"
    return {
        "sample_id": f"cal:r{index}",
        "transaction_label": "tx0001:wp4a-req-cal",
        "record_index": index,
        "status": "VALID",
        "flags": [],
        "exclusion_reasons": [],
        "experiment": _experiment_block(step_id=f"cal_s{min(index // 60, 4)}"),
        "transaction": {
            "present": True,
            "status": "CONSISTENT",
            "session_id": SESSION_ID,
            "request_id": "wp4a-req-cal",
            "intent_id": "wp4a-intent-cal",
            "context_revision": 0,
        },
        "physics": {
            "motion_direction": "FORWARD",
            "speed_class": "MOVING",
            "turn_direction": turn,
            "yaw_direction": yaw_dir,
            "direction_consistency": "CONSISTENT",
            "regime": "STEADY",
            "frame_gap_frames": 1,
        },
        "usable": {"steer_response": True, "primary": True},
        "values": {
            "steer_reference": {"value": float(steer)},
            "yaw_implied_steer_ratio": {"value": abs(float(steer)) * ratio},
            "speed_horizontal_pre_mps": {"value": 0.12},
            "sample_interval_s": {"value": 0.05},
        },
        "provenance": {
            "run_id": "run-01",
            "configuration_hash": "cfg-hash-wp4a",
            "request_id": "wp4a-req-cal",
            "intent_id": "wp4a-intent-cal",
            "transaction_index": 1,
            "transaction_status": "completed",
            "received_utc": received_utc,
        },
    }


def _samples(*, total=250, high=60, received_utc=RECEIVED_FRESH):
    out = []
    for index in range(total):
        magnitude = 0.7 if index < high else 0.2
        sign = 1.0 if index % 2 == 0 else -1.0
        out.append(
            _sample(
                index,
                steer=sign * magnitude,
                received_utc=received_utc,
            )
        )
    return out


def _report(samples):
    return {
        "sample_records": list(samples),
        "evidence": {
            "records_total": len(samples),
            "paired_records": len(samples),
        },
    }


def _metrics(samples, *, captured_at=RECEIVED_FRESH):
    usable = [s for s in samples if s["usable"]["steer_response"]]
    high = [
        s
        for s in usable
        if abs(s["values"]["steer_reference"]["value"]) >= 0.6
    ]
    return {
        "captured_at": captured_at,
        "sample_count": len(usable),
        "high_command_sample_count": len(high),
        "max_observed_command": max(
            abs(s["values"]["steer_reference"]["value"]) for s in usable
        ),
        "support_envelope_deg": SUPPORT_DEG,
        "response_ratio_low": RATIO,
        "phase_qualification": {
            "qualified_samples": len(usable),
            "total_samples": len(usable),
        },
    }


def _write_run(
    tmp_path,
    *,
    samples=None,
    write_artifact=True,
    write_transactions=True,
    artifact_overrides=None,
    record_mode=False,
    terminal_state="CALIBRATION_COMPLETE",
    qualification_ok=True,
    transaction_overrides=None,
    experiment_id=EXPERIMENT_ID,
    session_id=SESSION_ID,
):
    samples = _samples() if samples is None else samples
    run_root = tmp_path / "run-01"
    alignment_dir = run_root / "alignment"
    alignment_dir.mkdir(parents=True)
    if write_transactions:
        transaction = {
            "index": 1,
            "request_id": "wp4a-req-cal",
            "intent_id": "wp4a-intent-cal",
            "session_id": session_id,
            "context_revision": 0,
            "authorization_verified": True,
            "authorization_key_id": "key-id-wp4a",
            "experiment_id": experiment_id,
            "schedule_digest": "schedule-" + experiment_id,
            "binding_digest": "binding-" + experiment_id,
            "status": "completed",
            "handler_finished": True,
            "received_utc": RECEIVED_FRESH,
        }
        transaction.update(transaction_overrides or {})
        (alignment_dir / "kernel_bridge_transactions.jsonl").write_text(
            json.dumps(transaction, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
    metrics = _metrics(samples)
    if record_mode:
        record = {
            "schema": "vln.carla.steering_evidence_acquisition.v1",
            "status": "CALIBRATION_COMPLETE_BIDIRECTIONAL_EVIDENCE_VALID",
            "experiment_id": experiment_id,
            "calibration_executed": True,
            "execution_ok": True,
            "evidence_qualification_ok": bool(qualification_ok),
            "provenance_ok": True,
            "calibration_qualification": {
                "ok": bool(qualification_ok),
                "reasons": [] if qualification_ok else ["demand_failed"],
            },
            "execution": {
                "ok": True,
                "round_provenance": {"session_id": session_id},
            },
            "post_calibration": {"evidence": metrics},
        }
        record.update(artifact_overrides or {})
        (alignment_dir / "steering_calibration.json").write_text(
            json.dumps(record, ensure_ascii=False), encoding="utf-8"
        )
    elif write_artifact:
        artifact = {
            "schema": "vln.carla.steering_calibration_evidence.v1",
            "terminal_state": terminal_state,
            "experiment_id": experiment_id,
            "session_id": session_id,
            "population_scope": "calibration_only",
            "calibration_experiment_ids": [experiment_id],
            "qualification": {
                "ok": bool(qualification_ok),
                "reasons": [] if qualification_ok else ["qualification_failed"],
            },
            "evidence_metrics": metrics,
            "terminal_conditions": {
                "calibration_executed": True,
                "evidence_qualification_ok": bool(qualification_ok),
            },
        }
        artifact.update(artifact_overrides or {})
        (
            alignment_dir / "steering_calibration_evidence.json"
        ).write_text(
            json.dumps(artifact, ensure_ascii=False), encoding="utf-8"
        )
    return run_root, samples


def _load(run_root, *, now=NOW_FRESH, **kwargs):
    return sc.load_forward_evidence_from_run(
        run_root,
        vehicle_id=VEHICLE_ID,
        map_name=MAP_NAME,
        now_utc=now,
        **kwargs,
    )


def test_loader_rebuilds_fresh_evidence_from_terminal_artifact(
    monkeypatch, tmp_path
):
    run_root, samples = _write_run(tmp_path)
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    evidence, meta = _load(run_root)
    assert evidence is not None, meta
    assert meta["source"] == "fresh_calibration_run_transactions"
    assert meta["live_eligible"] is True
    assert meta["reasons"] == []
    assert meta["population_scope"] == "calibration_only"
    assert meta["experiment_id"] == EXPERIMENT_ID
    assert meta["session_id"] == SESSION_ID
    assert meta["calibration_artifact_kind"] == "steering_calibration_evidence"
    assert meta["sample_count"] == 250
    assert meta["high_command_sample_count"] == 60
    assert meta["support_envelope_deg"] == pytest.approx(SUPPORT_DEG)
    assert meta["max_observed_command"] == pytest.approx(0.7)
    assert evidence.sample_count == 250
    assert evidence.high_command_sample_count == 60
    assert evidence.support_envelope_deg == pytest.approx(SUPPORT_DEG)
    assert evidence.captured_at == RECEIVED_FRESH
    assert evidence.source_episode_id == "run-01"
    assert evidence.quality == "REAL_CARLA_INFERRED_FROM_YAW"
    assert meta["validity"]["live_eligible"] is True
    assert meta["validity"]["freshness_ok"] is True
    assert meta["validity"]["structural_ok"] is True
    assert meta["evidence_support"]["direction_coverage"] == "BIDIRECTIONAL"


def test_loader_accepts_alignment_directory_and_normal_completion_record(
    monkeypatch, tmp_path
):
    run_root, samples = _write_run(tmp_path, record_mode=True)
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    evidence, meta = _load(run_root / "alignment")
    assert evidence is not None, meta
    assert meta["calibration_artifact_kind"] == "steering_calibration_record"
    assert meta["session_id"] == SESSION_ID
    assert meta["live_eligible"] is True
    assert meta["source_episode_id"] == "run-01"


def test_loader_expired_evidence_fails_closed(monkeypatch, tmp_path):
    run_root, samples = _write_run(tmp_path)
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    evidence, meta = _load(run_root, now=NOW_EXPIRED)
    assert evidence is None
    assert meta["source"] == "unavailable"
    assert meta["live_eligible"] is False
    # Phase qualification drops stale samples before evidence construction,
    # so the expiry is still fail-closed without extending any TTL.
    assert any(
        "calibration_evidence_unavailable" in reason
        for reason in meta["reasons"]
    )
    assert meta["captured_at"] is None


def test_loader_fail_closed_cases(monkeypatch, tmp_path):
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(_samples()),
    )

    def _case(name, **kwargs):
        return _write_run(tmp_path / name, **kwargs)

    run_ok, samples = _case("ok")
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    bad_terminal, _ = _case(
        "bad-terminal", terminal_state="SAFE_STOP"
    )
    evidence, meta = _load(bad_terminal)
    assert evidence is None
    assert any(
        "calibration_evidence_artifact_not_complete" in r
        for r in meta["reasons"]
    )

    bad_quals, _ = _case("bad-quals", qualification_ok=False)
    evidence, meta = _load(bad_quals)
    assert evidence is None
    assert "calibration_artifact_qualification_not_ok" in meta["reasons"]

    no_tx, _ = _case("no-tx", write_transactions=False)
    evidence, meta = _load(no_tx)
    assert evidence is None
    assert "calibration_transactions_missing" in meta["reasons"]

    bad_metrics, _ = _case(
        "bad-metrics",
        artifact_overrides={"evidence_metrics": {**_metrics(samples), "sample_count": 999}},
    )
    evidence, meta = _load(bad_metrics)
    assert evidence is None
    assert any(
        "calibration_artifact_evidence_mismatch:sample_count" in r
        for r in meta["reasons"]
    )

    bad_config, _ = _case("bad-config")
    evidence, meta = _load(
        bad_config, expected_configuration_hash="different-config-hash"
    )
    assert evidence is None
    assert any(
        "calibration_evidence_unavailable" in r for r in meta["reasons"]
    )

    missing_exp = _write_run(
        tmp_path / "missing-exp",
        artifact_overrides={"experiment_id": None},
    )[0]
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    evidence, meta = _load(missing_exp)
    assert evidence is None
    assert "calibration_experiment_id_missing" in meta["reasons"]

    mismatch_exp = _write_run(tmp_path / "mismatch-exp")[0]
    evidence, meta = _load(mismatch_exp, experiment_id="not-matching")
    assert evidence is None
    assert "calibration_experiment_id_mismatch" in meta["reasons"]


def test_loader_rejects_identity_mismatch(monkeypatch, tmp_path):
    run_root, samples = _write_run(tmp_path)
    monkeypatch.setattr(
        sc,
        "analyze_transactions",
        lambda transactions, source_files=None: _report(samples),
    )
    evidence, meta = sc.load_forward_evidence_from_run(
        run_root,
        vehicle_id=VEHICLE_ID,
        map_name=MAP_NAME,
        now_utc=NOW_FRESH,
        expectation=SteeringEvidenceExpectation(
            vehicle_id="other-vehicle",
            map_name=MAP_NAME,
        ),
    )
    assert evidence is None
    assert meta["live_eligible"] is False
    assert any(
        "calibration_evidence_not_live_eligible" in r
        for r in meta["reasons"]
    )
    assert "evidence_vehicle_mismatch" in meta["validity"]["reasons"]


def test_loader_default_evidence_missing_is_live_blocked():
    validity, meta = wli.resolve_live_forward_evidence(None)
    assert validity.live_eligible is False
    assert validity.valid is False
    assert "evidence_missing" in validity.reasons
    assert meta["usable_for_discovery"] is False


def test_graph_parking_uses_fresh_loader_not_static_evidence():
    source = GRAPH_SCRIPT.read_text(encoding="utf-8")
    assert "PRODUCTION_CLOSED_LOOP_EVIDENCE" not in source
    tree = ast.parse(source)
    constants = {
        node.value
        for node in ast.walk(tree)
        if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }
    assert "--forward-steering-evidence-run" in constants
    assert "--forward-steering-evidence-experiment-id" in constants
    main = next(
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == "main"
    )
    call_names = {
        item.func.id
        for item in ast.walk(main)
        if isinstance(item, ast.Call) and isinstance(item.func, ast.Name)
    }
    assert "load_forward_evidence_from_run" in call_names
    wp2_calls = [
        item
        for item in ast.walk(main)
        if isinstance(item, ast.Call)
        and isinstance(item.func, ast.Name)
        and item.func.id == "run_live_wp2_r2_staging_planning"
    ]
    assert len(wp2_calls) == 1
    keyword = next(
        kw for kw in wp2_calls[0].keywords if kw.arg == "forward_evidence"
    )
    assert isinstance(keyword.value, ast.Name)
    assert keyword.value.id == "forward_evidence"
