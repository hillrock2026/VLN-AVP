"""CAP-SIM-LOOP-13-C1-R4-RUN-02 Phase B calibration accounting tests.

Offline only.  Verifies the real RUN-01 transaction keeps partial cal_s3
samples while not counting it as a complete independent maneuver, and that
mixed old/new timestamps fail directional freshness.
"""

from __future__ import annotations

import json
from datetime import datetime, timezone
from pathlib import Path

from vln.carla import steering_response_analysis as sra
from vln.carla.entry_reachability import (
    MOTION_FORWARD,
    TURN_LEFT,
    TURN_RIGHT,
    directional_evidence_from_samples,
)

REPO_ROOT = Path(__file__).resolve().parents[2]
RUN01_ALIGN = (
    REPO_ROOT
    / "artifacts"
    / "cap-sim-loop-13-c1-r4-run-01"
    / "run-20261221T145321Z"
    / "alignment"
)
RUN01_TX = RUN01_ALIGN / "kernel_bridge_transactions.jsonl"


def _sample(
    *,
    steer: float,
    yaw_implied: float,
    yaw_direction: str,
    step_id: str,
    received_utc: str,
) -> dict:
    return {
        "status": "VALID",
        "flags": [],
        "physics": {
            "motion_direction": "FORWARD",
            "yaw_direction": yaw_direction,
            "direction_consistency": "CONSISTENT",
        },
        "usable": {"steer_response": True},
        "values": {
            "steer_reference": {"value": steer},
            "yaw_implied_steer_ratio": {"value": yaw_implied},
        },
        "experiment": {
            "present": True,
            "step_id": step_id,
        },
        "provenance": {
            "request_id": "cal-req",
            "received_utc": received_utc,
        },
    }


def _run01_directional(now_utc: datetime):
    assert RUN01_TX.is_file(), f"missing RUN-01 transactions: {RUN01_TX}"
    transactions = [
        json.loads(line)
        for line in RUN01_TX.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    calibration = [
        item
        for item in transactions
        if item.get("request_id") == "cap07b-03-cal-1944521-req"
    ]
    report = sra.analyze_transactions(
        calibration, source_files=[str(RUN01_TX)]
    )
    qualified, _audit = sra.qualify_motion_phases(
        report,
        require_forward=True,
        max_phase_age_s=10**9,
        now_utc=now_utc,
    )
    directional = directional_evidence_from_samples(
        qualified,
        now_utc=now_utc,
        source_id="paired_telemetry_analysis",
        source_episode_id="run-01",
        source_telemetry_ref=str(RUN01_TX),
        min_high_command=0.6,
    )
    return report, qualified, directional


def test_run01_partial_cal_s3_samples_preserved_but_not_complete_maneuver():
    now = datetime(2026, 12, 21, 15, 7, 0, tzinfo=timezone.utc)
    report, qualified, directional = _run01_directional(now)
    by_step_completion = {}
    for sample in report["sample_records"]:
        experiment = sample.get("experiment") or {}
        key = (experiment.get("step_id"), experiment.get("step_completion"))
        by_step_completion[key] = by_step_completion.get(key, 0) + 1
    assert by_step_completion[("cal_s0", "COMPLETE")] == 38
    assert by_step_completion[("cal_s1", "COMPLETE")] == 38
    assert by_step_completion[("cal_s2", "COMPLETE")] == 38
    assert by_step_completion[("cal_s3", "PARTIAL")] == 27
    assert len(qualified) == 133

    left = directional.to_metadata()["entries"]["forward_left"]
    right = directional.to_metadata()["entries"]["forward_right"]
    pooled = directional.to_metadata()["entries"]["pooled"]

    # Partial samples stay in the usable population.
    assert left["usable_records"] == 67
    assert right["usable_records"] == 57
    assert pooled["usable_records"] == 133

    assert left["complete_maneuver_ids"] == [
        "cap07b-03-cal-1944521-req:cal_s0",
        "cap07b-03-cal-1944521-req:cal_s2",
    ]
    assert left["partial_maneuver_ids"] == []
    assert left["independent_maneuvers"] == 2

    assert right["complete_maneuver_ids"] == [
        "cap07b-03-cal-1944521-req:cal_s1"
    ]
    assert right["partial_maneuver_ids"] == [
        "cap07b-03-cal-1944521-req:cal_s3"
    ]
    assert right["independent_maneuvers"] == 1
    assert any(
        "directional_independent_maneuvers_insufficient:1<2" == reason
        for reason in right["reasons"]
    )
    assert right["status"] == "INSUFFICIENT"
    assert right["qualified"] is False

    assert pooled["complete_maneuver_ids"] == [
        "cap07b-03-cal-1944521-req:cal_s0",
        "cap07b-03-cal-1944521-req:cal_s1",
        "cap07b-03-cal-1944521-req:cal_s2",
    ]
    assert pooled["partial_maneuver_ids"] == [
        "cap07b-03-cal-1944521-req:cal_s3"
    ]
    assert pooled["independent_maneuvers"] == 3
    assert pooled["status"] == "INSUFFICIENT"

    # Unchanged thresholds: RUN-01 remains insufficient and not live-eligible.
    assert left["status"] == "INSUFFICIENT"
    assert any(
        "directional_usable_samples_insufficient:67<200" == reason
        for reason in left["reasons"]
    )
    assert pooled["max_abs_command"] == 0.8
    assert all(
        entry["status"] != "QUALIFIED"
        for entry in (left, right, pooled)
    )
    assert right["freshness_ok"] is True
    assert left["freshness_ok"] is True


def test_mixed_old_and_new_timestamps_fail_directional_freshness():
    new_time = "2026-12-21T02:42:28.937573+00:00"
    old_time = "2026-12-20T02:42:28.937573+00:00"
    now = datetime(2026, 12, 21, 2, 43, 0, tzinfo=timezone.utc)
    samples = []
    for index in range(120):
        samples.append(
            _sample(
                steer=0.8,
                yaw_implied=0.7,
                yaw_direction="POSITIVE",
                step_id="s0",
                received_utc=new_time,
            )
        )
        samples.append(
            _sample(
                steer=0.8,
                yaw_implied=0.7,
                yaw_direction="POSITIVE",
                step_id="s1",
                received_utc=new_time,
            )
        )
    samples.append(
        _sample(
            steer=0.8,
            yaw_implied=0.7,
            yaw_direction="POSITIVE",
            step_id="s0",
            received_utc=old_time,
        )
    )
    evidence = directional_evidence_from_samples(
        samples,
        now_utc=now,
        source_id="unit",
        source_episode_id="unit",
    )
    left = evidence.entry(MOTION_FORWARD, TURN_LEFT)
    assert left is not None
    # Old sample is preserved in the data population, never dropped silently.
    assert left.usable_records == 241
    assert left.freshness_ok is False
    assert left.age_s < 60.0
    assert left.oldest_age_s > 1800.0
    assert left.status == "EXPIRED"
    assert any(
        "directional_evidence_not_fresh" in reason and "oldest_age_s" in reason
        for reason in left.reasons
    )
    assert not any(
        reason.startswith("directional_usable") for reason in left.reasons
    )


def test_partial_maneuver_samples_preserved_in_ratio_population():
    now = datetime(2026, 12, 21, 2, 43, 0, tzinfo=timezone.utc)
    timestamp = "2026-12-21T02:42:28.937573+00:00"
    samples = []
    for _ in range(120):
        samples.append(
            _sample(
                steer=0.8,
                yaw_implied=0.7,
                yaw_direction="POSITIVE",
                step_id="s0",
                received_utc=timestamp,
            )
        )
        partial = _sample(
            steer=0.8,
            yaw_implied=0.7,
            yaw_direction="POSITIVE",
            step_id="s1",
            received_utc=timestamp,
        )
        partial["experiment"]["step_completion"] = "PARTIAL"
        samples.append(partial)
    evidence = directional_evidence_from_samples(
        samples, now_utc=now, source_id="unit", source_episode_id="unit"
    )
    left = evidence.entry(MOTION_FORWARD, TURN_LEFT)
    assert left is not None
    assert left.usable_records == 240
    assert left.complete_maneuver_ids == ("cal-req:s0",)
    assert left.partial_maneuver_ids == ("cal-req:s1",)
    assert left.maneuver_ids == ("cal-req:s0", "cal-req:s1")
    assert left.independent_maneuvers == 1
    assert left.status == "INSUFFICIENT"
    assert any(
        "directional_independent_maneuvers_insufficient:1<2" == reason
        for reason in left.reasons
    )


def test_direction_entries_are_computed_separately():
    now = datetime(2026, 12, 21, 2, 43, 0, tzinfo=timezone.utc)
    timestamp = "2026-12-21T02:42:28.937573+00:00"
    samples = []
    for index in range(120):
        samples.append(
            _sample(
                steer=0.8,
                yaw_implied=0.7,
                yaw_direction="POSITIVE",
                step_id=f"left_s{index % 2}",
                received_utc=timestamp,
            )
        )
        samples.append(
            _sample(
                steer=-0.8,
                yaw_implied=0.7,
                yaw_direction="NEGATIVE",
                step_id=f"right_s{index % 2}",
                received_utc=timestamp,
            )
        )
    evidence = directional_evidence_from_samples(
        samples, now_utc=now, source_id="unit", source_episode_id="unit"
    )
    left = evidence.entry(MOTION_FORWARD, TURN_LEFT)
    right = evidence.entry(MOTION_FORWARD, TURN_RIGHT)
    assert left is not None and right is not None
    assert left.usable_records == 120
    assert right.usable_records == 120
    assert left.maneuver_ids != right.maneuver_ids
    assert left.max_abs_command == 0.8
    assert right.max_abs_command == 0.8
    assert left.high_command_samples == 120
    assert right.high_command_samples == 120
