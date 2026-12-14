"""CAP-18.03-08-18 WP2: phase-level telemetry qualification.

A reverse phase must not disqualify a forward phase in the same transaction,
and a forward phase must never inherit qualification from a reverse phase.
The freshness TTL is unchanged.
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone

import pytest

from vln.carla.entry_reachability import (
    DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    closed_loop_evidence_from_analysis,
)
from vln.carla.steering_response_analysis import (
    qualify_motion_phases,
)

NOW = datetime.now(timezone.utc)


def _sample(
    *,
    request_id: str,
    motion: str,
    status: str = "VALID",
    usable: bool = True,
    flags=(),
    transaction_status: str = "CONSISTENT",
    received: datetime | None = None,
    ratio: float = 0.60,
    steer: float = 0.70,
):
    return {
        "physics": {"motion_direction": motion},
        "usable": {"steer_response": usable},
        "status": status,
        "flags": list(flags),
        "exclusion_reasons": [],
        "transaction": {"status": transaction_status},
        "provenance": {
            "request_id": request_id,
            "received_utc": (received or NOW).isoformat(),
        },
        "values": {
            "steer_reference": {"value": steer},
            "yaw_implied_steer_ratio": {"value": ratio},
            "speed_horizontal_pre_mps": {"value": 0.20},
        },
    }


def _report(samples):
    return {
        "sample_records": samples,
        "evidence": {
            "capture_provenance": {
                "last_captured_utc": NOW.isoformat(),
            },
            "source_files": ["run/alignment/kernel_bridge_transactions.jsonl"],
        },
    }


def _evidence(report, **kwargs):
    return closed_loop_evidence_from_analysis(
        report,
        vehicle_id="vehicle.dodge.charger",
        map_name="Carla/Maps/UndergroundCarPark",
        source_episode_id="cap18-03-08-18",
        **kwargs,
    )


def test_only_complete_forward_phases_contribute_to_entry_evidence():
    samples = [
        *[
            _sample(request_id="fwd", motion="FORWARD")
            for _ in range(220)
        ],
        *[
            _sample(request_id="rev", motion="REVERSE", ratio=0.95)
            for _ in range(100)
        ],
        _sample(request_id="partial", motion="FORWARD", status="PARTIAL"),
        _sample(request_id="unknown", motion="UNKNOWN"),
        _sample(
            request_id="incomplete",
            motion="FORWARD",
            flags=("INCOMPLETE_TRANSACTION",),
        ),
        _sample(
            request_id="mismatch",
            motion="FORWARD",
            transaction_status="MISMATCH",
        ),
        _sample(
            request_id="conflict",
            motion="FORWARD",
            flags=("DIRECTION_INCONSISTENT",),
        ),
    ]

    evidence = _evidence(_report(samples))

    assert evidence.sample_count == 220
    assert evidence.high_command_sample_count == 220
    assert evidence.response_ratio_low == pytest.approx(0.60 / 0.70)
    qualification = evidence.phase_qualification
    assert qualification["qualified_samples"] == 220
    assert qualification["motion_counts"]["REVERSE"] == 100
    reasons = qualification["exclusion_counts"]
    assert reasons["motion_reverse"] == 100
    assert reasons["motion_unknown"] == 1
    assert reasons["sample_status_PARTIAL"] == 1
    assert reasons["flag_INCOMPLETE_TRANSACTION"] == 1
    assert reasons["transaction_identity_mismatch"] == 1
    assert reasons["flag_DIRECTION_INCONSISTENT"] == 1


def test_reverse_phase_in_the_same_transaction_does_not_exclude_forward_phase():
    samples = [
        _sample(request_id="same-request", motion="FORWARD"),
        _sample(request_id="same-request", motion="REVERSE", ratio=0.95),
    ]

    qualified, audit = qualify_motion_phases(_report(samples))

    assert len(qualified) == 1
    assert qualified[0]["physics"]["motion_direction"] == "FORWARD"
    assert audit["total_samples"] == 2
    assert audit["qualified_samples"] == 1
    assert audit["per_transaction"][0]["motions"] == {
        "FORWARD": 1,
        "REVERSE": 1,
    }


def test_reverse_only_report_has_no_forward_evidence():
    report = _report(
        [_sample(request_id="rev", motion="REVERSE") for _ in range(220)]
    )

    with pytest.raises(ValueError, match="no qualified FORWARD"):
        _evidence(report)


def test_phase_freshness_uses_the_unchanged_ttl():
    stale = NOW - timedelta(
        seconds=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s + 60
    )
    samples = [
        *[
            _sample(request_id="fresh", motion="FORWARD")
            for _ in range(220)
        ],
        *[
            _sample(request_id="stale", motion="FORWARD", received=stale)
            for _ in range(100)
        ],
    ]

    evidence = _evidence(
        _report(samples),
        max_phase_age_s=DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s,
        now_utc=NOW,
    )

    assert DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s == 1800.0
    assert evidence.sample_count == 220
    assert (
        evidence.phase_qualification["exclusion_counts"]["stale_phase:1860"]
        == 100
    )
    assert evidence.captured_at == NOW.isoformat()


def test_forward_qualification_is_the_production_default():
    samples = [
        _sample(request_id="fwd", motion="FORWARD"),
        _sample(request_id="rev", motion="REVERSE"),
    ]

    # No explicit flag: the production default must exclude the reverse phase.
    qualified, audit = qualify_motion_phases(_report(samples))
    assert len(qualified) == 1
    assert audit["require_forward_phases"] is True
