"""Unified evidence freshness budget reporting (CAP-SIM-LOOP-08).

The freshness rule is unchanged: ``age_s = now_utc - captured_at`` and the
evidence is expired iff ``age_s > max_age_s`` (equivalently ``now_utc >
captured_at + max_age_s``; the exact boundary remains eligible).  This module
only turns the same authoritative fields into one explicit budget snapshot so
different stages cannot report inconsistent ages or remaining budgets.

Authoritative timestamp semantics
---------------------------------
``captured_at`` on the closed-loop evidence / steering validity object is the
latest qualified FORWARD sample capture time (the ``previous`` production
freshness reference).  For the paired telemetry analyzer it equals the latest
qualified transaction ``received_utc`` (also exposed as
``phase_qualification.qualified_capture_window.last_utc``).  The oldest
qualified sample, the phase-qualification evaluation time, transaction start
times and wall-clock stage starts are reported separately and are never used as
the freshness reference.
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
from typing import Any, Mapping, Optional

__all__ = ["EVIDENCE_BUDGET_SCHEMA", "build_evidence_budget_snapshot"]

EVIDENCE_BUDGET_SCHEMA = "vln.carla.evidence_budget.v1"


def _utc(value: Any) -> Optional[datetime]:
    if isinstance(value, datetime):
        return (
            value.replace(tzinfo=timezone.utc)
            if value.tzinfo is None
            else value.astimezone(timezone.utc)
        )
    if isinstance(value, str) and value.strip():
        try:
            parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))
        except ValueError:
            return None
        if parsed.tzinfo is None:
            parsed = parsed.replace(tzinfo=timezone.utc)
        return parsed.astimezone(timezone.utc)
    return None


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    if number <= 0.0 or number != number or number in (
        float("inf"),
        float("-inf"),
    ):
        return None
    return number


def build_evidence_budget_snapshot(
    *,
    validity: Any = None,
    evidence: Any = None,
    evidence_deadline: Any = None,
    now_utc: datetime,
    boundary: Optional[str] = None,
) -> dict:
    """Return one consistent authoritative evidence budget snapshot."""

    now = _utc(now_utc)
    if now is None:
        raise ValueError("now_utc must be a datetime")

    captured_raw = getattr(validity, "captured_at", None)
    if captured_raw is None:
        captured_raw = getattr(evidence, "captured_at", None)
    captured_dt = _utc(captured_raw)

    max_age_s = _finite(getattr(validity, "max_age_s", None))
    if max_age_s is None:
        policy = getattr(evidence, "validity_policy", None)
        if isinstance(policy, Mapping):
            max_age_s = _finite(policy.get("max_age_s"))
        else:
            max_age_s = _finite(getattr(policy, "max_age_s", None))
    if max_age_s is None:
        from vln.carla.entry_reachability import (
            DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
        )

        max_age_s = _finite(
            getattr(
                DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
                "max_age_s",
                None,
            )
        )
    if max_age_s is None:
        max_age_s = 1800.0

    computed_deadline = (
        captured_dt + timedelta(seconds=max_age_s)
        if captured_dt is not None
        else None
    )
    explicit_deadline_dt = None
    if evidence_deadline is not None and getattr(
        evidence_deadline, "has_deadline", False
    ):
        explicit_deadline_dt = _utc(
            getattr(evidence_deadline, "deadline_utc", None)
        )
    candidates = [
        value
        for value in (explicit_deadline_dt, computed_deadline)
        if value is not None
    ]
    effective_deadline = min(candidates) if candidates else None

    age_s = (
        (now - captured_dt).total_seconds()
        if captured_dt is not None
        else None
    )
    remaining_s = (
        (effective_deadline - now).total_seconds()
        if effective_deadline is not None
        else None
    )
    # Match SteeringEvidenceValidity: expiry is strict ``now > deadline``.
    expired = (
        bool(now > effective_deadline)
        if effective_deadline is not None
        else True
    )
    eligible = bool(effective_deadline is not None and not expired)

    phase_qualification = getattr(evidence, "phase_qualification", None)
    phase_qualification = (
        dict(phase_qualification)
        if isinstance(phase_qualification, Mapping)
        else None
    )
    window = None
    if phase_qualification is not None:
        raw_window = phase_qualification.get("qualified_capture_window")
        if isinstance(raw_window, Mapping):
            window = {
                "first_utc": raw_window.get("first_utc"),
                "last_utc": raw_window.get("last_utc"),
            }

    return {
        "schema": EVIDENCE_BUDGET_SCHEMA,
        "boundary": boundary,
        "now_utc": now.isoformat(),
        "authoritative_evidence_timestamp": (
            captured_dt.isoformat() if captured_dt is not None else None
        ),
        "max_age_s": round(float(max_age_s), 3),
        "authoritative_deadline_at": (
            effective_deadline.isoformat()
            if effective_deadline is not None
            else None
        ),
        "authoritative_age_s": (
            None if age_s is None else round(age_s, 3)
        ),
        "authoritative_remaining_s": (
            None if remaining_s is None else round(remaining_s, 3)
        ),
        "expired": expired,
        "eligible": eligible,
        "deadline_source": (
            "explicit_earliest_and_capture_ttl"
            if explicit_deadline_dt is not None
            and computed_deadline is not None
            else (
                "explicit_deadline"
                if explicit_deadline_dt is not None
                else (
                    "capture_ttl"
                    if computed_deadline is not None
                    else None
                )
            )
        ),
        "explicit_deadline_at": (
            explicit_deadline_dt.isoformat()
            if explicit_deadline_dt is not None
            else None
        ),
        "capture_ttl_deadline_at": (
            computed_deadline.isoformat()
            if computed_deadline is not None
            else None
        ),
        "oldest_qualified_sample_timestamp": (
            None if window is None else window.get("first_utc")
        ),
        "last_qualified_sample_timestamp": (
            None if window is None else window.get("last_utc")
        ),
        "phase_qualification_now_utc": (
            None
            if phase_qualification is None
            else phase_qualification.get("now_utc")
        ),
        "time_fields": {
            "authoritative_evidence_timestamp": (
                "closed_loop_evidence.captured_at / validity.captured_at = "
                "latest qualified FORWARD sample received_utc "
                "(phase_qualification.qualified_capture_window.last_utc)"
            ),
            "age_definition": "now_utc - authoritative_evidence_timestamp",
            "deadline_definition": (
                "authoritative_evidence_timestamp + max_age_s; earliest of "
                "explicit deadline sources if present"
            ),
            "expiry_rule": (
                "expired iff now_utc > authoritative_deadline_at "
                "(age_s > max_age_s); exact boundary is eligible"
            ),
            "oldest_qualified_sample_timestamp": (
                "phase_qualification.qualified_capture_window.first_utc; "
                "diagnostic only, never the freshness reference"
            ),
            "last_qualified_sample_timestamp": (
                "same instant as authoritative_evidence_timestamp when "
                "phase qualification is present"
            ),
            "transaction_timestamp": (
                "kernel_bridge_transactions received_utc is the per-record "
                "sample received_utc used by phase qualification; transaction "
                "start time, wall-clock stage start and vehicle sim_time are "
                "not freshness references"
            ),
            "phase_qualification_now_utc": (
                "clock used when the evidence object was constructed; not a "
                "substitute for the current boundary clock"
            ),
        },
        "evidence_validity_captured_at": getattr(
            validity, "captured_at", None
        ),
        "steering_evidence_captured_at": getattr(
            evidence, "captured_at", None
        ),
        "qualified_capture_window": window,
    }
