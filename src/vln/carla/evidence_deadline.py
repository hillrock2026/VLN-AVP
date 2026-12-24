"""CAP-18.03-08-39-D2: explicit steering-evidence deadline propagation.

The production freshness rule lives in
:func:`vln.carla.entry_reachability.evaluate_steering_evidence_validity`
(``SteeringEvidenceValidityPolicy.max_age_s``, unchanged at 1800 s).  This
module turns the same captured-at/max-age facts into an explicit deadline that
can be passed through staging search, route qualification and joint selection,
and checked before/after expensive computations.

Multiple evidence dependencies are represented as multiple deadline sources.
A deadline is expired when *any* required source is expired; the earliest
deadline wins.  The policy/TTL itself is never changed here.
"""

from __future__ import annotations

from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
from typing import Any, Callable, Mapping, Optional, Sequence

__all__ = [
    "EvidenceDeadline",
    "EvidenceDeadlineExpired",
    "EvidenceDeadlineSource",
    "active_deadline_context",
    "active_deadline_snapshot",
    "build_evidence_deadline",
    "deadline_snapshot",
    "evidence_deadline_scope",
    "raise_if_active_deadline_expired",
]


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


def _finite_positive(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    number = float(value)
    if number <= 0.0 or number != number or number in (float("inf"), float("-inf")):
        raise ValueError(f"{name} must be a positive finite number")
    return number


@dataclass(frozen=True)
class EvidenceDeadlineSource:
    name: str
    captured_at: datetime
    max_age_s: float
    deadline_utc: datetime
    policy_id: Optional[str] = None

    def age_s(self, now_utc: datetime) -> float:
        return (now_utc - self.captured_at).total_seconds()

    def remaining_s(self, now_utc: datetime) -> float:
        return (self.deadline_utc - now_utc).total_seconds()

    def expired(self, now_utc: datetime) -> bool:
        # Match SteeringEvidenceValidity: age > max_age_s is expired; exactly
        # at the boundary remains eligible.
        return now_utc > self.deadline_utc

    def to_metadata(self, now_utc: Optional[datetime] = None) -> dict:
        payload = {
            "name": self.name,
            "captured_at": self.captured_at.isoformat(),
            "max_age_s": round(float(self.max_age_s), 3),
            "deadline_at": self.deadline_utc.isoformat(),
            "policy_id": self.policy_id,
        }
        if now_utc is not None:
            payload.update(
                {
                    "age_s": round(self.age_s(now_utc), 3),
                    "remaining_s": round(self.remaining_s(now_utc), 3),
                    "expired": bool(self.expired(now_utc)),
                }
            )
        return payload


@dataclass(frozen=True)
class EvidenceDeadline:
    sources: tuple[EvidenceDeadlineSource, ...] = ()
    policy_ids: tuple[str, ...] = ()

    @property
    def has_deadline(self) -> bool:
        return bool(self.sources)

    @property
    def deadline_utc(self) -> Optional[datetime]:
        if not self.sources:
            return None
        return min(source.deadline_utc for source in self.sources)

    @property
    def earliest_expired_source(self) -> Optional[str]:
        if not self.sources:
            return None
        source = min(self.sources, key=lambda item: item.deadline_utc)
        return source.name

    def age_s(self, now_utc: datetime) -> Optional[float]:
        if not self.sources:
            return None
        return max(source.age_s(now_utc) for source in self.sources)

    def remaining_s(self, now_utc: datetime) -> Optional[float]:
        if not self.sources:
            return None
        return min(source.remaining_s(now_utc) for source in self.sources)

    def expired(self, now_utc: datetime) -> bool:
        if not self.sources:
            return True
        return any(source.expired(now_utc) for source in self.sources)

    def expired_sources(self, now_utc: datetime) -> tuple[str, ...]:
        return tuple(
            source.name for source in self.sources if source.expired(now_utc)
        )

    def to_metadata(self, now_utc: Optional[datetime] = None) -> dict:
        now = None if now_utc is None else _utc(now_utc)
        deadline = self.deadline_utc
        payload = {
            "schema": "vln.carla.evidence_deadline.v1",
            "has_deadline": self.has_deadline,
            "deadline_at": None if deadline is None else deadline.isoformat(),
            "source_count": len(self.sources),
            "sources": [
                source.to_metadata(now) for source in self.sources
            ],
            "policy_ids": list(self.policy_ids),
        }
        if now is not None:
            payload.update(
                {
                    "now_utc": now.isoformat(),
                    "age_s": (
                        None
                        if self.age_s(now) is None
                        else round(self.age_s(now), 3)
                    ),
                    "remaining_s": (
                        None
                        if self.remaining_s(now) is None
                        else round(self.remaining_s(now), 3)
                    ),
                    "expired": bool(self.expired(now)),
                    "expired_sources": list(self.expired_sources(now)),
                    "eligible": bool(self.has_deadline and not self.expired(now)),
                }
            )
        return payload


def _default_max_age_s() -> float:
    from vln.carla.entry_reachability import (
        DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY,
    )

    return float(DEFAULT_STEERING_EVIDENCE_VALIDITY_POLICY.max_age_s)


def _source_from_record(
    name: str,
    captured_at: Any,
    max_age_s: Any,
    policy_id: Optional[str] = None,
) -> Optional[EvidenceDeadlineSource]:
    captured = _utc(captured_at)
    if captured is None:
        return None
    max_age = _finite_positive(
        _default_max_age_s() if max_age_s is None else max_age_s,
        f"{name}.max_age_s",
    )
    return EvidenceDeadlineSource(
        name=name,
        captured_at=captured,
        max_age_s=max_age,
        deadline_utc=captured + timedelta(seconds=max_age),
        policy_id=policy_id,
    )


def build_evidence_deadline(
    *,
    validity: Any = None,
    evidence: Any = None,
    extra_sources: Sequence[Any] = (),
    max_age_s: Optional[float] = None,
) -> EvidenceDeadline:
    """Build an explicit deadline set from production evidence records.

    ``extra_sources`` accepts mappings with ``name``, ``captured_at`` and
    optional ``max_age_s``/``policy_id`` (or ``EvidenceDeadlineSource``).
    """

    sources: list[EvidenceDeadlineSource] = []
    policy_ids: list[str] = []
    fallback_age = max_age_s
    if fallback_age is None and validity is not None:
        fallback_age = getattr(validity, "max_age_s", None)
    if fallback_age is None:
        fallback_age = _default_max_age_s()
    validation_age = getattr(validity, "max_age_s", None) or fallback_age
    validation_policy = getattr(validity, "policy_id", None)

    if validity is not None:
        source = _source_from_record(
            "steering_evidence_validity",
            getattr(validity, "captured_at", None),
            validation_age,
            validation_policy,
        )
        if source is not None:
            sources.append(source)
    if evidence is not None:
        evidence_policy = getattr(evidence, "validity_policy", None)
        if isinstance(evidence_policy, str):
            evidence_policy_id = evidence_policy
        else:
            evidence_policy_id = validation_policy
        source = _source_from_record(
            "steering_evidence",
            getattr(evidence, "captured_at", None),
            fallback_age,
            evidence_policy_id,
        )
        if source is not None:
            sources.append(source)
        qualification = getattr(evidence, "phase_qualification", None)
        if isinstance(qualification, Mapping):
            window = qualification.get("qualified_capture_window")
            if isinstance(window, Mapping):
                phase_policy_id = str(
                    qualification.get("schema") or "phase_qualification"
                )
                source = _source_from_record(
                    "phase_qualification_window",
                    window.get("last_utc"),
                    qualification.get("max_phase_age_s") or fallback_age,
                    phase_policy_id,
                )
                if source is not None:
                    sources.append(source)
    for item in extra_sources:
        if isinstance(item, EvidenceDeadlineSource):
            sources.append(item)
            if item.policy_id:
                policy_ids.append(item.policy_id)
            continue
        if isinstance(item, Mapping):
            name = str(item.get("name") or "extra_evidence")
            source = _source_from_record(
                name,
                item.get("captured_at"),
                item.get("max_age_s", fallback_age),
                item.get("policy_id"),
            )
            if source is not None:
                sources.append(source)
                if source.policy_id:
                    policy_ids.append(source.policy_id)
            continue
        if isinstance(item, (tuple, list)) and len(item) >= 2:
            name = str(item[0])
            item_age = item[2] if len(item) >= 3 else fallback_age
            source = _source_from_record(
                name, item[1], item_age, item[3] if len(item) >= 4 else None
            )
            if source is not None:
                sources.append(source)
    # Stable ordering / deduplication by name+captured+deadline while keeping
    # the earliest deadline across all declared dependencies.
    unique: dict[tuple, EvidenceDeadlineSource] = {}
    for source in sources:
        unique[
            (
                source.name,
                source.captured_at,
                source.max_age_s,
                source.deadline_utc,
            )
        ] = source
    ordered = tuple(
        sorted(unique.values(), key=lambda item: (item.deadline_utc, item.name))
    )
    if validation_policy:
        policy_ids.insert(0, str(validation_policy))
    return EvidenceDeadline(
        sources=ordered,
        policy_ids=tuple(dict.fromkeys(policy_ids)),
    )


def deadline_snapshot(
    deadline: Optional[EvidenceDeadline],
    now_utc: datetime,
) -> dict:
    now = _utc(now_utc)
    if now is None:
        raise ValueError("now_utc must be a datetime")
    if deadline is None or not deadline.has_deadline:
        return {
            "eligible": False,
            "expired": True,
            "reasons": ["evidence_deadline_missing"],
            "age_s": None,
            "remaining_s": None,
            "deadline_at": None,
            "now_utc": now.isoformat(),
            "sources": [],
            "expired_sources": [],
        }
    expired = deadline.expired(now)
    reasons = ["evidence_expired"] if expired else []
    expired_sources = list(deadline.expired_sources(now))
    if expired and expired_sources:
        reasons.append(
            "evidence_expired_sources:" + ",".join(expired_sources)
        )
    return {
        "eligible": not expired,
        "expired": expired,
        "reasons": reasons,
        "age_s": deadline.age_s(now),
        "remaining_s": deadline.remaining_s(now),
        "deadline_at": deadline.deadline_utc.isoformat(),
        "now_utc": now.isoformat(),
        "sources": [
            source.to_metadata(now) for source in deadline.sources
        ],
        "expired_sources": expired_sources,
    }


class EvidenceDeadlineExpired(RuntimeError):
    """Raised deep inside a bounded computation after evidence expiry."""


_ACTIVE_DEADLINE: ContextVar[
    Optional[tuple[EvidenceDeadline, Callable[[], datetime]]]
] = ContextVar("cap39_d2_active_evidence_deadline", default=None)


@contextmanager
def evidence_deadline_scope(
    deadline: Optional[EvidenceDeadline],
    clock: Optional[Callable[[], datetime]],
):
    if deadline is None or clock is None:
        yield None
        return
    token = _ACTIVE_DEADLINE.set((deadline, clock))
    try:
        yield deadline
    finally:
        _ACTIVE_DEADLINE.reset(token)


def active_deadline_context():
    return _ACTIVE_DEADLINE.get()


def active_deadline_snapshot() -> Optional[dict]:
    context = _ACTIVE_DEADLINE.get()
    if context is None:
        return None
    deadline, clock = context
    now = _utc(clock())
    if now is None:
        return None
    return deadline_snapshot(deadline, now)


def raise_if_active_deadline_expired(operation: str = "computation") -> None:
    context = _ACTIVE_DEADLINE.get()
    if context is None:
        return
    deadline, clock = context
    now = _utc(clock())
    if now is not None and deadline.expired(now):
        raise EvidenceDeadlineExpired(
            f"evidence_deadline_expired_during_{operation}"
        )
