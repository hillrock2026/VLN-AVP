"""CAP-18.03-08-39-D2: lightweight machine-readable performance records.

Records use monotonic timestamps for elapsed time and optional wall-clock
timestamps for diagnostics.  Instrumentation never changes calculation order
or results; when no :func:`performance_scope` is active it is a no-op.
"""

from __future__ import annotations

import hashlib
import json
import time
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional

from vln.carla.evidence_deadline import (
    EvidenceDeadline,
    active_deadline_snapshot,
    deadline_snapshot,
    evidence_deadline_scope,
)

__all__ = [
    "OperationTraceContext",
    "PerformanceRecorder",
    "active_recorder",
    "fingerprint_payload",
    "performance_scope",
    "record_operation",
    "traced_operation",
]


def _utc_iso() -> str:
    return datetime.now(timezone.utc).isoformat()


def fingerprint_payload(payload: Any) -> str:
    encoded = json.dumps(
        payload,
        sort_keys=True,
        separators=(",", ":"),
        default=repr,
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


@dataclass
class OperationTraceContext:
    candidate_id: Optional[str] = None
    input_fingerprint: Optional[str] = None
    cache_hit: Optional[bool] = None
    result: Any = None
    failure_reason: Optional[str] = None
    metadata: dict = field(default_factory=dict)
    enabled: bool = False


class PerformanceRecorder:
    def __init__(
        self,
        episode_id: str,
        *,
        evidence_deadline: Optional[EvidenceDeadline] = None,
        clock: Optional[Callable[[], datetime]] = None,
    ):
        if not isinstance(episode_id, str) or not episode_id.strip():
            raise ValueError("episode_id must be a non-blank str")
        self.episode_id = episode_id
        self.evidence_deadline = evidence_deadline
        self.clock = clock or (lambda: datetime.now(timezone.utc))
        self.records: list[dict] = []
        self.started_ns = time.monotonic_ns()
        self.started_wall_utc = _utc_iso()

    def _evidence_snapshot(self, at_ns: int) -> dict:
        if self.evidence_deadline is None:
            return {
                "evidence_age_s": None,
                "evidence_remaining_s": None,
                "evidence_eligible": None,
                "evidence_expired": None,
                "evidence_deadline_at": None,
            }
        now = self.clock()
        if isinstance(now, str):
            now = datetime.fromisoformat(now.replace("Z", "+00:00"))
        if getattr(now, "tzinfo", None) is None:
            now = now.replace(tzinfo=timezone.utc)
        snapshot = deadline_snapshot(self.evidence_deadline, now)
        return {
            "evidence_age_s": (
                None
                if snapshot.get("age_s") is None
                else round(float(snapshot["age_s"]), 3)
            ),
            "evidence_remaining_s": (
                None
                if snapshot.get("remaining_s") is None
                else round(float(snapshot["remaining_s"]), 3)
            ),
            "evidence_eligible": bool(snapshot.get("eligible")),
            "evidence_expired": bool(snapshot.get("expired")),
            "evidence_deadline_at": snapshot.get("deadline_at"),
        }

    def append(
        self,
        *,
        operation: str,
        start_ns: int,
        end_ns: int,
        candidate_id: Optional[str] = None,
        input_fingerprint: Optional[str] = None,
        cache_hit: Optional[bool] = None,
        result: Any = None,
        failure_reason: Optional[str] = None,
        metadata: Optional[Mapping[str, Any]] = None,
        entry_evidence: Optional[Mapping[str, Any]] = None,
        exit_evidence: Optional[Mapping[str, Any]] = None,
        wall_start_utc: Optional[str] = None,
        wall_end_utc: Optional[str] = None,
    ) -> dict:
        entry = (
            dict(entry_evidence)
            if entry_evidence is not None
            else self._evidence_snapshot(start_ns)
        )
        exit_snap = (
            dict(exit_evidence)
            if exit_evidence is not None
            else self._evidence_snapshot(end_ns)
        )
        record = {
            "schema": "cap18_03_08_39_d2.performance_record.v1",
            "episode_id": self.episode_id,
            "candidate_id": candidate_id,
            "operation": operation,
            "start_monotonic_ns": int(start_ns),
            "end_monotonic_ns": int(end_ns),
            "start_monotonic_s": round(start_ns / 1e9, 6),
            "end_monotonic_s": round(end_ns / 1e9, 6),
            "elapsed_ms": round((end_ns - start_ns) / 1e6, 4),
            "input_fingerprint": input_fingerprint,
            "cache_hit": cache_hit,
            "evidence_age_entry_s": entry.get("evidence_age_s"),
            "evidence_age_exit_s": exit_snap.get("evidence_age_s"),
            "evidence_eligible_entry": entry.get("evidence_eligible"),
            "evidence_eligible_exit": exit_snap.get("evidence_eligible"),
            "evidence_deadline_at": exit_snap.get(
                "evidence_deadline_at", entry.get("evidence_deadline_at")
            ),
            "evidence_remaining_entry_s": entry.get("evidence_remaining_s"),
            "evidence_remaining_exit_s": exit_snap.get(
                "evidence_remaining_s"
            ),
            "result": (
                result
                if isinstance(result, (str, int, float, bool, type(None)))
                else repr(result)[:500]
            ),
            "failure_reason": failure_reason,
            "wall_start_utc": wall_start_utc,
            "wall_end_utc": wall_end_utc,
            "metadata": dict(metadata or {}),
        }
        self.records.append(record)
        return record

    def summary(self) -> dict:
        by_operation: dict[str, dict] = {}
        for record in self.records:
            key = str(record["operation"])
            bucket = by_operation.setdefault(
                key,
                {
                    "count": 0,
                    "total_ms": 0.0,
                    "max_ms": 0.0,
                    "cache_hits": 0,
                    "cache_misses": 0,
                    "failures": 0,
                },
            )
            elapsed = float(record["elapsed_ms"])
            bucket["count"] += 1
            bucket["total_ms"] = round(bucket["total_ms"] + elapsed, 4)
            bucket["max_ms"] = round(max(bucket["max_ms"], elapsed), 4)
            if record.get("cache_hit") is True:
                bucket["cache_hits"] += 1
            elif record.get("cache_hit") is False:
                bucket["cache_misses"] += 1
            if record.get("failure_reason"):
                bucket["failures"] += 1
        return {
            "schema": "cap18_03_08_39_d2.performance_summary.v1",
            "episode_id": self.episode_id,
            "started_wall_utc": self.started_wall_utc,
            "total_records": len(self.records),
            "started_monotonic_ns": self.started_ns,
            "by_operation": by_operation,
            "evidence_deadline": (
                None
                if self.evidence_deadline is None
                else self.evidence_deadline.to_metadata(self.clock())
            ),
        }

    def to_metadata(self, *, include_records: bool = True) -> dict:
        payload = self.summary()
        if include_records:
            payload["records"] = list(self.records)
        return payload


_ACTIVE_RECORDER: ContextVar[Optional[PerformanceRecorder]] = ContextVar(
    "cap39_d2_active_performance_recorder", default=None
)


def active_recorder() -> Optional[PerformanceRecorder]:
    return _ACTIVE_RECORDER.get()


@contextmanager
def performance_scope(
    recorder: Optional[PerformanceRecorder],
    *,
    deadline: Optional[EvidenceDeadline] = None,
    clock: Optional[Callable[[], datetime]] = None,
):
    if recorder is None:
        yield None
        return
    token = _ACTIVE_RECORDER.set(recorder)
    try:
        if deadline is None:
            # A recorder-only scope logs evidence age from the recorder's own
            # clock/deadline but must not turn instrumentation into enforcement.
            yield recorder
        else:
            with evidence_deadline_scope(
                deadline,
                clock if clock is not None else recorder.clock,
            ):
                yield recorder
    finally:
        _ACTIVE_RECORDER.reset(token)


@contextmanager
def traced_operation(
    operation: str,
    *,
    candidate_id: Optional[str] = None,
    input_fingerprint: Optional[str] = None,
    evidence_deadline: Optional[EvidenceDeadline] = None,
    evidence_clock: Optional[Callable[[], datetime]] = None,
):
    recorder = active_recorder()
    context = OperationTraceContext(
        candidate_id=candidate_id,
        input_fingerprint=input_fingerprint,
        enabled=recorder is not None,
    )
    start_ns = time.monotonic_ns()
    wall_start = _utc_iso()
    if recorder is None:
        try:
            yield context
        finally:
            pass
        return
    if evidence_deadline is not None and evidence_clock is not None:
        entry_snapshot = deadline_snapshot(
            evidence_deadline, evidence_clock()
        )
        entry_evidence = {
            "evidence_age_s": (
                None
                if entry_snapshot.get("age_s") is None
                else round(float(entry_snapshot["age_s"]), 3)
            ),
            "evidence_remaining_s": (
                None
                if entry_snapshot.get("remaining_s") is None
                else round(float(entry_snapshot["remaining_s"]), 3)
            ),
            "evidence_eligible": bool(entry_snapshot.get("eligible")),
            "evidence_expired": bool(entry_snapshot.get("expired")),
            "evidence_deadline_at": entry_snapshot.get("deadline_at"),
        }
    else:
        entry_evidence = None
    try:
        yield context
    except BaseException as error:
        end_ns = time.monotonic_ns()
        context.failure_reason = (
            context.failure_reason
            or f"{type(error).__name__}:{error}"
        )
        context.result = "EXCEPTION"
        if evidence_deadline is not None and evidence_clock is not None:
            exit_snapshot = deadline_snapshot(
                evidence_deadline, evidence_clock()
            )
            exit_evidence = {
                "evidence_age_s": (
                    None
                    if exit_snapshot.get("age_s") is None
                    else round(float(exit_snapshot["age_s"]), 3)
                ),
                "evidence_remaining_s": (
                    None
                    if exit_snapshot.get("remaining_s") is None
                    else round(float(exit_snapshot["remaining_s"]), 3)
                ),
                "evidence_eligible": bool(exit_snapshot.get("eligible")),
                "evidence_expired": bool(exit_snapshot.get("expired")),
                "evidence_deadline_at": exit_snapshot.get("deadline_at"),
            }
        else:
            exit_evidence = None
        recorder.append(
            operation=operation,
            start_ns=start_ns,
            end_ns=end_ns,
            candidate_id=context.candidate_id,
            input_fingerprint=context.input_fingerprint,
            cache_hit=context.cache_hit,
            result=context.result,
            failure_reason=context.failure_reason,
            metadata=context.metadata,
            entry_evidence=entry_evidence,
            exit_evidence=exit_evidence,
            wall_start_utc=wall_start,
            wall_end_utc=_utc_iso(),
        )
        raise
    end_ns = time.monotonic_ns()
    if evidence_deadline is not None and evidence_clock is not None:
        exit_snapshot = deadline_snapshot(evidence_deadline, evidence_clock())
        exit_evidence = {
            "evidence_age_s": (
                None
                if exit_snapshot.get("age_s") is None
                else round(float(exit_snapshot["age_s"]), 3)
            ),
            "evidence_remaining_s": (
                None
                if exit_snapshot.get("remaining_s") is None
                else round(float(exit_snapshot["remaining_s"]), 3)
            ),
            "evidence_eligible": bool(exit_snapshot.get("eligible")),
            "evidence_expired": bool(exit_snapshot.get("expired")),
            "evidence_deadline_at": exit_snapshot.get("deadline_at"),
        }
    else:
        exit_evidence = None
    if context.result is None:
        context.result = "ok" if context.failure_reason is None else "failed"
    recorder.append(
        operation=operation,
        start_ns=start_ns,
        end_ns=end_ns,
        candidate_id=context.candidate_id,
        input_fingerprint=context.input_fingerprint,
        cache_hit=context.cache_hit,
        result=context.result,
        failure_reason=context.failure_reason,
        metadata=context.metadata,
        entry_evidence=entry_evidence,
        exit_evidence=exit_evidence,
        wall_start_utc=wall_start,
        wall_end_utc=_utc_iso(),
    )


def record_operation(
    operation: str,
    *,
    candidate_id: Optional[str] = None,
    input_fingerprint: Optional[str] = None,
    cache_hit: Optional[bool] = None,
    result: Any = None,
    failure_reason: Optional[str] = None,
    metadata: Optional[Mapping[str, Any]] = None,
    elapsed_ms: Optional[float] = None,
) -> None:
    recorder = active_recorder()
    if recorder is None:
        return
    end_ns = time.monotonic_ns()
    elapsed_ns = (
        int(round(float(elapsed_ms) * 1e6))
        if elapsed_ms is not None
        else 0
    )
    recorder.append(
        operation=operation,
        start_ns=end_ns - elapsed_ns,
        end_ns=end_ns,
        candidate_id=candidate_id,
        input_fingerprint=input_fingerprint,
        cache_hit=cache_hit,
        result=result,
        failure_reason=failure_reason,
        metadata=metadata,
    )
