"""Stage vocabulary shared by the AB-03-06 episode archive and reports.

These are result labels for one experiment run. They do not form a second
lifecycle state machine: every label is derived from the existing production
entry's own result fields, and ``parking_completed`` is still only read from
the ParkingCompletionGate result.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping

__all__ = [
    "POSITIVE_STAGE_STATUSES",
    "STAGE_ORDER",
    "StageName",
    "StageRecord",
    "StageStatus",
    "TerminalState",
    "last_completed_stage",
]


class StageName:
    SCENE = "scene"
    TASK = "task"
    GROUNDING = "grounding"
    PLANNING = "planning"
    SKILL_GRAPH = "skill_graph"
    KERNEL = "kernel"
    EXECUTION = "execution"
    FINAL_VERIFICATION = "final_verification"
    COMPLETION = "completion"

    ALL = (
        SCENE,
        TASK,
        GROUNDING,
        PLANNING,
        SKILL_GRAPH,
        KERNEL,
        EXECUTION,
        FINAL_VERIFICATION,
        COMPLETION,
    )


class StageStatus:
    NOT_REACHED = "NOT_REACHED"

    SCENE_READY = "SCENE_READY"
    SCENE_FAILED = "SCENE_FAILED"

    TASK_UNDERSTOOD = "TASK_UNDERSTOOD"
    TASK_FAILED = "TASK_FAILED"

    READY = "READY"
    NOT_READY = "NOT_READY"
    CONFLICT = "CONFLICT"

    PLANNED = "PLANNED"
    INFEASIBLE = "INFEASIBLE"
    PLANNING_FAILED = "PLANNING_FAILED"

    GENERATED = "GENERATED"
    GENERATION_FAILED = "GENERATION_FAILED"
    VALIDATION_FAILED = "VALIDATION_FAILED"

    SESSION_CREATED = "SESSION_CREATED"
    AUTHORIZATION_FAILED = "AUTHORIZATION_FAILED"

    EXECUTED = "EXECUTED"
    SAFE_STOP = "SAFE_STOP"
    EXECUTION_FAILED = "EXECUTION_FAILED"

    VERIFIED = "VERIFIED"
    VERIFICATION_FAILED = "VERIFICATION_FAILED"

    PARKING_COMPLETED = "PARKING_COMPLETED"
    NOT_COMPLETED = "NOT_COMPLETED"

    ALL = frozenset(
        {
            NOT_REACHED,
            SCENE_READY,
            SCENE_FAILED,
            TASK_UNDERSTOOD,
            TASK_FAILED,
            READY,
            NOT_READY,
            CONFLICT,
            PLANNED,
            INFEASIBLE,
            PLANNING_FAILED,
            GENERATED,
            GENERATION_FAILED,
            VALIDATION_FAILED,
            SESSION_CREATED,
            AUTHORIZATION_FAILED,
            EXECUTED,
            SAFE_STOP,
            EXECUTION_FAILED,
            VERIFIED,
            VERIFICATION_FAILED,
            PARKING_COMPLETED,
            NOT_COMPLETED,
        }
    )


class TerminalState:
    COMPLETED = "COMPLETED"
    NOT_COMPLETED = "NOT_COMPLETED"
    SAFE_STOP = "SAFE_STOP"
    BLOCKED = "BLOCKED"
    FAILED = "FAILED"
    TIMEOUT = "TIMEOUT"
    CANCELLED = "CANCELLED"
    PROCESS_ERROR = "PROCESS_ERROR"
    EXTERNAL_UNAVAILABLE = "EXTERNAL_UNAVAILABLE"
    NOT_RUN = "NOT_RUN"

    ALL = frozenset(
        {
            COMPLETED,
            NOT_COMPLETED,
            SAFE_STOP,
            BLOCKED,
            FAILED,
            TIMEOUT,
            CANCELLED,
            PROCESS_ERROR,
            EXTERNAL_UNAVAILABLE,
            NOT_RUN,
        }
    )


STAGE_ORDER = StageName.ALL

POSITIVE_STAGE_STATUSES = frozenset(
    {
        StageStatus.SCENE_READY,
        StageStatus.TASK_UNDERSTOOD,
        StageStatus.READY,
        StageStatus.PLANNED,
        StageStatus.GENERATED,
        StageStatus.SESSION_CREATED,
        StageStatus.EXECUTED,
        StageStatus.VERIFIED,
        StageStatus.PARKING_COMPLETED,
    }
)


@dataclass(frozen=True)
class StageRecord:
    name: str
    status: str
    reached: bool
    detail: Mapping[str, Any] = field(default_factory=dict)
    error: str | None = None
    evidence_refs: tuple[str, ...] = ()
    reason_codes: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.name not in StageName.ALL:
            raise ValueError(f"unknown experiment stage {self.name!r}")
        if self.status not in StageStatus.ALL:
            raise ValueError(f"unknown experiment stage status {self.status!r}")
        if not self.reached and self.status != StageStatus.NOT_REACHED:
            raise ValueError("an unreached stage must use NOT_REACHED")

    @property
    def passed(self) -> bool:
        return self.status in POSITIVE_STAGE_STATUSES

    def to_dict(self) -> dict:
        return {
            "status": self.status,
            "reached": self.reached,
            "passed": self.passed,
            "detail": dict(self.detail),
            "error": self.error,
            "evidence_refs": list(self.evidence_refs),
            "reason_codes": list(self.reason_codes),
        }


def last_completed_stage(stages: Mapping[str, StageRecord]) -> str | None:
    last: str | None = None
    for name in STAGE_ORDER:
        record = stages.get(name)
        if record is not None and record.reached and record.passed:
            last = name
    return last