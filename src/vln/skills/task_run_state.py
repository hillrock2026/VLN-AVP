"""Minimal TaskRunState persistence for continuous autonomous task recovery.

R10-IMPLEMENT-01. The task-level state survives the orchestrator process:
a deferred task stores its goal, checkpoint, failure attribution, evidence
references, attempted candidates, recovery budget and transition history,
so a later invocation can resume a recoverable task instead of dying with
a generic SAFE_STOP.

Guarantees implemented here:

- resume is refused when the scenario/config fingerprint differs, so a
  stored state can never be applied to a different task;
- stored vehicle poses are reference data only: resume requires fresh
  confirmation against the *measured* pose, never assumes it;
- expired evidence is flagged and authorization-grade evidence blocks the
  resume instead of being silently reused;
- persistence failures are reported, never turned into a completion;
- existing artifacts are never overwritten or deleted: the state file is
  written atomically into the current run directory and transitions are
  appended to an append-only JSONL log.

The module is CARLA-free and Kernel-free.
"""

from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

TASK_RUN_STATE_SCHEMA = "vln.task_run_state.v1"
TASK_RUN_STATE_FILENAME = "task_run_state.json"
TASK_STATE_TRANSITIONS_FILENAME = "task_state_transitions.jsonl"

#: Evidence kinds that must still be valid for a resume to be legal.
AUTHORIZATION_GRADE_EVIDENCE_KINDS = frozenset(
    {
        "alignment_authorization",
        "entry_authorization",
        "kernel_permit",
    }
)

#: Evidence kinds whose expiry alone flags (but does not block) a resume.
OBSERVATION_EVIDENCE_KINDS = frozenset(
    {
        "observation",
        "telemetry",
        "binding",
        "occupancy",
    }
)


class TaskRunStateError(ValueError):
    """Raised for schema/version problems in a stored TaskRunState."""


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _parse_utc(value: str | None) -> datetime | None:
    if not value:
        return None
    try:
        return datetime.fromisoformat(value)
    except ValueError:
        return None


@dataclass
class TaskRunState:
    """Durable, resumable state of one autonomous parking task."""

    task_id: str
    scenario_id: str | None = None
    graph_id: str | None = None
    graph_fingerprint: str | None = None
    scenario_config_hash: str | None = None

    goal: dict | None = None
    user_constraints: dict | None = None

    current_stage: str | None = None
    checkpoint_stage: str | None = None
    completed_stages: list[str] = field(default_factory=list)
    failed_stage: str | None = None

    failure_class: str | None = None
    failure_reason: str | None = None
    safety_facts: dict = field(default_factory=dict)

    expected_vehicle_pose: dict | None = None
    last_observed_vehicle_pose: dict | None = None

    evidence_refs: list[dict] = field(default_factory=list)
    attempted_candidates: list[dict] = field(default_factory=list)

    recovery: dict = field(
        default_factory=lambda: {"max_cycles": 3, "cycles_used": 0}
    )

    task_state: str = "RECOVERY_PENDING"
    transitions: list[dict] = field(default_factory=list)

    parking_completed: bool = False

    run_dirs: list[str] = field(default_factory=list)
    created_utc: str = field(default_factory=_utc_now)
    updated_utc: str = field(default_factory=_utc_now)

    def to_dict(self) -> dict:
        return {
            "schema": TASK_RUN_STATE_SCHEMA,
            "task_id": self.task_id,
            "scenario_id": self.scenario_id,
            "graph_id": self.graph_id,
            "graph_fingerprint": self.graph_fingerprint,
            "scenario_config_hash": self.scenario_config_hash,
            "goal": self.goal,
            "user_constraints": self.user_constraints,
            "current_stage": self.current_stage,
            "checkpoint_stage": self.checkpoint_stage,
            "completed_stages": list(self.completed_stages),
            "failed_stage": self.failed_stage,
            "failure_class": self.failure_class,
            "failure_reason": self.failure_reason,
            "safety_facts": dict(self.safety_facts),
            "expected_vehicle_pose": self.expected_vehicle_pose,
            "last_observed_vehicle_pose": self.last_observed_vehicle_pose,
            "evidence_refs": list(self.evidence_refs),
            "attempted_candidates": list(self.attempted_candidates),
            "recovery": dict(self.recovery),
            "task_state": self.task_state,
            "transitions": list(self.transitions),
            "parking_completed": self.parking_completed,
            "run_dirs": list(self.run_dirs),
            "created_utc": self.created_utc,
            "updated_utc": self.updated_utc,
        }

    @classmethod
    def from_dict(cls, data: dict) -> "TaskRunState":
        schema = data.get("schema")
        if schema != TASK_RUN_STATE_SCHEMA:
            raise TaskRunStateError(
                f"unsupported task run state schema: {schema!r}"
            )
        known = {
            "task_id",
            "scenario_id",
            "graph_id",
            "graph_fingerprint",
            "scenario_config_hash",
            "goal",
            "user_constraints",
            "current_stage",
            "checkpoint_stage",
            "completed_stages",
            "failed_stage",
            "failure_class",
            "failure_reason",
            "safety_facts",
            "expected_vehicle_pose",
            "last_observed_vehicle_pose",
            "evidence_refs",
            "attempted_candidates",
            "recovery",
            "task_state",
            "transitions",
            "parking_completed",
            "run_dirs",
            "created_utc",
            "updated_utc",
        }
        kwargs: dict[str, Any] = {}
        for key in known:
            if key in data:
                kwargs[key] = data[key]
        if "task_id" not in kwargs:
            raise TaskRunStateError("task_id missing")
        return cls(**kwargs)

    def touch(self) -> None:
        self.updated_utc = _utc_now()


def build_task_run_state(**kwargs) -> TaskRunState:
    """Build a TaskRunState, filling the recovery budget by default."""
    recovery = kwargs.pop("recovery", None)
    state = TaskRunState(**kwargs)
    if recovery is not None:
        state.recovery = dict(recovery)
    return state


def save_task_run_state(state: TaskRunState, out_dir: Path) -> Path:
    """Atomically write the state into ``out_dir`` (current run dir).

    Existing artifacts are never overwritten across runs: each run has its
    own directory; within a run the latest snapshot replaces the previous
    snapshot of the *same* run only.
    """
    state.touch()
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    target = out_dir / TASK_RUN_STATE_FILENAME
    tmp = out_dir / f"{TASK_RUN_STATE_FILENAME}.tmp"
    payload = json.dumps(state.to_dict(), ensure_ascii=False, indent=1)
    with open(tmp, "w", encoding="utf-8") as handle:
        handle.write(payload)
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(tmp, target)
    return target


def load_task_run_state(path: Path | str) -> TaskRunState:
    """Load and validate a stored TaskRunState (read-only)."""
    with open(Path(path), "r", encoding="utf-8") as handle:
        data = json.load(handle)
    return TaskRunState.from_dict(data)


def append_state_transition(out_dir: Path, transition: dict) -> Path:
    """Append one transition record to the append-only transitions log."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    target = out_dir / TASK_STATE_TRANSITIONS_FILENAME
    with open(target, "a", encoding="utf-8") as handle:
        handle.write(
            json.dumps(transition, ensure_ascii=False) + "\n"
        )
        handle.flush()
        os.fsync(handle.fileno())
    return target


@dataclass
class ResumeDecision:
    """Outcome of the pre-resume eligibility gate."""

    ok: bool
    reason: str | None = None
    detail: dict = field(default_factory=dict)
    pose_confirmation_required: bool = False
    evidence_refs: list[dict] = field(default_factory=list)

    def to_metadata(self) -> dict:
        return {
            "ok": self.ok,
            "reason": self.reason,
            "detail": self.detail,
            "pose_confirmation_required": self.pose_confirmation_required,
            "evidence_refs": list(self.evidence_refs),
        }


def _heading_delta_deg(a: float, b: float) -> float:
    delta = (a - b) % 360.0
    if delta > 180.0:
        delta -= 360.0
    return abs(delta)


def evidence_status_snapshot(
    state: TaskRunState,
    *,
    now_utc: str | None = None,
) -> list[dict]:
    """Compute per-ref freshness flags for the stored evidence refs.

    UNKNOWN evidence is never promoted to valid: a ref without a capture
    time or TTL is flagged ``must_revalidate``.
    """
    now = _parse_utc(now_utc or _utc_now())
    snapshot: list[dict] = []
    for ref in state.evidence_refs or ():
        entry = dict(ref)
        captured = _parse_utc(ref.get("captured_utc"))
        ttl = ref.get("ttl_s")
        entry["expired"] = False
        entry["must_revalidate"] = True
        if captured is not None and ttl is not None and now is not None:
            age_s = (now - captured).total_seconds()
            entry["age_s"] = round(age_s, 3)
            entry["expired"] = age_s > float(ttl)
            entry["must_revalidate"] = entry["expired"]
        snapshot.append(entry)
    return snapshot


def resume_eligibility(
    state: TaskRunState,
    *,
    scenario_config_hash: str | None = None,
    now_utc: str | None = None,
    fresh_vehicle_pose: dict | None = None,
    pose_tolerance_m: float = 0.5,
    pose_heading_tolerance_deg: float = 10.0,
) -> ResumeDecision:
    """Decide whether a stored deferred task may be resumed.

    The fingerprint (``scenario_config_hash``) must match the task being
    invoked; HARD_STOP / terminal states are never resumable; an exhausted
    recovery budget blocks further automatic resumes; authorization-grade
    evidence that has expired blocks the resume; and a *freshly measured*
    vehicle pose that disagrees with the checkpoint's expected pose blocks
    the resume instead of trusting the stored pose.
    """
    evidence = evidence_status_snapshot(state, now_utc=now_utc)
    detail: dict = {}

    if state.parking_completed:
        return ResumeDecision(
            ok=False,
            reason="task_already_completed",
            detail=detail,
            evidence_refs=evidence,
        )
    if state.task_state in ("HARD_STOP", "TASK_ABORTED", "TASK_COMPLETED"):
        return ResumeDecision(
            ok=False,
            reason="task_state_not_recoverable",
            detail={"task_state": state.task_state},
            evidence_refs=evidence,
        )
    if (
        scenario_config_hash is not None
        and state.scenario_config_hash is not None
        and scenario_config_hash != state.scenario_config_hash
    ):
        return ResumeDecision(
            ok=False,
            reason="scenario_config_hash_mismatch",
            detail={
                "stored": state.scenario_config_hash,
                "current": scenario_config_hash,
            },
            evidence_refs=evidence,
        )
    max_cycles = int((state.recovery or {}).get("max_cycles", 3))
    cycles_used = int((state.recovery or {}).get("cycles_used", 0))
    if cycles_used >= max_cycles:
        return ResumeDecision(
            ok=False,
            reason="recovery_budget_exhausted",
            detail={"cycles_used": cycles_used, "max_cycles": max_cycles},
            evidence_refs=evidence,
        )
    expired_authorizations = [
        ref
        for ref in evidence
        if ref.get("kind") in AUTHORIZATION_GRADE_EVIDENCE_KINDS
        and ref.get("expired")
    ]
    if expired_authorizations:
        return ResumeDecision(
            ok=False,
            reason="authorization_evidence_expired",
            detail={"expired_refs": [ref.get("path") for ref in expired_authorizations]},
            evidence_refs=evidence,
        )
    detail["expired_observation_refs"] = [
        ref.get("path")
        for ref in evidence
        if ref.get("expired")
        and ref.get("kind") in OBSERVATION_EVIDENCE_KINDS
    ]

    pose_confirmation_required = False
    expected = state.expected_vehicle_pose
    if expected:
        if fresh_vehicle_pose is None:
            pose_confirmation_required = True
            detail["pose_gate"] = (
                "stored expected pose must be re-confirmed against a "
                "fresh measurement; no pose was supplied"
            )
        else:
            try:
                distance = math.hypot(
                    float(fresh_vehicle_pose["x"]) - float(expected["x"]),
                    float(fresh_vehicle_pose["y"]) - float(expected["y"]),
                )
                heading_delta = _heading_delta_deg(
                    float(
                        fresh_vehicle_pose.get(
                            "yaw_deg",
                            fresh_vehicle_pose.get("yaw", 0.0),
                        )
                    ),
                    float(
                        expected.get("yaw_deg", expected.get("yaw", 0.0))
                    ),
                )
            except (KeyError, TypeError, ValueError):
                return ResumeDecision(
                    ok=False,
                    reason="vehicle_pose_unreadable",
                    detail=detail,
                    evidence_refs=evidence,
                )
            detail["pose_gate"] = {
                "distance_m": round(distance, 4),
                "heading_delta_deg": round(heading_delta, 4),
                "tolerance_m": pose_tolerance_m,
                "heading_tolerance_deg": pose_heading_tolerance_deg,
            }
            if (
                distance > pose_tolerance_m
                or heading_delta > pose_heading_tolerance_deg
            ):
                return ResumeDecision(
                    ok=False,
                    reason="vehicle_pose_mismatch",
                    detail=detail,
                    evidence_refs=evidence,
                )
    elif fresh_vehicle_pose is not None:
        detail["pose_gate"] = "no stored expected pose; fresh pose recorded"

    return ResumeDecision(
        ok=True,
        reason=None,
        detail=detail,
        pose_confirmation_required=pose_confirmation_required,
        evidence_refs=evidence,
    )


__all__ = [
    "AUTHORIZATION_GRADE_EVIDENCE_KINDS",
    "OBSERVATION_EVIDENCE_KINDS",
    "TASK_RUN_STATE_FILENAME",
    "TASK_RUN_STATE_SCHEMA",
    "TASK_STATE_TRANSITIONS_FILENAME",
    "ResumeDecision",
    "TaskRunState",
    "TaskRunStateError",
    "append_state_transition",
    "build_task_run_state",
    "evidence_status_snapshot",
    "load_task_run_state",
    "resume_eligibility",
    "save_task_run_state",
]
