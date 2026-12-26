"""Task-continuation semantics: separate Motion Stop from Task Stop.

R10-IMPLEMENT-01. Before this module a generic ``SAFE_STOP`` meant both
"stop the current motion" and "terminate the whole autonomous parking
task". This module provides the task-level vocabulary and the bounded
continuation policy used by the live orchestrator:

- classify a stage failure into ``HARD_STOP`` / ``LOCAL_STOP`` /
  ``EVIDENCE_BLOCKED`` / ``PLANNING_DEFERRED`` / ``RECOVERY_PENDING`` /
  ``TASK_COMPLETED`` / ``TASK_ABORTED``;
- select the recovery branch for recoverable classes (re-observe, replan,
  alternate candidate, recovery motion through existing authorized paths,
  target review) under an explicit recovery budget;
- guarantee that ``HARD_STOP`` is never converted into an automatic motion
  continuation, and that ``TASK_COMPLETED`` can only ever come from the
  ParkingCompletionGate decision.

The module is intentionally CARLA-free and Kernel-free: it only decides.
Stopping the vehicle still happens exclusively through the existing
Agent-Kernel authorization/execution/stop machinery; this module can never
issue motion, create authorizations, or bypass any gate.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
from enum import Enum
from typing import Iterable, Sequence


class TaskContinuationState(str, Enum):
    """Task-level lifecycle states (distinct from vehicle motion state)."""

    HARD_STOP = "HARD_STOP"
    LOCAL_STOP = "LOCAL_STOP"
    EVIDENCE_BLOCKED = "EVIDENCE_BLOCKED"
    PLANNING_DEFERRED = "PLANNING_DEFERRED"
    RECOVERY_PENDING = "RECOVERY_PENDING"
    TASK_COMPLETED = "TASK_COMPLETED"
    TASK_ABORTED = "TASK_ABORTED"


class RecoveryBranch(str, Enum):
    """Recovery branch planned after a recoverable stop."""

    NONE = "NONE"
    REOBSERVE = "REOBSERVE"
    REPLAN = "REPLAN"
    ALTERNATE_CANDIDATE = "ALTERNATE_CANDIDATE"
    RECOVERY_MOTION = "RECOVERY_MOTION"
    TARGET_REVIEW = "TARGET_REVIEW"


class StageFailureClass(str, Enum):
    """Failure classification used to derive the task state."""

    HARD_SAFETY = "HARD_SAFETY"
    LOCAL_MOTION = "LOCAL_MOTION"
    EVIDENCE = "EVIDENCE"
    PLANNING = "PLANNING"
    AUTHORIZATION = "AUTHORIZATION"
    UNKNOWN = "UNKNOWN"


#: States in which the task is stopped but resumable with fresh evidence.
DEFERRED_TASK_STATES = frozenset(
    {
        TaskContinuationState.LOCAL_STOP,
        TaskContinuationState.EVIDENCE_BLOCKED,
        TaskContinuationState.PLANNING_DEFERRED,
        TaskContinuationState.RECOVERY_PENDING,
    }
)

#: States that end the task. Only the completion gate may set TASK_COMPLETED.
TERMINAL_TASK_STATES = frozenset(
    {
        TaskContinuationState.TASK_COMPLETED,
        TaskContinuationState.TASK_ABORTED,
    }
)

#: Failure classes that may be deferred for recovery. Anything else
#: (hard safety, kernel authorization, unclassified) stays fatal.
RECOVERABLE_FAILURE_CLASSES = frozenset(
    {
        StageFailureClass.LOCAL_MOTION,
        StageFailureClass.EVIDENCE,
        StageFailureClass.PLANNING,
    }
)

_TASK_STATE_FOR_FAILURE_CLASS = {
    StageFailureClass.HARD_SAFETY: TaskContinuationState.HARD_STOP,
    StageFailureClass.AUTHORIZATION: TaskContinuationState.HARD_STOP,
    StageFailureClass.UNKNOWN: TaskContinuationState.HARD_STOP,
    StageFailureClass.LOCAL_MOTION: TaskContinuationState.LOCAL_STOP,
    StageFailureClass.EVIDENCE: TaskContinuationState.EVIDENCE_BLOCKED,
    StageFailureClass.PLANNING: TaskContinuationState.PLANNING_DEFERRED,
}

_BRANCH_FOR_FAILURE_CLASS = {
    StageFailureClass.LOCAL_MOTION: RecoveryBranch.RECOVERY_MOTION,
    StageFailureClass.EVIDENCE: RecoveryBranch.REOBSERVE,
    StageFailureClass.PLANNING: RecoveryBranch.ALTERNATE_CANDIDATE,
}

# Keyword fallback used only when a call site provides no explicit class
# hint and no safety flag. Ordered: safety-critical patterns first.
_EVIDENCE_KEYWORDS = (
    "telemetry_evidence",
    "evidence_",
    "_expired",
    "expired_",
    "reobservation",
    "observation",
    "capture",
    "no_qualified",
)
_PLANNING_KEYWORDS = (
    "no_feasible",
    "no_execution_ready_candidate",
    "search_budget",
    "search_limit",
    "preview_obstacle_clearance",
    "joint_hard_constraint",
    "no_path",
    "infeasible",
    "entry_planning",
    "not_executable_after",
    "feasibility",
)
_LOCAL_KEYWORDS = (
    "did not reach",
    "endpoint_not_reached",
    "above_tolerance",
    "tolerance",
    "handoff",
    "post_reposition_alignment_failed",
    "route_refused",
)
_HARD_KEYWORDS = ("collision", "collision_event", "operator_abort")
_AUTHORIZATION_KEYWORDS = ("denied", "permit", "unauthorized")

# R10-IMPLEMENT-02-R1 (S1-A): structured safety markers that report a real
# hard-safety fact in the reason text itself (e.g. a collision count carried
# out of a stage result). These are checked BEFORE the failure_class hint:
# a hint may re-label the stage taxonomy, but it must never silence a
# collision / kernel denial reported by the stage result. The token set is
# deliberately narrow and structured to avoid false positives.
_HARD_REASON_MARKERS = (
    "collision_events",
    "collision_event_count",
    "collision_count",
    "phase_collision",
    "collision detected",
    "collision with",
    "kernel_denied",
    "kernel denied",
    "kernel_failed",
    "kernel failed",
    "kernel_rejected",
    "kernel rejected",
    # Production stop_reason/error prefix written by the Entry stage when a
    # Kernel motion request itself failed (grounded on
    # docs/evidence/cap-08c-01-attempt2-session-mismatch/entry/result.json).
    "kernel_execution_failed",
)


def extract_safety_facts(*payloads) -> dict:
    """Extract structured hard-safety facts from stage result payloads.

    R10-IMPLEMENT-02-R1/R2 (S1-A). Production call sites pass the real stage
    results here so that collision events, kernel request/execution
    outcomes (DENIED / FAILED / request-not-ok), verifier safety failures
    and operator aborts reach the task-continuation classifier as facts
    instead of being lost.

    Extraction rules are conservative, key-driven and grounded on real
    production artifacts:

    - collision: non-empty ``collision_events`` / ``collisions`` lists,
      ``collision_count`` / ``collision_event_count`` > 0, or a literal
      ``collision: true`` flag on an execution/event record;
    - kernel_denied: kernel bridge transactions with ``authorized:
      false``, or kernel status keys (``execution_status`` /
      ``kernel_status`` / ``permit_status`` / ``authorization_status`` /
      ``motion_outcome`` / ``kernel_outcome``) valued DENIED / REJECTED;
    - kernel_failed: kernel status keys valued FAILED, or kernel bridge
      transaction dicts with ``status: "failed"``;
    - kernel_request_failed: a kernel round record (a dict carrying the
      kernel round signature ``request_id`` / ``capability_id`` /
      ``called``) whose ``request_ok`` is False — the Kernel motion
      request itself failed (grounded on
      ``docs/evidence/cap-08c-01-attempt2-session-mismatch/entry/result.json``
      ``rounds[0].kernel``). A plain ``request_ok: false`` outside a
      kernel round record is NOT interpreted as a kernel failure;
    - kernel_unknown: kernel status keys valued UNKNOWN (a kernel motion
      outcome of UNKNOWN can never be treated as success);
    - verifier_safety: non-empty ``safety_failures``, truthy
      ``safety_stop`` / ``phase_safety_stop`` on execution/event records,
      or a verification verdict ``stage: "SAFE_STOP"`` (grounded on
      ``artifacts/cap-18-03-08-11/run-05/entry/result.json``
      ``final_verification.stage``);
    - operator_abort: truthy ``operator_abort`` / ``abort_requested`` on
      execution/event records, or ``stop_reason`` containing
      ``operator_abort``.

    Configuration-vs-event discipline (R2 / S1-A Task C): subtrees under
    configuration keys (``stop_conditions`` — grounded on the real r2
    Alignment result, where ``steering_calibration.qualification.candidate.
    spec.stop_conditions`` lists *which conditions would trigger a stop*)
    describe policy, not events, and are never interpreted as safety
    facts. The same safety keys inside real execution records, verifier
    results and kernel transactions remain fully detected.

    ``sources`` maps each raised fact to the JSON paths that produced it,
    preserving the original event provenance without duplicating events.
    """
    facts = {
        "collision": False,
        "kernel_denied": False,
        "kernel_failed": False,
        "kernel_unknown": False,
        "kernel_request_failed": False,
        "verifier_safety": False,
        "operator_abort": False,
        "collision_events": [],
        "sources": {},
    }
    _COLLISION_LIST_KEYS = ("collision_events", "collisions")
    _COLLISION_COUNT_KEYS = ("collision_count", "collision_event_count")
    _KERNEL_STATUS_KEYS = (
        "execution_status",
        "kernel_status",
        "permit_status",
        "authorization_status",
        "motion_outcome",
        "kernel_outcome",
    )
    # A kernel round/transaction record signature (grounded on real
    # rounds[].kernel and bridge transaction payloads).
    _KERNEL_RECORD_KEYS = ("request_id", "capability_id", "called")
    # Subtrees that are configuration descriptions, never event records.
    _CONFIG_SUBTREE_KEYS = ("stop_conditions",)

    def _raise_fact(name: str, path: str) -> None:
        facts[name] = True
        facts["sources"].setdefault(name, [])
        if path not in facts["sources"][name]:
            facts["sources"][name].append(path)

    def _walk(node, path: str = "") -> None:
        if isinstance(node, dict):
            is_kernel_record = any(k in node for k in _KERNEL_RECORD_KEYS)
            for key, value in node.items():
                child_path = f"{path}.{key}" if path else key
                if key in _CONFIG_SUBTREE_KEYS:
                    # Configuration spec: describes which conditions would
                    # trigger a stop; it is not an executed event.
                    continue
                if key in _COLLISION_LIST_KEYS and isinstance(value, list):
                    if value:
                        _raise_fact("collision", child_path)
                        for item in value[:8]:
                            if item not in facts["collision_events"]:
                                facts["collision_events"].append(item)
                elif key in _COLLISION_COUNT_KEYS and isinstance(
                    value, (int, float)
                ):
                    if value > 0:
                        _raise_fact("collision", child_path)
                elif key == "collision" and value is True and is_kernel_record is False:
                    # A literal collision flag is only meaningful on an
                    # execution/event record; kernel round records carry
                    # request metadata, not collision events.
                    _raise_fact("collision", child_path)
                elif key in _KERNEL_STATUS_KEYS and isinstance(value, str):
                    upper = value.upper()
                    if upper in ("DENIED", "REJECTED"):
                        _raise_fact("kernel_denied", child_path)
                    elif upper == "FAILED":
                        _raise_fact("kernel_failed", child_path)
                    elif upper == "UNKNOWN":
                        _raise_fact("kernel_unknown", child_path)
                elif (
                    key == "request_ok"
                    and value is False
                    and is_kernel_record
                ):
                    # The Kernel motion request itself failed (real Entry
                    # kernel failure shape: rounds[].kernel.request_ok
                    # false with called=true / request_id present).
                    _raise_fact("kernel_request_failed", child_path)
                elif key == "safety_failures":
                    if isinstance(value, (list, tuple)) and value:
                        _raise_fact("verifier_safety", child_path)
                elif key in ("safety_stop", "phase_safety_stop"):
                    if value:
                        _raise_fact("verifier_safety", child_path)
                elif key == "stage" and value == "SAFE_STOP":
                    # Stage verification verdict (e.g. the Entry verifier's
                    # final_verification metadata): a safety verification
                    # failure, not a taxonomy label a caller may re-map.
                    _raise_fact("verifier_safety", child_path)
                elif key in ("operator_abort", "abort_requested"):
                    if value and is_kernel_record is False:
                        _raise_fact("operator_abort", child_path)
                elif key in ("stop_reason", "abort_reason") and isinstance(
                    value, str
                ):
                    if "operator_abort" in value:
                        _raise_fact("operator_abort", child_path)
                if key == "authorized" and value is False:
                    # Kernel bridge transaction: authorization refused.
                    _raise_fact("kernel_denied", child_path)
                if (
                    key == "status"
                    and isinstance(value, str)
                    and "authorized" in node
                    and isinstance(node.get("authorized"), bool)
                ):
                    # Kernel bridge transaction status column.
                    lower = value.lower()
                    if lower in ("rejected", "denied"):
                        _raise_fact("kernel_denied", child_path)
                    elif lower == "failed":
                        _raise_fact("kernel_failed", child_path)
                if isinstance(value, (dict, list)):
                    _walk(value, child_path)
        elif isinstance(node, list):
            for index, item in enumerate(node):
                _walk(item, f"{path}[{index}]")

    for payload in payloads:
        _walk(payload)
    return facts


def classify_stage_failure(
    stage: str,
    *,
    failure_class: str | StageFailureClass | None = None,
    reason: str = "",
    verifier_safety: bool = False,
    kernel_denied: bool = False,
    collision: bool = False,
    operator_abort: bool = False,
    motion_unknown: bool = False,
) -> StageFailureClass:
    """Classify a stage failure into a :class:`StageFailureClass`.

    Precedence (R10-IMPLEMENT-02-R1): hard safety facts override everything
    — a Kernel motion denial, a collision, an operator abort, a verifier
    safety failure or an unknown motion outcome can never be played down by
    a ``failure_class`` hint. Structured hard-safety markers inside the
    reason text (e.g. ``collision_count: 2`` carried out of a stage result)
    rank next. Only then does the explicit ``failure_class`` hint apply,
    followed by ordered keyword matching on the reason, and finally
    ``UNKNOWN`` — which is always treated as hard (fail-closed).
    """
    del stage  # kept in the signature so callers log the stage uniformly
    if kernel_denied:
        return StageFailureClass.AUTHORIZATION
    if collision or operator_abort or verifier_safety or motion_unknown:
        return StageFailureClass.HARD_SAFETY
    text = (reason or "").lower()
    for marker in _HARD_REASON_MARKERS:
        if marker in text:
            return StageFailureClass.HARD_SAFETY
    if failure_class is not None:
        return StageFailureClass(failure_class)
    for pattern in _AUTHORIZATION_KEYWORDS:
        if pattern in text:
            return StageFailureClass.AUTHORIZATION
    for pattern in _HARD_KEYWORDS:
        if pattern in text:
            return StageFailureClass.HARD_SAFETY
    for pattern in _EVIDENCE_KEYWORDS:
        if pattern in text:
            return StageFailureClass.EVIDENCE
    for pattern in _PLANNING_KEYWORDS:
        if pattern in text:
            return StageFailureClass.PLANNING
    for pattern in _LOCAL_KEYWORDS:
        if pattern in text:
            return StageFailureClass.LOCAL_MOTION
    return StageFailureClass.UNKNOWN


@dataclass
class TaskRecoveryBudget:
    """Bounded recovery budget shared across process resumes.

    A "cycle" is one defer-with-recovery-plan event. When the budget is
    exhausted the task stays in its deferred state with the recorded
    failure context, but a further automatic resume is refused: handling
    becomes external and is never fabricated as completion.
    """

    max_cycles: int = 3
    cycles_used: int = 0

    def can_defer_again(self) -> bool:
        return self.cycles_used < self.max_cycles

    def consume(self) -> int:
        if not self.can_defer_again():
            raise RuntimeError("task recovery budget exhausted")
        self.cycles_used += 1
        return self.cycles_used

    @property
    def remaining(self) -> int:
        return max(0, self.max_cycles - self.cycles_used)

    def to_dict(self) -> dict:
        return {"max_cycles": self.max_cycles, "cycles_used": self.cycles_used}

    @classmethod
    def from_dict(cls, data: dict | None) -> "TaskRecoveryBudget":
        data = dict(data or {})
        return cls(
            max_cycles=int(data.get("max_cycles", 3)),
            cycles_used=int(data.get("cycles_used", 0)),
        )


@dataclass
class CandidateAttempt:
    """One planner candidate that failed, kept so it is never blindly
    resubmitted with the same rejection signature."""

    candidate_id: str
    stage: str
    reason: str
    at_utc: str
    failure_class: str

    def to_dict(self) -> dict:
        return {
            "candidate_id": self.candidate_id,
            "stage": self.stage,
            "reason": self.reason,
            "at_utc": self.at_utc,
            "failure_class": self.failure_class,
        }

    @classmethod
    def from_dict(cls, data: dict) -> "CandidateAttempt":
        return cls(
            candidate_id=str(data.get("candidate_id")),
            stage=str(data.get("stage")),
            reason=str(data.get("reason")),
            at_utc=str(data.get("at_utc")),
            failure_class=str(data.get("failure_class")),
        )


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass
class ContinuationDecision:
    """The outcome of classifying one stage failure at task level."""

    task_state: TaskContinuationState
    failure_class: StageFailureClass
    branch: RecoveryBranch
    defer: bool
    stage: str
    reason: str
    recovery_cycle: int | None = None
    planned_action: str = ""
    candidate_ids: tuple[str, ...] = ()
    safety_facts: dict = field(default_factory=dict)

    def to_metadata(self) -> dict:
        return {
            "task_state": self.task_state.value,
            "failure_class": self.failure_class.value,
            "branch": self.branch.value,
            "defer": self.defer,
            "stage": self.stage,
            "reason": self.reason,
            "recovery_cycle": self.recovery_cycle,
            "planned_action": self.planned_action,
            "candidate_ids": list(self.candidate_ids),
            "safety_facts": dict(self.safety_facts),
        }


class TaskContinuationController:
    """Bounded task-level continuation policy for the live orchestrator.

    The controller only classifies and plans. It never moves the vehicle,
    never touches Kernel authorization, and never relaxes a hard geometric
    constraint. HARD_STOP decisions always carry ``branch=NONE`` and
    ``defer=False``; callers must keep their existing fatal path for them.
    """

    def __init__(self, budget: TaskRecoveryBudget | None = None):
        self.budget = budget or TaskRecoveryBudget()
        self.ledger: list[CandidateAttempt] = []
        self.transitions: list[dict] = []
        # R10-IMPLEMENT-02-R1 (Task C): run-directory lineage inherited from
        # a resumed TaskRunState so later deferrals append to the original
        # execution history instead of restarting it.
        self.inherited_run_dirs: list[str] = []

    # -- ledger ----------------------------------------------------------
    def record_candidates(
        self,
        stage: str,
        candidates: Iterable[dict],
        *,
        failure_class: StageFailureClass,
        reason: str,
    ) -> tuple[str, ...]:
        """Record failed planner candidates so they are not blindly
        resubmitted. Accepts dicts with ``candidate_id``/``id`` keys."""
        recorded: list[str] = []
        for item in candidates or ():
            if not isinstance(item, dict):
                continue
            candidate_id = (
                item.get("candidate_id")
                or item.get("id")
                or item.get("joint_candidate_id")
            )
            if not candidate_id or str(candidate_id) in recorded:
                continue
            self.ledger.append(
                CandidateAttempt(
                    candidate_id=str(candidate_id),
                    stage=stage,
                    reason=str(item.get("reason") or reason),
                    at_utc=_utc_now(),
                    failure_class=failure_class.value,
                )
            )
            recorded.append(str(candidate_id))
        return tuple(recorded)

    def ledger_records(self) -> list[dict]:
        return [item.to_dict() for item in self.ledger]

    def plan_candidate_retry(
        self,
        stage: str,
        candidates: Iterable[dict],
    ) -> tuple[str, ...]:
        """Return the candidate ids that are still legal to submit.

        A candidate is excluded when the same id was already attempted at
        the same stage and failed with the same failure class.
        """
        legal: list[str] = []
        for item in candidates or ():
            if not isinstance(item, dict):
                continue
            candidate_id = (
                item.get("candidate_id")
                or item.get("id")
                or item.get("joint_candidate_id")
            )
            if candidate_id is None:
                continue
            duplicate = any(
                prior.candidate_id == str(candidate_id)
                and prior.stage == stage
                for prior in self.ledger
            )
            if not duplicate:
                legal.append(str(candidate_id))
        return tuple(legal)

    # -- classification / decision ----------------------------------------
    def handle_stage_failure(
        self,
        stage: str,
        reason: str,
        *,
        failure_class: str | StageFailureClass | None = None,
        verifier_safety: bool = False,
        kernel_denied: bool = False,
        collision: bool = False,
        operator_abort: bool = False,
        motion_unknown: bool = False,
        stage_payloads: Sequence = (),
        candidates: Sequence[dict] = (),
        expected_pose: dict | None = None,
    ) -> ContinuationDecision:
        """Classify a stage failure and decide the task-level handling.

        ``stage_payloads`` are the REAL stage result payloads the call site
        holds; structured hard-safety facts (collision events, kernel
        authorization outcomes, verifier safety failures, operator aborts)
        are extracted from them and take precedence over the
        ``failure_class`` hint, so a stage taxonomy label can never silence
        a hard safety fact (R10-IMPLEMENT-02-R1 / S1-A).

        Returns a :class:`ContinuationDecision`. For recoverable classes
        the decision consumes one recovery-budget cycle and plans the
        resume branch. For hard classes ``defer`` is always ``False``.
        """
        facts = extract_safety_facts(*stage_payloads)
        kernel_denied = bool(kernel_denied or facts["kernel_denied"])
        kernel_failed = bool(facts["kernel_failed"])
        kernel_request_failed = bool(facts["kernel_request_failed"])
        collision = bool(collision or facts["collision"])
        operator_abort = bool(operator_abort or facts["operator_abort"])
        verifier_safety = bool(verifier_safety or facts["verifier_safety"])
        motion_unknown = bool(motion_unknown or facts["kernel_unknown"])
        cls = classify_stage_failure(
            stage,
            failure_class=failure_class,
            reason=reason,
            verifier_safety=(
                verifier_safety or kernel_failed or kernel_request_failed
            ),
            kernel_denied=kernel_denied,
            collision=collision,
            operator_abort=operator_abort,
            motion_unknown=motion_unknown,
        )
        recorded_ids: tuple[str, ...] = ()
        if candidates:
            recorded_ids = self.record_candidates(
                stage, candidates, failure_class=cls, reason=reason
            )
        safety_summary = {
            key: facts[key]
            for key in (
                "collision",
                "kernel_denied",
                "kernel_failed",
                "kernel_request_failed",
                "kernel_unknown",
                "verifier_safety",
                "operator_abort",
            )
        }
        if facts["sources"]:
            safety_summary["sources"] = facts["sources"]
        if cls not in RECOVERABLE_FAILURE_CLASSES:
            decision = ContinuationDecision(
                task_state=TaskContinuationState.HARD_STOP,
                failure_class=cls,
                branch=RecoveryBranch.NONE,
                defer=False,
                stage=stage,
                reason=reason,
                candidate_ids=recorded_ids,
                safety_facts=safety_summary,
                planned_action=(
                    "hard stop: vehicle motion stays forbidden; "
                    "no automatic recovery branch is entered"
                ),
            )
            self.transitions.append(self._transition(decision))
            return decision
        if not self.budget.can_defer_again():
            decision = ContinuationDecision(
                task_state=_TASK_STATE_FOR_FAILURE_CLASS[cls],
                failure_class=cls,
                branch=RecoveryBranch.NONE,
                defer=False,
                stage=stage,
                reason=reason,
                candidate_ids=recorded_ids,
                safety_facts=safety_summary,
                planned_action=(
                    "recovery budget exhausted; task state and failure "
                    "context are preserved for external handling"
                ),
            )
            self.transitions.append(self._transition(decision))
            return decision
        self.budget.consume()
        branch = _BRANCH_FOR_FAILURE_CLASS[cls]
        task_state = _TASK_STATE_FOR_FAILURE_CLASS[cls]
        planned_action = self._plan_action(cls, branch, expected_pose)
        decision = ContinuationDecision(
            task_state=task_state,
            failure_class=cls,
            branch=branch,
            defer=True,
            stage=stage,
            reason=reason,
            recovery_cycle=self.budget.cycles_used,
            planned_action=planned_action,
            candidate_ids=recorded_ids,
            safety_facts=safety_summary,
        )
        self.transitions.append(self._transition(decision))
        return decision

    @staticmethod
    def _plan_action(
        cls: StageFailureClass,
        branch: RecoveryBranch,
        expected_pose: dict | None,
    ) -> str:
        if cls is StageFailureClass.EVIDENCE:
            return (
                "re-acquire required evidence and re-validate target, "
                "occupancy and vehicle state; UNKNOWN is never promoted "
                "to CLEAR/VACANT"
            )
        if cls is StageFailureClass.PLANNING:
            planned = (
                "re-run scene planning with fresh evidence; already-failed "
                "candidate ids are recorded and must not be blindly "
                "resubmitted; hard geometric constraints stay unchanged"
            )
            if expected_pose:
                planned += "; resume from the verified checkpoint pose"
            return planned
        if branch is RecoveryBranch.RECOVERY_MOTION:
            return (
                "confirm the real measured vehicle pose first (never "
                "assume the expected pose), then re-evaluate recovery "
                "through the existing authorized reposition/restaging flow"
            )
        return "preserve task state"

    def _transition(self, decision: ContinuationDecision) -> dict:
        return {
            "at_utc": _utc_now(),
            "to_state": decision.task_state.value,
            "failure_class": decision.failure_class.value,
            "branch": decision.branch.value,
            "stage": decision.stage,
            "reason": decision.reason,
            "defer": decision.defer,
            "safety": dict(decision.safety_facts),
        }

    # -- resume ------------------------------------------------------------
    def adopt(self, prior: "object") -> None:
        """Adopt budget, candidate ledger, transitions and run-directory
        lineage from a loaded TaskRunState so recovery stays bounded and
        the execution history stays continuous across process resumes
        (R10-IMPLEMENT-02-R1 / Task C)."""
        budget = getattr(prior, "recovery", None) or {}
        self.budget = TaskRecoveryBudget.from_dict(
            budget if isinstance(budget, dict) else {}
        )
        for item in getattr(prior, "attempted_candidates", None) or ():
            if isinstance(item, dict):
                try:
                    self.ledger.append(CandidateAttempt.from_dict(item))
                except Exception:  # noqa: BLE001 - legacy entries
                    continue
        self.transitions = list(
            getattr(prior, "transitions", None) or []
        )
        self.inherited_run_dirs = list(
            getattr(prior, "run_dirs", None) or []
        )

    # -- completion guard ----------------------------------------------------
    @staticmethod
    def completion_gate_state(gate_decision: str | None):
        """Map a ParkingCompletionGate decision onto the task state.

        ``TASK_COMPLETED`` can only ever be produced here; no recovery
        node, resume path or planner result may set it directly.
        """
        if gate_decision == "PARKING_COMPLETED":
            return TaskContinuationState.TASK_COMPLETED
        return None


class TaskDeferredError(Exception):
    """Raised when a recoverable stage failure defers the task.

    This is deliberate task-level control flow (not a vehicle safety
    event): the vehicle has been stopped through the normal Kernel path,
    the task context has been persisted, and a later invocation may resume
    the task after fresh verification.
    """

    def __init__(
        self,
        *,
        task_state: TaskContinuationState,
        stage: str,
        reason: str,
        decision: ContinuationDecision,
        state_file: str | None = None,
    ):
        super().__init__(f"[{task_state.value}] {stage}: {reason}")
        self.task_state = task_state
        self.stage = stage
        self.reason = reason
        self.decision = decision
        self.state_file = state_file

    def to_metadata(self) -> dict:
        metadata = self.decision.to_metadata()
        metadata["state_file"] = self.state_file
        return metadata


__all__ = [
    "DEFERRED_TASK_STATES",
    "RECOVERABLE_FAILURE_CLASSES",
    "TERMINAL_TASK_STATES",
    "CandidateAttempt",
    "ContinuationDecision",
    "RecoveryBranch",
    "StageFailureClass",
    "TaskContinuationController",
    "TaskContinuationState",
    "TaskDeferredError",
    "TaskRecoveryBudget",
    "classify_stage_failure",
    "extract_safety_facts",
]
