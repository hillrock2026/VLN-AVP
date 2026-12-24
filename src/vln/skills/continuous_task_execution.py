"""CAP-SIM-LOOP-13-C1-R11-IMPLEMENT-01: same-process continuous task execution.

Before this module the production orchestrator executed one pass of the
parking task: a single recoverable stage failure deferred the whole task to a
later *process* (``TaskRunState`` + ``--resume-from``). This module turns that
into a real continuous task loop inside one process:

    observe -> plan -> execute -> classify failure -> recover -> continue

The loop owns no capability of its own. Each attempt is one full
:func:`~vln.skills.live_pipeline.run_live_pipeline` pass through the real
production chain (``execute_production_requirement_graph`` ->
``execute_incremental_graph`` -> ``dispatch_instantiated_graph`` ->
``GraphSessionRunner`` -> ``KernelMotionDelegate`` -> Agent-Kernel). On a
recoverable stage failure the loop:

1. classifies the failure with the existing
   :class:`~vln.skills.task_continuation.TaskContinuationController` (hard
   safety facts extracted from the real stage payloads always win);
2. executes the planned branch through an *injected* production capability —
   ``reobserve`` (real re-observation), ``replan`` (existing candidate
   generation/planning), ``recovery`` (existing recovery skill; the task is in
   ``RECOVERY_PENDING`` while it runs) or a bounded ``wait``;
3. re-enters the pipeline with the failed pass's runtime state as
   ``prior_state``, so the real production executor re-dispatches exactly the
   nodes that never completed.

Guarantees (the R11 acceptance criteria):

* a successful stage progresses to the next stage — that is the pipeline's own
  frontier order, unchanged here;
* a local failure is never converted into a task terminal failure: exhaustion
  of the recovery budget leaves the task in its deferred state with the
  failure context preserved;
* completed stages are never re-executed: completed graph nodes survive via
  the production ``prior_state`` gate (same graph fingerprint only), and the
  loop caches the task-understanding/scene-plan front half until a branch
  explicitly invalidates it;
* stale evidence is refused: a reobserve outcome that does not advance the
  observation revision defers the task instead of continuing; every dispatch
  additionally passes the existing live-revision gate;
* ``HARD_STOP`` globally blocks the task: no branch handler is called and no
  further pass is started after a hard-safety decision;
* ``parking_completed`` comes only from the injected completion gate; the loop
  maps the gate decision through
  :meth:`TaskContinuationController.completion_gate_state` and never sets it
  itself;
* task identity, user constraints, candidate history and the recovery budget
  are preserved across attempts (the instruction, task id, scene facts and the
  controller's ledger/budget live for the whole loop).

The module is CARLA-free and Kernel-free: the environment-specific
capabilities are injected, exactly as ``run_live_pipeline`` injects them. It
never moves a vehicle, never creates a session/permit and never relaxes a
safety threshold. Cross-process resume stays with the existing
``TaskRunState`` machinery and is not duplicated here.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Any, Callable, Mapping, Optional

from .kernel_dispatch import KernelSessionLink
from .live_pipeline import (
    EVENT_TASK_CONTINUATION,
    LivePipelineEvent,
    LivePipelineResult,
    LivePipelineStatus,
    LiveScenePlan,
    run_live_pipeline,
)
from .registry import SkillRegistry
from .session_runtime import NodeState
from .task_continuation import (
    ContinuationDecision,
    RecoveryBranch,
    StageFailureClass,
    TaskContinuationController,
    TaskContinuationState,
    TaskRecoveryBudget,
)

__all__ = [
    "ContinuousTaskResult",
    "ContinuousTaskStatus",
    "RecoveryOutcome",
    "StageFailureReport",
    "extract_stage_failure",
    "run_continuous_task",
]


class ContinuousTaskStatus:
    """Outcome of the continuous task loop (never a completion claim)."""

    #: The completion gate confirmed parking (gate authority only).
    PARKING_COMPLETED = "PARKING_COMPLETED"
    #: The graph completed but the completion gate refused parking.
    COMPLETED_NOT_PARKED = "COMPLETED_NOT_PARKED"
    #: A hard-safety decision blocked all further motion and recovery.
    HARD_STOP = "HARD_STOP"
    #: The task stopped in a deferred, resumable state (budget exhausted,
    #: branch handler missing/failed, attempt limit reached). This is not a
    #: terminal failure claim.
    TASK_DEFERRED = "TASK_DEFERRED"
    #: The loop itself failed unexpectedly (reported, never hidden).
    CONTINUATION_ERROR = "CONTINUATION_ERROR"


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


@dataclass(frozen=True)
class RecoveryOutcome:
    """Contract every injected recovery-branch handler must return.

    ``ok`` is the handler's own verdict. ``fresh_observation_revision`` is
    required from reobserve handlers: the loop refuses an outcome whose
    revision does not advance past the failed attempt's revision. ``scene`` is
    a fresh :class:`~vln.skills.live_pipeline.LiveScenePlan` when the handler
    recomputed the planning inputs (mandatory for replan; ``None`` for
    reobserve means "the real ``plan_scene`` must re-run on the fresh
    evidence"; ``None`` for recovery means "the recovery action did not change
    the planning inputs"). ``candidate_ids`` names the candidates the new scene
    plan selected, so the loop can verify none of them reuses an id that
    already failed at this stage.
    """

    ok: bool
    reason: str = ""
    fresh_observation_revision: Optional[int] = None
    scene: Optional[LiveScenePlan] = None
    candidate_ids: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "ok": self.ok,
            "reason": self.reason,
            "fresh_observation_revision": self.fresh_observation_revision,
            "scene": None if self.scene is None else self.scene.scene_id,
            "candidate_ids": list(self.candidate_ids),
        }


@dataclass(frozen=True)
class StageFailureReport:
    """The real failed stage extracted from one pipeline pass."""

    stage: str
    reason: str
    skill_id: str = ""
    node_id: str = ""
    node_state: str = ""
    payloads: tuple[Mapping[str, Any], ...] = ()

    def to_metadata(self) -> dict:
        return {
            "stage": self.stage,
            "skill_id": self.skill_id,
            "node_id": self.node_id,
            "node_state": self.node_state,
            "reason": self.reason,
        }


def extract_stage_failure(
    result: LivePipelineResult,
) -> Optional[StageFailureReport]:
    """Extract the failed stage from a real pipeline result.

    Walks the requirement rounds' dispatched stage submissions in execution
    order and returns the first node record that did not complete and carries
    a failure reason. The node record (including its Kernel evidence) is kept
    as the classification payload, so structured hard-safety facts reach the
    task-continuation classifier unmodified.
    """

    requirement = result.requirement
    if requirement is None:
        return None
    for round_result in requirement.rounds:
        for stage in round_result.stages:
            submission = (
                None if stage.decision is None else stage.decision.submission
            )
            run_state = getattr(submission, "run_state", None)
            nodes = getattr(run_state, "nodes", None) or {}
            for node_id in sorted(nodes):
                node = nodes[node_id]
                if getattr(node, "state", None) == NodeState.COMPLETED:
                    continue
                reason = getattr(node, "failure_reason", None)
                if not reason:
                    outcome = getattr(node, "outcome", None)
                    if not outcome or str(outcome) == "OK":
                        continue
                    reason = f"node outcome {outcome}"
                return StageFailureReport(
                    stage=str(node_id),
                    reason=str(reason),
                    skill_id=str(getattr(node, "skill_id", "") or ""),
                    node_id=str(node_id),
                    node_state=str(getattr(node, "state", "") or ""),
                    payloads=(node.to_dict(),),
                )
    return None


def _scene_candidate_id(scene: Optional[LiveScenePlan]) -> str:
    """The candidate id the scene plan is currently executing, if any."""

    if scene is None:
        return ""
    joint_plan = getattr(scene.plan, "joint_plan", None)
    selected = None if joint_plan is None else getattr(joint_plan, "selected", None)
    candidate_id = None if selected is None else getattr(selected, "candidate_id", None)
    return "" if candidate_id is None else str(candidate_id)


def _front_half_failure(result: LivePipelineResult) -> StageFailureReport:
    """Failure report for a pass that stopped before any graph dispatch."""

    payloads: tuple[Mapping[str, Any], ...] = ()
    if result.requirement is not None and result.requirement.verification:
        payloads = (dict(result.requirement.verification),)
    reason = "; ".join(result.reasons) or result.status
    return StageFailureReport(
        stage="PIPELINE",
        reason=reason,
        node_state="FAILED",
        payloads=payloads,
    )


@dataclass(frozen=True)
class ContinuousTaskResult:
    """The loop outcome. Like the pipeline result it never self-certifies."""

    status: str
    task_state: str
    parking_completed: bool
    attempts: int
    instruction: str
    task_id: str
    completed_nodes: tuple[str, ...] = ()
    attempt_reports: tuple[Mapping[str, Any], ...] = ()
    completion_gate: Mapping[str, Any] = field(default_factory=dict)
    final_verification: Mapping[str, Any] = field(default_factory=dict)
    last_pipeline: Optional[LivePipelineResult] = None
    last_decision: Optional[Mapping[str, Any]] = None
    last_failure: Optional[Mapping[str, Any]] = None
    transitions: tuple[Mapping[str, Any], ...] = ()
    recovery_budget: Mapping[str, Any] = field(default_factory=dict)
    motion_blocked: bool = False
    reasons: tuple[str, ...] = ()

    def to_metadata(self) -> dict:
        return {
            "schema": "vln.skill.continuous_task_execution.v1",
            "status": self.status,
            "task_state": self.task_state,
            "parking_completed": self.parking_completed,
            "attempts": self.attempts,
            "task_id": self.task_id,
            "completed_nodes": list(self.completed_nodes),
            "attempt_reports": [dict(item) for item in self.attempt_reports],
            "completion_gate": dict(self.completion_gate),
            "final_verification": dict(self.final_verification),
            "last_pipeline_status": (
                None if self.last_pipeline is None else self.last_pipeline.status
            ),
            "last_decision": (
                None if self.last_decision is None else dict(self.last_decision)
            ),
            "last_failure": (
                None if self.last_failure is None else dict(self.last_failure)
            ),
            "transitions": [dict(item) for item in self.transitions],
            "recovery_budget": dict(self.recovery_budget),
            "motion_blocked": self.motion_blocked,
            "reasons": list(self.reasons),
            "kernel_authorization_granted": False,
            "semantic_note": (
                "continuous task loop over run_live_pipeline passes; "
                "PARKING_COMPLETED stays with the injected completion gate"
            ),
        }


def _emit_continuation(
    sink: Any, status: str, data: Mapping[str, Any]
) -> LivePipelineEvent:
    event = LivePipelineEvent(
        name=EVENT_TASK_CONTINUATION,
        source="vln.skills.continuous_task_execution:run_continuous_task",
        status=status,
        at_utc=_utc_now(),
        data=dict(data),
    )
    if sink is not None:
        sink.emit(event)
    return event


def run_continuous_task(
    instruction: str,
    *,
    understand_task: Callable[[str], Mapping[str, Any]],
    plan_scene: Callable[[str, Mapping[str, Any]], LiveScenePlan],
    registry: SkillRegistry,
    link: KernelSessionLink,
    runner: Any,
    after_approach: Callable[[Any], Mapping[str, Any]],
    final_verify: Callable[[Mapping[str, Mapping[str, Any]]], Mapping[str, Any]],
    completion_gate: Callable[[Any], Mapping[str, Any]],
    reobserve: Optional[
        Callable[[StageFailureReport, ContinuationDecision], RecoveryOutcome]
    ] = None,
    replan: Optional[Callable[..., RecoveryOutcome]] = None,
    recovery: Optional[
        Callable[[StageFailureReport, ContinuationDecision], RecoveryOutcome]
    ] = None,
    wait: Optional[
        Callable[[StageFailureReport, ContinuationDecision], RecoveryOutcome]
    ] = None,
    task_id: str,
    initial_task_state: Optional[str] = None,
    resume_prior_state: Any = None,
    budget: Optional[TaskRecoveryBudget] = None,
    max_attempts: int = 4,
    max_waits: int = 1,
    require_refinement: bool = True,
    events: Any = None,
) -> ContinuousTaskResult:
    """Run the autonomous parking task as one continuous in-process loop.

    The pipeline-side arguments are exactly ``run_live_pipeline``'s: the same
    production registry/session link/runner and the same production stage
    executors. The loop adds only the four recovery-branch capabilities:

    - ``reobserve(failure, decision)``: acquire fresh evidence. Must report a
      ``fresh_observation_revision`` strictly newer than the failed attempt's
      revision, else the task defers (stale evidence is never reused);
    - ``replan(failure, decision, excluded_candidate_ids)``: re-run the
      existing candidate generation/planning. Must return a fresh scene plan;
      the loop verifies its candidates do not reuse an already-failed id;
    - ``recovery(failure, decision)``: the existing recovery skill. It must
      confirm the *measured* vehicle pose itself — the loop never passes an
      assumed pose. While it runs the task state is ``RECOVERY_PENDING``;
    - ``wait(failure, decision)``: bounded wait with the vehicle already
      stopped. Only reached for local-motion failures without a recovery
      capability; it never bypasses reobservation (evidence-classified
      failures always take the reobserve branch).

    ``initial_task_state="RECOVERY_PENDING"`` runs the recovery skill once
    before the first pass (a task resumed in that state must recover before
    any new motion). ``resume_prior_state`` seeds the first pass with a
    :class:`~vln.skills.session_runtime.GraphRunState` whose COMPLETED nodes
    the production executor adopts (same-graph check included).
    """

    if not str(instruction or "").strip():
        raise ValueError("instruction must be a non-blank string")
    if not str(task_id or "").strip():
        raise ValueError("task_id must be a non-blank string")
    if not isinstance(registry, SkillRegistry):
        raise TypeError("registry must be a SkillRegistry")
    if not isinstance(link, KernelSessionLink):
        raise TypeError("link must be a KernelSessionLink")
    for name, value in (
        ("understand_task", understand_task),
        ("plan_scene", plan_scene),
        ("after_approach", after_approach),
        ("final_verify", final_verify),
        ("completion_gate", completion_gate),
    ):
        if not callable(value):
            raise TypeError(f"{name} must be callable")
    for name, value in (
        ("reobserve", reobserve),
        ("replan", replan),
        ("recovery", recovery),
        ("wait", wait),
    ):
        if value is not None and not callable(value):
            raise TypeError(f"{name} must be callable or None")
    if type(max_attempts) is not int or max_attempts < 1:
        raise ValueError("max_attempts must be a positive int")
    if type(max_waits) is not int or max_waits < 0:
        raise ValueError("max_waits must be a non-negative int")

    controller = TaskContinuationController(
        budget=budget if budget is not None else TaskRecoveryBudget()
    )

    cached_understanding: Optional[Mapping[str, Any]] = None
    cached_scene: Optional[LiveScenePlan] = None
    prior_state: Any = resume_prior_state
    completed: list[str] = []
    attempt_reports: list[Mapping[str, Any]] = []
    transitions: list[Mapping[str, Any]] = []
    waits_used = 0
    last_result: Optional[LivePipelineResult] = None
    last_decision_metadata: Optional[dict] = None
    last_failure_metadata: Optional[dict] = None
    used_revision: Optional[int] = None

    def _understand(text: str) -> Mapping[str, Any]:
        # Task understanding is a completed front-half stage once it has
        # succeeded; later attempts reuse it instead of re-querying the model.
        nonlocal cached_understanding
        if cached_understanding is None:
            cached_understanding = understand_task(text)
        return cached_understanding

    def _plan_scene(
        text: str, understanding: Mapping[str, Any]
    ) -> LiveScenePlan:
        # The scene plan is reused while it stays valid; a recovery branch
        # invalidates it (sets it to None) so the real planner re-runs on the
        # fresh evidence instead of reusing the stale plan.
        nonlocal cached_scene
        if cached_scene is None:
            cached_scene = plan_scene(text, understanding)
        return cached_scene

    def _final_result(
        status: str,
        *,
        task_state: str,
        parking_completed: bool,
        attempts: int,
        reasons: tuple[str, ...] = (),
        motion_blocked: bool = False,
        last_decision: Optional[dict] = None,
        last_failure: Optional[dict] = None,
    ) -> ContinuousTaskResult:
        gate: Mapping[str, Any] = {}
        final_verification: Mapping[str, Any] = {}
        if last_result is not None:
            gate = dict(last_result.completion_gate)
            final_verification = dict(last_result.final_verification)
        return ContinuousTaskResult(
            status=status,
            task_state=task_state,
            parking_completed=parking_completed,
            attempts=attempts,
            instruction=instruction,
            task_id=task_id,
            completed_nodes=tuple(dict.fromkeys(completed)),
            attempt_reports=tuple(attempt_reports),
            completion_gate=gate,
            final_verification=final_verification,
            last_pipeline=last_result,
            last_decision=last_decision,
            last_failure=last_failure,
            transitions=tuple(transitions),
            recovery_budget=controller.budget.to_dict(),
            motion_blocked=motion_blocked,
            reasons=tuple(dict.fromkeys(str(item) for item in reasons)),
        )

    def _defer(
        reason: str,
        *,
        attempts: int,
        task_state: str = "",
        last_decision: Optional[dict] = None,
        last_failure: Optional[dict] = None,
    ) -> ContinuousTaskResult:
        _emit_continuation(
            events,
            "TASK_DEFERRED",
            {
                "reason": reason,
                "attempts": attempts,
                "task_state": task_state,
                "recovery_budget": controller.budget.to_dict(),
            },
        )
        return _final_result(
            ContinuousTaskStatus.TASK_DEFERRED,
            task_state=task_state,
            parking_completed=False,
            attempts=attempts,
            reasons=(reason,),
            last_decision=last_decision,
            last_failure=last_failure,
        )

    # A task resumed in RECOVERY_PENDING must run the recovery skill before
    # any new pipeline pass; no motion or dispatch happens before it.
    if (
        str(initial_task_state or "").upper()
        == TaskContinuationState.RECOVERY_PENDING.value
    ):
        if recovery is None:
            return _defer(
                "RECOVERY_HANDLER_MISSING_FOR_RESUMED_RECOVERY_PENDING",
                attempts=0,
                task_state=TaskContinuationState.RECOVERY_PENDING.value,
            )
        resume_failure = StageFailureReport(
            stage="RESUME",
            reason="task resumed in RECOVERY_PENDING; recovery skill required "
            "before any new dispatch",
            node_state="RECOVERY_PENDING",
        )
        resume_decision = ContinuationDecision(
            task_state=TaskContinuationState.RECOVERY_PENDING,
            failure_class=StageFailureClass.LOCAL_MOTION,
            branch=RecoveryBranch.RECOVERY_MOTION,
            defer=True,
            stage="RESUME",
            reason=resume_failure.reason,
            planned_action=(
                "resumed RECOVERY_PENDING task: run the existing recovery "
                "skill, then revalidate before any new motion dispatch"
            ),
        )
        transitions.append(
            {
                "at_utc": _utc_now(),
                "to_state": TaskContinuationState.RECOVERY_PENDING.value,
                "branch": RecoveryBranch.RECOVERY_MOTION.value,
                "stage": "RESUME",
                "reason": resume_failure.reason,
            }
        )
        outcome = recovery(resume_failure, resume_decision)
        _emit_continuation(
            events,
            "RECOVERY_EXECUTED",
            {
                "stage": "RESUME",
                "branch": RecoveryBranch.RECOVERY_MOTION.value,
                "outcome": outcome.to_metadata(),
            },
        )
        if not outcome.ok:
            return _defer(
                outcome.reason or "resumed recovery skill failed",
                attempts=0,
                task_state=TaskContinuationState.RECOVERY_PENDING.value,
            )
        # None scene: the recovery action did not change the planning inputs.
        if outcome.scene is not None:
            cached_scene = outcome.scene

    for attempt in range(1, max_attempts + 1):
        try:
            result = run_live_pipeline(
                instruction,
                understand_task=_understand,
                plan_scene=_plan_scene,
                registry=registry,
                link=link,
                runner=runner,
                after_approach=after_approach,
                final_verify=final_verify,
                completion_gate=completion_gate,
                events=events,
                task_id=task_id,
                require_refinement=require_refinement,
                prior_state=prior_state,
            )
        except Exception as error:  # noqa: BLE001 - reported, never hidden
            return _final_result(
                ContinuousTaskStatus.CONTINUATION_ERROR,
                task_state="",
                parking_completed=False,
                attempts=attempt,
                reasons=(f"PIPELINE_ERROR:{type(error).__name__}:{error}",),
            )
        last_result = result
        if result.scene is not None:
            used_revision = result.scene.observation_revision

        # Task-level completed-stage set: only nodes the production executor
        # itself reported completed are ever counted.
        if result.requirement is not None:
            for node_id in result.requirement.completed_nodes:
                if node_id not in completed:
                    completed.append(node_id)
            if result.requirement.final_state is not None:
                prior_state = result.requirement.final_state

        attempt_reports.append(
            {
                "attempt": attempt,
                "pipeline_status": result.status,
                "completed_nodes": list(result.requirement.completed_nodes)
                if result.requirement is not None
                else [],
                "parking_completed": result.parking_completed,
                "reasons": list(result.reasons),
            }
        )

        if result.status == LivePipelineStatus.PARKING_COMPLETED:
            gate_state = TaskContinuationController.completion_gate_state(
                result.completion_gate.get("decision")
            )
            _emit_continuation(
                events,
                "TASK_COMPLETED",
                {
                    "attempt": attempt,
                    "gate_decision": result.completion_gate.get("decision"),
                    "gate_state": (
                        None if gate_state is None else gate_state.value
                    ),
                },
            )
            return _final_result(
                ContinuousTaskStatus.PARKING_COMPLETED,
                # TASK_COMPLETED can only originate from the completion gate
                # (mapped through completion_gate_state above); the loop
                # never sets it from a recovery branch or a graph result.
                task_state=TaskContinuationState.TASK_COMPLETED.value,
                parking_completed=True,
                attempts=attempt,
            )
        if result.status == LivePipelineStatus.COMPLETED_NOT_PARKED:
            # The completion gate is the only completion authority: its
            # refusal on a completed graph is terminal for this loop. No
            # recovery branch may overrule it.
            _emit_continuation(
                events,
                "GATE_REFUSED",
                {"attempt": attempt, "gate": dict(result.completion_gate)},
            )
            return _final_result(
                ContinuousTaskStatus.COMPLETED_NOT_PARKED,
                task_state=TaskContinuationState.TASK_ABORTED.value,
                parking_completed=False,
                attempts=attempt,
                reasons=("COMPLETION_GATE_NOT_COMPLETED",),
            )

        failure = extract_stage_failure(result)
        if failure is None:
            failure = _front_half_failure(result)
        decision = controller.handle_stage_failure(
            failure.stage,
            failure.reason,
            stage_payloads=failure.payloads,
        )
        if controller.transitions:
            transitions.append(dict(controller.transitions[-1]))
        last_decision_metadata = decision.to_metadata()
        last_failure_metadata = failure.to_metadata()
        _emit_continuation(
            events,
            "STAGE_FAILURE_CLASSIFIED",
            {
                "attempt": attempt,
                "failure": failure.to_metadata(),
                "decision": last_decision_metadata,
            },
        )

        if decision.task_state is TaskContinuationState.HARD_STOP:
            # Global block: no branch handler, no further pass, no motion.
            return _final_result(
                ContinuousTaskStatus.HARD_STOP,
                task_state=TaskContinuationState.HARD_STOP.value,
                parking_completed=False,
                attempts=attempt,
                reasons=(failure.reason,),
                motion_blocked=True,
                last_decision=last_decision_metadata,
                last_failure=last_failure_metadata,
            )
        if not decision.defer:
            # Recovery budget exhausted (or an unrecoverable class the
            # controller refuses to defer): the task keeps its deferred state
            # and failure context. This is NOT converted into a terminal
            # failure claim.
            return _defer(
                "RECOVERY_BUDGET_EXHAUSTED:"
                f"{controller.budget.cycles_used}/{controller.budget.max_cycles}",
                attempts=attempt,
                task_state=decision.task_state.value,
                last_decision=last_decision_metadata,
                last_failure=last_failure_metadata,
            )

        branch = decision.branch

        if branch is RecoveryBranch.REOBSERVE:
            if reobserve is None:
                return _defer(
                    "REOBSERVE_HANDLER_MISSING",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            outcome = reobserve(failure, decision)
            _emit_continuation(
                events,
                "REOBSERVE_EXECUTED",
                {
                    "attempt": attempt,
                    "stage": failure.stage,
                    "outcome": outcome.to_metadata(),
                },
            )
            if not outcome.ok:
                return _defer(
                    outcome.reason or "reobserve failed",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            fresh = outcome.fresh_observation_revision
            if type(fresh) is not int:
                return _defer(
                    "REOBSERVE_PRODUCED_NO_REVISION: refusing to continue "
                    "on unverifiable evidence",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            if used_revision is not None and fresh <= used_revision:
                return _defer(
                    f"REOBSERVE_STALE:revision {fresh} does not advance past "
                    f"{used_revision}; stale evidence is never reused",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            # A None scene drops the cache so the real planner re-runs on the
            # fresh evidence; the graph stays comparable (same plan digest)
            # so completed nodes survive through the prior_state gate.
            cached_scene = outcome.scene
            continue

        if branch is RecoveryBranch.ALTERNATE_CANDIDATE:
            if replan is None:
                return _defer(
                    "REPLAN_HANDLER_MISSING",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            # The candidate the failed attempt was executing must never be
            # resubmitted: record it in the controller's ledger (the same
            # ledger the cross-process resume adopts) before replanning.
            prior_candidate = _scene_candidate_id(cached_scene)
            if prior_candidate:
                controller.record_candidates(
                    failure.stage,
                    [{"candidate_id": prior_candidate}],
                    failure_class=decision.failure_class,
                    reason=failure.reason,
                )
            excluded = tuple(
                record["candidate_id"]
                for record in controller.ledger_records()
                if record.get("stage") == failure.stage
            )
            outcome = replan(
                failure,
                decision,
                excluded_candidate_ids=excluded,
            )
            _emit_continuation(
                events,
                "REPLAN_EXECUTED",
                {
                    "attempt": attempt,
                    "stage": failure.stage,
                    "excluded_candidate_ids": list(excluded),
                    "outcome": outcome.to_metadata(),
                },
            )
            if not outcome.ok or outcome.scene is None:
                return _defer(
                    outcome.reason or "replan produced no fresh scene plan",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            new_ids = tuple(outcome.candidate_ids)
            if new_ids:
                legal = controller.plan_candidate_retry(
                    failure.stage,
                    [{"candidate_id": candidate_id} for candidate_id in new_ids],
                )
                if len(legal) != len(new_ids):
                    resubmitted = [
                        candidate_id
                        for candidate_id in new_ids
                        if candidate_id not in legal
                    ]
                    return _defer(
                        "REPLAN_RESUBMITS_FAILED_CANDIDATES:"
                        + ",".join(resubmitted),
                        attempts=attempt,
                        task_state=decision.task_state.value,
                        last_decision=last_decision_metadata,
                        last_failure=last_failure_metadata,
                    )
            # The new plan has a new digest; the production prior_state gate
            # will itself refuse to adopt the old completed nodes across a
            # different graph fingerprint.
            cached_scene = outcome.scene
            continue

        if branch is RecoveryBranch.RECOVERY_MOTION:
            if recovery is not None:
                transitions.append(
                    {
                        "at_utc": _utc_now(),
                        "to_state": TaskContinuationState.RECOVERY_PENDING.value,
                        "branch": branch.value,
                        "stage": failure.stage,
                        "reason": failure.reason,
                    }
                )
                outcome = recovery(failure, decision)
                _emit_continuation(
                    events,
                    "RECOVERY_EXECUTED",
                    {
                        "attempt": attempt,
                        "stage": failure.stage,
                        "outcome": outcome.to_metadata(),
                    },
                )
                if outcome.ok:
                    # None scene: the recovery action did not change the
                    # planning inputs; the failed node simply re-dispatches.
                    if outcome.scene is not None:
                        cached_scene = outcome.scene
                    continue
                reason = outcome.reason or "recovery skill failed"
                if wait is not None and waits_used < max_waits:
                    waits_used += 1
                    wait_outcome = wait(failure, decision)
                    _emit_continuation(
                        events,
                        "WAIT_EXECUTED",
                        {
                            "attempt": attempt,
                            "stage": failure.stage,
                            "outcome": wait_outcome.to_metadata(),
                        },
                    )
                    if wait_outcome.ok:
                        continue
                return _defer(
                    reason,
                    attempts=attempt,
                    task_state=TaskContinuationState.RECOVERY_PENDING.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            if wait is not None and waits_used < max_waits:
                waits_used += 1
                outcome = wait(failure, decision)
                _emit_continuation(
                    events,
                    "WAIT_EXECUTED",
                    {
                        "attempt": attempt,
                        "stage": failure.stage,
                        "outcome": outcome.to_metadata(),
                    },
                )
                if outcome.ok:
                    continue
                return _defer(
                    outcome.reason or "wait failed",
                    attempts=attempt,
                    task_state=decision.task_state.value,
                    last_decision=last_decision_metadata,
                    last_failure=last_failure_metadata,
                )
            return _defer(
                "RECOVERY_HANDLER_MISSING",
                attempts=attempt,
                task_state=decision.task_state.value,
                last_decision=last_decision_metadata,
                last_failure=last_failure_metadata,
            )

        return _defer(
            f"BRANCH_NOT_CONTINUABLE:{branch.value}",
            attempts=attempt,
            task_state=decision.task_state.value,
            last_decision=last_decision_metadata,
            last_failure=last_failure_metadata,
        )

    return _defer(
        f"ATTEMPT_LIMIT_REACHED:{max_attempts}",
        attempts=max_attempts,
        task_state=(
            last_decision_metadata.get("task_state", "")
            if last_decision_metadata
            else ""
        ),
        last_decision=last_decision_metadata,
        last_failure=last_failure_metadata,
    )
