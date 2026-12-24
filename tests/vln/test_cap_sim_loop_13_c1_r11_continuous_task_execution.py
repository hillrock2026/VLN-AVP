"""CAP-SIM-LOOP-13-C1-R11-IMPLEMENT-01 tests: continuous task execution.

These are orchestrator *behavior* tests, not source-string checks. They drive
:func:`vln.skills.continuous_task_execution.run_continuous_task` end to end
through the real production chain (``run_live_pipeline`` ->
``execute_production_requirement_graph`` -> ``execute_incremental_graph`` ->
``dispatch_instantiated_graph`` -> ``GraphSessionRunner`` ->
``KernelMotionDelegate``) with a controlled, recording Agent-Kernel host whose
context revision can advance (fresh evidence). The front half and the recovery
branches are injected, exactly as the production wiring injects them; no CARLA
session, no real vehicle motion, no permit is created.

Verified loop semantics:

* LOCAL_STOP -> failure analysis -> recovery skill -> revalidation -> next
  stage (completed stages are NOT re-executed);
* EVIDENCE_BLOCKED -> reobserve -> fresh evidence (advanced observation
  revision) -> continue; a reobserve that does not advance the revision
  defers the task instead of reusing stale evidence;
* PLANNING_DEFERRED -> alternative candidate -> continue; a replan that
  resubmits the failed candidate id is refused;
* HARD_STOP (kernel denial inside the real stage payload) -> no branch
  handler, no further motion dispatch;
* recovery-budget exhaustion -> TASK_DEFERRED with the failure context, never
  a fabricated terminal failure or completion;
* the completion gate stays the only completion authority (gate refusal is
  terminal; nothing else sets parking_completed);
* resumed execution preserves task identity and completed stages through the
  real ``prior_state`` mechanism.
"""

from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from vln.skills.continuous_task_execution import (
    ContinuousTaskStatus,
    RecoveryOutcome,
    extract_stage_failure,
    run_continuous_task,
)
from vln.skills.kernel_dispatch import KernelMotionDelegate, KernelSessionLink
from vln.skills.live_driver import (
    LiveDriverAdapters,
    LiveDriverRecovery,
    LiveDriverScene,
    run_continuous_live_driver,
)
from vln.skills.live_pipeline import ListEventSink, LiveScenePlan
from vln.skills.production_requirement_execution import plan_trust
from vln.skills.production_stages import (
    attach_stage_executors,
    build_production_registry,
)
from vln.skills.session_runtime import GraphSessionRunner, NodeState
from vln.skills.task_continuation import (
    RecoveryBranch,
    TaskContinuationState,
    TaskRecoveryBudget,
)

# The real plan + controlled Kernel host harness (sibling test modules).
import test_cap15_03_04_02_02_production_requirement_execution as req

INSTRUCTION = "请将车辆停入左侧靠近出口的空闲车位"
TASK_ID = "cap-sim-loop-13-c1-r11-continuous"

APPROACH = req.APPROACH
ALIGNMENT = req.ALIGNMENT
ENTRY = req.ENTRY
REFINEMENT = req.REFINEMENT


@pytest.fixture(scope="module")
def plan():
    return req._plan()

ENTRY_LOCAL_REASON = (
    "live entry did not reach the bay interior: endpoint_not_reached: "
    "final_position_above_tolerance"
)
ALIGN_EVIDENCE_REASON = (
    "post-alignment reobservation did not authorize Entry: no qualified "
    "FORWARD telemetry phase: telemetry_evidence_expired_during_selection"
)
ALIGN_PLANNING_REASON = (
    "live alignment did not complete: production_reposition_staging_not_"
    "entry_feasible: no_feasible_executable_entry_candidate"
)
ENTRY_DENIED_REASON = "entry motion was not authorized"


class _RevisionHost(req._Host):
    """Controlled host whose context revision can advance (fresh evidence)."""

    def __init__(self) -> None:
        super().__init__()
        self.revision = req.REVISION

    def send(self, request):
        response = super().send(request)
        return replace(response, context_revision=self.revision)


class _Providers:
    """Injected front half; counts calls so tests can prove stage skipping."""

    def __init__(self, scenario) -> None:
        self.scenario = scenario
        self.understand_calls: list[str] = []
        self.plan_calls: list[int] = []
        self._scene: LiveScenePlan | None = None

    def understand_task(self, instruction):
        self.understand_calls.append(instruction)
        return {
            "outcome": "OK",
            "binding_instruction": "左侧靠近出口的车位",
            "failure_reason": None,
        }

    def _build_scene(self) -> LiveScenePlan:
        plan = self.scenario.plan
        return LiveScenePlan(
            instruction=INSTRUCTION,
            scenario={"scenario_id": plan.planning_input.scene_id},
            plan=plan,
            session_context={"session_id": req.SESSION_ID},
            facts=req._facts(),
            observation_revision=self.scenario.host.revision,
            scene_id=plan.planning_input.scene_id,
            upstream={
                "plan_approach": {
                    "endpoint_plan_path": "live/endpoint_plan.json",
                    "joint_execution_plan_path": (
                        "live/joint_execution_plan.json"
                    ),
                    "joint_execution_plan": {"terminal_kind": "ARC"},
                },
                "bind_target": {"binding_path": "live/binding.json"},
            },
            observation={"source": "carla:live_capture"},
            grounding={"source": "automatic_target_grounding"},
        )

    def plan_scene(self, instruction, understanding):
        # A fresh planning run always uses the live observation revision, so
        # a reobserve that advanced the revision is really consumed.
        self.plan_calls.append(self.scenario.host.revision)
        self._scene = self._build_scene()
        return self._scene

    def replace_plan(self, plan) -> None:
        self.scenario.plan = plan
        self._scene = None


def _scenario(plan, *, scripts: dict | None = None):
    """Controlled production scenario with scripted per-skill outcomes.

    ``scripts`` maps a motion skill id to a callable returning the stage
    result; a script entry of ``None`` is not used (the default success
    result applies).
    """

    host = _RevisionHost()
    link = KernelSessionLink(
        host,
        session_id=req.SESSION_ID,
        task_id=TASK_ID,
        context_revision=req.REVISION,
    )
    calls: list[dict] = []
    registry = build_production_registry()
    delegates = {}
    scripts = scripts or {}
    for skill_id in req.MOTION_SKILLS:

        def _stage(inputs, _skill=skill_id):
            calls.append({"skill": _skill, "inputs": dict(inputs)})
            script = scripts.get(_skill)
            if script is not None:
                result = script()
                if result is not None:
                    return result
            result = dict(req._declared_outputs(_skill))
            result["kernel_executions"] = [
                {
                    "request_id": f"req-{_skill}-{len(calls)}",
                    "session_id": req.SESSION_ID,
                    "capability_id": "parking.move",
                    "execution_status": "completed",
                }
            ]
            return result

        delegates[skill_id] = KernelMotionDelegate(
            link, _stage, stage_name=skill_id
        )
    attach_stage_executors(registry, delegates)
    identity, digest = plan_trust(plan)
    return SimpleNamespace(
        host=host,
        link=link,
        calls=calls,
        registry=registry,
        runner=GraphSessionRunner(registry, link=link),
        identity=identity,
        digest=digest,
        plan=plan,
    )


def _final_verify_ok(outputs):
    return {
        "outcome": "OK",
        "final_verification": {
            "status": "VERIFIED",
            "after_entry": dict(outputs.get("enter_bay") or {}),
        },
    }


def _run_continuous(
    scenario,
    providers,
    *,
    gate_completed=True,
    reobserve=None,
    replan=None,
    recovery=None,
    wait=None,
    initial_task_state=None,
    resume_prior_state=None,
    budget=None,
    max_attempts=4,
):
    sink = ListEventSink()
    gate_calls: list[dict] = []

    def completion_gate(final_verification):
        gate_calls.append(dict(final_verification or {}))
        return {
            "decision": (
                "PARKING_COMPLETED" if gate_completed else "NOT_COMPLETED"
            ),
            "parking_completed": bool(gate_completed),
        }

    result = run_continuous_task(
        INSTRUCTION,
        understand_task=providers.understand_task,
        plan_scene=providers.plan_scene,
        registry=scenario.registry,
        link=scenario.link,
        runner=scenario.runner,
        after_approach=lambda _round: req._verification_evidence(
            scenario.identity, scenario.digest
        ),
        final_verify=_final_verify_ok,
        completion_gate=completion_gate,
        reobserve=reobserve,
        replan=replan,
        recovery=recovery,
        wait=wait,
        events=sink,
        task_id=TASK_ID,
        initial_task_state=initial_task_state,
        resume_prior_state=resume_prior_state,
        budget=budget,
        max_attempts=max_attempts,
    )
    return result, sink, gate_calls


def _motion_calls(scenario, skill_id):
    return [call for call in scenario.calls if call["skill"] == skill_id]


def _events(sink, status):
    return [
        event
        for event in sink.events
        if event.name == "TASK_CONTINUATION" and event.status == status
    ]


def _fail_once(reason, *, kernel_executions=None):
    state = {"left": 1}

    def _script():
        if state["left"] > 0:
            state["left"] -= 1
            result = {
                "outcome": "EXECUTION_FAILED",
                "failure_reason": reason,
            }
            if kernel_executions is not None:
                result["kernel_executions"] = kernel_executions
            return result
        return None  # fall through to the default success result

    return _script


def _always_fail(reason):
    def _script():
        return {
            "outcome": "EXECUTION_FAILED",
            "failure_reason": reason,
            # The Kernel round evidence a real motion stage reports even on
            # failure (authorized motion that did not reach its goal).
            "kernel_executions": [
                {
                    "request_id": "req-failed-stage",
                    "session_id": req.SESSION_ID,
                    "capability_id": "parking.move",
                    "execution_status": "completed",
                }
            ],
        }

    return _script


# --------------------------------------------------------------------------- #
# Stage success -> next stage; completion only through the gate
# --------------------------------------------------------------------------- #


def test_successful_stages_progress_and_gate_completes(plan):
    scenario = _scenario(plan)
    providers = _Providers(scenario)
    result, sink, gate_calls = _run_continuous(scenario, providers)

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert result.parking_completed is True
    assert result.attempts == 1
    assert gate_calls, "the completion gate must have decided"
    # Motion dispatch order proves success -> next stage.
    order = [call["skill"] for call in scenario.calls]
    assert order.index(APPROACH) < order.index(ALIGNMENT)
    assert order.index(ALIGNMENT) < order.index(ENTRY)
    assert order.index(ENTRY) < order.index(REFINEMENT)
    # One dispatch per motion stage: no stage ran twice.
    assert len(_motion_calls(scenario, APPROACH)) == 1
    assert len(_motion_calls(scenario, ENTRY)) == 1
    assert providers.understand_calls == [INSTRUCTION]
    assert result.task_state == TaskContinuationState.TASK_COMPLETED.value


def test_gate_refusal_is_terminal_and_not_retried(plan):
    scenario = _scenario(plan)
    providers = _Providers(scenario)
    result, _sink, gate_calls = _run_continuous(
        scenario, providers, gate_completed=False
    )

    assert result.status == ContinuousTaskStatus.COMPLETED_NOT_PARKED
    assert result.parking_completed is False
    assert result.attempts == 1
    assert len(gate_calls) == 1
    # The loop ran no recovery branch and no second attempt.
    assert len(_motion_calls(scenario, ENTRY)) == 1


# --------------------------------------------------------------------------- #
# LOCAL_STOP -> failure analysis -> recovery -> revalidation -> continue
# --------------------------------------------------------------------------- #


def test_local_stop_runs_recovery_skill_and_continues(plan):
    scenario = _scenario(
        plan, scripts={ENTRY: _fail_once(ENTRY_LOCAL_REASON)}
    )
    providers = _Providers(scenario)
    recovery_calls: list[dict] = []

    def recovery(failure, decision):
        recovery_calls.append(
            {"failure": failure.to_metadata(), "decision": decision.to_metadata()}
        )
        # The recovery skill measures the real pose itself; the planning
        # inputs are unchanged by the recovery motion.
        return RecoveryOutcome(ok=True, reason="repositioned")

    result, sink, gate_calls = _run_continuous(
        scenario, providers, recovery=recovery
    )

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert result.attempts == 2
    assert result.parking_completed is True
    # The failure was really classified LOCAL_STOP with the recovery branch.
    classified = _events(sink, "STAGE_FAILURE_CLASSIFIED")
    assert classified
    assert classified[0].data["decision"]["task_state"] == (
        TaskContinuationState.LOCAL_STOP.value
    )
    assert classified[0].data["decision"]["branch"] == (
        RecoveryBranch.RECOVERY_MOTION.value
    )
    assert classified[0].data["failure"]["stage"] == "enter_bay"
    # RECOVERY_PENDING was recorded while the recovery skill ran.
    assert any(
        item.get("to_state") == TaskContinuationState.RECOVERY_PENDING.value
        for item in result.transitions
    )
    assert recovery_calls and recovery_calls[0]["failure"]["reason"] == (
        ENTRY_LOCAL_REASON
    )
    # Completed stages were not re-executed across attempts: approach and
    # alignment ran once, only entry re-dispatched.
    assert len(_motion_calls(scenario, APPROACH)) == 1
    assert len(_motion_calls(scenario, ALIGNMENT)) == 1
    assert len(_motion_calls(scenario, ENTRY)) == 2
    assert providers.understand_calls == [INSTRUCTION]
    assert result.completed_nodes


def test_local_stop_without_recovery_waits_once_then_continues(plan):
    scenario = _scenario(
        plan, scripts={ENTRY: _fail_once(ENTRY_LOCAL_REASON)}
    )
    providers = _Providers(scenario)
    wait_calls: list[str] = []

    def wait(failure, decision):
        wait_calls.append(failure.stage)
        return RecoveryOutcome(ok=True, reason="waited")

    result, _sink, _gate = _run_continuous(scenario, providers, wait=wait)

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert result.attempts == 2
    assert wait_calls == ["enter_bay"]


def test_local_stop_with_no_handlers_defers_the_task(plan):
    scenario = _scenario(
        plan, scripts={ENTRY: _always_fail(ENTRY_LOCAL_REASON)}
    )
    providers = _Providers(scenario)
    result, _sink, _gate = _run_continuous(
        scenario, providers, budget=TaskRecoveryBudget(max_cycles=3)
    )

    assert result.status == ContinuousTaskStatus.TASK_DEFERRED
    assert result.parking_completed is False
    assert result.task_state == TaskContinuationState.LOCAL_STOP.value
    assert result.reasons == ("RECOVERY_HANDLER_MISSING",)
    # Not a terminal-failure fabrication: status is deferred with context.
    assert result.last_failure and result.last_decision


# --------------------------------------------------------------------------- #
# EVIDENCE_BLOCKED -> reobserve -> fresh evidence -> continue
# --------------------------------------------------------------------------- #


def test_evidence_blocked_reobserves_and_continues_on_fresh_revision(plan):
    scenario = _scenario(
        plan, scripts={ALIGNMENT: _fail_once(ALIGN_EVIDENCE_REASON)}
    )
    providers = _Providers(scenario)
    reobserve_calls: list[dict] = []

    def reobserve(failure, decision):
        reobserve_calls.append(failure.to_metadata())
        scenario.host.revision += 1  # fresh evidence really landed
        return RecoveryOutcome(
            ok=True,
            reason="re-observed",
            fresh_observation_revision=scenario.host.revision,
        )

    result, sink, _gate = _run_continuous(
        scenario, providers, reobserve=reobserve
    )

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert result.attempts == 2
    assert reobserve_calls and reobserve_calls[0]["stage"] == "align_vehicle"
    # The reobserve branch was planned for the evidence failure.
    classified = _events(sink, "STAGE_FAILURE_CLASSIFIED")
    assert classified[0].data["decision"]["task_state"] == (
        TaskContinuationState.EVIDENCE_BLOCKED.value
    )
    assert classified[0].data["decision"]["branch"] == (
        RecoveryBranch.REOBSERVE.value
    )
    # The fresh revision was really consumed: the second planning run used it.
    assert providers.plan_calls[-1] > req.REVISION
    # The failed alignment re-dispatched; upstream approach did not.
    assert len(_motion_calls(scenario, APPROACH)) == 1
    assert len(_motion_calls(scenario, ALIGNMENT)) == 2


def test_reobserve_without_new_revision_defers_no_stale_reuse(plan):
    scenario = _scenario(
        plan, scripts={ALIGNMENT: _fail_once(ALIGN_EVIDENCE_REASON)}
    )
    providers = _Providers(scenario)

    def reobserve(failure, decision):
        # No revision advance: the "fresh" evidence is actually stale.
        return RecoveryOutcome(
            ok=True,
            reason="re-observed",
            fresh_observation_revision=req.REVISION,
        )

    result, _sink, _gate = _run_continuous(
        scenario, providers, reobserve=reobserve
    )

    assert result.status == ContinuousTaskStatus.TASK_DEFERRED
    assert result.attempts == 1
    assert "REOBSERVE_STALE" in " ".join(result.reasons)
    # No second attempt happened: stale evidence never reached a dispatch.
    assert len(_motion_calls(scenario, ALIGNMENT)) == 1
    assert result.parking_completed is False


# --------------------------------------------------------------------------- #
# PLANNING_DEFERRED -> alternative candidate -> continue
# --------------------------------------------------------------------------- #


def test_planning_deferred_replans_with_alternate_candidate(plan):
    scenario = _scenario(
        plan, scripts={ALIGNMENT: _fail_once(ALIGN_PLANNING_REASON)}
    )
    providers = _Providers(scenario)
    replan_calls: list[dict] = []

    def replan(failure, decision, excluded_candidate_ids):
        replan_calls.append(
            {
                "failure": failure.to_metadata(),
                "excluded": list(excluded_candidate_ids),
            }
        )
        return RecoveryOutcome(
            ok=True,
            reason="alternate candidate",
            scene=providers._build_scene(),
            candidate_ids=("APPROACH_POSE_alternate_1",),
        )

    result, sink, _gate = _run_continuous(scenario, providers, replan=replan)

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert result.attempts == 2
    classified = _events(sink, "STAGE_FAILURE_CLASSIFIED")
    assert classified[0].data["decision"]["task_state"] == (
        TaskContinuationState.PLANNING_DEFERRED.value
    )
    assert classified[0].data["decision"]["branch"] == (
        RecoveryBranch.ALTERNATE_CANDIDATE.value
    )
    # The failed candidate id was excluded from the replan.
    assert replan_calls and replan_calls[0]["excluded"]
    assert len(_motion_calls(scenario, ALIGNMENT)) == 2
    assert result.parking_completed is True


def test_replan_resubmitting_failed_candidate_is_refused(plan):
    scenario = _scenario(
        plan, scripts={ALIGNMENT: _fail_once(ALIGN_PLANNING_REASON)}
    )
    providers = _Providers(scenario)
    prior_candidate = ""
    joint = getattr(plan, "joint_plan", None)
    selected = getattr(joint, "selected", None) if joint else None
    prior_candidate = str(getattr(selected, "candidate_id", "") or "")

    def replan(failure, decision, excluded_candidate_ids):
        # A broken planner blindly resubmits the same candidate id.
        return RecoveryOutcome(
            ok=True,
            reason="blind retry",
            scene=providers._build_scene(),
            candidate_ids=(prior_candidate,),
        )

    result, _sink, _gate = _run_continuous(scenario, providers, replan=replan)

    assert result.status == ContinuousTaskStatus.TASK_DEFERRED
    assert "REPLAN_RESUBMITS_FAILED_CANDIDATES" in " ".join(result.reasons)
    assert result.attempts == 1
    assert len(_motion_calls(scenario, ALIGNMENT)) == 1
    assert result.parking_completed is False


# --------------------------------------------------------------------------- #
# HARD_STOP: no branch handler, no further motion dispatch
# --------------------------------------------------------------------------- #


def test_kernel_denial_hard_stops_and_blocks_all_recovery(plan):
    denied_executions = [
        {
            "request_id": "req-entry-denied",
            "session_id": req.SESSION_ID,
            "capability_id": "parking.move",
            "execution_status": "DENIED",
            "authorized": False,
        }
    ]
    scenario = _scenario(
        plan,
        scripts={ENTRY: _fail_once(ENTRY_DENIED_REASON, kernel_executions=denied_executions)},
    )
    providers = _Providers(scenario)
    branch_calls: list[str] = []

    def reobserve(failure, decision):
        branch_calls.append("reobserve")
        return RecoveryOutcome(ok=True, fresh_observation_revision=99)

    def recovery(failure, decision):
        branch_calls.append("recovery")
        return RecoveryOutcome(ok=True)

    result, sink, _gate = _run_continuous(
        scenario, providers, reobserve=reobserve, recovery=recovery
    )

    assert result.status == ContinuousTaskStatus.HARD_STOP
    assert result.task_state == TaskContinuationState.HARD_STOP.value
    assert result.motion_blocked is True
    assert result.parking_completed is False
    assert result.attempts == 1
    # The denial was extracted from the real stage payload as a fact.
    classified = _events(sink, "STAGE_FAILURE_CLASSIFIED")
    assert classified[0].data["decision"]["safety_facts"]["kernel_denied"] is True
    # No recovery branch executed and nothing was dispatched afterwards:
    # entry was attempted once and refinement never ran.
    assert branch_calls == []
    assert len(_motion_calls(scenario, ENTRY)) == 1
    assert len(_motion_calls(scenario, REFINEMENT)) == 0


# --------------------------------------------------------------------------- #
# Budget exhaustion defers instead of fabricating a terminal failure
# --------------------------------------------------------------------------- #


def test_budget_exhaustion_defers_with_context_not_terminal_failure(plan):
    scenario = _scenario(
        plan, scripts={ENTRY: _always_fail(ENTRY_LOCAL_REASON)}
    )
    providers = _Providers(scenario)
    recovery_calls: list[str] = []

    def recovery(failure, decision):
        recovery_calls.append(failure.stage)
        return RecoveryOutcome(ok=True, reason="repositioned")

    result, _sink, _gate = _run_continuous(
        scenario,
        providers,
        recovery=recovery,
        budget=TaskRecoveryBudget(max_cycles=1),
        max_attempts=6,
    )

    assert result.status == ContinuousTaskStatus.TASK_DEFERRED
    assert result.parking_completed is False
    assert result.task_state == TaskContinuationState.LOCAL_STOP.value
    assert "RECOVERY_BUDGET_EXHAUSTED" in " ".join(result.reasons)
    # One recoverable cycle happened, then the budget refused the second.
    assert recovery_calls == ["enter_bay"]
    assert result.attempts == 2
    assert result.recovery_budget == {"max_cycles": 1, "cycles_used": 1}


# --------------------------------------------------------------------------- #
# Resume: task identity and completed stages are preserved
# --------------------------------------------------------------------------- #


def test_resume_preserves_identity_and_completed_stages(plan):
    # First loop defers after a local entry failure (single attempt).
    scenario = _scenario(
        plan, scripts={ENTRY: _always_fail(ENTRY_LOCAL_REASON)}
    )
    providers = _Providers(scenario)
    deferred, _sink, _gate = _run_continuous(
        scenario,
        providers,
        max_attempts=1,
        budget=TaskRecoveryBudget(max_cycles=3),
    )
    assert deferred.status == ContinuousTaskStatus.TASK_DEFERRED
    assert deferred.completed_nodes
    approach_count = len(_motion_calls(scenario, APPROACH))
    assert approach_count == 1

    # Same-process re-entry with the deferred pass's runtime state and the
    # entry failure cleared: completed stages must not re-execute.
    prior_state = deferred.last_pipeline.requirement.final_state
    assert prior_state is not None
    scenario2 = _scenario(plan)
    providers2 = _Providers(scenario2)
    result, _sink2, _gate2 = _run_continuous(
        scenario2,
        providers2,
        resume_prior_state=prior_state,
        budget=TaskRecoveryBudget(max_cycles=3),
    )

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert result.attempts == 1
    assert result.task_id == TASK_ID
    # Approach completed in the prior pass and was NOT dispatched again.
    assert len(_motion_calls(scenario2, APPROACH)) == 0
    assert len(_motion_calls(scenario2, ALIGNMENT)) == 0
    assert len(_motion_calls(scenario2, ENTRY)) == 1
    assert set(deferred.completed_nodes) <= set(result.completed_nodes)


def test_resumed_recovery_pending_runs_recovery_before_any_dispatch(plan):
    scenario = _scenario(plan)
    providers = _Providers(scenario)
    order: list[str] = []

    def recovery(failure, decision):
        order.append("recovery")
        return RecoveryOutcome(ok=True, reason="repositioned")

    real_runner = scenario.runner

    class _OrderingRunner:
        def __init__(self, inner):
            self._inner = inner

        def __getattr__(self, name):
            return getattr(self._inner, name)

        def run(self, *args, **kwargs):
            order.append("dispatch")
            return self._inner.run(*args, **kwargs)

    scenario.runner = _OrderingRunner(real_runner)
    result, _sink, _gate = _run_continuous(
        scenario, providers, recovery=recovery,
        initial_task_state=TaskContinuationState.RECOVERY_PENDING.value,
    )

    assert result.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert order and order[0] == "recovery"
    assert order.index("recovery") < order.index("dispatch")
    # Task identity preserved.
    assert result.task_id == TASK_ID


# --------------------------------------------------------------------------- #
# Production driver seam: run_continuous_live_driver
# --------------------------------------------------------------------------- #


def test_production_driver_seam_runs_continuous_loop(plan):
    scenario = _scenario(
        plan, scripts={ENTRY: _fail_once(ENTRY_LOCAL_REASON)}
    )
    front_calls: list[str] = []

    def understand_task(instruction):
        front_calls.append("understand")
        return {
            "outcome": "OK",
            "binding_instruction": "左侧靠近出口的车位",
        }

    def bind_target(understanding):
        front_calls.append("bind")
        return {
            "outcome": "OK",
            "binding": {"bay_id": plan.planning_input.bay_id},
            "binding_path": "live/binding.json",
        }

    def plan_approach(binding, joint_candidate):
        front_calls.append("plan_approach")
        return {
            "outcome": "OK",
            "endpoint_plan_path": "live/endpoint_plan.json",
            "joint_execution_plan_path": "live/joint_execution_plan.json",
            "joint_execution_plan": {"terminal_kind": "ARC"},
        }

    driver_scene = LiveDriverScene(
        plan=plan,
        session_context={"session_id": req.SESSION_ID},
        scenario={"scenario_id": plan.planning_input.scene_id},
        facts=req._facts(),
        observation_revision=req.REVISION,
        scene_id=plan.planning_input.scene_id,
        observation={"source": "carla:live_capture"},
        grounding={"source": "automatic_target_grounding"},
        joint_candidate={"candidate_id": "live-candidate"},
        observation_revision_source=lambda: scenario.host.revision,
    )
    adapters = LiveDriverAdapters(
        understand_task=understand_task,
        bind_target=bind_target,
        plan_approach=plan_approach,
        after_approach=lambda _round: req._verification_evidence(
            scenario.identity, scenario.digest
        ),
        final_verify=_final_verify_ok,
        completion_gate=lambda _fv: {
            "decision": "PARKING_COMPLETED",
            "parking_completed": True,
        },
        scene=driver_scene,
        task_id=TASK_ID,
        events=ListEventSink(),
    )

    def recovery(failure, decision):
        front_calls.append("recovery")
        return RecoveryOutcome(ok=True, reason="repositioned")

    outcome = run_continuous_live_driver(
        INSTRUCTION,
        adapters=adapters,
        registry=scenario.registry,
        link=scenario.link,
        runner=scenario.runner,
        recovery_adapters=LiveDriverRecovery(recovery=recovery),
    )

    assert outcome.task.status == ContinuousTaskStatus.PARKING_COMPLETED
    assert outcome.task.attempts == 2
    assert outcome.pipeline is not None
    assert outcome.evidence["parking_completed"] is True
    # The cached front half ran once; the recovery branch re-dispatched only
    # the failed motion stage.
    assert front_calls.count("understand") == 1
    assert front_calls.count("bind") == 1
    assert front_calls.count("plan_approach") == 1
    assert front_calls.count("recovery") == 1
    assert len(_motion_calls(scenario, APPROACH)) == 1
    assert len(_motion_calls(scenario, ENTRY)) == 2


# --------------------------------------------------------------------------- #
# extract_stage_failure unit: real records only
# --------------------------------------------------------------------------- #


def test_extract_stage_failure_reads_real_node_records(plan):
    scenario = _scenario(
        plan, scripts={ENTRY: _always_fail(ENTRY_LOCAL_REASON)}
    )
    providers = _Providers(scenario)
    # One bare pipeline pass produces the real failed result.
    from vln.skills.live_pipeline import run_live_pipeline

    pass_result = run_live_pipeline(
        INSTRUCTION,
        understand_task=providers.understand_task,
        plan_scene=providers.plan_scene,
        registry=scenario.registry,
        link=scenario.link,
        runner=scenario.runner,
        after_approach=lambda _round: req._verification_evidence(
            scenario.identity, scenario.digest
        ),
        final_verify=_final_verify_ok,
        completion_gate=lambda _fv: {
            "decision": "PARKING_COMPLETED",
            "parking_completed": True,
        },
        task_id=TASK_ID,
    )
    failure = extract_stage_failure(pass_result)
    assert failure is not None
    assert failure.stage == "enter_bay"
    assert failure.node_state in (
        NodeState.FAILED,
        NodeState.SAFE_STOP,
        NodeState.BLOCKED,
        NodeState.UNKNOWN,
    )
    assert failure.reason == ENTRY_LOCAL_REASON
    # The Kernel evidence of the failed node is preserved for the classifier.
    assert failure.payloads and failure.payloads[0].get("kernel")
