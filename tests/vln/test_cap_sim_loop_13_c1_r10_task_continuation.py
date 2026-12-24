"""CAP-SIM-LOOP-13-C1-R10-IMPLEMENT-01 tests.

Covers the SAFE_STOP decoupling acceptance criteria: a local failure no
longer terminates the whole autonomous parking task, recoverable classes
are deferred with a resumable TaskRunState, HARD_STOP is never converted
into automatic motion recovery, and completion stays gated by the
ParkingCompletionGate.

The orchestrator-level behavior is verified through source-structure
checks (same technique as test_cap_sim_loop_13_wp4a6c1_r1_operator_abort)
plus the pure task-continuation / task-run-state units; no CARLA session,
Kernel session, permit or vehicle motion is created.
"""

from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from vln.skills.task_continuation import (  # noqa: E402
    DEFERRED_TASK_STATES,
    ContinuationDecision,
    RecoveryBranch,
    StageFailureClass,
    TaskContinuationController,
    TaskContinuationState,
    TaskDeferredError,
    TaskRecoveryBudget,
    classify_stage_failure,
)
from vln.skills.task_run_state import (  # noqa: E402
    ResumeDecision,
    TaskRunStateError,
    append_state_transition,
    build_task_run_state,
    evidence_status_snapshot,
    load_task_run_state,
    resume_eligibility,
    save_task_run_state,
)
from vln.session_closure import determine_session_close_reason  # noqa: E402

LIVE_SCRIPT = REPO_ROOT / "scripts" / "carla_cap08c02_live_parking.py"

CONFIG_HASH = "1b096380f77f544ff8b666000f5c0db89576fab8b30e07ba2ea0179590e90494"


# ---------------------------------------------------------------------------
# Requirement 1: a planning failure keeps the task recoverable and does not
# terminate the whole task.
# ---------------------------------------------------------------------------


def test_planning_failure_defers_instead_of_terminating_task():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ALIGNMENT",
        "live alignment did not complete: "
        "production_reposition_staging_not_entry_feasible:"
        "no_feasible_executable_entry_candidate",
    )
    assert decision.task_state is TaskContinuationState.PLANNING_DEFERRED
    assert decision.defer is True
    assert decision.branch is RecoveryBranch.ALTERNATE_CANDIDATE
    assert decision.task_state in DEFERRED_TASK_STATES


def test_orchestrator_routes_alignment_failure_through_continuation_boundary():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    assert source.count("_stage_task_failure(") >= 10
    request_id_at = source.index(
        "request_id=f\"{TASK_ID}-stage-alignment-failed\""
    )
    call_start = source.rindex("_stage_task_failure(", 0, request_id_at)
    call_body = source[call_start:request_id_at]
    assert '"ALIGNMENT",' in call_body
    assert "failure_class=None," in call_body
    assert "_extract_failed_candidates(" in call_body
    assert (
        'alignment_detail_reason = alignment_run.get("reason")' in source
    )


# ---------------------------------------------------------------------------
# Requirement 2: expired evidence triggers re-observation instead of a
# permanent task end.
# ---------------------------------------------------------------------------


def test_evidence_failure_plans_reobservation_branch():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "POST_ALIGNMENT_OBSERVATION",
        "post-alignment reobservation did not authorize Entry: "
        "no qualified FORWARD telemetry phase",
        failure_class="EVIDENCE",
    )
    assert decision.task_state is TaskContinuationState.EVIDENCE_BLOCKED
    assert decision.branch is RecoveryBranch.REOBSERVE
    assert "UNKNOWN is never promoted" in decision.planned_action


def test_keyword_classifier_maps_evidence_and_planning_reasons():
    assert (
        classify_stage_failure(
            "ALIGNMENT",
            reason="entry_feasibility_unrecovered: telemetry_evidence_"
            "expired_during_selection",
        )
        is StageFailureClass.EVIDENCE
    )
    assert (
        classify_stage_failure(
            "ALIGNMENT",
            reason="joint_hard_constraint:preview_obstacle_clearance:"
            "0.079<0.2",
        )
        is StageFailureClass.PLANNING
    )
    assert (
        classify_stage_failure(
            "APPROACH",
            reason="TARGET_APPROACH_NOT_CONFIRMED: "
            "approach_distance_above_tolerance",
        )
        is StageFailureClass.LOCAL_MOTION
    )


# ---------------------------------------------------------------------------
# Requirement 3: a local motion failure confirms the real vehicle state
# before recovery planning.
# ---------------------------------------------------------------------------


def test_local_motion_failure_requires_fresh_pose_before_recovery():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH",
        "live approach did not reach the selected endpoint: "
        "approach_distance_above_tolerance",
        failure_class="LOCAL_MOTION",
    )
    assert decision.task_state is TaskContinuationState.LOCAL_STOP
    assert decision.branch is RecoveryBranch.RECOVERY_MOTION
    assert "real measured vehicle pose" in decision.planned_action
    assert "never assume the expected pose" in decision.planned_action


def test_resume_with_stored_pose_requires_fresh_confirmation():
    state = build_task_run_state(
        task_id="cap08c-02",
        scenario_config_hash=CONFIG_HASH,
        expected_vehicle_pose={"x": -3.4, "y": -16.19, "yaw_deg": -90.0},
        task_state="LOCAL_STOP",
        failure_class="LOCAL_MOTION",
    )
    decision = resume_eligibility(
        state, scenario_config_hash=CONFIG_HASH
    )
    assert decision.ok is True
    assert decision.pose_confirmation_required is True

    mismatched = resume_eligibility(
        state,
        scenario_config_hash=CONFIG_HASH,
        fresh_vehicle_pose={"x": 0.5, "y": 1.0, "yaw_deg": 12.0},
    )
    assert mismatched.ok is False
    assert mismatched.reason == "vehicle_pose_mismatch"


# ---------------------------------------------------------------------------
# Requirement 4 + 5: alternate candidates are chosen; the same failed
# candidate is never resubmitted infinitely.
# ---------------------------------------------------------------------------


def test_failed_candidates_are_excluded_from_retry_plan():
    controller = TaskContinuationController()
    candidates = [
        {
            "candidate_id": "APPROACH_POSE_d0.75_l+0.00_R3.583",
            "reason": "joint_hard_constraint:preview_obstacle_clearance:0.079<0.2",
        },
        {
            "candidate_id": "APPROACH_POSE_d0.75_l+0.00_R3.513",
            "reason": "joint_hard_constraint:preview_obstacle_clearance:0.077<0.2",
        },
        {
            "candidate_id": "ARC_LINE_ARC_RSR_R3.875",
            "reason": "joint_hard_constraint:preview_obstacle_clearance:0.001<0.2",
        },
    ]
    decision = controller.handle_stage_failure(
        "ALIGNMENT",
        "no_feasible_executable_entry_candidate",
        candidates=candidates,
    )
    assert decision.candidate_ids == tuple(
        item["candidate_id"] for item in candidates
    )
    assert controller.plan_candidate_retry("ALIGNMENT", candidates) == ()
    fresh = [dict(item) for item in candidates]
    fresh.append({"candidate_id": "ARC_ADAPTIVE_SOLVED_R7.100"})
    assert controller.plan_candidate_retry("ALIGNMENT", fresh) == (
        "ARC_ADAPTIVE_SOLVED_R7.100",
    )


# ---------------------------------------------------------------------------
# Requirement 6: an exhausted recovery budget lands in an explicit deferred
# state, keeps the failure context, and blocks further automatic resumes.
# ---------------------------------------------------------------------------


def test_recovery_budget_exhaustion_preserves_state_and_blocks_resume():
    controller = TaskContinuationController(
        budget=TaskRecoveryBudget(max_cycles=1)
    )
    first = controller.handle_stage_failure(
        "ALIGNMENT",
        "no_feasible_executable_entry_candidate",
    )
    assert first.defer is True
    second = controller.handle_stage_failure(
        "APPROACH",
        "approach_distance_above_tolerance",
    )
    assert second.defer is False
    assert second.branch is RecoveryBranch.NONE
    assert "budget exhausted" in second.planned_action
    assert second.task_state in DEFERRED_TASK_STATES

    state = build_task_run_state(
        task_id="cap08c-02",
        scenario_config_hash=CONFIG_HASH,
        task_state=second.task_state.value,
        recovery={"max_cycles": 1, "cycles_used": 1},
    )
    refused = resume_eligibility(state, scenario_config_hash=CONFIG_HASH)
    assert refused.ok is False
    assert refused.reason == "recovery_budget_exhausted"


# ---------------------------------------------------------------------------
# Requirement 7 + 8: HARD_STOP never enters an automatic motion recovery
# branch and is never converted into a continuable state.
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "kwargs",
    [
        {"verifier_safety": True},
        {"kernel_denied": True},
        {"failure_class": "AUTHORIZATION"},
        {},
    ],
)
def test_hard_stop_has_no_recovery_branch(kwargs):
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        kwargs.pop("reason", "verifier obstacle_clearance failure"),
        **kwargs,
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.branch is RecoveryBranch.NONE
    assert decision.defer is False
    assert "no automatic recovery branch" in decision.planned_action


def test_orchestrator_keeps_runtimeerror_path_for_hard_stops():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    boundary = source.index("def _stage_task_failure(")
    body = source[boundary : boundary + 3200]
    assert (
        "if decision.task_state is TaskContinuationState.HARD_STOP:"
        in body
    )
    assert 'raise RuntimeError(reason)' in body
    hard_branch = body.index(
        "if decision.task_state is TaskContinuationState.HARD_STOP:"
    )
    deferred_branch = body.index('status="deferred"')
    assert hard_branch < deferred_branch


def test_verifier_collision_is_hard_even_inside_runtimeerror_wrapper():
    # A verifier safety failure must stay HARD_STOP regardless of the
    # exception wrapper that carries it out of the stage.
    cls = classify_stage_failure(
        "ENTRY",
        reason="RuntimeError: verifier obstacle_clearance failure",
        verifier_safety=True,
    )
    assert cls is StageFailureClass.HARD_SAFETY
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        "RuntimeError: verifier obstacle_clearance failure",
        failure_class="LOCAL_MOTION",
        verifier_safety=True,
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


# ---------------------------------------------------------------------------
# Requirement 9: a legal checkpoint survives the process and is resumable.
# ---------------------------------------------------------------------------


def _deferred_state(tmp_dir: Path) -> Path:
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ALIGNMENT",
        "no_feasible_executable_entry_candidate",
        candidates=[{"candidate_id": "ARC_LINE_ARC_RSR_R3.875"}],
    )
    state = build_task_run_state(
        task_id="cap08c-02",
        scenario_id="cap15_05_06_01a_w7_bay03_intent_consistent",
        scenario_config_hash=CONFIG_HASH,
        user_constraints={"target_bay": "bay03"},
        checkpoint_stage="ALIGNMENT",
        failed_stage="ALIGNMENT",
        failure_class=decision.failure_class.value,
        failure_reason=decision.reason,
        attempted_candidates=controller.ledger_records(),
        recovery={
            "max_cycles": controller.budget.max_cycles,
            "cycles_used": controller.budget.cycles_used,
        },
        task_state=decision.task_state.value,
        transitions=list(controller.transitions),
    )
    return save_task_run_state(state, tmp_dir)


def test_task_state_survives_process_exit_and_resumes(tmp_path):
    state_file = _deferred_state(tmp_path)
    loaded = load_task_run_state(state_file)
    assert loaded.task_state == "PLANNING_DEFERRED"
    assert loaded.scenario_config_hash == CONFIG_HASH
    decision = resume_eligibility(
        loaded, scenario_config_hash=CONFIG_HASH
    )
    assert decision.ok is True
    transitions_file = tmp_path / "task_state_transitions.jsonl"
    append_state_transition(
        tmp_path,
        {"at_utc": "2026-12-23T00:00:00+00:00", "to_state": "RESUMED"},
    )
    assert transitions_file.exists()
    assert "RESUMED" in transitions_file.read_text(encoding="utf-8")


def test_unsupported_schema_is_refused(tmp_path):
    import json

    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps({"schema": "v1", "task_id": "x"}))
    with pytest.raises(TaskRunStateError):
        load_task_run_state(bad)


# ---------------------------------------------------------------------------
# Requirement 10: a fingerprint mismatch refuses the resume.
# ---------------------------------------------------------------------------


def test_fingerprint_mismatch_refuses_resume(tmp_path):
    state_file = _deferred_state(tmp_path)
    loaded = load_task_run_state(state_file)
    decision = resume_eligibility(
        loaded,
        scenario_config_hash="0" * 64,
    )
    assert decision.ok is False
    assert decision.reason == "scenario_config_hash_mismatch"


# ---------------------------------------------------------------------------
# Requirement 11: expired evidence is never silently reused.
# ---------------------------------------------------------------------------


def test_expired_authorization_evidence_blocks_resume(tmp_path):
    state = build_task_run_state(
        task_id="cap08c-02",
        scenario_config_hash=CONFIG_HASH,
        task_state="EVIDENCE_BLOCKED",
        evidence_refs=[
            {
                "path": "alignment/alignment_authorization.json",
                "kind": "alignment_authorization",
                "captured_utc": "2026-12-01T00:00:00+00:00",
                "ttl_s": 1800.0,
            },
        ],
    )
    decision = resume_eligibility(
        state,
        scenario_config_hash=CONFIG_HASH,
        now_utc="2026-12-23T00:00:00+00:00",
    )
    assert decision.ok is False
    assert decision.reason == "authorization_evidence_expired"


def test_expired_observation_evidence_is_flagged_must_revalidate(tmp_path):
    state = build_task_run_state(
        task_id="cap08c-02",
        scenario_config_hash=CONFIG_HASH,
        task_state="EVIDENCE_BLOCKED",
        evidence_refs=[
            {
                "path": "post_alignment_reobservation/attempt_01/observation.json",
                "kind": "observation",
                "captured_utc": "2026-12-22T00:00:00+00:00",
                "ttl_s": 1800.0,
            },
            {
                "path": "target_binding/binding.json",
                "kind": "binding",
            },
        ],
    )
    decision = resume_eligibility(
        state,
        scenario_config_hash=CONFIG_HASH,
        now_utc="2026-12-23T00:00:00+00:00",
    )
    assert decision.ok is True
    snapshot = evidence_status_snapshot(
        state, now_utc="2026-12-23T00:00:00+00:00"
    )
    by_path = {ref["path"]: ref for ref in snapshot}
    assert by_path["post_alignment_reobservation/attempt_01/observation.json"][
        "expired"
    ] is True
    assert by_path["post_alignment_reobservation/attempt_01/observation.json"][
        "must_revalidate"
    ] is True
    assert by_path["target_binding/binding.json"]["must_revalidate"] is True
    assert decision.detail["expired_observation_refs"]


# ---------------------------------------------------------------------------
# Requirement 12 + 13: Kernel authorization and the ParkingCompletionGate
# cannot be skipped by the recovery machinery.
# ---------------------------------------------------------------------------


def test_recovery_modules_issue_no_motion_and_no_kernel_calls():
    for name in ("task_continuation", "task_run_state"):
        source = (
            REPO_ROOT / "src" / "vln" / "skills" / f"{name}.py"
        ).read_text(encoding="utf-8")
        assert "import carla" not in source
        assert "kernel_dispatch" not in source
        assert "parking.move" not in source
        assert "spawn_actor" not in source


def test_completion_only_from_parking_completion_gate():
    assert (
        TaskContinuationController.completion_gate_state("PARKING_COMPLETED")
        is TaskContinuationState.TASK_COMPLETED
    )
    assert (
        TaskContinuationController.completion_gate_state("NOT_COMPLETED")
        is None
    )
    assert TaskContinuationController.completion_gate_state(None) is None


def test_orchestrator_deferred_status_cannot_mark_parking_completed():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    deferred_status = source.index(
        'else "TASK_DEFERRED"\n        if run_state.get("task_deferred")'
    )
    segment = source[deferred_status : deferred_status + 800]
    assert 'result["parking_completed"]' in segment
    assert segment.index('if result["parking_completed"]') > 0


# ---------------------------------------------------------------------------
# Requirement 14: SAFE_STOP-stage exceptions no longer unconditionally exit
# the task; the deferred branch is distinct from the fatal branch.
# ---------------------------------------------------------------------------


def test_orchestrator_has_dedicated_deferred_exception_branch():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    deferred_branch = source.index("elif isinstance(error, TaskDeferredError)")
    generic_else = source.index(
        'result["error"] = f"{type(error).__name__}: {error}"',
        deferred_branch,
    )
    segment = source[deferred_branch:generic_else]
    assert 'result["task_deferred"] = True' in segment
    assert 'result["task_continuation"] = error.to_metadata()' in segment
    assert "traceback" not in segment


def test_orchestrator_resume_block_runs_after_controller_and_run_state():
    # R2 ordering guard: resume VALIDATION must precede every side effect
    # (output dirs, TraceRecorder, result dict), while the adoption of the
    # validated state stays after the continuation controller exists.
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    gate_at = source.index("    prior_task_state = None")
    output_at = source.index("    output = Path(args.output_dir)")
    trace_at = source.index(
        "trace_recorder = TraceRecorder(", output_at
    )
    controller_at = source.index("continuation = TaskContinuationController(")
    adopt_at = source.index("continuation.adopt(prior_task_state)")
    assert gate_at < output_at < trace_at
    assert controller_at < adopt_at


def test_deferred_close_reason_and_legacy_behavior():
    legacy = determine_session_close_reason(
        {"error": "RuntimeError: live target verification failed"},
        {"current_stage": "TARGET_VERIFICATION"},
        {
            "revisions": [{"status": "safe_stop"}],
            "failure": "live target verification failed",
        },
    )
    assert legacy == "SAFETY_STOP"
    deferred = determine_session_close_reason(
        {},
        {"current_stage": "ALIGNMENT"},
        {"revisions": [{"status": "deferred"}], "failure": "x"},
        task_state="PLANNING_DEFERRED",
    )
    assert deferred == "TASK_DEFERRED"
    # A motion safety stop recorded after the defer marker still wins.
    still_safety = determine_session_close_reason(
        {},
        {"current_stage": "ALIGNMENT"},
        {"revisions": [{"status": "safe_stop"}], "failure": "x"},
        task_state="PLANNING_DEFERRED",
    )
    assert still_safety == "SAFETY_STOP"


def test_deferred_error_metadata_roundtrip():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "TARGET_BINDING",
        "live target binding did not select bay03/park_slot",
        failure_class="EVIDENCE",
    )
    error = TaskDeferredError(
        task_state=decision.task_state,
        stage=decision.stage,
        reason=decision.reason,
        decision=decision,
        state_file="/tmp/task_run_state.json",
    )
    metadata = error.to_metadata()
    assert metadata["task_state"] == "EVIDENCE_BLOCKED"
    assert metadata["branch"] == "REOBSERVE"
    assert metadata["state_file"] == "/tmp/task_run_state.json"
    assert "[EVIDENCE_BLOCKED]" in str(error)


# ===========================================================================
# R10-IMPLEMENT-02-R1 behavior tests (S1-A / S1-B / Task C)
# Production functions are actually invoked; the orchestrator wiring is
# source-verified because the live script requires a live CARLA import.
# ===========================================================================

from vln.skills.task_continuation import extract_safety_facts  # noqa: E402
from vln.parking.entry_restaging import restaging_eligibility  # noqa: E402

CONFIG_HASH_R1 = "1b096380f77f544ff8b666000f5c0db89576fab8b30e07ba2ea0179590e90494"

# Real kernel bridge denial transaction shape (docs/evidence/carla-02-safety-auth-fail)
_KERNEL_DENIED_TX = {
    "request_id": "carla-02-r01-req-84",
    "intent_id": "carla-01e-r1-f82",
    "authorized": False,
    "handler_started": False,
    "status": "rejected",
    "reason": "KernelBridgeError: token mismatch",
    "vehicle": None,
}

# Production-shaped Entry collision result (decision SAFE_STOP, real motion)
_ENTRY_COLLISION_RESULT = {
    "status": "SAFE_STOP",
    "decision": "SAFE_STOP",
    "entry_completed": False,
    "kernel_executions": 3,
    "collision_events": [
        {"frame": 195, "other_actor_id": 841, "normal_impulse": {"x": 120.0}}
    ],
    "entry_staging_suggestion": {
        "status": "EXECUTABLE_STAGING_FOUND",
        "selected": {"pose": {"x": -3.4, "y": -16.2}},
    },
}

# Production-shaped restaging record for an ineligible collided Entry
# (fields as built by carla_cap08c02_live_parking._run_entry_restaging)
def _restaging_record_for(entry_result):
    eligible, reason, failure_class = restaging_eligibility(entry_result)
    record = {
        "schema": "vln.cap18_03_08_17.entry_restaging.v1",
        "ok": False,
        "status": "NOT_RUN",
        "failure_class": failure_class,
        "reason": reason,
        "stages": [],
        "entry_motion": False,
        "source_entry": {
            key: entry_result.get(key)
            for key in (
                "status",
                "decision",
                "entry_completed",
                "kernel_executions",
                "collision_events",
                "collision_count",
                "collision_event_count",
                "safety_failures",
                "safety_stop",
                "stop_reason",
                "operator_abort",
            )
            if entry_result.get(key) is not None
        },
    }
    return record, eligible, reason, failure_class


_RESTAGING_FAILURE_CLASS_MAP = {
    "STAGING": "LOCAL_MOTION",
    "ALIGNMENT": "LOCAL_MOTION",
    "EVIDENCE": "EVIDENCE",
    "REOBSERVATION": "EVIDENCE",
    "ENTRY_PLANNING": "PLANNING",
    "AUTHORIZATION": "AUTHORIZATION",
}


# --- safety classification (spec tests 1-15) -------------------------------

def test_r1_01_approach_collision_is_hard_stop():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH",
        "live approach did not reach park_entry",
        failure_class="LOCAL_MOTION",
        stage_payloads=(
            {"result": {"collision_events": [{"other_actor_id": 841}]}},
        ),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.defer is False
    assert decision.safety_facts["collision"] is True


def test_r1_02_entry_collision_is_hard_stop():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        "entry did not complete",
        failure_class="EVIDENCE",
        stage_payloads=({"collision_events": [{"frame": 1}]},),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


def test_r1_03_kernel_denied_is_hard_stop():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH",
        "approach motion refused",
        failure_class="LOCAL_MOTION",
        stage_payloads=(_KERNEL_DENIED_TX,),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.failure_class is StageFailureClass.AUTHORIZATION


def test_r1_04_kernel_failed_is_hard_stop():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH",
        "kernel motion failed",
        failure_class="LOCAL_MOTION",
        stage_payloads=(
            {"execution_status": "FAILED", "intent_id": "x"},
        ),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


def test_r1_05_verifier_safety_failure_is_hard_stop():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        "entry final verification failed",
        failure_class="EVIDENCE",
        stage_payloads=(
            {"final_verification": {
                "stage": "SAFE_STOP",
                "checks": {"obstacle_clearance": False},
            }},
        ),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.safety_facts["verifier_safety"] is True


def test_r1_06_runtime_operator_abort_is_hard_stop():
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH",
        "approach aborted",
        failure_class="LOCAL_MOTION",
        stage_payloads=({"stop_reason": "operator_abort_requested"},),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.safety_facts["operator_abort"] is True


def test_r1_07_unknown_is_hard_stop():
    assert (
        classify_stage_failure("REFINEMENT", reason="a novel failure")
        is StageFailureClass.UNKNOWN
    )
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "REFINEMENT", "a novel failure"
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    decision_unknown_motion = controller.handle_stage_failure(
        "ENTRY",
        "motion outcome unclear",
        failure_class="LOCAL_MOTION",
        stage_payloads=({"execution_status": "UNKNOWN", "intent_id": "y"},),
    )
    assert decision_unknown_motion.task_state is TaskContinuationState.HARD_STOP


def test_r1_08_local_motion_hint_with_collision_flag_is_hard():
    decision = TaskContinuationController().handle_stage_failure(
        "APPROACH",
        "approach failed: collision detected with staged obstacle",
        failure_class="LOCAL_MOTION",
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert (
        classify_stage_failure(
            "APPROACH",
            reason="approach failed",
            failure_class="LOCAL_MOTION",
            collision=True,
        )
        is StageFailureClass.HARD_SAFETY
    )


def test_r1_09_planning_hint_with_kernel_denied_is_hard():
    assert (
        classify_stage_failure(
            "ALIGNMENT",
            reason="candidate rejected",
            failure_class="PLANNING",
            kernel_denied=True,
        )
        is StageFailureClass.AUTHORIZATION
    )
    decision = TaskContinuationController().handle_stage_failure(
        "ALIGNMENT",
        "candidate rejected",
        failure_class="PLANNING",
        stage_payloads=(_KERNEL_DENIED_TX,),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


def test_r1_10_planning_hint_with_verifier_safety_is_hard():
    decision = TaskContinuationController().handle_stage_failure(
        "ALIGNMENT",
        "feasibility check sequence failed",
        failure_class="PLANNING",
        verifier_safety=True,
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP


def test_r1_11_entry_collision_survives_restaging_mapping_end_to_end():
    """E2E-A: real-shaped Entry collision -> restaging eligibility ->
    restaging record (with source_entry) -> continuation classification ->
    persistence -> resume eligibility. Must be HARD_STOP and NOT
    auto-resumable."""
    record, eligible, reason, failure_class = _restaging_record_for(
        _ENTRY_COLLISION_RESULT
    )
    assert eligible is False
    assert failure_class == "ENTRY_PLANNING"
    assert record["source_entry"]["collision_events"]
    mapped = _RESTAGING_FAILURE_CLASS_MAP[failure_class]
    assert mapped == "PLANNING"

    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        reason=reason,
        failure_class=mapped,
        stage_payloads=(record, {"final_verification": {"stage": "SAFE_STOP"}}),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    assert decision.defer is False
    assert decision.safety_facts["collision"] is True

    with tempfile.TemporaryDirectory() as tmp:
        state = build_task_run_state(
            task_id="cap08c-02",
            scenario_config_hash=CONFIG_HASH_R1,
            failed_stage="ENTRY",
            failure_class=decision.failure_class.value,
            failure_reason=decision.reason,
            safety_facts=dict(decision.safety_facts),
            recovery={
                "max_cycles": controller.budget.max_cycles,
                "cycles_used": controller.budget.cycles_used,
            },
            task_state=decision.task_state.value,
            transitions=list(controller.transitions),
        )
        state_file = save_task_run_state(state, Path(tmp))
        loaded = load_task_run_state(state_file)
        assert loaded.safety_facts["collision"] is True
        refused = resume_eligibility(
            loaded, scenario_config_hash=CONFIG_HASH_R1
        )
        assert refused.ok is False
        assert refused.reason == "task_state_not_recoverable"


def test_r1_12_stage_exit3_shapes_classified_by_actual_result():
    # Safety abort artifact text -> HARD
    assert classify_stage_failure(
        "ALIGNMENT",
        reason="live alignment did not complete: "
        "operator_abort_channel_unreadable:operator_input_eof",
    ) is StageFailureClass.HARD_SAFETY
    # Kernel denial artifact text -> hard (structured marker wins;
    # the requirement is HARD semantics, not the specific hard label)
    assert classify_stage_failure(
        "ALIGNMENT",
        reason="live alignment did not complete: KernelBridgeError: "
        "token mismatch, kernel denied by bridge",
    ) in (StageFailureClass.AUTHORIZATION, StageFailureClass.HARD_SAFETY)
    # Non-safety feasibility text -> PLANNING (recoverable)
    assert classify_stage_failure(
        "ALIGNMENT",
        reason="no_feasible_executable_entry_candidate",
    ) is StageFailureClass.PLANNING
    # Non-safety evidence text -> EVIDENCE (recoverable)
    assert classify_stage_failure(
        "ALIGNMENT",
        reason="telemetry_evidence_expired_during_selection",
    ) is StageFailureClass.EVIDENCE


def test_r1_13_evidence_expiry_is_evidence_blocked():
    decision = TaskContinuationController().handle_stage_failure(
        "POST_ALIGNMENT_OBSERVATION",
        "no qualified FORWARD telemetry phase",
        failure_class="EVIDENCE",
    )
    assert decision.task_state is TaskContinuationState.EVIDENCE_BLOCKED


def test_r1_14_planning_failure_is_planning_deferred():
    decision = TaskContinuationController().handle_stage_failure(
        "ALIGNMENT",
        "no_feasible_executable_entry_candidate",
        failure_class="PLANNING",
    )
    assert decision.task_state is TaskContinuationState.PLANNING_DEFERRED


def test_r1_15_non_safety_local_motion_is_local_stop():
    decision = TaskContinuationController().handle_stage_failure(
        "APPROACH",
        "approach_distance_above_tolerance",
        failure_class="LOCAL_MOTION",
    )
    assert decision.task_state is TaskContinuationState.LOCAL_STOP


def test_r1_extractor_reads_real_kernel_denial_artifact():
    facts = extract_safety_facts(_KERNEL_DENIED_TX)
    assert facts["kernel_denied"] is True
    facts_ok = extract_safety_facts(
        {"authorized": True, "status": "completed", "reason": "executed"}
    )
    assert facts_ok["kernel_denied"] is False
    facts_failed = extract_safety_facts(
        {"authorized": True, "status": "failed"}
    )
    assert facts_failed["kernel_failed"] is True


def test_r1_orchestrator_wires_stage_payloads_at_every_boundary():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    assert source.count("stage_payloads=(") >= 10
    for request_id in (
        "stage-binding-blocked",
        "stage-approach-failed",
        "stage-target-verification-failed",
        "stage-entry-authorization-failed",
        "stage-alignment-failed",
        "stage-alignment-pose-handoff",
        "stage-post-alignment-reobservation",
        "stage-post-alignment-entry-audit",
        "stage-entry-restaging",
    ):
        anchor = source.index(f'{request_id}"')
        call_start = source.rindex("_stage_task_failure(", 0, anchor)
        segment = source[call_start:anchor]
        assert "stage_payloads=(" in segment or (
            "stage_payloads=_entry_failure_stage_payloads(" in segment
        )


def test_r1_restaging_record_carries_source_entry_safety_facts():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    capture_at = source.index('record["source_entry"]')
    eligibility_at = source.index(
        "restaging_eligibility(\n        entry_result"
    )
    assert capture_at < eligibility_at, (
        "source_entry must be captured before the eligibility early-return"
    )
    for key in (
        '"collision_events"',
        '"kernel_executions"',
        '"safety_failures"',
        '"stop_reason"',
        '"operator_abort"',
    ):
        assert key in source[capture_at:eligibility_at]


# --- resume rejection (spec tests 16-28) -----------------------------------

def test_r1_16_fingerprint_mismatch_is_explicit_resume_rejected(tmp_path):
    state_file = save_task_run_state(
        _make_task_run_state(), tmp_path / "fp"
    )
    loaded = load_task_run_state(state_file)
    decision = resume_eligibility(loaded, scenario_config_hash="0" * 64)
    assert decision.ok is False
    assert decision.reason == "scenario_config_hash_mismatch"


def test_r1_17_corrupt_json_maps_to_state_file_corrupt(tmp_path):
    bad = tmp_path / "corrupt"
    bad.mkdir()
    (bad / "task_run_state.json").write_text("{broken json")
    with pytest.raises(json.JSONDecodeError):
        load_task_run_state(bad / "task_run_state.json")


def test_r1_18_incompatible_schema_maps_to_schema_rejection(tmp_path):
    bad = tmp_path / "schema"
    bad.mkdir()
    (bad / "task_run_state.json").write_text(
        json.dumps({"schema": "other.v9", "task_id": "x"})
    )
    with pytest.raises(TaskRunStateError):
        load_task_run_state(bad / "task_run_state.json")


def test_r1_19_missing_file_maps_to_state_file_missing(tmp_path):
    with pytest.raises(FileNotFoundError):
        load_task_run_state(tmp_path / "absent" / "task_run_state.json")


def test_r1_orchestrator_rejection_is_explicit_terminal_before_task_init():
    # R2 contract: the rejection gate runs BEFORE output dir creation and
    # TraceRecorder; it returns 5 without writing output/result.json, and
    # only writes a dedicated resume_rejected.json diagnostic when the
    # output dir already exists and the file is absent.
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    assert source.count("RESUME_REJECTED") >= 6
    gate_at = source.index("    prior_task_state = None")
    output_at = source.index("    output = Path(args.output_dir)")
    trace_at = source.index(
        "trace_recorder = TraceRecorder(", output_at
    )
    rejection_return = source.index("            return 5")
    session_at = source.index("session = nav01b.Session(")
    assert gate_at < rejection_return < output_at < trace_at < session_at
    gate_segment = source[gate_at:rejection_return]
    assert "nav01b.Session(" not in gate_segment
    assert "spawn_vehicle" not in gate_segment
    assert 'result["status"] = "RESUME_REJECTED"' not in gate_segment
    assert 'output / "result.json"' not in gate_segment
    # Dedicated, non-overwriting diagnostic.
    assert "resume_rejected.json" in gate_segment
    assert "not diagnostic.exists()" in gate_segment
    assert "output_path_early.is_dir()" in gate_segment
    # Rejection reason vocabulary for every required case.
    for marker in (
        "state_file_missing",
        "state_file_corrupt",
        "state_schema_incompatible",
        "state_file_unreadable",
    ):
        assert f'"RESUME_REJECTED:{marker}"' in source
    assert 'f"RESUME_REJECTED:{resume_decision.reason}"' in source
    # The honored branch (adoption) only runs for a validated state.
    assert (
        "if args.resume_from and prior_task_state is not None:" in source
    )

def test_r1_20_budget_exhausted_rejection_reason():
    state_file = save_task_run_state(
        _make_task_run_state(recovery={"max_cycles": 3, "cycles_used": 3}),
        Path(tempfile.mkdtemp()) / "exh",
    )
    decision = resume_eligibility(
        load_task_run_state(state_file), scenario_config_hash=CONFIG_HASH_R1
    )
    assert decision.ok is False
    assert decision.reason == "recovery_budget_exhausted"


def test_r1_21_persisted_hard_stop_rejects_auto_recovery(tmp_path):
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "ENTRY",
        "entry collision",
        failure_class="EVIDENCE",
        stage_payloads=({"collision_events": [{"x": 1}]},),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    state_file = save_task_run_state(
        build_task_run_state(
            task_id="cap08c-02",
            scenario_config_hash=CONFIG_HASH_R1,
            task_state=decision.task_state.value,
            safety_facts=dict(decision.safety_facts),
        ),
        tmp_path / "hard",
    )
    refused = resume_eligibility(
        load_task_run_state(state_file), scenario_config_hash=CONFIG_HASH_R1
    )
    assert refused.ok is False
    assert refused.reason == "task_state_not_recoverable"


def _make_task_run_state(**overrides):
    base = dict(
        task_id="cap08c-02",
        scenario_config_hash=CONFIG_HASH_R1,
        task_state="PLANNING_DEFERRED",
        failed_stage="ALIGNMENT",
        recovery={"max_cycles": 3, "cycles_used": 1},
        run_dirs=["/prior/run/dir"],
        attempted_candidates=[
            {
                "candidate_id": "ARC_LINE_ARC_RSR_R3.875",
                "stage": "ALIGNMENT",
                "reason": "preview_obstacle_clearance",
                "at_utc": "2026-12-24T00:00:00+00:00",
                "failure_class": "PLANNING",
            }
        ],
        transitions=[{"at_utc": "t0", "to_state": "PLANNING_DEFERRED"}],
    )
    base.update(overrides)
    return build_task_run_state(**base)


def test_r1_22_24_rejections_never_initialize_new_task_or_mutate_state(tmp_path):
    # Source-level: the honored branch is the ONLY place that adopts state,
    # and the rejection branch returns before task initialization.
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    resume_at = source.index("if args.resume_from:")
    rejection_return = source.index("            return 5")
    session_at = source.index("session = nav01b.Session(")
    assert resume_at < rejection_return < session_at, (
        "RESUME_REJECTED must exit before Session/task initialization"
    )
    rejection_segment = source[resume_at:rejection_return]
    assert "nav01b.Session(" not in rejection_segment
    assert "spawn_vehicle" not in rejection_segment
    honored = source.index("continuation.adopt(prior_task_state)")
    assert honored > rejection_return  # honored path continues past the exit
    assert source.count("save_task_run_state(") == 1  # only _persist path
    # Dynamic: eligibility evaluation is pure — original file untouched and
    # no new files created next to it.
    state_file = save_task_run_state(_make_task_run_state(), tmp_path / "s")
    raw_before = (state_file).read_bytes()
    decision = resume_eligibility(
        load_task_run_state(state_file), scenario_config_hash="f" * 64
    )
    assert decision.ok is False
    assert state_file.read_bytes() == raw_before
    assert sorted(p.name for p in state_file.parent.iterdir()) == [
        "task_run_state.json"
    ]


def test_r1_25_27_legal_resume_preserves_identity_history_and_ledger():
    controller = TaskContinuationController()
    prior = _make_task_run_state()
    decision = resume_eligibility(prior, scenario_config_hash=CONFIG_HASH_R1)
    assert decision.ok is True
    controller.adopt(prior)
    # task_id is preserved (single production task identity)
    assert prior.task_id == "cap08c-02"
    # run_dirs lineage inherited and appended (never rebuilt empty)
    assert controller.inherited_run_dirs == ["/prior/run/dir"]
    # candidate ledger and budget carried across
    assert [item.candidate_id for item in controller.ledger] == [
        "ARC_LINE_ARC_RSR_R3.875"
    ]
    assert controller.budget.cycles_used == 1
    assert controller.transitions


def test_r1_persisted_deferral_appends_to_inherited_run_dirs(tmp_path):
    controller = TaskContinuationController()
    prior = _make_task_run_state()
    controller.adopt(prior)
    new_dir = str(tmp_path / "current_run")
    controller.handle_stage_failure(
        "ALIGNMENT",
        "no_feasible_executable_entry_candidate",
        failure_class="PLANNING",
    )
    run_dirs = list(controller.inherited_run_dirs)
    if new_dir not in run_dirs:
        run_dirs.append(new_dir)
    state = build_task_run_state(
        task_id="cap08c-02",
        scenario_config_hash=CONFIG_HASH_R1,
        task_state=TaskContinuationState.PLANNING_DEFERRED.value,
        run_dirs=run_dirs,
        recovery={
            "max_cycles": controller.budget.max_cycles,
            "cycles_used": controller.budget.cycles_used,
        },
        attempted_candidates=controller.ledger_records(),
        transitions=list(controller.transitions),
    )
    state_file = save_task_run_state(state, Path(new_dir))
    loaded = load_task_run_state(state_file)
    assert loaded.run_dirs == ["/prior/run/dir", new_dir]
    assert len(loaded.attempted_candidates) == 1
    assert loaded.transitions[0]["to_state"] == "PLANNING_DEFERRED"


def test_r1_28_no_resume_argument_creates_fresh_task():
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    assert 'parser.add_argument(\n        "--resume-from",' in source
    assert 'default=None' in source[
        source.index('"--resume-from"'): source.index('"--resume-from"') + 200
    ]


def test_r1_29_deferred_never_becomes_completed():
    assert (
        TaskContinuationController.completion_gate_state("PARKING_COMPLETED")
        is TaskContinuationState.TASK_COMPLETED
    )
    assert TaskContinuationController.completion_gate_state("NOT_COMPLETED") is None
    source = LIVE_SCRIPT.read_text(encoding="utf-8")
    persisted = source[
        source.index("def _persist_task_run_state(") : source.index(
            "def _stage_task_failure("
        )
    ]
    assert "parking_completed" not in persisted


def test_r1_safety_facts_recorded_in_persisted_state(tmp_path):
    controller = TaskContinuationController()
    decision = controller.handle_stage_failure(
        "APPROACH",
        "approach failed",
        failure_class="LOCAL_MOTION",
        stage_payloads=({"collision_events": [{"other_actor_id": 841}]},),
    )
    assert decision.task_state is TaskContinuationState.HARD_STOP
    state_file = save_task_run_state(
        build_task_run_state(
            task_id="cap08c-02",
            scenario_config_hash=CONFIG_HASH_R1,
            task_state=decision.task_state.value,
            failure_class=decision.failure_class.value,
            safety_facts=dict(decision.safety_facts),
            transitions=list(controller.transitions),
        ),
        tmp_path,
    )
    append_state_transition(tmp_path, dict(controller.transitions[-1]))
    loaded = load_task_run_state(state_file)
    assert loaded.safety_facts["collision"] is True
    transition = json.loads(
        (tmp_path / "task_state_transitions.jsonl").read_text().splitlines()[0]
    )
    assert transition["safety"]["collision"] is True
