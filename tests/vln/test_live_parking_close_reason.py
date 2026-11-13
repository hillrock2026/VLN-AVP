"""Tests for live parking close_reason classification (P1-2).

These tests verify the production determine_session_close_reason() function
directly, using real production state structures.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from vln.session_closure import determine_session_close_reason


def _make_run_state_with_revision(
    stage: str,
    status: str,
    failure: str | None = None,
) -> dict:
    """Helper to create a run_state dict with a revision entry."""
    run_state = {
        "revisions": [
            {
                "stage": stage,
                "status": status,
                "context_revision": 123,
                "turn": 1,
                "request_id": f"test-{stage}",
            }
        ],
    }
    if failure is not None:
        run_state["failure"] = failure
    return run_state


def test_close_reason_success_when_parking_completed():
    """SUCCESS when parking_completed is True."""
    result = {"parking_completed": True}
    state = {
        "current_stage": "COMPLETED",
        "completion_gate": {"parking_completed": True},
    }
    run_state = {"revisions": []}

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SUCCESS"


def test_close_reason_safety_stop_for_target_verification_raise():
    """SAFETY_STOP when TARGET_VERIFICATION fails via raise RuntimeError.

    This is the critical P1-2 fix: raise RuntimeError with result["error"]
    should still be SAFETY_STOP if the last revision status is safe_stop.
    """
    result = {"error": "RuntimeError: live target verification failed"}
    state = {"current_stage": "TARGET_VERIFICATION"}
    run_state = _make_run_state_with_revision(
        "TARGET_VERIFICATION",
        "safe_stop",
        failure="live target verification failed",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_binding_blocked():
    """SAFETY_STOP when TARGET_BINDING is blocked."""
    result = {"error": "RuntimeError: live target binding did not select bay03"}
    state = {"current_stage": "TARGET_BINDING"}
    run_state = _make_run_state_with_revision(
        "TARGET_BINDING",
        "blocked",
        failure="live target binding did not select bay03/park_slot",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_goal_understanding_blocked():
    """SAFETY_STOP when GOAL_UNDERSTANDING is blocked."""
    result = {"error": "RuntimeError: task understanding failed"}
    state = {"current_stage": "GOAL_UNDERSTANDING"}
    run_state = _make_run_state_with_revision(
        "GOAL_UNDERSTANDING",
        "blocked",
        failure="task understanding failed",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_approach_failed():
    """SAFETY_STOP when APPROACH fails."""
    result = {"error": "RuntimeError: live approach did not reach park_entry"}
    state = {"current_stage": "APPROACH"}
    run_state = _make_run_state_with_revision(
        "APPROACH",
        "safe_stop",
        failure="live approach did not reach park_entry",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_entry_failed():
    """SAFETY_STOP when ENTRY fails (non-raise path)."""
    result = {}
    state = {"current_stage": "ENTRY"}
    run_state = _make_run_state_with_revision(
        "ENTRY",
        "safe_stop",
        failure="Entry did not complete",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_failure_for_generic_failure():
    """FAILURE for generic failure without safe_stop/blocked status."""
    result = {}
    state = {"current_stage": "ALIGNMENT"}
    run_state = _make_run_state_with_revision(
        "ALIGNMENT",
        "failed",
        failure="live alignment did not complete",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_exception_when_unexpected_error():
    """EXCEPTION when result has error but no run_state failure."""
    result = {"error": "ValueError: unexpected Python error"}
    state = {"current_stage": "GOAL_UNDERSTANDING"}
    run_state = {"revisions": []}

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "EXCEPTION"


def test_close_reason_failure_when_no_failure_message():
    """FAILURE when no failure message but not completed."""
    result = {}
    state = {"current_stage": "ENTRY"}
    run_state = {"revisions": [{"stage": "ENTRY", "status": "running"}]}

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_not_success_without_parking_completed():
    """Not SUCCESS even if current_stage is COMPLETED but parking_completed is False."""
    result = {"parking_completed": False}
    state = {
        "current_stage": "COMPLETED",
        "completion_gate": {"parking_completed": False},
    }
    run_state = _make_run_state_with_revision(
        "COMPLETED",
        "completed",
        failure="final verification or completion gate did not complete",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_pre_entry_exception_no_stage_history():
    """EXCEPTION for pre-entry exception with no stage history."""
    result = {"error": "RuntimeError: CARLA connection failed"}
    state = {"current_stage": "GOAL_UNDERSTANDING"}
    run_state = {"revisions": []}

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "EXCEPTION"


def test_close_reason_empty_revisions():
    """FAILURE when revisions is empty and no error."""
    result = {}
    state = {"current_stage": "GOAL_UNDERSTANDING"}
    run_state = {"revisions": []}

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_revisions_missing_status():
    """FAILURE when last revision missing status field."""
    result = {}
    state = {"current_stage": "APPROACH"}
    run_state = {
        "revisions": [
            {
                "stage": "APPROACH",
                "context_revision": 123,
            }
        ],
        "failure": "approach failed",
    }

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_historical_safe_stop_not_final():
    """SUCCESS when historical safe_stop but final result is parking_completed."""
    result = {"parking_completed": True}
    state = {
        "current_stage": "COMPLETED",
        "completion_gate": {"parking_completed": True},
    }
    run_state = {
        "revisions": [
            {"stage": "APPROACH", "status": "safe_stop"},
            {"stage": "APPROACH", "status": "completed"},
            {"stage": "COMPLETED", "status": "completed"},
        ],
    }

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SUCCESS"


def test_close_reason_safety_stop_for_target_binding_raise():
    """SAFETY_STOP when TARGET_BINDING raises RuntimeError."""
    result = {"error": "RuntimeError: target binding failed"}
    state = {"current_stage": "TARGET_BINDING"}
    run_state = _make_run_state_with_revision(
        "TARGET_BINDING",
        "blocked",
        failure="target binding did not select bay03/park_slot",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_failure_with_run_state_failure_no_safe_stop():
    """FAILURE when run_state has failure but last revision is not safe_stop/blocked."""
    result = {}
    state = {"current_stage": "FINAL_VERIFICATION"}
    run_state = _make_run_state_with_revision(
        "FINAL_VERIFICATION",
        "completed",
        failure="final verification incomplete",
    )

    reason = determine_session_close_reason(result, state, run_state)
    assert reason == "FAILURE"
