"""Tests for live parking close_reason classification (P1-2)."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))


def _make_state(
    current_stage: str = "GOAL_UNDERSTANDING",
    parking_completed: bool = False,
    stage_status: str = "running",
) -> dict:
    """Helper to create a state dict for testing."""
    return {
        "current_stage": current_stage,
        "completion_gate": {"parking_completed": parking_completed},
        "stage_results": {
            current_stage: {"status": stage_status, "ok": stage_status == "completed"}
        },
    }


def _determine_close_reason(
    result: dict,
    state: dict,
    run_state: dict,
) -> str:
    """Replicate the close_reason determination logic from carla_cap08c02_live_parking.py."""
    if result.get("error"):
        return "EXCEPTION"
    elif state.get("current_stage") == "COMPLETED" and (
        (state.get("completion_gate") or {}).get("parking_completed") is True
    ):
        return "SUCCESS"
    else:
        last_stage = state.get("current_stage")
        stage_result = (state.get("stage_results") or {}).get(last_stage) or {}
        stage_status = stage_result.get("status")
        if stage_status in ("safe_stop", "blocked"):
            return "SAFETY_STOP"
        elif run_state.get("failure"):
            return "FAILURE"
        else:
            return "FAILURE"


def test_close_reason_success_when_parking_completed():
    """SUCCESS when parking_completed is True."""
    result = {"parking_completed": True}
    state = _make_state("COMPLETED", parking_completed=True, stage_status="completed")
    run_state = {}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "SUCCESS"


def test_close_reason_safety_stop_for_target_verification_failed():
    """SAFETY_STOP when target verification fails (safe_stop status)."""
    result = {}
    state = _make_state("TARGET_VERIFICATION", stage_status="safe_stop")
    run_state = {"failure": "live target verification failed"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_binding_failed():
    """SAFETY_STOP when binding fails (blocked status)."""
    result = {}
    state = _make_state("TARGET_BINDING", stage_status="blocked")
    run_state = {"failure": "live target binding did not select bay03/park_slot"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_approach_failed():
    """SAFETY_STOP when approach fails (safe_stop status)."""
    result = {}
    state = _make_state("APPROACH", stage_status="safe_stop")
    run_state = {"failure": "live approach did not reach park_entry"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_failure_for_generic_failure():
    """FAILURE for generic failure without safe_stop/blocked status."""
    result = {}
    state = _make_state("ALIGNMENT", stage_status="failed")
    run_state = {"failure": "live alignment did not complete"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_exception_when_error_present():
    """EXCEPTION when result has error field."""
    result = {"error": "RuntimeError: something went wrong"}
    state = _make_state("GOAL_UNDERSTANDING")
    run_state = {}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "EXCEPTION"


def test_close_reason_failure_when_no_failure_message():
    """FAILURE when no failure message but not completed."""
    result = {}
    state = _make_state("ENTRY", stage_status="running")
    run_state = {}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_not_success_without_parking_completed():
    """Not SUCCESS even if current_stage is COMPLETED but parking_completed is False."""
    result = {"parking_completed": False}
    state = _make_state("COMPLETED", parking_completed=False, stage_status="completed")
    run_state = {"failure": "final verification or completion gate did not complete"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "FAILURE"


def test_close_reason_safety_stop_for_entry_failed():
    """SAFETY_STOP when entry fails (safe_stop status)."""
    result = {}
    state = _make_state("ENTRY", stage_status="safe_stop")
    run_state = {"failure": "Entry did not complete"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"


def test_close_reason_safety_stop_for_goal_understanding_blocked():
    """SAFETY_STOP when goal understanding is blocked."""
    result = {}
    state = _make_state("GOAL_UNDERSTANDING", stage_status="blocked")
    run_state = {"failure": "task understanding failed"}

    reason = _determine_close_reason(result, state, run_state)
    assert reason == "SAFETY_STOP"
